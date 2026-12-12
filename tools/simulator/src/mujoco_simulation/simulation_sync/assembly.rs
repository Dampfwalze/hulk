use bevy::{
    asset::AssetId,
    ecs::{query::QueryData, system::SystemParam},
    platform::collections::{HashMap, HashSet},
    prelude::*,
};
use mujoco_rs::prelude::*;

use crate::mujoco_simulation::{
    MujocoSimulation,
    conversion::BevyToMujoco,
    identification::{MujocoItemId, MujocoItemName, MujocoItemOf},
    scope::{MujocoInstance, MujocoInstanceKey, MujocoMount, MujocoPrivateSpec, SCOPE_SEPARATOR},
    spec::{MujocoSpec, MujocoSpecs},
    world_items::body::MujocoBody,
};

/// One resolved child scope beneath a [`MujocoSimulation`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) struct ScopeEntry {
    pub entity: Entity,
    pub enclosing: Entity,
    pub prefix: String,
    pub mount_body_name: String,
}

/// Child scopes collected by Phase 1 and handed off through
/// [`MujocoSpecRecompiled`](super::MujocoSpecRecompiled) to Phase 3.
pub(super) type ScopeLayout = Vec<ScopeEntry>;

pub(super) fn scope_for_compiled_name(scopes: &[ScopeEntry], compiled_name: &str) -> Option<Entity> {
    scopes
        .iter()
        .filter(|entry| compiled_name.starts_with(&entry.prefix))
        .max_by_key(|entry| entry.prefix.len())
        .map(|entry| entry.entity)
}

#[derive(QueryData)]
struct ScopeNodeQuery {
    key: Option<&'static MujocoInstanceKey>,
    instance: Option<&'static MujocoInstance>,
    private_spec: Option<&'static MujocoPrivateSpec>,
    mount: Option<&'static MujocoMount>,
    transform: Option<&'static Transform>,
}

#[derive(SystemParam)]
pub(super) struct AssemblyQueries<'w, 's> {
    children: Query<'w, 's, &'static Children>,
    nodes: Query<'w, 's, ScopeNodeQuery>,
    bodies: Query<
        'w,
        's,
        (
            &'static MujocoItemOf,
            &'static MujocoItemId,
            Option<&'static MujocoItemName>,
        ),
        With<MujocoBody>,
    >,
    nested_sims: Query<'w, 's, (), With<MujocoSimulation>>,
}

#[derive(Clone)]
struct FrameState {
    enclosing_scope: Entity,
    enclosing_prefix: String,
    /// `None` indicates an unnamed reconciled `MujocoBody` ancestor.
    mount_body: Option<String>,
    relative_transform: Transform,
}

/// Walks the Bevy `Children` hierarchy under `sim_entity` in parent-first order
/// and deep-copy attaches every ready child spec onto its mount body and pose.
pub(super) fn assemble_children(
    sim_entity: Entity,
    root_asset_id: AssetId<MujocoSpec>,
    queries: &AssemblyQueries,
    specs: &mut MujocoSpecs,
) -> Result<(Option<MjSpec>, ScopeLayout)> {
    let mut assembled: Option<MjSpec> = None;
    let mut scopes = Vec::new();
    let mut sibling_keys: HashMap<Entity, HashSet<String>> = HashMap::new();

    let mut stack = vec![(
        sim_entity,
        FrameState {
            enclosing_scope: sim_entity,
            enclosing_prefix: String::new(),
            mount_body: Some("world".to_owned()),
            relative_transform: Transform::IDENTITY,
        },
    )];

    while let Some((parent, state)) = stack.pop() {
        let Ok(children) = queries.children.get(parent) else {
            continue;
        };

        let mut next_entries = Vec::new();

        for child in children.iter() {
            if queries.nested_sims.contains(child) {
                continue;
            }
            let Ok(node) = queries.nodes.get(child) else {
                continue;
            };
            let own_transform = node.transform.copied().unwrap_or(Transform::IDENTITY);

            if let Some(key) = node.key {
                validate_key(key.as_str(), child)?;

                if !sibling_keys
                    .entry(state.enclosing_scope)
                    .or_default()
                    .insert(key.as_str().to_owned())
                {
                    return Err(format!(
                        "Duplicate MuJoCo instance key '{}' under scope {}",
                        key.as_str(),
                        state.enclosing_scope
                    )
                    .into());
                }

                let effective_spec = node
                    .private_spec
                    .map(|p| p.0.id())
                    .or_else(|| node.instance.map(|i| i.0.id()));

                // Still loading: keep this scope and its entire subtree pending.
                if let Some(asset_id) = effective_spec
                    && specs.metadata(asset_id).is_none()
                {
                    continue;
                }

                let (mount_body_name, frame_pose) =
                    resolve_mount(child, node.mount, own_transform, &state)?;
                let prefix = format!(
                    "{}{}{SCOPE_SEPARATOR}",
                    state.enclosing_prefix,
                    key.as_str()
                );

                if let Some(child_asset_id) = effective_spec {
                    let target = match assembled.as_mut() {
                        Some(spec) => spec,
                        None => {
                            let root_spec = specs
                                .get_mut_untracked(root_asset_id)
                                .ok_or("Simulation root spec not available in store")?;
                            assembled.insert(
                                root_spec
                                    .try_clone()
                                    .map_err(|err| format!("Failed to clone root spec: {err}"))?,
                            )
                        }
                    };
                    attach_child_spec(
                        target,
                        child,
                        child_asset_id,
                        &mount_body_name,
                        &prefix,
                        frame_pose,
                        specs,
                    )?;
                } else {
                    let check_spec = match assembled.as_ref() {
                        Some(spec) => spec,
                        None => specs
                            .get_mut_untracked(root_asset_id)
                            .ok_or("Simulation root spec not available in store")?,
                    };
                    if mount_body_name != "world" && check_spec.body(&mount_body_name).is_none() {
                        return Err(format!(
                            "Mount body '{mount_body_name}' not found for scope {child}"
                        )
                        .into());
                    }
                }

                scopes.push(ScopeEntry {
                    entity: child,
                    enclosing: state.enclosing_scope,
                    prefix: prefix.clone(),
                    mount_body_name: mount_body_name.clone(),
                });

                next_entries.push((
                    child,
                    FrameState {
                        enclosing_scope: child,
                        enclosing_prefix: prefix,
                        mount_body: Some(mount_body_name),
                        relative_transform: frame_pose,
                    },
                ));
            } else {
                let next_state = if let Ok((owner, id, name)) = queries.bodies.get(child)
                    && owner.0 == sim_entity
                {
                    let mount_body = if id.id() == 0 {
                        Some("world".to_owned())
                    } else {
                        name.map(|n| n.name().to_owned())
                    };
                    FrameState {
                        enclosing_scope: state.enclosing_scope,
                        enclosing_prefix: state.enclosing_prefix.clone(),
                        mount_body,
                        relative_transform: Transform::IDENTITY,
                    }
                } else {
                    FrameState {
                        enclosing_scope: state.enclosing_scope,
                        enclosing_prefix: state.enclosing_prefix.clone(),
                        mount_body: state.mount_body.clone(),
                        relative_transform: state.relative_transform * own_transform,
                    }
                };
                next_entries.push((child, next_state));
            }
        }

        // Push in reverse so siblings are visited in `Children` order.
        stack.extend(next_entries.into_iter().rev());
    }

    Ok((assembled, scopes))
}

fn validate_key(key: &str, entity: Entity) -> Result {
    if key.is_empty() || key.contains('\0') || key.contains(SCOPE_SEPARATOR) {
        return Err(format!("Invalid MuJoCo instance key '{key}' on entity {entity}").into());
    }
    Ok(())
}

fn resolve_mount(
    scope_entity: Entity,
    mount: Option<&MujocoMount>,
    own_transform: Transform,
    state: &FrameState,
) -> Result<(String, Transform)> {
    match mount.unwrap_or(&MujocoMount::Inherit) {
        MujocoMount::World => Ok(("world".to_owned(), own_transform)),
        MujocoMount::LocalBody(local_name) => {
            if local_name.is_empty() {
                return Err(
                    format!("MujocoMount::LocalBody on {scope_entity} must not be empty").into(),
                );
            }
            let compiled = if local_name == "world" && state.enclosing_prefix.is_empty() {
                "world".to_owned()
            } else {
                format!("{}{local_name}", state.enclosing_prefix)
            };
            Ok((compiled, own_transform))
        }
        MujocoMount::Inherit => {
            let body = state.mount_body.clone().ok_or_else(|| {
                format!("Cannot inherit-mount {scope_entity} onto an unnamed MujocoBody")
            })?;
            Ok((body, state.relative_transform * own_transform))
        }
    }
}

fn attach_child_spec(
    assembled: &mut MjSpec,
    scope_entity: Entity,
    child_asset_id: AssetId<MujocoSpec>,
    mount_body_name: &str,
    prefix: &str,
    frame_pose: Transform,
    specs: &mut MujocoSpecs,
) -> Result {
    let child_spec = specs
        .get_mut_untracked(child_asset_id)
        .ok_or_else(|| format!("Child spec for scope {scope_entity} not available in store"))?;
    let mut child_working = child_spec
        .try_clone()
        .map_err(|err| format!("Failed to clone child spec for {scope_entity}: {err}"))?;

    let mount_body = if mount_body_name == "world" {
        assembled.world_body_mut()
    } else {
        assembled.body_mut(mount_body_name).ok_or_else(|| {
            format!("Mount body '{mount_body_name}' not found for scope {scope_entity}")
        })?
    };

    if (frame_pose.scale - Vec3::ONE).length_squared() > 1e-6 {
        warn!(
            entity = ?scope_entity,
            scale = ?frame_pose.scale,
            "Non-unit Transform scale on MuJoCo scope is ignored during attachment"
        );
    }

    let pos: [f64; 3] = frame_pose.translation.to_mujoco();
    let quat: [f64; 4] = frame_pose.rotation.normalize().to_mujoco();
    let frame = mount_body.add_frame();
    frame.with_pos(pos).with_quat(quat);
    frame
        .attach_by_deep_copy(&mut child_working, prefix, "")
        .map_err(|err| {
            format!(
                "Failed to attach scope {scope_entity} (prefix '{prefix}') onto '{mount_body_name}': {err}"
            )
        })?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use std::path::Path;

    use bevy::{
        asset::{
            AssetPlugin, LoadState,
            io::{
                AssetSourceBuilder, AssetSourceId,
                memory::{Dir, MemoryAssetReader},
            },
        },
        ecs::system::RunSystemOnce,
    };

    use super::*;
    use crate::mujoco_simulation::{
        self, MujocoAssemblyError, MujocoAssemblyFailed, MujocoItemScope, MujocoScope,
        MujocoSimulationData, MujocoVfs,
        assets::mesh::MujocoMeshAsset,
        identification::MujocoItemIndex,
        simulation_sync::{
            MujocoSimulationDirty, MujocoSpecRecompiled, dirty_queue::SyncSimulation,
        },
        world_items::geom::MujocoGeom,
    };

    fn sim_app() -> App {
        let mut app = App::new();
        app.add_plugins((
            MinimalPlugins,
            AssetPlugin::default(),
            mujoco_simulation::vfs::plugin,
            mujoco_simulation::spec::plugin,
            mujoco_simulation::asset_loader::plugin,
            mujoco_simulation::scope::plugin,
            mujoco_simulation::identification::plugin,
            mujoco_simulation::components::plugin,
            mujoco_simulation::simulation_sync::plugin,
            mujoco_simulation::world_items::plugin,
            mujoco_simulation::assets::plugin,
            mujoco_simulation::groups::plugin,
        ))
        .init_asset::<Mesh>()
        .init_asset::<Image>()
        .init_asset::<StandardMaterial>();
        app
    }

    fn add_xml_spec(app: &mut App, xml: &str) -> Handle<MujocoSpec> {
        let xml = xml.to_owned();
        app.world_mut()
            .run_system_once(move |mut specs: MujocoSpecs| {
                specs.add(MjSpec::from_xml_string(&xml).unwrap())
            })
            .unwrap()
    }

    #[test]
    fn direct_root_spec_edit_recompiles_plain_root() {
        let mut app = sim_app();
        #[derive(Resource, Default)]
        struct Counts {
            syncs: usize,
            recompiled: usize,
        }
        app.init_resource::<Counts>()
            .add_observer(|_: On<SyncSimulation>, mut c: ResMut<Counts>| {
                c.syncs += 1;
            })
            .add_observer(|_: On<MujocoSpecRecompiled>, mut c: ResMut<Counts>| {
                c.recompiled += 1;
            });

        let root_handle = add_xml_spec(
            &mut app,
            r#"<mujoco><worldbody><body name="a"/></worldbody></mujoco>"#,
        );
        let sim = app
            .world_mut()
            .spawn(MujocoSimulation(root_handle.clone()))
            .id();
        app.update();

        assert_eq!(app.world().resource::<Counts>().syncs, 1);
        assert_eq!(app.world().resource::<Counts>().recompiled, 1);

        // Edit the root spec directly -> single sync + recompile.
        app.world_mut()
            .run_system_once(move |mut specs: MujocoSpecs| {
                specs
                    .get_mut(&root_handle)
                    .unwrap()
                    .world_body_mut()
                    .add_body()
                    .with_name("b");
            })
            .unwrap();
        app.update();

        assert_eq!(app.world().resource::<Counts>().syncs, 2);
        assert_eq!(app.world().resource::<Counts>().recompiled, 2);
        assert!(
            app.world()
                .get::<MujocoItemIndex>(sim)
                .unwrap()
                .get_by_name::<MujocoBody>("b")
                .is_some()
        );
    }

    #[test]
    fn shared_template_attaches_two_instances_with_prefixes_poses_and_scopes() {
        let mut app = sim_app();
        let field_handle = add_xml_spec(
            &mut app,
            r#"<mujoco><worldbody><body name="Field">
                <geom name="pitch" type="plane" size="5 3 0.1"/>
            </body></worldbody></mujoco>"#,
        );
        let goal_handle = add_xml_spec(
            &mut app,
            r#"<mujoco><worldbody><body name="frame">
                <geom name="crossbar" type="box" size="0.1 1.0 0.1"/>
            </body></worldbody></mujoco>"#,
        );

        let sim = app.world_mut().spawn(MujocoSimulation(field_handle)).id();
        let home = app
            .world_mut()
            .spawn((
                ChildOf(sim),
                MujocoInstanceKey::new("home").unwrap(),
                MujocoInstance(goal_handle.clone()),
                MujocoMount::local_body("Field"),
                Transform::from_xyz(-4.5, 0.0, 0.0),
            ))
            .id();
        let away = app
            .world_mut()
            .spawn((
                ChildOf(sim),
                MujocoInstanceKey::new("away").unwrap(),
                MujocoInstance(goal_handle.clone()),
                MujocoMount::local_body("Field"),
                Transform::from_xyz(4.5, 0.0, 0.0),
            ))
            .id();

        app.update();

        let index = app.world().get::<MujocoItemIndex>(sim).unwrap();
        let field_body = index.get_by_name::<MujocoBody>("Field").unwrap();
        let home_frame = index.get_by_name::<MujocoBody>("home__frame").unwrap();
        let away_frame = index.get_by_name::<MujocoBody>("away__frame").unwrap();
        let home_bar = index.get_by_name::<MujocoGeom>("home__crossbar").unwrap();
        let away_bar = index.get_by_name::<MujocoGeom>("away__crossbar").unwrap();
        assert_ne!(home_frame, away_frame);
        assert_ne!(home_bar, away_bar);

        assert_eq!(
            app.world().get::<MujocoScope>(sim),
            Some(&MujocoScope {
                root: sim,
                enclosing: None,
                prefix: String::new(),
                mount_body: None,
            })
        );
        assert_eq!(
            app.world().get::<MujocoScope>(home),
            Some(&MujocoScope {
                root: sim,
                enclosing: Some(sim),
                prefix: "home__".to_owned(),
                mount_body: Some(field_body),
            })
        );
        assert_eq!(
            app.world().get::<MujocoScope>(away),
            Some(&MujocoScope {
                root: sim,
                enclosing: Some(sim),
                prefix: "away__".to_owned(),
                mount_body: Some(field_body),
            })
        );

        assert_eq!(
            app.world().get::<MujocoItemScope>(field_body),
            Some(&MujocoItemScope(sim))
        );
        assert_eq!(
            app.world().get::<MujocoItemScope>(home_bar),
            Some(&MujocoItemScope(home))
        );
        assert_eq!(
            app.world().get::<MujocoItemScope>(away_bar),
            Some(&MujocoItemScope(away))
        );

        let data = app.world().get::<MujocoSimulationData>(sim).unwrap();
        let home_id = app.world().get::<MujocoItemId>(home_frame).unwrap().id();
        let away_id = app.world().get::<MujocoItemId>(away_frame).unwrap().id();
        assert!((data.xpos()[home_id][0] - (-4.5)).abs() < 1e-5);
        assert!((data.xpos()[away_id][0] - 4.5).abs() < 1e-5);

        // Shared template spec must remain unmutated (no extra frames added by attach).
        let template = app
            .world()
            .non_send::<mujoco_simulation::MjSpecStore>()
            .get(&goal_handle)
            .unwrap();
        assert_eq!(template.frame_iter().count(), 0);
    }

    #[test]
    fn nested_and_spec_less_scopes_compose_prefixes_and_transforms() {
        let mut app = sim_app();
        let root_handle = add_xml_spec(&mut app, "<mujoco><worldbody/></mujoco>");
        let goal_handle = add_xml_spec(
            &mut app,
            r#"<mujoco><worldbody><body name="frame">
                <geom name="crossbar" type="box" size="0.1 1.0 0.1"/>
            </body></worldbody></mujoco>"#,
        );

        let sim = app.world_mut().spawn(MujocoSimulation(root_handle)).id();
        let field_scope = app
            .world_mut()
            .spawn((
                ChildOf(sim),
                MujocoInstanceKey::new("field").unwrap(),
                Transform::from_xyz(1.0, 0.0, 0.0),
            ))
            .id();
        let home_goal = app
            .world_mut()
            .spawn((
                ChildOf(field_scope),
                MujocoInstanceKey::new("home").unwrap(),
                MujocoInstance(goal_handle),
                Transform::from_xyz(-4.5, 0.0, 0.0),
            ))
            .id();
        let observer_goal = app
            .world_mut()
            .spawn((
                ChildOf(field_scope),
                MujocoInstanceKey::new("observer").unwrap(),
                Transform::from_xyz(2.0, 0.0, 0.0),
            ))
            .id();

        app.update();

        let index = app.world().get::<MujocoItemIndex>(sim).unwrap();
        let world_body = index.get_by_id::<MujocoBody>(0).unwrap();
        let home_frame = index
            .get_by_name::<MujocoBody>("field__home__frame")
            .unwrap();
        assert!(
            index
                .get_by_name::<MujocoGeom>("field__home__crossbar")
                .is_some()
        );
        assert_eq!(
            app.world().get::<MujocoScope>(field_scope),
            Some(&MujocoScope {
                root: sim,
                enclosing: Some(sim),
                prefix: "field__".to_owned(),
                mount_body: Some(world_body),
            })
        );
        assert_eq!(
            app.world().get::<MujocoScope>(home_goal),
            Some(&MujocoScope {
                root: sim,
                enclosing: Some(field_scope),
                prefix: "field__home__".to_owned(),
                mount_body: Some(world_body),
            })
        );
        assert_eq!(
            app.world().get::<MujocoScope>(observer_goal),
            Some(&MujocoScope {
                root: sim,
                enclosing: Some(field_scope),
                prefix: "field__observer__".to_owned(),
                mount_body: Some(world_body),
            })
        );

        let data = app.world().get::<MujocoSimulationData>(sim).unwrap();
        let home_id = app.world().get::<MujocoItemId>(home_frame).unwrap().id();
        assert!((data.xpos()[home_id][0] - (-3.5)).abs() < 1e-5);

        let private_handle = add_xml_spec(
            &mut app,
            r#"<mujoco><worldbody><body name="post"/></worldbody></mujoco>"#,
        );
        app.world_mut()
            .entity_mut(observer_goal)
            .insert(MujocoPrivateSpec(private_handle));
        app.update();

        let index = app.world().get::<MujocoItemIndex>(sim).unwrap();
        let post = index
            .get_by_name::<MujocoBody>("field__observer__post")
            .unwrap();
        assert_eq!(
            app.world().get::<MujocoItemScope>(post),
            Some(&MujocoItemScope(observer_goal))
        );
        let data = app.world().get::<MujocoSimulationData>(sim).unwrap();
        let post_id = app.world().get::<MujocoItemId>(post).unwrap().id();
        assert!((data.xpos()[post_id][0] - 3.0).abs() < 1e-5);
    }

    #[test]
    fn cross_directory_child_meshes_compile_cleanly_via_shared_vfs() {
        let dir = Dir::default();
        let tet = b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 2 3\nf 1 2 4\nf 1 3 4\nf 2 3 4\n";
        dir.insert_asset(
            Path::new("fields/match.xml"),
            br#"<mujoco>
                <asset><mesh name="pitch" file="pitch.obj"/></asset>
                <worldbody><body name="field"><geom name="g" type="mesh" mesh="pitch"/></body></worldbody>
            </mujoco>"#,
        );
        dir.insert_asset(Path::new("fields/pitch.obj"), tet);
        dir.insert_asset(
            Path::new("robots/bot.xml"),
            br#"<mujoco>
                <compiler meshdir="geo"/>
                <asset><mesh name="hull" file="hull.obj"/></asset>
                <worldbody><body name="base"><geom name="g" type="mesh" mesh="hull"/></body></worldbody>
            </mujoco>"#,
        );
        dir.insert_asset(Path::new("robots/geo/hull.obj"), tet);

        let reader = MemoryAssetReader { root: dir };
        let mut app = App::new();
        app.register_asset_source(
            AssetSourceId::from("mem"),
            AssetSourceBuilder::new(move || Box::new(reader.clone())),
        );
        app.add_plugins((
            MinimalPlugins,
            AssetPlugin::default(),
            mujoco_simulation::vfs::plugin,
            mujoco_simulation::spec::plugin,
            mujoco_simulation::asset_loader::plugin,
            mujoco_simulation::scope::plugin,
            mujoco_simulation::identification::plugin,
            mujoco_simulation::components::plugin,
            mujoco_simulation::simulation_sync::plugin,
        ));

        let server = app.world().resource::<AssetServer>();
        let root_handle: Handle<MujocoSpec> = server.load("mem://fields/match.xml");
        let bot_handle: Handle<MujocoSpec> = server.load("mem://robots/bot.xml");

        let sim = app
            .world_mut()
            .spawn(MujocoSimulation(root_handle.clone()))
            .id();
        let bot = app
            .world_mut()
            .spawn((
                ChildOf(sim),
                MujocoInstanceKey::new("bot_1").unwrap(),
                MujocoInstance(bot_handle.clone()),
            ))
            .id();

        for _ in 0..200 {
            app.update();
            let server = app.world().resource::<AssetServer>();
            if matches!(server.get_load_state(&root_handle), Some(LoadState::Loaded))
                && matches!(server.get_load_state(&bot_handle), Some(LoadState::Loaded))
                && app.world().get::<MujocoScope>(bot).is_some()
            {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(2));
        }

        let data = app.world().get::<MujocoSimulationData>(sim).unwrap();
        assert_eq!(data.model().nmesh(), 2);

        let index = app.world().get::<MujocoItemIndex>(sim).unwrap();
        let pitch_mesh = index.get_by_name::<MujocoMeshAsset>("pitch").unwrap();
        let hull_mesh = index.get_by_name::<MujocoMeshAsset>("bot_1__hull").unwrap();
        assert_eq!(
            app.world().get::<MujocoItemScope>(pitch_mesh),
            Some(&MujocoItemScope(sim))
        );
        assert_eq!(
            app.world().get::<MujocoItemScope>(hull_mesh),
            Some(&MujocoItemScope(bot))
        );
    }

    #[test]
    fn two_k1_robots_on_world_mount_share_vfs_and_preserve_free_joints() {
        let asset_dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("assets");
        let mut app = App::new();
        app.add_plugins((
            MinimalPlugins,
            AssetPlugin {
                file_path: asset_dir.to_string_lossy().into_owned(),
                unapproved_path_mode: bevy::asset::UnapprovedPathMode::Deny,
                ..default()
            },
            mujoco_simulation::vfs::plugin,
            mujoco_simulation::spec::plugin,
            mujoco_simulation::asset_loader::plugin,
            mujoco_simulation::scope::plugin,
            mujoco_simulation::identification::plugin,
            mujoco_simulation::components::plugin,
            mujoco_simulation::simulation_sync::plugin,
        ));

        let field_handle = add_xml_spec(
            &mut app,
            r#"<mujoco><worldbody><body name="Field"/></worldbody></mujoco>"#,
        );
        let k1_handle: Handle<MujocoSpec> =
            app.world().resource::<AssetServer>().load("k1_robot.xml");

        let sim = app.world_mut().spawn(MujocoSimulation(field_handle)).id();
        let home_1 = app
            .world_mut()
            .spawn((
                ChildOf(sim),
                MujocoInstanceKey::new("home_1").unwrap(),
                MujocoInstance(k1_handle.clone()),
                MujocoMount::World,
                Transform::from_xyz(-1.5, 0.0, 0.0),
            ))
            .id();
        let away_1 = app
            .world_mut()
            .spawn((
                ChildOf(sim),
                MujocoInstanceKey::new("away_1").unwrap(),
                MujocoInstance(k1_handle.clone()),
                MujocoMount::World,
                Transform::from_xyz(1.5, 0.0, 0.0),
            ))
            .id();

        for _ in 0..500 {
            app.update();
            if matches!(
                app.world()
                    .resource::<AssetServer>()
                    .get_load_state(&k1_handle),
                Some(LoadState::Loaded)
            ) && app.world().get::<MujocoScope>(home_1).is_some()
                && app.world().get::<MujocoScope>(away_1).is_some()
            {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(5));
        }

        assert!(app.world().get::<MujocoAssemblyError>(sim).is_none());
        let data = app.world().get::<MujocoSimulationData>(sim).unwrap();
        assert_eq!(data.model().nmesh(), 48);

        assert_eq!(
            app.world()
                .resource::<MujocoVfs>()
                .ref_count("meshes/Trunk.STL"),
            1
        );

        let index = app.world().get::<MujocoItemIndex>(sim).unwrap();
        let home_trunk_body = index.get_by_name::<MujocoBody>("home_1__Trunk").unwrap();
        let away_trunk_body = index.get_by_name::<MujocoBody>("away_1__Trunk").unwrap();
        let home_trunk_mesh = index
            .get_by_name::<MujocoMeshAsset>("home_1__Trunk")
            .unwrap();
        let away_trunk_mesh = index
            .get_by_name::<MujocoMeshAsset>("away_1__Trunk")
            .unwrap();

        assert_eq!(
            app.world().get::<MujocoItemScope>(home_trunk_mesh),
            Some(&MujocoItemScope(home_1))
        );
        assert_eq!(
            app.world().get::<MujocoItemScope>(away_trunk_mesh),
            Some(&MujocoItemScope(away_1))
        );

        let home_id = app
            .world()
            .get::<MujocoItemId>(home_trunk_body)
            .unwrap()
            .id();
        let away_id = app
            .world()
            .get::<MujocoItemId>(away_trunk_body)
            .unwrap()
            .id();
        assert!((data.xpos()[home_id][0] - (-1.5)).abs() < 1e-4);
        assert!((data.xpos()[away_id][0] - 1.5).abs() < 1e-4);

        let mut data_mut = app
            .world_mut()
            .get_mut::<MujocoSimulationData>(sim)
            .unwrap();
        data_mut.step();
    }

    #[test]
    fn duplicate_sibling_key_and_missing_mount_report_assembly_errors_and_recover() {
        let mut app = sim_app();
        #[derive(Resource, Default)]
        struct Failures(Vec<String>);
        app.init_resource::<Failures>().add_observer(
            |e: On<MujocoAssemblyFailed>, mut failures: ResMut<Failures>| {
                failures.0.push(e.error.to_string());
            },
        );

        let root_handle = add_xml_spec(&mut app, "<mujoco><worldbody/></mujoco>");
        let child_handle = add_xml_spec(
            &mut app,
            r#"<mujoco><worldbody><body name="b"/></worldbody></mujoco>"#,
        );

        let sim = app.world_mut().spawn(MujocoSimulation(root_handle)).id();
        let a = app
            .world_mut()
            .spawn((
                ChildOf(sim),
                MujocoInstanceKey::new("dup").unwrap(),
                MujocoInstance(child_handle.clone()),
            ))
            .id();
        let b = app
            .world_mut()
            .spawn((
                ChildOf(sim),
                MujocoInstanceKey::new("dup").unwrap(),
                MujocoInstance(child_handle.clone()),
            ))
            .id();

        app.update();
        assert!(app.world().get::<MujocoAssemblyError>(sim).is_some());
        assert_eq!(app.world().resource::<Failures>().0.len(), 1);

        // Despawn the duplicate -> recovers cleanly.
        app.world_mut().entity_mut(b).despawn();
        app.update();
        assert!(app.world().get::<MujocoAssemblyError>(sim).is_none());
        assert!(app.world().get::<MujocoSimulationData>(sim).is_some());
        assert!(app.world().get::<MujocoScope>(a).is_some());

        // Missing mount body triggers an assembly failure too.
        app.world_mut()
            .entity_mut(a)
            .insert(MujocoMount::local_body("nonexistent"));
        app.update();
        assert!(app.world().get::<MujocoAssemblyError>(sim).is_some());
        assert_eq!(app.world().resource::<Failures>().0.len(), 2);
    }

    #[test]
    fn despawning_child_instance_reassembles_and_preserves_siblings() {
        let mut app = sim_app();
        let root_handle = add_xml_spec(&mut app, "<mujoco><worldbody/></mujoco>");
        let child_handle = add_xml_spec(
            &mut app,
            r#"<mujoco><worldbody><body name="frame">
                <geom name="bar" type="box" size="0.1 0.5 0.1"/>
            </body></worldbody></mujoco>"#,
        );

        let sim = app.world_mut().spawn(MujocoSimulation(root_handle)).id();
        let home = app
            .world_mut()
            .spawn((
                ChildOf(sim),
                MujocoInstanceKey::new("home").unwrap(),
                MujocoInstance(child_handle.clone()),
            ))
            .id();
        let away = app
            .world_mut()
            .spawn((
                ChildOf(sim),
                MujocoInstanceKey::new("away").unwrap(),
                MujocoInstance(child_handle),
            ))
            .id();

        app.update();
        let index = app.world().get::<MujocoItemIndex>(sim).unwrap();
        let home_bar = index.get_by_name::<MujocoGeom>("home__bar").unwrap();
        let away_bar = index.get_by_name::<MujocoGeom>("away__bar").unwrap();

        app.world_mut().entity_mut(away).despawn();
        app.update();

        let index = app.world().get::<MujocoItemIndex>(sim).unwrap();
        assert_eq!(index.get_by_name::<MujocoGeom>("home__bar"), Some(home_bar));
        assert!(index.get_by_name::<MujocoGeom>("away__bar").is_none());
        assert!(app.world().get_entity(away_bar).is_err());
        assert!(app.world().get::<MujocoScope>(home).is_some());
    }

    #[test]
    fn removing_last_child_returns_to_plain_root_spec() {
        let mut app = sim_app();
        let root_handle = add_xml_spec(
            &mut app,
            r#"<mujoco><worldbody><body name="root_only"/></worldbody></mujoco>"#,
        );
        let child_handle = add_xml_spec(
            &mut app,
            r#"<mujoco><worldbody><body name="temp"/></worldbody></mujoco>"#,
        );

        let sim = app.world_mut().spawn(MujocoSimulation(root_handle)).id();
        let child = app
            .world_mut()
            .spawn((
                ChildOf(sim),
                MujocoInstanceKey::new("c").unwrap(),
                MujocoInstance(child_handle),
            ))
            .id();

        app.update();
        assert!(
            app.world()
                .get::<MujocoItemIndex>(sim)
                .unwrap()
                .get_by_name::<MujocoBody>("c__temp")
                .is_some()
        );

        app.world_mut().entity_mut(child).despawn();
        app.update();
        let index = app.world().get::<MujocoItemIndex>(sim).unwrap();
        assert!(index.get_by_name::<MujocoBody>("c__temp").is_none());
        assert!(index.get_by_name::<MujocoBody>("root_only").is_some());
    }

    #[test]
    fn pending_child_stays_without_scope_until_asset_loads() {
        let mut app = sim_app();
        let root_handle = add_xml_spec(
            &mut app,
            r#"<mujoco><worldbody><body name="root_body"/></worldbody></mujoco>"#,
        );
        let pending_handle = app
            .world()
            .resource::<Assets<MujocoSpec>>()
            .reserve_handle();

        let sim = app.world_mut().spawn(MujocoSimulation(root_handle)).id();
        let child = app
            .world_mut()
            .spawn((
                ChildOf(sim),
                MujocoInstanceKey::new("late").unwrap(),
                MujocoInstance(pending_handle.clone()),
            ))
            .id();

        app.update();
        assert!(app.world().get::<MujocoScope>(sim).is_some());
        assert!(app.world().get::<MujocoScope>(child).is_none());
        assert!(
            app.world()
                .get::<MujocoItemIndex>(sim)
                .unwrap()
                .get_by_name::<MujocoBody>("root_body")
                .is_some()
        );

        let late_spec = MjSpec::from_xml_string(
            r#"<mujoco><worldbody><body name="arrived"/></worldbody></mujoco>"#,
        )
        .unwrap();
        // SAFETY: Freshly parsed spec; never cloned and nothing attached.
        let late_proxy = MujocoSpec::from_sendable(
            unsafe { late_spec.into_sendable() },
            Vec::new(),
            AssetSourceId::Default,
        );
        app.world_mut()
            .resource_mut::<Assets<MujocoSpec>>()
            .insert(pending_handle.id(), late_proxy)
            .unwrap();

        app.update();
        assert!(app.world().get::<MujocoScope>(child).is_some());
        assert!(
            app.world()
                .get::<MujocoItemIndex>(sim)
                .unwrap()
                .get_by_name::<MujocoBody>("late__arrived")
                .is_some()
        );
    }

    #[test]
    fn on_demand_k1_robot_spawn_and_despawn_preserves_running_state() {
        let mut app = App::new();
        app.add_plugins((
            MinimalPlugins,
            AssetPlugin {
                file_path: Path::new(env!("CARGO_MANIFEST_DIR"))
                    .join("assets")
                    .to_string_lossy()
                    .into_owned(),
                ..default()
            },
            mujoco_simulation::vfs::plugin,
            mujoco_simulation::spec::plugin,
            mujoco_simulation::asset_loader::plugin,
            mujoco_simulation::scope::plugin,
            mujoco_simulation::identification::plugin,
            mujoco_simulation::components::plugin,
            mujoco_simulation::simulation_sync::plugin,
        ));

        let field_handle = add_xml_spec(
            &mut app,
            r#"
            <mujoco>
              <worldbody>
                <geom name="ground" type="plane" size="10 10 0.1"/>
              </worldbody>
            </mujoco>
            "#,
        );
        let k1_handle: Handle<MujocoSpec> =
            app.world().resource::<AssetServer>().load("k1_robot.xml");

        let sim = app.world_mut().spawn(MujocoSimulation(field_handle)).id();
        let home_1 = app
            .world_mut()
            .spawn((
                ChildOf(sim),
                MujocoInstanceKey::new("home_1").unwrap(),
                MujocoInstance(k1_handle.clone()),
                MujocoMount::World,
                Transform::from_xyz(-1.5, 0.0, 0.0),
            ))
            .id();

        for _ in 0..500 {
            app.update();
            if matches!(
                app.world()
                    .resource::<AssetServer>()
                    .get_load_state(&k1_handle),
                Some(LoadState::Loaded)
            ) && app.world().get::<MujocoScope>(home_1).is_some()
            {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(5));
        }

        assert!(app.world().get::<MujocoScope>(home_1).is_some());

        // Step physics and inject distinct joint + actuator + time state on home_1.
        let (expected_free_qpos, expected_free_qvel, expected_head_qpos, expected_head_qvel, expected_time) = {
            let mut data = app
                .world_mut()
                .get_mut::<MujocoSimulationData>(sim)
                .unwrap();
            for _ in 0..5 {
                data.step();
            }

            let free_id = data
                .model()
                .name_to_id(MjtObjBase::mjOBJ_JOINT, "home_1__world_joint")
                .unwrap();
            let free_qadr = data.model().jnt_qposadr()[free_id] as usize;
            let free_dadr = data.model().jnt_dofadr()[free_id] as usize;
            let free_qpos = [-2.25, 0.75, 0.62, 1.0, 0.0, 0.0, 0.0];
            let free_qvel = [0.3, -0.2, 0.1, 0.05, -0.04, 0.02];
            data.qpos_mut()[free_qadr..free_qadr + 7].copy_from_slice(&free_qpos);
            data.qvel_mut()[free_dadr..free_dadr + 6].copy_from_slice(&free_qvel);

            let head_id = data
                .model()
                .name_to_id(MjtObjBase::mjOBJ_JOINT, "home_1__Head_pitch")
                .unwrap();
            let head_qadr = data.model().jnt_qposadr()[head_id] as usize;
            let head_dadr = data.model().jnt_dofadr()[head_id] as usize;
            data.qpos_mut()[head_qadr] = 0.41;
            data.qvel_mut()[head_dadr] = -0.19;

            if data.model().nactuator() > 0 {
                let act_id = data
                    .model()
                    .name_to_id(MjtObjBase::mjOBJ_ACTUATOR, "home_1__Head_pitch")
                    .unwrap();
                let ctrl_adr = data.model().actuator_ctrladr()[act_id] as usize;
                data.ctrl_mut()[ctrl_adr] = 0.28;
            }

            let t = data.time();
            (free_qpos, free_qvel, 0.41, -0.19, t)
        };

        // Spawn a second K1 robot on demand mid-simulation.
        let away_1 = app
            .world_mut()
            .spawn((
                ChildOf(sim),
                MujocoInstanceKey::new("away_1").unwrap(),
                MujocoInstance(k1_handle),
                MujocoMount::World,
                Transform::from_xyz(2.0, 0.0, 0.0),
            ))
            .id();

        app.update();
        assert!(app.world().get::<MujocoScope>(away_1).is_some());

        let verify_home_1_state = |app: &App| {
            let data = app.world().get::<MujocoSimulationData>(sim).unwrap();
            assert_eq!(data.time(), expected_time);

            let free_id = data
                .model()
                .name_to_id(MjtObjBase::mjOBJ_JOINT, "home_1__world_joint")
                .unwrap();
            let free_qadr = data.model().jnt_qposadr()[free_id] as usize;
            let free_dadr = data.model().jnt_dofadr()[free_id] as usize;
            assert_eq!(&data.qpos()[free_qadr..free_qadr + 7], &expected_free_qpos);
            assert_eq!(&data.qvel()[free_dadr..free_dadr + 6], &expected_free_qvel);

            let head_id = data
                .model()
                .name_to_id(MjtObjBase::mjOBJ_JOINT, "home_1__Head_pitch")
                .unwrap();
            let head_qadr = data.model().jnt_qposadr()[head_id] as usize;
            let head_dadr = data.model().jnt_dofadr()[head_id] as usize;
            assert_eq!(data.qpos()[head_qadr], expected_head_qpos);
            assert_eq!(data.qvel()[head_dadr], expected_head_qvel);

            if data.model().nactuator() > 0 {
                let act_id = data
                    .model()
                    .name_to_id(MjtObjBase::mjOBJ_ACTUATOR, "home_1__Head_pitch")
                    .unwrap();
                let ctrl_adr = data.model().actuator_ctrladr()[act_id] as usize;
                assert_eq!(data.ctrl()[ctrl_adr], 0.28);
            }
        };

        verify_home_1_state(&app);

        // Newly spawned away_1 starts cleanly at its own spawn pose (x = 2.0).
        {
            let data = app.world().get::<MujocoSimulationData>(sim).unwrap();
            let away_trunk_id = data
                .model()
                .name_to_id(MjtObjBase::mjOBJ_BODY, "away_1__Trunk")
                .unwrap();
            assert!((data.xpos()[away_trunk_id][0] - 2.0).abs() < 1e-4);
        }

        // Despawn away_1 mid-simulation: home_1's state must still survive.
        app.world_mut().entity_mut(away_1).despawn();
        app.update();
        verify_home_1_state(&app);
    }

    #[test]
    fn root_edit_preserves_child_state_and_root_swap_resets_state() {
        let mut app = sim_app();
        let root_a = add_xml_spec(
            &mut app,
            r#"<mujoco><worldbody><body name="field"/></worldbody></mujoco>"#,
        );
        let root_b = add_xml_spec(
            &mut app,
            r#"<mujoco><worldbody><body name="other_field"/></worldbody></mujoco>"#,
        );
        let child_handle = add_xml_spec(
            &mut app,
            r#"
            <mujoco>
              <worldbody>
                <body name="pendulum" pos="0 0 1">
                  <joint name="swing" type="hinge" axis="0 1 0"/>
                  <geom name="bob" type="sphere" size="0.1"/>
                </body>
              </worldbody>
            </mujoco>
            "#,
        );

        let sim = app.world_mut().spawn(MujocoSimulation(root_a.clone())).id();
        app.world_mut().spawn((
            ChildOf(sim),
            MujocoInstanceKey::new("p1").unwrap(),
            MujocoInstance(child_handle),
        ));
        app.update();

        {
            let mut data = app
                .world_mut()
                .get_mut::<MujocoSimulationData>(sim)
                .unwrap();
            let jid = data
                .model()
                .name_to_id(MjtObjBase::mjOBJ_JOINT, "p1__swing")
                .unwrap();
            let qadr = data.model().jnt_qposadr()[jid] as usize;
            let dadr = data.model().jnt_dofadr()[jid] as usize;
            data.qpos_mut()[qadr] = 1.35;
            data.qvel_mut()[dadr] = -0.85;
            data.set_time(2.5);
        }

        // Editing root_a in place must reassemble and preserve p1's state.
        let edit_handle = root_a.clone();
        app.world_mut()
            .run_system_once(move |mut specs: MujocoSpecs| {
                let spec = specs.get_mut(&edit_handle).unwrap();
                spec.body_mut("field")
                    .unwrap()
                    .add_geom()
                    .with_name("marker")
                    .with_size([0.2, 0.2, 0.2]);
            })
            .unwrap();
        app.update();

        assert!(
            app.world()
                .get::<MujocoItemIndex>(sim)
                .unwrap()
                .get_by_name::<MujocoGeom>("marker")
                .is_some()
        );
        {
            let data = app.world().get::<MujocoSimulationData>(sim).unwrap();
            let jid = data
                .model()
                .name_to_id(MjtObjBase::mjOBJ_JOINT, "p1__swing")
                .unwrap();
            let qadr = data.model().jnt_qposadr()[jid] as usize;
            let dadr = data.model().jnt_dofadr()[jid] as usize;
            assert_eq!(data.qpos()[qadr], 1.35);
            assert_eq!(data.qvel()[dadr], -0.85);
            assert_eq!(data.time(), 2.5);
        }

        // Swapping to an unrelated root handle must NOT carry over old state.
        app.world_mut().entity_mut(sim).insert(MujocoSimulation(root_b));
        app.update();

        let data = app.world().get::<MujocoSimulationData>(sim).unwrap();
        let jid = data
            .model()
            .name_to_id(MjtObjBase::mjOBJ_JOINT, "p1__swing")
            .unwrap();
        let qadr = data.model().jnt_qposadr()[jid] as usize;
        let dadr = data.model().jnt_dofadr()[jid] as usize;
        assert_eq!(data.qpos()[qadr], 0.0);
        assert_eq!(data.qvel()[dadr], 0.0);
        assert_eq!(data.time(), 0.0);
    }

    #[test]
    fn coalesces_multiple_dirty_signals_into_single_sync() {
        let mut app = sim_app();

        #[derive(Resource, Default)]
        struct PhaseCounts {
            syncs: usize,
            recompiled: usize,
        }

        app.init_resource::<PhaseCounts>()
            .add_observer(|_: On<SyncSimulation>, mut c: ResMut<PhaseCounts>| {
                c.syncs += 1;
            })
            .add_observer(|_: On<MujocoSpecRecompiled>, mut c: ResMut<PhaseCounts>| {
                c.recompiled += 1;
            });

        let root_handle = add_xml_spec(
            &mut app,
            r#"<mujoco><worldbody><body name="root"/></worldbody></mujoco>"#,
        );
        let sim = app.world_mut().spawn(MujocoSimulation(root_handle)).id();
        app.update();

        // Reset counters after initial compile.
        *app.world_mut().resource_mut::<PhaseCounts>() = PhaseCounts::default();

        // Trigger multiple dirty signals in the same frame; only one sync runs.
        app.world_mut()
            .run_system_once(move |mut commands: Commands| {
                commands.entity(sim).trigger(MujocoSimulationDirty);
                commands.entity(sim).trigger(MujocoSimulationDirty);
            })
            .unwrap();
        app.update();

        let counts = app.world().resource::<PhaseCounts>();
        assert_eq!(counts.syncs, 1);
        assert_eq!(counts.recompiled, 1);
    }
}
