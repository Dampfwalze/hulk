use std::collections::BTreeSet;

use bevy::{
    ecs::{query::QueryData, relationship::RelationshipTarget, world::CommandQueue},
    platform::collections::{HashMap, HashSet},
    prelude::*,
};
use mujoco_rs::prelude::*;

use crate::mujoco_simulation::{
    assets::{material::MujocoMaterialAsset, mesh::MujocoMeshAsset, texture::MujocoTextureAsset},
    identification::{MujocoItemId, MujocoItemIndex, MujocoItemName, MujocoItemOf, MujocoItems},
    world_items::{body::MujocoBody, geom::MujocoGeom, site::MujocoSite},
};

use super::{
    components::*,
    scope::{
        MujocoAssemblyError, MujocoAssemblyFailed, MujocoItemScope, MujocoPrivateSpec, MujocoScope,
    },
    spec::{MujocoSpec, MujocoSpecId, MujocoSpecs},
    vfs::MujocoVfs,
};

mod assembly;
mod change_detection;
mod dirty_queue;
mod state_transfer;

pub use dirty_queue::MujocoSimulationDirty;

use assembly::{AssemblyQueries, ScopeLayout, assemble_children, scope_for_compiled_name};
use dirty_queue::SyncSimulation;

/// System set in [`PostUpdate`] that forwards asset-change and mutation signals
/// into the observer-driven sync pipeline.
#[derive(SystemSet, Debug, Clone, PartialEq, Eq, Hash)]
pub struct MujocoSimulationSyncSystems;

/// Phase 3 event: triggered right after successful compilation and forward
/// computation (or when only spec-less scope metadata changed).
#[derive(EntityEvent, Debug)]
pub struct MujocoSpecRecompiled {
    #[event_target]
    pub entity: Entity,
    layout: ScopeLayout,
}

/// Fired on the simulation after its [`MujocoCompilationError`] is available.
#[derive(EntityEvent, Debug)]
pub struct MujocoSpecCompilationFailed {
    pub entity: Entity,
    pub error: MjEditError,
}

// Triggered for every item entity that needs to be updated after a MujocoSpec
// is recompiled.
#[derive(EntityEvent, Reflect, Debug, Deref, Clone, Copy, PartialEq, Eq, Hash)]
pub struct MujocoSyncData<Scope: super::MujocoItem>(
    #[event_target]
    #[deref]
    pub Entity,
    #[reflect(ignore)] std::marker::PhantomData<fn() -> Scope>,
);

impl<Scope: super::MujocoItem> MujocoSyncData<Scope> {
    pub fn new(entity: Entity) -> Self {
        Self(entity, std::marker::PhantomData)
    }
}

/// Tracks the last compiled root identity and whether it was assembled with
/// child specs, so Phase 1/2 know when to transfer state across recompiles and
/// when to skip redundant root-only compiles.
#[derive(Component, PartialEq, Eq, Debug)]
#[component(storage = "SparseSet")]
struct SpecIdentity {
    root_spec_id: MujocoSpecId,
    root_asset_id: AssetId<MujocoSpec>,
    assembled: bool,
}

#[derive(QueryData)]
#[query_data(mutable)]
struct SimSyncQuery {
    sim: &'static MujocoSimulation,
    private_root: Option<&'static MujocoPrivateSpec>,
    data: Option<&'static mut MujocoSimulationData>,
    identity: Option<&'static SpecIdentity>,
    compile_error: Option<&'static MujocoCompilationError>,
    assembly_error: Option<&'static MujocoAssemblyError>,
}

#[derive(Clone, Copy)]
struct RootSpecInfo {
    asset_id: AssetId<MujocoSpec>,
    spec_id: MujocoSpecId,
    revision: usize,
}

struct WorkingSpec {
    spec: MjSpec,
    assembled: bool,
}

pub(super) fn plugin(app: &mut App) {
    app.add_plugins((dirty_queue::plugin, change_detection::plugin))
        .add_observer(sync_simulation)
        .add_observer(reconcile_hierarchy);
}

/// Orchestrates Phase 1 (`assemble_phase`) and Phase 2 (`compile_phase`) for a
/// dirty simulation, then triggers Phase 3 (`MujocoSpecRecompiled`).
fn sync_simulation(
    e: On<SyncSimulation>,
    mut sims: Query<SimSyncQuery>,
    assembly_queries: AssemblyQueries,
    mut specs: MujocoSpecs,
    vfs: Res<MujocoVfs>,
    mut commands: Commands,
) {
    let sim_entity = e.0;
    let Ok(mut sim) = sims.get_mut(sim_entity) else {
        return;
    };

    let root_asset_id = sim
        .private_root
        .map(|p| p.0.id())
        .unwrap_or_else(|| sim.sim.0.id());
    let Some(root_meta) = specs.metadata(root_asset_id) else {
        return;
    };
    let root = RootSpecInfo {
        asset_id: root_asset_id,
        spec_id: root_meta.instance_id(),
        revision: root_meta.revision(),
    };

    // Phase 1: walk child scopes and produce the disposable working MjSpec when
    // compilation is needed.
    let Ok((working_spec, layout)) = assemble_phase(
        sim_entity,
        root,
        &sim,
        &assembly_queries,
        &mut specs,
        &mut commands,
    ) else {
        return;
    };

    // Phase 2: compile the working MjSpec and transfer named simulation state.
    if let Some(working) = working_spec {
        if !compile_phase(sim_entity, root, working, &mut sim, &vfs, &mut commands) {
            return;
        }
    } else if sim.data.is_none() {
        return;
    }

    // Phase 3: reconcile compiled model items and publish scopes.
    commands.trigger(MujocoSpecRecompiled {
        entity: sim_entity,
        layout,
    });
}

/// Phase 1: walks child scopes beneath `sim_entity` and produces a disposable
/// [`WorkingSpec`] whenever compilation is needed, or `None` when the existing
/// plain-root compilation is already up to date (e.g. only spec-less scopes
/// changed).
fn assemble_phase(
    sim_entity: Entity,
    root: RootSpecInfo,
    sim: &SimSyncQueryItem<'_, '_>,
    queries: &AssemblyQueries,
    specs: &mut MujocoSpecs,
    commands: &mut Commands,
) -> Result<(Option<WorkingSpec>, ScopeLayout), ()> {
    let (assembled, layout) = match assemble_children(sim_entity, root.asset_id, queries, specs) {
        Ok(result) => result,
        Err(error) => {
            report_assembly_error(sim_entity, error, sim.assembly_error, commands);
            return Err(());
        }
    };

    if let Some(spec) = assembled {
        commands.entity(sim_entity).remove::<MujocoAssemblyError>();
        return Ok((
            Some(WorkingSpec {
                spec,
                assembled: true,
            }),
            layout,
        ));
    }

    let plain_identity = SpecIdentity {
        root_spec_id: root.spec_id,
        root_asset_id: root.asset_id,
        assembled: false,
    };
    let same_plain_identity = sim.identity == Some(&plain_identity);

    if same_plain_identity && sim.assembly_error.is_none() {
        if sim
            .compile_error
            .is_some_and(|f| f.revision == root.revision)
        {
            return Ok((None, layout));
        }
        if sim
            .data
            .as_ref()
            .is_some_and(|d| d.revision == root.revision)
        {
            return Ok((None, layout));
        }
    }

    let Some(root_spec) = specs.get_mut_untracked(root.asset_id) else {
        return Err(());
    };
    let spec = match root_spec.try_clone() {
        Ok(spec) => spec,
        Err(error) => {
            report_compile_error(sim_entity, root, plain_identity, error, commands);
            return Err(());
        }
    };

    commands.entity(sim_entity).remove::<MujocoAssemblyError>();
    Ok((
        Some(WorkingSpec {
            spec,
            assembled: false,
        }),
        layout,
    ))
}

/// Phase 2: compiles the disposable [`WorkingSpec`], drops it immediately,
/// transfers runtime state by name when the root identity is unchanged, runs
/// `forward()`, and updates [`MujocoSimulationData`].
fn compile_phase(
    sim_entity: Entity,
    root: RootSpecInfo,
    mut working: WorkingSpec,
    sim: &mut SimSyncQueryItem<'_, '_>,
    vfs: &MujocoVfs,
    commands: &mut Commands,
) -> bool {
    let identity = SpecIdentity {
        root_spec_id: root.spec_id,
        root_asset_id: root.asset_id,
        assembled: working.assembled,
    };
    let same_root = sim
        .identity
        .is_some_and(|prev| prev.root_spec_id == root.spec_id);

    info!("Compiling MujocoSpec for simulation {sim_entity}");
    let compile_result = vfs.read(|vfs| working.spec.compile_with_vfs(vfs));
    drop(working);

    match compile_result {
        Ok(model) => {
            let mut compiled_data = MjData::new(ModelHandle::new(model));
            if let Some(existing) = sim.data.as_deref_mut() {
                if same_root {
                    state_transfer::transfer_state(&existing.data, &mut compiled_data);
                }
                compiled_data.forward();
                existing.data = compiled_data;
                existing.revision = root.revision;
                commands
                    .entity(sim_entity)
                    .remove::<(MujocoCompilationError, MujocoAssemblyError)>()
                    .insert(identity);
            } else {
                compiled_data.forward();
                commands
                    .entity(sim_entity)
                    .remove::<(MujocoCompilationError, MujocoAssemblyError)>()
                    .insert((
                        MujocoSimulationData {
                            data: compiled_data,
                            revision: root.revision,
                        },
                        identity,
                    ));
            }
            true
        }
        Err(error) => {
            report_compile_error(sim_entity, root, identity, error, commands);
            false
        }
    }
}

fn report_assembly_error(
    sim_entity: Entity,
    error: BevyError,
    previous_error: Option<&MujocoAssemblyError>,
    commands: &mut Commands,
) {
    let message = error.to_string();
    if previous_error.is_some_and(|prev| prev.error == message) {
        return;
    }
    error!("Failed to assemble MujocoSimulation {sim_entity}: {message}");
    commands
        .entity(sim_entity)
        .remove::<(MujocoSimulationData, MujocoCompilationError)>()
        .insert(MujocoAssemblyError { error: message });
    commands.trigger(MujocoAssemblyFailed {
        entity: sim_entity,
        error,
    });
}

fn report_compile_error(
    sim_entity: Entity,
    root: RootSpecInfo,
    identity: SpecIdentity,
    error: MjEditError,
    commands: &mut Commands,
) {
    error!(
        "Failed to compile MujocoSpec {:?} for {sim_entity}: {error}",
        root.asset_id
    );
    commands
        .entity(sim_entity)
        .remove::<MujocoSimulationData>()
        .insert((
            MujocoCompilationError {
                spec: root.asset_id,
                revision: root.revision,
                error: error.to_string(),
            },
            identity,
        ));
    commands.trigger(MujocoSpecCompilationFailed {
        entity: sim_entity,
        error,
    });
}

/// Phase 3 observer: reconciles compiled MuJoCo items into Bevy entities,
/// updates [`MujocoItemIndex`], tags [`MujocoItemScope`], publishes
/// [`MujocoScope`], and dispatches [`MujocoSyncData`] events.
fn reconcile_hierarchy(
    e: On<MujocoSpecRecompiled>,
    sim: Query<(
        &MujocoSimulationData,
        &MujocoItemIndex,
        Option<&MujocoItems>,
    )>,
    named_items: Query<(), With<MujocoItemName>>,
    existing_scopes: Query<(Entity, &MujocoScope)>,
    mut commands: Commands,
) -> Result {
    let sim_entity = e.entity;
    let layout = e.layout.as_slice();
    let (data, index, items) = sim.get(sim_entity)?;

    let model = data.model();

    let mut entities_to_retain = BTreeSet::new();
    let mut sync_queue = CommandQueue::default();
    let sync_commands = commands.rebound_to(&mut sync_queue);

    struct SyncContext<'a> {
        sim: Entity,
        index: &'a MujocoItemIndex,
        named_items: Query<'a, 'a, (), With<MujocoItemName>>,
        commands: Commands<'a, 'a>,
        sync_commands: Commands<'a, 'a>,
        entities_to_retain: &'a mut BTreeSet<Entity>,
    }

    fn sync_item<Scope: super::MujocoItem + 'static>(
        id: usize,
        name: Option<&str>,
        parent: Entity,
        item_scope: Entity,
        SyncContext {
            sim,
            index,
            named_items,
            commands,
            sync_commands,
            entities_to_retain,
        }: &mut SyncContext<'_>,
    ) -> Entity {
        let name = name.filter(|name| !name.is_empty());

        let existing = match name {
            Some(name) => index.get_by_name::<Scope>(name),
            None => index
                .get_by_id::<Scope>(id)
                .filter(|entity| !named_items.contains(*entity)),
        };

        let mut entity = if let Some(existing) = existing {
            commands.entity(existing)
        } else {
            let mut entity = commands.spawn(MujocoItemOf(*sim));
            if let Some(name) = name {
                entity.insert(MujocoItemName::new::<Scope>(name));
            }
            entity
        };

        entity.insert((
            MujocoItemId::new::<Scope>(id),
            MujocoItemScope(item_scope),
            ChildOf(parent),
            Name::new(format!(
                "{} ({:?} {id})",
                name.unwrap_or("<unnamed>"),
                Scope::ITEM_TYPE
            )),
        ));

        entities_to_retain.insert(entity.id());

        sync_commands.trigger(MujocoSyncData::<Scope>::new(entity.id()));

        entity.id()
    }

    let mut ctx = SyncContext {
        sim: sim_entity,
        index,
        named_items,
        commands: commands.reborrow(),
        sync_commands,
        entities_to_retain: &mut entities_to_retain,
    };

    let scope_for_name = |name: Option<&str>, fallback: Entity| -> Entity {
        name.filter(|n| !n.is_empty())
            .and_then(|n| scope_for_compiled_name(layout, n))
            .unwrap_or(fallback)
    };

    for id in 0..model.nmesh() as usize {
        let name = model.id_to_name(MjtObjBase::mjOBJ_MESH, id);
        let item_scope = scope_for_name(name, sim_entity);
        sync_item::<MujocoMeshAsset>(id, name, sim_entity, item_scope, &mut ctx);
    }

    for id in 0..model.ntex() as usize {
        let name = model.id_to_name(MjtObjBase::mjOBJ_TEXTURE, id);
        let item_scope = scope_for_name(name, sim_entity);
        sync_item::<MujocoTextureAsset>(id, name, sim_entity, item_scope, &mut ctx);
    }

    for id in 0..model.nmat() as usize {
        let name = model.id_to_name(MjtObjBase::mjOBJ_MATERIAL, id);
        let item_scope = scope_for_name(name, sim_entity);
        sync_item::<MujocoMaterialAsset>(id, name, sim_entity, item_scope, &mut ctx);
    }

    let mut bodies = Vec::with_capacity(model.nbody() as usize);
    let mut body_scopes = Vec::with_capacity(model.nbody() as usize);
    let mut body_entities_by_name: HashMap<String, Entity> = HashMap::new();
    // Compiled bodies are ordered parent first; body zero is the world body.
    for id in 0..model.nbody() as usize {
        let (parent, fallback_scope) = if id == 0 {
            (sim_entity, sim_entity)
        } else {
            let parent_id = model.body_parentid()[id] as usize;
            (bodies[parent_id], body_scopes[parent_id])
        };
        let name = model.id_to_name(MjtObjBase::mjOBJ_BODY, id);
        let item_scope = scope_for_name(name, fallback_scope);
        let body_entity = sync_item::<MujocoBody>(id, name, parent, item_scope, &mut ctx);
        if id == 0 {
            body_entities_by_name.insert("world".to_owned(), body_entity);
        }
        if let Some(name) = name.filter(|n| !n.is_empty()) {
            body_entities_by_name.insert(name.to_owned(), body_entity);
        }
        bodies.push(body_entity);
        body_scopes.push(item_scope);
    }

    for id in 0..model.ngeom() as usize {
        let body_id = model.geom_bodyid()[id] as usize;
        let name = model.id_to_name(MjtObjBase::mjOBJ_GEOM, id);
        let item_scope = scope_for_name(name, body_scopes[body_id]);
        sync_item::<MujocoGeom>(id, name, bodies[body_id], item_scope, &mut ctx);
    }

    for id in 0..model.nsite() as usize {
        let body_id = model.site_bodyid()[id] as usize;
        let name = model.id_to_name(MjtObjBase::mjOBJ_SITE, id);
        let item_scope = scope_for_name(name, body_scopes[body_id]);
        sync_item::<MujocoSite>(id, name, bodies[body_id], item_scope, &mut ctx);
    }

    // Cleanup leftover entities
    for entity in items.into_iter().flat_map(MujocoItems::iter) {
        if !entities_to_retain.contains(&entity) {
            commands.entity(entity).try_despawn();
        }
    }

    // Publish MujocoScope on the root and every attached child scope, and remove
    // stale scopes from any detached or pending entities.
    let mut published = HashSet::new();
    published.insert(sim_entity);
    commands.entity(sim_entity).insert(MujocoScope {
        root: sim_entity,
        enclosing: None,
        prefix: String::new(),
        mount_body: None,
    });
    for entry in layout {
        published.insert(entry.entity);
        let mount_body = body_entities_by_name.get(&entry.mount_body_name).copied();
        commands.entity(entry.entity).insert(MujocoScope {
            root: sim_entity,
            enclosing: Some(entry.enclosing),
            prefix: entry.prefix.clone(),
            mount_body,
        });
    }
    for (entity, scope) in &existing_scopes {
        if scope.root == sim_entity && !published.contains(&entity) {
            commands.entity(entity).try_remove::<MujocoScope>();
        }
    }

    // Queuing after reconciliation ensures that all event receivers see the
    // completed hierarchy, index, and published scopes.
    commands.append(&mut sync_queue);

    Ok(())
}
