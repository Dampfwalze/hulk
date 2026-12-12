use bevy::{asset::AsAssetId, prelude::*};

use crate::mujoco_simulation::{
    MujocoSimulation,
    scope::{MujocoInstance, MujocoInstanceKey, MujocoMount, MujocoPrivateSpec, MujocoScope},
    spec::{MujocoSpec, MujocoSpecSyncSystems},
};

use super::{MujocoSimulationSyncSystems, dirty_queue::MujocoSimulationDirty};

pub(super) fn plugin(app: &mut App) {
    app.add_systems(
        PostUpdate,
        (
            detect_simulation_changes,
            detect_private_spec_changes,
            detect_scope_asset_changes::<MujocoInstance>,
            detect_scope_component_mutations::<MujocoInstanceKey>,
            detect_scope_component_mutations::<MujocoMount>,
        )
            .in_set(MujocoSimulationSyncSystems)
            .after(MujocoSpecSyncSystems),
    )
    .add_observer(on_simulation_inserted)
    .add_observer(on_private_spec_inserted)
    .add_observer(on_private_spec_removed)
    .add_observer(on_scope_reparented)
    .add_plugins((
        scope_handlers::<MujocoInstanceKey>,
        scope_handlers::<MujocoInstance>,
        scope_handlers::<MujocoMount>,
    ));
}

fn find_owning_simulation(
    entity: Entity,
    sims: &Query<(), With<MujocoSimulation>>,
    parents: &Query<&ChildOf>,
) -> Option<Entity> {
    if sims.contains(entity) {
        return Some(entity);
    }
    parents
        .iter_ancestors(entity)
        .find(|&ancestor| sims.contains(ancestor))
}

fn mark_dirty(
    entity: Entity,
    scope: Option<&MujocoScope>,
    sims: &Query<(), With<MujocoSimulation>>,
    parents: &Query<&ChildOf>,
    commands: &mut Commands,
) {
    let owning = find_owning_simulation(entity, sims, parents);
    if let Some(sim) = owning {
        commands.entity(sim).trigger(MujocoSimulationDirty);
    }
    if let Some(scope) = scope
        && Some(scope.root) != owning
    {
        commands.entity(scope.root).trigger(MujocoSimulationDirty);
    }
}

fn on_simulation_inserted(
    e: On<Insert<MujocoSimulation>>,
    spec_assets: Res<Assets<MujocoSpec>>,
    sims: Query<(&MujocoSimulation, Option<&MujocoPrivateSpec>)>,
    mut commands: Commands,
) {
    let Ok((sim, private_root)) = sims.get(e.entity) else {
        return;
    };
    let root_id = private_root.map(|p| p.0.id()).unwrap_or_else(|| sim.0.id());
    if !spec_assets.contains(root_id) {
        return;
    }

    commands.entity(e.entity).trigger(MujocoSimulationDirty);
}

fn on_private_spec_inserted(
    e: On<Insert<MujocoPrivateSpec>>,
    sims: Query<(), With<MujocoSimulation>>,
    parents: Query<&ChildOf>,
    scopes: Query<&MujocoScope>,
    mut commands: Commands,
) {
    mark_dirty(e.entity, scopes.get(e.entity).ok(), &sims, &parents, &mut commands);
}

fn on_private_spec_removed(
    e: On<Remove<MujocoPrivateSpec>>,
    sims: Query<(), With<MujocoSimulation>>,
    parents: Query<&ChildOf>,
    scopes: Query<&MujocoScope>,
    mut commands: Commands,
) {
    mark_dirty(e.entity, scopes.get(e.entity).ok(), &sims, &parents, &mut commands);
}

fn scope_handlers<C: Component>(app: &mut App) {
    app.add_observer(on_scope_inserted::<C>)
        .add_observer(on_scope_removed::<C>);

    fn on_scope_inserted<C: Component>(
        e: On<Insert<C>>,
        sims: Query<(), With<MujocoSimulation>>,
        parents: Query<&ChildOf>,
        scopes: Query<&MujocoScope>,
        mut commands: Commands,
    ) {
        mark_dirty(e.entity, scopes.get(e.entity).ok(), &sims, &parents, &mut commands);
    }

    fn on_scope_removed<C: Component>(
        e: On<Remove<C>>,
        sims: Query<(), With<MujocoSimulation>>,
        parents: Query<&ChildOf>,
        scopes: Query<&MujocoScope>,
        mut commands: Commands,
    ) {
        mark_dirty(e.entity, scopes.get(e.entity).ok(), &sims, &parents, &mut commands);
    }
}

fn on_scope_reparented(
    e: On<Insert<ChildOf>>,
    keys: Query<(), With<MujocoInstanceKey>>,
    sims: Query<(), With<MujocoSimulation>>,
    parents: Query<&ChildOf>,
    scopes: Query<&MujocoScope>,
    mut commands: Commands,
) {
    if !keys.contains(e.entity) {
        return;
    }
    mark_dirty(e.entity, scopes.get(e.entity).ok(), &sims, &parents, &mut commands);
}

type ChangedOrAsset<C> = Or<(Changed<C>, AssetChanged<C>)>;
type SimRef<'a> = (
    Entity,
    Ref<'a, MujocoSimulation>,
    Option<&'a MujocoPrivateSpec>,
);
type ScopedRef<'a, C> = (Entity, Ref<'a, C>, Option<&'a MujocoScope>);

fn detect_simulation_changes(
    changed: Query<SimRef, ChangedOrAsset<MujocoSimulation>>,
    asset_changed: Query<(), AssetChanged<MujocoSimulation>>,
    spec_assets: Res<Assets<MujocoSpec>>,
    mut commands: Commands,
) {
    for (entity, sim, private_root) in &changed {
        if !asset_changed.contains(entity) && sim.is_added() {
            continue;
        }
        let root_id = private_root.map(|p| p.0.id()).unwrap_or_else(|| sim.0.id());
        if !spec_assets.contains(root_id) {
            continue;
        }
        commands.entity(entity).trigger(MujocoSimulationDirty);
    }
}

fn detect_private_spec_changes(
    changed: Query<ScopedRef<MujocoPrivateSpec>, ChangedOrAsset<MujocoPrivateSpec>>,
    asset_changed: Query<(), AssetChanged<MujocoPrivateSpec>>,
    sims: Query<(), With<MujocoSimulation>>,
    parents: Query<&ChildOf>,
    mut commands: Commands,
) {
    for (entity, private_spec, scope) in &changed {
        if !asset_changed.contains(entity) && private_spec.is_added() {
            continue;
        }
        mark_dirty(entity, scope, &sims, &parents, &mut commands);
    }
}

fn detect_scope_asset_changes<C: Component + AsAssetId<Asset = MujocoSpec>>(
    changed: Query<ScopedRef<C>, ChangedOrAsset<C>>,
    asset_changed: Query<(), AssetChanged<C>>,
    sims: Query<(), With<MujocoSimulation>>,
    parents: Query<&ChildOf>,
    mut commands: Commands,
) {
    for (entity, component, scope) in &changed {
        if !asset_changed.contains(entity) && component.is_added() {
            continue;
        }
        mark_dirty(entity, scope, &sims, &parents, &mut commands);
    }
}

fn detect_scope_component_mutations<C: Component>(
    changed: Query<ScopedRef<C>, Changed<C>>,
    sims: Query<(), With<MujocoSimulation>>,
    parents: Query<&ChildOf>,
    mut commands: Commands,
) {
    for (entity, component, scope) in &changed {
        if component.is_added() {
            continue;
        }
        mark_dirty(entity, scope, &sims, &parents, &mut commands);
    }
}
