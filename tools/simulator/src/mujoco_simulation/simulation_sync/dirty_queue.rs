use bevy::{platform::collections::HashSet, prelude::*};

use super::MujocoSimulationSyncSystems;

/// Public event emitted by dirty producers (change detection or user code) to
/// schedule a simulation sync.
#[derive(EntityEvent, Reflect, Debug, Deref, Clone, Copy, PartialEq, Eq, Hash)]
pub struct MujocoSimulationDirty(pub Entity);

/// Internal event emitted once per dirty simulation when [`QueuedDirty`] is
/// drained.
#[derive(EntityEvent, Debug, Deref, Clone, Copy, PartialEq, Eq, Hash)]
pub(super) struct SyncSimulation(pub Entity);

/// Coalesces [`MujocoSimulationDirty`] signals across all schedules and
/// commands until [`dispatch_queued_simulations`] drains them.
#[derive(Resource, Default)]
struct QueuedDirty(HashSet<Entity>);

pub(super) fn plugin(app: &mut App) {
    app.register_type::<MujocoSimulationDirty>()
        .init_resource::<QueuedDirty>()
        .add_observer(queue_dirty_simulation)
        .add_systems(
            PostUpdate,
            dispatch_queued_simulations.after(MujocoSimulationSyncSystems),
        );
}

fn queue_dirty_simulation(e: On<MujocoSimulationDirty>, mut queued: ResMut<QueuedDirty>) {
    queued.0.insert(e.0);
}

fn dispatch_queued_simulations(mut queued: ResMut<QueuedDirty>, mut commands: Commands) {
    for sim in queued.0.drain() {
        commands.entity(sim).trigger(SyncSimulation);
    }
}
