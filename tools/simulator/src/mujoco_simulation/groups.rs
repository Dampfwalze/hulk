use std::marker::PhantomData;

use bevy::prelude::*;

use crate::mujoco_simulation::world_items::{geom::MujocoGeom, site::MujocoSite};

pub(super) fn plugin(app: &mut App) {
    app.register_type::<MujocoGroup<MujocoGeom>>()
        .register_type::<MujocoGroup<MujocoSite>>();
}

/// A category-specific MuJoCo group tag, independent of the viewer's visibility
/// policy. Retains the compiled integer, including tags outside the native
/// viewer's 0..=5 slots.
#[derive(Component, Reflect, Debug, Default, Clone, Deref, DerefMut)]
#[reflect(Component)]
pub struct MujocoGroup<Scope: super::MujocoGroupItem + 'static>(
    #[deref] i32,
    #[reflect(ignore)] PhantomData<fn() -> Scope>,
);

impl<Scope: super::MujocoGroupItem + 'static> MujocoGroup<Scope> {
    pub fn new(id: i32) -> Self {
        Self(id, PhantomData)
    }

    pub fn id(&self) -> i32 {
        self.0
    }
}
