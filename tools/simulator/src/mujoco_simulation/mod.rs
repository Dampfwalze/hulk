use bevy::prelude::*;

pub mod asset_loader;
pub mod assets;
pub mod components;
mod conversion;
pub mod identification;
pub mod simulation_step;
pub mod simulation_sync;
pub mod world_items;

#[cfg(test)]
mod playground;

pub use asset_loader::MujocoSpec;
pub use components::*;

pub fn plugin(app: &mut App) {
    app.add_plugins((
        asset_loader::plugin,
        identification::plugin,
        components::plugin,
        simulation_sync::plugin,
        simulation_step::plugin,
        assets::plugin,
        world_items::plugin,
    ));
}

pub trait MujocoItem {
    const ITEM_TYPE: MujocoItemType;
}

macro_rules! impl_mj_item {
    ($($item_type:ident => $type:ident),+ $(,)?) => {
        #[derive(Reflect, Debug, Clone, Copy, PartialEq, Eq, Hash)]
        pub enum MujocoItemType {
            $($item_type,)+
        }

        $(
        impl $crate::mujoco_simulation::MujocoItem for ::mujoco_rs::wrappers::mj_editing::$type {
            const ITEM_TYPE: $crate::mujoco_simulation::MujocoItemType =
                $crate::mujoco_simulation::MujocoItemType::$item_type;
        }
        )+
    };
}

impl_mj_item!(
    Body => MjsBody,
    Geom => MjsGeom,
    Mesh => MjsMesh,
    Material => MjsMaterial,
);
