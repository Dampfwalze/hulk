use bevy::prelude::*;

pub mod asset_loader;
pub mod assets;
pub mod components;
mod conversion;
pub mod groups;
pub mod identification;
pub mod scope;
pub mod simulation_step;
pub mod simulation_sync;
pub mod spec;
pub mod vfs;
pub mod world_items;

#[cfg(test)]
mod playground;

#[allow(unused_imports)]
pub use components::*;
#[allow(unused_imports)]
pub use scope::{
    MujocoAssemblyError, MujocoAssemblyFailed, MujocoInstance, MujocoInstanceKey, MujocoItemScope,
    MujocoMount, MujocoPrivateSpec, MujocoScope, SCOPE_SEPARATOR,
};
#[allow(unused_imports)]
pub use simulation_sync::{MujocoSimulationDirty, MujocoSimulationSyncSystems};
#[allow(unused_imports)]
pub use spec::{EditableMujocoItem, MjSpecStore, MujocoSpec, MujocoSpecSyncSystems, MujocoSpecs};
#[allow(unused_imports)]
pub use vfs::MujocoVfs;

pub fn plugin(app: &mut App) {
    app.add_plugins((
        vfs::plugin,
        spec::plugin,
        asset_loader::plugin,
        scope::plugin,
        identification::plugin,
        components::plugin,
        simulation_sync::plugin,
        simulation_step::plugin,
        assets::plugin,
        world_items::plugin,
        groups::plugin,
    ));
}

pub trait MujocoItem {
    const ITEM_TYPE: MujocoItemType;
}

pub trait MujocoGroupItem: MujocoItem {}

macro_rules! impl_mj_item {
    (@group $type:ty) => {
        impl $crate::mujoco_simulation::MujocoGroupItem for $type {}
    };
    ($($item_type:ident => $type:ty$(:$group:ident)?),+ $(,)?) => {
        #[derive(Reflect, Debug, Clone, Copy, PartialEq, Eq, Hash)]
        pub enum MujocoItemType {
            $($item_type,)+
        }

        $(

        impl $crate::mujoco_simulation::MujocoItem for $type {
            const ITEM_TYPE: $crate::mujoco_simulation::MujocoItemType =
                $crate::mujoco_simulation::MujocoItemType::$item_type;
        }

        $(impl_mj_item!(@$group $type);)?
        )+
    };
}

impl_mj_item!(
    Body => world_items::body::MujocoBody,
    Geom => world_items::geom::MujocoGeom: group,
    Site => world_items::site::MujocoSite: group,
    Mesh => assets::mesh::MujocoMeshAsset,
    Material => assets::material::MujocoMaterialAsset,
    Texture => assets::texture::MujocoTextureAsset,
);
