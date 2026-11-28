use bevy::prelude::*;

pub mod material;
pub mod material_extension;
pub mod mesh;
pub mod texture;

pub(super) fn plugin(app: &mut App) {
    app.add_plugins((
        texture::MujocoTextureAsset::plugin,
        material::MujocoMaterialAsset::plugin,
        mesh::MujocoMeshAsset::plugin,
    ));
}

#[derive(Component, Reflect)]
pub struct MujocoAssetHandle<A: Asset>(pub Handle<A>);
