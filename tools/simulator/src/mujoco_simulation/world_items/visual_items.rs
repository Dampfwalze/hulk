use bevy::{
    prelude::*,
    reflect::{GetTypeRegistration, Typed},
};

use crate::mujoco_simulation::assets::{MujocoAssetHandle, material::MujocoMaterialAsset};

/// Shared visual item policy; sites and geoms retain distinct extracted
/// components.
pub(super) trait VisualItem: Component {
    type MeshRecipe: MeshRecipe;

    fn recipe(&self) -> Self::MeshRecipe;
    fn material(&self) -> Option<Entity>;
    fn rgba(&self) -> Option<LinearRgba>;
}

/// A comparable geometry recipe. Building it must be cheap; mesh generation is
/// deferred until the recipe changes or the generated asset is missing.
pub(super) trait MeshRecipe:
    Reflect + FromReflect + TypePath + Typed + GetTypeRegistration + Clone + PartialEq
{
    /// None denotes geometry that is not supported yet.
    fn mesh(&self) -> Option<VisualMesh>;
}

#[allow(clippy::large_enum_variant)]
pub(super) enum VisualMesh {
    Mesh(Mesh),
    /// The entity carrying the source MujocoAssetHandle<Mesh>.
    Entity(Entity),
}

pub(super) fn plugin<T: VisualItem>(app: &mut App) {
    app.register_type::<GeneratedVisualMesh<T::MeshRecipe>>()
        .add_observer(build_material::<T>)
        .add_observer(build_mesh::<T>)
        .add_observer(remove_visual::<T>);
}

/// A recipe and asset ID, not an additional strong handle. Mesh3d owns the
/// mesh.
#[derive(Component, Reflect, Debug)]
#[reflect(Component)]
struct GeneratedVisualMesh<Recipe> {
    recipe: Recipe,
    asset: AssetId<Mesh>,
}

fn build_material<T: VisualItem>(
    e: On<Insert<T>>,
    query: Query<(&T, Option<&MeshMaterial3d<StandardMaterial>>)>,
    material_assets: Query<(&MujocoMaterialAsset, &MujocoAssetHandle<StandardMaterial>)>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut commands: Commands,
) -> Result {
    let (visual, owned_material) = query.get(e.entity)?;
    let effective_material = if let Some(material_entity) = visual.material() {
        let (material, base_handle) = material_assets.get(material_entity)?;
        let mut effective = materials
            .get(&base_handle.0)
            .ok_or("Base material asset is not loaded")?
            .clone();
        if let Some(rgba) = visual.rgba() {
            material.apply_bevy_rgba(&mut effective, rgba);
        }
        effective
    } else {
        let rgba = visual
            .rgba()
            .ok_or("Visual without a material must have RGBA")?;
        StandardMaterial {
            base_color: rgba.into(),
            alpha_mode: if rgba.alpha < 1.0 {
                AlphaMode::Blend
            } else {
                AlphaMode::Opaque
            },
            ..Default::default()
        }
    };

    // Each visual owns its material; source asset handles stay on asset entities.
    if let Some(owned) = owned_material
        && let Some(mut existing) = materials.get_mut(&owned.0)
    {
        *existing = effective_material;
    } else {
        commands
            .entity(e.entity)
            .insert(MeshMaterial3d(materials.add(effective_material)));
    }
    Ok(())
}
#[allow(clippy::type_complexity)]
fn build_mesh<T: VisualItem>(
    e: On<Insert<T>>,
    query: Query<(
        &T,
        Option<&Mesh3d>,
        Option<&GeneratedVisualMesh<T::MeshRecipe>>,
    )>,
    sources: Query<&MujocoAssetHandle<Mesh>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut commands: Commands,
) -> Result {
    let (visual, mesh, generated) = query.get(e.entity)?;
    let mut entity = commands.entity(e.entity);

    let owned = generated
        .zip(mesh)
        .filter(|(generated, mesh)| generated.asset == mesh.0.id());

    let recipe = visual.recipe();

    if owned.is_some_and(|(generated, _)| {
        generated.recipe == recipe && meshes.contains(generated.asset)
    }) {
        return Ok(());
    }

    let new_mesh = match recipe.mesh() {
        Some(VisualMesh::Mesh(mesh)) => mesh,
        Some(VisualMesh::Entity(source)) => match sources.get(source) {
            Ok(source) => {
                entity
                    .remove::<GeneratedVisualMesh<T::MeshRecipe>>()
                    .insert(Mesh3d(source.0.clone()));
                return Ok(());
            }
            Err(err) => {
                entity.remove::<(Mesh3d, GeneratedVisualMesh<T::MeshRecipe>)>();
                return Err(err.into());
            }
        },
        None => {
            entity.remove::<(Mesh3d, GeneratedVisualMesh<T::MeshRecipe>)>();
            return Ok(());
        }
    };

    let handle = if let Some((generated, mesh)) = owned {
        meshes.insert(generated.asset, new_mesh)?;
        mesh.0.clone()
    } else {
        meshes.add(new_mesh)
    };

    entity.insert((
        GeneratedVisualMesh {
            recipe,
            asset: handle.id(),
        },
        Mesh3d(handle),
    ));

    Ok(())
}

fn remove_visual<T: VisualItem>(e: On<Remove<T>>, mut commands: Commands) {
    commands.entity(e.entity).try_remove::<(
        Mesh3d,
        MeshMaterial3d<StandardMaterial>,
        GeneratedVisualMesh<T::MeshRecipe>,
    )>();
}
