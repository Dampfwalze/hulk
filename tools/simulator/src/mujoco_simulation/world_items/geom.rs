use bevy::{mesh::PlaneMeshBuilder, prelude::*};
use mujoco_rs::wrappers::MjtGeom;

use crate::mujoco_simulation::{
    MujocoSimulationData,
    assets::{MujocoAssetHandle, material::MujocoMaterialAsset, mesh::MujocoMeshAsset},
    conversion::MujocoToBevy,
    groups::MujocoGroup,
    identification::{MujocoItemId, MujocoItemIndex, MujocoItemOf},
    simulation_sync::MujocoSyncData,
};

#[derive(Component, Reflect, Debug, Clone, Copy, PartialEq)]
pub enum MujocoGeomType {
    Plane {
        /// Local X/Y half-extents. Zero means infinite along that axis.
        half_extents: Vec2,
        /// Spacing of the rendering subdivisions, not a thickness.
        grid_spacing: f32,
    },
    HeightField(Entity),
    Sphere {
        radius: f32,
    },
    Capsule {
        radius: f32,
        /// Half-length of the cylinder part along local Z, excluding the caps.
        half_length: f32,
    },
    Ellipsoid {
        /// Radii along local X/Y/Z.
        radii: Vec3,
    },
    Cylinder {
        radius: f32,
        /// Half-length along local Z.
        half_length: f32,
    },
    Box {
        /// Half-extents along local X/Y/Z.
        half_extents: Vec3,
    },
    Mesh(Entity),
    /// The visual mesh of a signed-distance-field geom; collision data stays in MuJoCo.
    Sdf(Entity),
}

#[derive(Component, Reflect, Debug)]
#[reflect(Component)]
#[require(Transform, Visibility)]
#[component(immutable)]
pub struct MujocoGeom {
    type_: MujocoGeomType,
    material: Option<Entity>,
    rgba: Option<LinearRgba>,
}

/// The last recipe and asset generated for this geom.
#[derive(Component, Reflect, Debug)]
#[reflect(Component)]
struct GeneratedGeomMesh {
    shape: MujocoGeomType,
    asset: AssetId<Mesh>,
}

impl MujocoGeom {
    pub(super) fn plugin(app: &mut App) {
        app.register_type::<Self>()
            .register_type::<GeneratedGeomMesh>()
            .add_observer(Self::extract_geom)
            .add_observer(Self::build_geom_material)
            .add_observer(Self::build_geom_mesh);
    }

    fn extract_geom(
        e: On<MujocoSyncData<MujocoGeom>>,
        geom: Query<(&MujocoItemId, &MujocoItemOf)>,
        simulation: Query<(&MujocoSimulationData, &MujocoItemIndex)>,
        mut commands: Commands,
    ) -> Result {
        let (id, &MujocoItemOf(sim_entity)) = geom.get(e.entity())?;
        let id = id.id();

        let (data, index) = simulation.get(sim_entity)?;

        let m = data.model();

        let size: Vec3 = m.geom_size()[id].to_bevy();

        let material = if let matid = m.geom_matid()[id]
            && matid >= 0
        {
            Some(
                index
                    .get_by_id::<MujocoMaterialAsset>(matid as usize)
                    .ok_or("No entity found for material")?,
            )
        } else {
            None
        };

        let rgba: LinearRgba = m.geom_rgba()[id].to_bevy();

        // Match MuJoCo's exact default-value comparison, including alpha.
        let rgba =
            (material.is_none() || rgba != LinearRgba::new(0.5, 0.5, 0.5, 1.0)).then_some(rgba);

        commands.entity(e.entity()).insert((
            MujocoGeom {
                type_: match m.geom_type()[id] {
                    MjtGeom::mjGEOM_PLANE => MujocoGeomType::Plane {
                        half_extents: size.truncate(),
                        grid_spacing: size.z,
                    },
                    MjtGeom::mjGEOM_HFIELD => {
                        warn!("TODO: Implement heightfield entity lookup");
                        MujocoGeomType::HeightField(Entity::PLACEHOLDER)
                    }
                    // MujocoGeomType::HeightField(
                    //     if let dataid = m.geom_dataid()[id]
                    //         && dataid >= 0
                    //     {

                    //         // index
                    //         //     .get_by_id::<MjsHfield>(dataid as usize)
                    //         //     .ok_or("No entity found for heightfield")?
                    //     } else {
                    //         return Err("mjGEOM_HFIELD should have valid dataid".into());
                    //     },
                    // ),
                    MjtGeom::mjGEOM_SPHERE => MujocoGeomType::Sphere { radius: size.x },
                    MjtGeom::mjGEOM_CAPSULE => MujocoGeomType::Capsule {
                        radius: size.x,
                        half_length: size.y,
                    },
                    MjtGeom::mjGEOM_ELLIPSOID => MujocoGeomType::Ellipsoid { radii: size },
                    MjtGeom::mjGEOM_CYLINDER => MujocoGeomType::Cylinder {
                        radius: size.x,
                        half_length: size.y,
                    },
                    MjtGeom::mjGEOM_BOX => MujocoGeomType::Box { half_extents: size },
                    geom_type @ (MjtGeom::mjGEOM_MESH | MjtGeom::mjGEOM_SDF) => {
                        let mesh = if let dataid = m.geom_dataid()[id]
                            && dataid >= 0
                        {
                            index
                                .get_by_id::<MujocoMeshAsset>(dataid as usize)
                                .ok_or("No entity found for mesh")?
                        } else {
                            return Err("Mesh and SDF geoms should have valid dataid".into());
                        };
                        if geom_type == MjtGeom::mjGEOM_SDF {
                            MujocoGeomType::Sdf(mesh)
                        } else {
                            MujocoGeomType::Mesh(mesh)
                        }
                    }
                    _ => return Err("Geom has unknown type".into()),
                },
                material,
                rgba,
            },
            Transform {
                translation: m.geom_pos()[id].to_bevy(),
                rotation: m.geom_quat()[id].to_bevy(),
                scale: Vec3::ONE,
            },
            MujocoGroup::<MujocoGeom>::new(m.geom_group()[id]),
        ));

        Ok(())
    }

    fn build_geom_material(
        e: On<Insert<MujocoGeom>>,
        query: Query<(&MujocoGeom, Option<&MeshMaterial3d<StandardMaterial>>)>,
        material_assets: Query<(&MujocoMaterialAsset, &MujocoAssetHandle<StandardMaterial>)>,
        mut m_assets: ResMut<Assets<StandardMaterial>>,
        mut commands: Commands,
    ) -> Result {
        let (geom, owned_material) = query.get(e.entity)?;

        let mut entity_commands = commands.entity(e.entity);

        let effective_material = if let Some(material_entity) = geom.material {
            let (material, base_handle) = material_assets.get(material_entity)?;

            let mut effective = m_assets
                .get(&base_handle.0)
                .ok_or("Base material asset is not loaded")?
                .clone();

            if let Some(rgba) = geom.rgba {
                material.apply_bevy_rgba(&mut effective, rgba);
            }

            effective
        } else {
            StandardMaterial {
                base_color: geom
                    .rgba
                    .ok_or("Geom without a material must have RGBA")?
                    .into(),
                ..Default::default()
            }
        };

        // Each geom owns its render material; source asset handles stay on material entities.
        if let Some(owned) = owned_material
            && let Some(mut existing) = m_assets.get_mut(&owned.0)
        {
            *existing = effective_material;
        } else {
            entity_commands.insert(MeshMaterial3d(m_assets.add(effective_material)));
        }

        Ok(())
    }

    fn build_geom_mesh(
        e: On<Insert<MujocoGeom>>,
        query: Query<(&MujocoGeom, Option<&Mesh3d>, Option<&GeneratedGeomMesh>)>,
        sources: Query<&MujocoAssetHandle<Mesh>>,
        mut meshes: ResMut<Assets<Mesh>>,
        mut commands: Commands,
    ) -> Result {
        let (geom, mesh, generated) = query.get(e.entity)?;
        let mut entity = commands.entity(e.entity);

        match geom.type_ {
            MujocoGeomType::Mesh(source) | MujocoGeomType::Sdf(source) => {
                match sources.get(source) {
                    Ok(source) => {
                        entity
                            .remove::<GeneratedGeomMesh>()
                            .insert(Mesh3d(source.0.clone()));
                        return Ok(());
                    }
                    Err(err) => {
                        entity.remove::<(Mesh3d, GeneratedGeomMesh)>();
                        return Err(err.into());
                    }
                };
            }
            MujocoGeomType::HeightField(_) => {
                entity.remove::<(Mesh3d, GeneratedGeomMesh)>();
                warn!("TODO: Build heightfield geom entity");
                return Ok(());
            }
            MujocoGeomType::Plane { half_extents, .. }
                if half_extents.x == 0.0 || half_extents.y == 0.0 =>
            {
                entity.remove::<(Mesh3d, GeneratedGeomMesh)>();
                warn!("TODO: Infinite planes need a viewer extent policy");
                return Ok(());
            }
            _ => {}
        }

        // Never overwrite a shared source mesh, including a Mesh3d replaced externally.
        let owned = generated
            .zip(mesh)
            .filter(|(generated, mesh)| generated.asset == mesh.0.id());
        if owned.is_some_and(|(generated, _)| {
            let same_geometry = match (generated.shape, geom.type_) {
                (
                    MujocoGeomType::Plane {
                        half_extents: a, ..
                    },
                    MujocoGeomType::Plane {
                        half_extents: b, ..
                    },
                ) => a == b,
                (previous, current) => previous == current,
            };
            same_geometry && meshes.contains(generated.asset)
        }) {
            return Ok(());
        }

        let new_mesh = primitive_mesh(geom.type_);
        let handle = if let Some((generated, mesh)) = owned {
            // Insertion also restores an explicitly removed asset under the same live handle.
            meshes.insert(generated.asset, new_mesh)?;
            mesh.0.clone()
        } else {
            meshes.add(new_mesh)
        };
        entity.insert((
            GeneratedGeomMesh {
                shape: geom.type_,
                asset: handle.id(),
            },
            Mesh3d(handle),
        ));
        Ok(())
    }
}

/// Fixed tessellation: 32 sectors and 18 stacks for spheres/ellipsoids, Bevy's
/// default capsule/cylinder resolution, and two triangles per finite plane.
/// Dimensions and axis corrections are baked into the mesh, not the geom pose.
fn primitive_mesh(shape: MujocoGeomType) -> Mesh {
    let z_up = Quat::from_rotation_x(std::f32::consts::FRAC_PI_2);
    match shape {
        MujocoGeomType::Plane {
            half_extents,
            // MuJoCo's subdivision spacing is retained as metadata only.
            grid_spacing: _,
        } => PlaneMeshBuilder::new(Dir3::Z, half_extents * 2.0).build(),
        MujocoGeomType::Box { half_extents } => Mesh::from(Cuboid::from_size(half_extents * 2.0)),
        MujocoGeomType::Sphere { radius } => Sphere::new(radius).mesh().uv(32, 18),
        MujocoGeomType::Ellipsoid { radii } => Sphere::new(1.0).mesh().uv(32, 18).scaled_by(radii),
        MujocoGeomType::Capsule {
            radius,
            half_length,
        } => Mesh::from(Capsule3d {
            radius,
            half_length,
        })
        .rotated_by(z_up),
        MujocoGeomType::Cylinder {
            radius,
            half_length,
        } => Cylinder::new(radius, half_length * 2.0)
            .mesh()
            .build()
            .rotated_by(z_up),

        MujocoGeomType::HeightField(_) | MujocoGeomType::Mesh(_) | MujocoGeomType::Sdf(_) => {
            unreachable!("asset-backed geoms do not generate primitive meshes")
        }
    }
}
