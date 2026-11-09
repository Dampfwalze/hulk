use bevy::{mesh::PlaneMeshBuilder, prelude::*};
use mujoco_rs::wrappers::MjtGeom;

use crate::mujoco_simulation::{
    MujocoSimulationData,
    assets::{material::MujocoMaterialAsset, mesh::MujocoMeshAsset},
    conversion::MujocoToBevy,
    groups::MujocoGroup,
    identification::{MujocoItemId, MujocoItemIndex, MujocoItemOf},
    simulation_sync::MujocoSyncData,
};

use super::visual_items::{self, VisualMesh};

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

impl MujocoGeom {
    pub(super) fn plugin(app: &mut App) {
        app.register_type::<Self>()
            .register_type::<MujocoGeomType>()
            .add_observer(Self::extract_geom)
            .add_plugins(visual_items::plugin::<Self>);
    }

    fn extract_geom(
        e: On<MujocoSyncData<Self>>,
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
            Self {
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
            MujocoGroup::<Self>::new(m.geom_group()[id]),
        ));

        Ok(())
    }
}

impl visual_items::VisualItem for MujocoGeom {
    type MeshRecipe = MujocoGeomType;

    fn recipe(&self) -> Self::MeshRecipe {
        match self.type_ {
            // Subdivision metadata does not affect the rendered quad.
            MujocoGeomType::Plane { half_extents, .. } => MujocoGeomType::Plane {
                half_extents,
                grid_spacing: 0.0,
            },
            shape => shape,
        }
    }

    fn material(&self) -> Option<Entity> {
        self.material
    }

    fn rgba(&self) -> Option<LinearRgba> {
        self.rgba
    }
}

impl visual_items::MeshRecipe for MujocoGeomType {
    fn mesh(&self) -> Option<VisualMesh> {
        let z_up = Quat::from_rotation_x(std::f32::consts::FRAC_PI_2);
        Some(VisualMesh::Mesh(match *self {
            MujocoGeomType::Plane {
                half_extents,
                // MuJoCo's subdivision spacing is retained as metadata only.
                grid_spacing: _,
            } => {
                if half_extents.x == 0.0 || half_extents.y == 0.0 {
                    warn!("TODO: Infinite planes need a viewer extent policy");
                    return None;
                }
                PlaneMeshBuilder::new(Dir3::Z, half_extents * 2.0).build()
            }
            MujocoGeomType::Box { half_extents } => {
                Cuboid::from_size(half_extents * 2.0).mesh().build()
            }
            MujocoGeomType::Sphere { radius } => Sphere::new(radius).mesh().uv(32, 18),
            MujocoGeomType::Ellipsoid { radii } => {
                Sphere::new(1.0).mesh().uv(32, 18).scaled_by(radii)
            }
            MujocoGeomType::Capsule {
                radius,
                half_length,
            } => Capsule3d {
                radius,
                half_length,
            }
            .mesh()
            .build()
            .rotated_by(z_up),
            MujocoGeomType::Cylinder {
                radius,
                half_length,
            } => Cylinder::new(radius, half_length * 2.0)
                .mesh()
                .build()
                .rotated_by(z_up),
            MujocoGeomType::HeightField(_) => {
                warn!("TODO: Build heightfield geom entity");
                return None;
            }
            MujocoGeomType::Mesh(source) | MujocoGeomType::Sdf(source) => {
                return Some(VisualMesh::Entity(source));
            }
        }))
    }
}
