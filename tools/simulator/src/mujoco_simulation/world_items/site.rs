use bevy::prelude::*;
use mujoco_rs::wrappers::MjtGeomBase;

use crate::mujoco_simulation::{
    MujocoSimulationData,
    assets::{material::MujocoMaterialAsset, mesh::MujocoMeshAsset},
    conversion::MujocoToBevy,
    groups::MujocoGroup,
    identification::{MujocoItemId, MujocoItemIndex, MujocoItemOf},
    simulation_sync::MujocoSyncData,
};

use super::visual_items::{self, VisualMesh};

/// Sites support marker primitives and meshes, but not planes, heightfields or SDFs.
#[derive(Reflect, Debug, Clone, Copy, PartialEq)]
pub enum MujocoSiteType {
    Mesh(Entity),
    Sphere {
        radius: f32,
    },
    Capsule {
        radius: f32,
        /// Half-length along local Z, excluding the caps.
        half_length: f32,
    },
    Ellipsoid {
        radii: Vec3,
    },
    Cylinder {
        radius: f32,
        /// Half-length along local Z.
        half_length: f32,
    },
    Box {
        half_extents: Vec3,
    },
}

/// A visual marker attached to a body. It adds no collision or inertial data.
#[derive(Component, Reflect, Debug)]
#[reflect(Component)]
#[require(Transform, Visibility)]
#[component(immutable)]
pub struct MujocoSite {
    texture_size: Vec2,
    type_: MujocoSiteType,
    material: Option<Entity>,
    rgba: Option<LinearRgba>,
}

impl MujocoSite {
    pub(super) fn plugin(app: &mut App) {
        app.register_type::<Self>()
            .register_type::<MujocoSiteType>()
            .add_observer(Self::extract_site)
            .add_plugins(visual_items::plugin::<Self>);
    }

    fn extract_site(
        e: On<MujocoSyncData<Self>>,
        sites: Query<(&MujocoItemId, &MujocoItemOf)>,
        simulation: Query<(&MujocoSimulationData, &MujocoItemIndex)>,
        mut commands: Commands,
    ) -> Result {
        let (id, &MujocoItemOf(sim_entity)) = sites.get(e.entity())?;
        let id = id.id();
        let (data, index) = simulation.get(sim_entity)?;
        let model = data.model();
        let size: Vec3 = model.site_size()[id].to_bevy();

        let material = if let matid = model.site_matid()[id]
            && matid >= 0
        {
            Some(
                index
                    .get_by_id::<MujocoMaterialAsset>(matid as usize)
                    .ok_or("No entity found for site material")?,
            )
        } else {
            None
        };
        let rgba: LinearRgba = model.site_rgba()[id].to_bevy();
        let rgba =
            (material.is_none() || rgba != LinearRgba::new(0.5, 0.5, 0.5, 1.0)).then_some(rgba);

        commands.entity(e.entity()).insert((
            Self {
                texture_size: size.truncate(),
                type_: match model.site_type()[id] {
                    MjtGeomBase::mjGEOM_MESH => {
                        let dataid = usize::try_from(model.site_dataid()[id])
                            .map_err(|_| "Mesh sites should have valid dataid")?;
                        MujocoSiteType::Mesh(
                            index
                                .get_by_id::<MujocoMeshAsset>(dataid)
                                .ok_or("No entity found for site mesh")?,
                        )
                    }
                    MjtGeomBase::mjGEOM_SPHERE => MujocoSiteType::Sphere { radius: size.x },
                    MjtGeomBase::mjGEOM_CAPSULE => MujocoSiteType::Capsule {
                        radius: size.x,
                        half_length: size.y,
                    },
                    MjtGeomBase::mjGEOM_ELLIPSOID => MujocoSiteType::Ellipsoid { radii: size },
                    MjtGeomBase::mjGEOM_CYLINDER => MujocoSiteType::Cylinder {
                        radius: size.x,
                        half_length: size.y,
                    },
                    MjtGeomBase::mjGEOM_BOX => MujocoSiteType::Box { half_extents: size },
                    _ => return Err("Site has unsupported marker type".into()),
                },
                material,
                rgba,
            },
            Transform {
                translation: model.site_pos()[id].to_bevy(),
                rotation: model.site_quat()[id].to_bevy(),
                scale: Vec3::ONE,
            },
            MujocoGroup::<Self>::new(model.site_group()[id]),
        ));
        Ok(())
    }
}

impl visual_items::VisualItem for MujocoSite {
    type MeshRecipe = MujocoSiteType;

    fn recipe(&self) -> Self::MeshRecipe {
        self.type_
    }

    fn material(&self) -> Option<Entity> {
        self.material
    }

    fn rgba(&self) -> Option<LinearRgba> {
        self.rgba
    }

    fn texture_size(&self) -> Vec2 {
        self.texture_size
    }
}

impl visual_items::MeshRecipe for MujocoSiteType {
    fn mesh(&self) -> Option<VisualMesh> {
        let z_up = Quat::from_rotation_x(std::f32::consts::FRAC_PI_2);
        Some(VisualMesh::Mesh(match *self {
            MujocoSiteType::Mesh(source) => return Some(VisualMesh::Entity(source)),
            MujocoSiteType::Sphere { radius } => {
                Sphere::new(radius).mesh().uv(32, 18).rotated_by(z_up)
            }
            MujocoSiteType::Capsule {
                radius,
                half_length,
            } => Capsule3d {
                radius,
                half_length,
            }
            .mesh()
            .build()
            .rotated_by(z_up),
            MujocoSiteType::Ellipsoid { radii } => Sphere::new(1.0)
                .mesh()
                .uv(32, 18)
                .rotated_by(z_up)
                .scaled_by(radii),
            MujocoSiteType::Cylinder {
                radius,
                half_length,
            } => Cylinder::new(radius, half_length * 2.0)
                .mesh()
                .build()
                .rotated_by(z_up),
            MujocoSiteType::Box { half_extents } => {
                Cuboid::from_size(half_extents * 2.0).mesh().build()
            }
        }))
    }
}
