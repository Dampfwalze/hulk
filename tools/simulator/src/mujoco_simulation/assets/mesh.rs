use bevy::{asset::RenderAssetUsages, mesh::PrimitiveTopology, prelude::*};

use crate::mujoco_simulation::{
    MujocoSimulationData,
    identification::{MujocoItemId, MujocoItemOf},
    simulation_sync::MujocoSyncData,
};

/// Compiled MuJoCo mesh geometry extracted from [`MjModel`](mujoco_rs::prelude::MjModel).
///
/// See: https://mujoco.readthedocs.io/en/stable/APIreference/APItypes.html#mjsmesh
#[derive(Component, Reflect, Debug, Clone, serde::Serialize, serde::Deserialize)]
#[reflect(Component)]
#[component(immutable)]
pub struct MujocoMeshAsset {
    pub vert: Vec<[f32; 3]>,
    pub normal: Vec<[f32; 3]>,
    pub face: Vec<[i32; 3]>,
    /// Per-corner indices into `normal`, not normal vectors.
    pub face_normal: Vec<[i32; 3]>,
    pub uv: Option<MujocoMeshUvData>,
}

/// A complete compiled UV set; coordinates and their corner indices coexist.
#[derive(Reflect, Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct MujocoMeshUvData {
    pub tex_coord: Vec<[f32; 2]>,
    /// Per-corner indices into `tex_coord`.
    pub face_texcoord: Vec<[i32; 3]>,
}

impl MujocoMeshAsset {
    pub(super) fn plugin(app: &mut App) {
        app.register_type::<Self>()
            .register_type::<super::MujocoAssetHandle<Mesh>>()
            .register_type::<MujocoMeshUvData>()
            .add_observer(Self::extract_mesh)
            .add_observer(Self::build_mesh_asset);
    }

    fn extract_mesh(
        e: On<MujocoSyncData<Self>>,
        mesh: Query<(&MujocoItemId, &MujocoItemOf)>,
        simulations: Query<&MujocoSimulationData>,
        mut commands: Commands,
    ) -> Result {
        let (id, &MujocoItemOf(sim_entity)) = mesh.get(e.entity())?;
        let id = id.id();
        let data = simulations.get(sim_entity)?;
        let model = data.model();

        fn mesh_slice<T: Clone>(buffer: &[T], address: i32, count: i32) -> Result<Vec<T>> {
            let start = usize::try_from(address)?;
            let count = usize::try_from(count)?;
            let end = start.checked_add(count).ok_or("Mesh data range overflow")?;
            let slice = buffer
                .get(start..end)
                .ok_or("Mesh data range out of bounds")?;
            Ok(slice.to_vec())
        }

        // UV presence is per mesh. Without UVs, its address can be -1 and its
        // face-UV entries are only compiler placeholders.
        let uv = if model.mesh_texcoordnum()[id] > 0 {
            Some(MujocoMeshUvData {
                tex_coord: mesh_slice(
                    model.mesh_texcoord(),
                    model.mesh_texcoordadr()[id],
                    model.mesh_texcoordnum()[id],
                )?,
                face_texcoord: mesh_slice(
                    model.mesh_facetexcoord(),
                    model.mesh_faceadr()[id],
                    model.mesh_facenum()[id],
                )?,
            })
        } else {
            None
        };

        let mesh_asset = Self {
            vert: mesh_slice(
                model.mesh_vert(),
                model.mesh_vertadr()[id],
                model.mesh_vertnum()[id],
            )?,
            normal: mesh_slice(
                model.mesh_normal(),
                model.mesh_normaladr()[id],
                model.mesh_normalnum()[id],
            )?,
            face: mesh_slice(
                model.mesh_face(),
                model.mesh_faceadr()[id],
                model.mesh_facenum()[id],
            )?,
            face_normal: mesh_slice(
                model.mesh_facenormal(),
                model.mesh_faceadr()[id],
                model.mesh_facenum()[id],
            )?,
            uv,
        };

        commands.entity(e.entity()).insert(mesh_asset);

        Ok(())
    }

    fn build_mesh_asset(
        e: On<Insert<Self>>,
        query: Query<(&Self, Option<&super::MujocoAssetHandle<Mesh>>)>,
        mut assets: ResMut<Assets<Mesh>>,
        mut commands: Commands,
    ) -> Result {
        let (mesh_asset, handle) = query.get(e.entity)?;
        let mesh = mesh_asset.build_mesh()?;

        if let Some(existing_handle) = handle
            && let Some(mut m) = assets.get_mut(&existing_handle.0)
        {
            *m = mesh;
        } else {
            let handle = assets.add(mesh);
            commands
                .entity(e.entity)
                .insert(super::MujocoAssetHandle(handle));
        }

        Ok(())
    }

    /// Build geometry from compiled MuJoCo data with independent corner indices.
    /// Faces, including any generated convex hull, are provided by the compiler.
    /// Compiled normals are always supplied; only the complete UV set is optional.
    fn build_mesh(&self) -> Result<Mesh, BevyError> {
        fn expand<const N: usize>(
            values: &[[f32; N]],
            faces: &[[i32; 3]],
            face_count: usize,
            attribute: &str,
        ) -> Result<Vec<[f32; N]>, BevyError> {
            // Vec lengths and bounds remain runtime invariants, including for
            // data edited through reflection or deserialized outside extraction.
            if faces.len() != face_count {
                return Err(format!("Mesh {attribute} indices must cover every triangle").into());
            }
            faces
                .iter()
                .flatten()
                .map(|&index| {
                    let index = usize::try_from(index)?;
                    values.get(index).copied().ok_or_else(|| {
                        format!("Mesh {attribute} index out of bounds: {index}").into()
                    })
                })
                .collect()
        }

        let mut mesh = Mesh::new(
            PrimitiveTopology::TriangleList,
            RenderAssetUsages::default(),
        );

        let positions = expand(&self.vert, &self.face, self.face.len(), "position")?;
        mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);

        let corner_normals = expand(&self.normal, &self.face_normal, self.face.len(), "normal")?;
        mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, corner_normals);

        if let Some(uv) = &self.uv {
            let corner_uvs = expand(&uv.tex_coord, &uv.face_texcoord, self.face.len(), "UV")?;
            mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, corner_uvs);

            if let Err(err) = mesh.generate_tangents() {
                warn!(
                    ?err,
                    "Cannot generate compiled mesh tangents for normal maps"
                );
            }
        }

        Ok(mesh)
    }
}
