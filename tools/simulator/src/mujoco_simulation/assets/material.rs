use std::ops::{Index, IndexMut};

use bevy::{math::Affine2, prelude::*};
use enum_iterator::Sequence;
use mujoco_rs::wrappers::MjtTextureRole;

use crate::mujoco_simulation::{
    MujocoSimulationData,
    conversion::MujocoToBevy,
    identification::{MujocoItemId, MujocoItemIndex, MujocoItemOf},
    simulation_sync::MujocoSyncData,
};

use super::{
    MujocoAssetHandle,
    material_extension::{self, MujocoMaterial},
    texture::{MujocoTextureAsset, MujocoTextureType},
};

/// In the same order as MuJoCo's compiled mat_texid table.
#[derive(Reflect, Debug, Clone, Copy, PartialEq, Eq, Sequence)]
pub enum MujocoTextureRole {
    User,
    Rgb,
    Occlusion,
    Roughness,
    Metallic,
    Normal,
    Opacity,
    Emissive,
    Rgba,
    Orm,
}

const _: () = assert!(MujocoTextureRole::CARDINALITY == MjtTextureRole::mjNTEXROLE as usize);

#[derive(Reflect, Debug)]
pub struct MujocoTextureBindings<T = Entity>([Option<T>; MujocoTextureRole::CARDINALITY]);

impl<T> Default for MujocoTextureBindings<T> {
    fn default() -> Self {
        Self(Default::default())
    }
}

impl<T> Index<MujocoTextureRole> for MujocoTextureBindings<T> {
    type Output = Option<T>;

    fn index(&self, role: MujocoTextureRole) -> &Self::Output {
        &self.0[role as usize]
    }
}

impl<T> IndexMut<MujocoTextureRole> for MujocoTextureBindings<T> {
    fn index_mut(&mut self, role: MujocoTextureRole) -> &mut Self::Output {
        &mut self.0[role as usize]
    }
}

/// See: https://mujoco.readthedocs.io/en/stable/APIreference/APItypes.html#mjsmaterial
#[derive(Component, Reflect)]
#[reflect(Component)]
#[component(immutable)]
pub struct MujocoMaterialAsset {
    /// Texture entity for each [`MujocoTextureRole`], or `None` if unbound.
    pub textures: MujocoTextureBindings,
    /// If true, texture repeats are measured in spatial units rather than relative to geom size.
    pub texuniform: bool,
    /// Texture repeat factors along the U and V axes, respectively.
    pub texrepeat: [f32; 2],
    /// Multiplier applied to the material's RGB color to obtain its emissive color.
    pub emission: f32,
    /// Intensity of the legacy white specular highlight.
    pub specular: f32,
    /// Legacy specular exponent divided by 128; higher values give sharper highlights.
    pub shininess: f32,
    /// Strength of MuJoCo's planar mirror reflections on planes and boxes.
    pub reflectance: f32,
    /// PBR metalness, from dielectric (0) to metallic (1), or `None` if unspecified.
    pub metallic: Option<f32>,
    /// PBR surface roughness, from smooth (0) to rough (1), or `None` if unspecified.
    pub roughness: Option<f32>,
    /// Linear base color (RGB) and opacity (alpha).
    pub rgba: LinearRgba,
}

impl MujocoMaterialAsset {
    pub(super) fn plugin(app: &mut App) {
        app.add_plugins(material_extension::plugin)
            .register_type::<MujocoMaterialAsset>()
            .register_type::<super::MujocoAssetHandle<MujocoMaterial>>()
            .add_observer(Self::extract_material)
            .add_observer(Self::build_material_asset);
    }

    fn extract_material(
        e: On<MujocoSyncData<MujocoMaterialAsset>>,
        materials: Query<(&MujocoItemId, &MujocoItemOf)>,
        simulation: Query<(&MujocoSimulationData, &MujocoItemIndex)>,
        mut commands: Commands,
    ) -> Result {
        let (id, &MujocoItemOf(sim_entity)) = materials.get(e.entity())?;
        let id = id.id();
        let (data, index) = simulation.get(sim_entity)?;
        let model = data.model();

        let mut textures = MujocoTextureBindings::default();
        for (slot, texture_id) in textures.0.iter_mut().zip(model.mat_texid()[id]) {
            if texture_id >= 0 {
                *slot = Some(
                    index
                        .get_by_id::<MujocoTextureAsset>(texture_id as usize)
                        .ok_or("No entity found for material texture")?,
                );
            }
        }

        let material = MujocoMaterialAsset {
            textures,
            texuniform: model.mat_texuniform()[id],
            texrepeat: model.mat_texrepeat()[id],
            emission: model.mat_emission()[id],
            specular: model.mat_specular()[id],
            shininess: model.mat_shininess()[id],
            reflectance: model.mat_reflectance()[id],
            metallic: (model.mat_metallic()[id] >= 0.0).then_some(model.mat_metallic()[id]),
            roughness: (model.mat_roughness()[id] >= 0.0).then_some(model.mat_roughness()[id]),
            rgba: model.mat_rgba()[id].to_bevy(),
        };

        commands.entity(e.entity()).insert(material);

        Ok(())
    }

    fn build_material_asset(
        e: On<Insert<MujocoMaterialAsset>>,
        query: Query<(
            &MujocoMaterialAsset,
            Option<&super::MujocoAssetHandle<MujocoMaterial>>,
        )>,
        textures: Query<(&MujocoTextureAsset, &MujocoAssetHandle<Image>)>,
        mut assets: ResMut<Assets<MujocoMaterial>>,
        mut commands: Commands,
    ) -> Result {
        let (material, maybe_handle) = query.get(e.entity)?;
        let mut m = MujocoMaterial::default();
        material.apply_bevy_approximation(&mut m);
        material.apply_textures(&mut m, &textures)?;
        if let Some(handle) = maybe_handle {
            assets.insert(handle.0.id(), m)?;
        } else {
            let handle = assets.add(m);
            commands
                .entity(e.entity)
                .insert(super::MujocoAssetHandle(handle));
        }
        Ok(())
    }

    /// Apply the scalar portion of the simulator's Bevy PBR approximation.
    /// This is an appearance policy, not an equivalent MuJoCo shading model.
    ///
    /// (AI Slop)
    fn apply_bevy_approximation(&self, material: &mut MujocoMaterial) {
        self.apply_bevy_rgba(material, self.rgba);
        let m = &mut material.base;

        m.specular_transmission = 0.0;
        m.anisotropy_strength = 0.0;

        // Deliberate highlight-control mapping; MuJoCo's planar reflectance is unsupported.
        m.reflectance = self.specular.clamp(0.0, 1.0);

        m.metallic = self.metallic.unwrap_or(0.0).clamp(0.0, 1.0);

        m.perceptual_roughness = if let Some(roughness) = self.roughness {
            roughness.clamp(0.089, 1.0)
        } else {
            // Approximate the legacy highlight exponent with GGX perceptual roughness.
            let exponent = 128.0 * self.shininess.clamp(0.0, 1.0);
            (2.0 / (exponent + 2.0)).powf(0.25).clamp(0.089, 1.0)
        };
    }

    fn apply_textures(
        &self,
        material: &mut MujocoMaterial,
        textures: &Query<(&MujocoTextureAsset, &MujocoAssetHandle<Image>)>,
    ) -> Result {
        use MujocoTextureRole::*;

        let mut handles = MujocoTextureBindings::default();
        for role in enum_iterator::all::<MujocoTextureRole>() {
            let Some(entity) = self.textures[role] else {
                continue;
            };
            let (texture, handle) = textures.get(entity)?;
            if texture.type_ != MujocoTextureType::Texture2d {
                warn!(
                    ?role,
                    "Cube/skybox texture retained but unsupported by the material shader"
                );
                continue;
            }
            if role == User {
                warn!("User texture role has no rendering interpretation");
                continue;
            }
            handles[role] = Some(&handle.0);
        }

        let color = handles[Rgba].or(handles[Rgb]);
        let orm = handles[Orm];
        let roughness = handles[Roughness];
        let metallic = handles[Metallic];
        let opacity = handles[Opacity];
        let emissive = handles[Emissive];
        let occlusion = handles[Occlusion];
        let normal = handles[Normal];

        let extension = &mut material.extension;
        let base = &mut material.base;

        base.base_color_texture = color.cloned();
        base.metallic_roughness_texture = orm.cloned();
        base.occlusion_texture = occlusion.or(orm).cloned();
        base.normal_map_texture = normal.cloned();
        base.emissive_texture = emissive.cloned();

        extension.metallic_texture = metallic.cloned();
        extension.roughness_texture = roughness.cloned();
        extension.opacity_texture = opacity.cloned();
        extension.ignore_color_alpha = handles[Rgb].is_some() && handles[Rgba].is_none();

        if metallic.is_some() || orm.is_some() {
            base.metallic = self.metallic.unwrap_or(1.0).clamp(0.0, 1.0);
        }
        if roughness.is_some() || orm.is_some() {
            base.perceptual_roughness = self.roughness.unwrap_or(1.0).clamp(0.089, 1.0);
        }
        // MuJoCo UVs use OpenGL's bottom-left origin. Repetition is applied
        // before the vertical flip into Bevy's top-left image coordinates.
        let repeat =
            Vec2::from_array(self.texrepeat).map(|value| if value > 0.0 { value } else { 1.0 });
        base.uv_transform =
            Affine2::from_scale_angle_translation(Vec2::new(repeat.x, -repeat.y), 0.0, Vec2::Y);
        Ok(())
    }

    /// Apply the effective color while retaining this material's emission scalar.
    pub(in crate::mujoco_simulation) fn apply_bevy_rgba(
        &self,
        material: &mut MujocoMaterial,
        rgba: LinearRgba,
    ) {
        let material = &mut material.base;
        let [r, g, b, a] = rgba.to_f32_array();
        material.base_color = rgba.into();
        material.alpha_mode = if a < 1.0
            || self.textures[MujocoTextureRole::Rgba].is_some()
            || self.textures[MujocoTextureRole::Opacity].is_some()
        {
            AlphaMode::Blend
        } else {
            AlphaMode::Opaque
        };
        material.emissive =
            LinearRgba::new(r * self.emission, g * self.emission, b * self.emission, 1.0);
        material.emissive_exposure_weight = 0.0;
    }
}
