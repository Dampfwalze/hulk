use bevy::{
    asset::embedded_asset,
    pbr::{ExtendedMaterial, MaterialExtension},
    prelude::*,
    render::{
        render_asset::RenderAssets,
        render_resource::{AsBindGroup, AsBindGroupShaderType, ShaderType},
        texture::GpuImage,
    },
    shader::ShaderRef,
};

pub type MujocoMaterial = ExtendedMaterial<StandardMaterial, MujocoMaterialExtension>;

const IGNORE_COLOR_ALPHA: u32 = 1;
const HAS_METALLIC: u32 = 2;
const HAS_ROUGHNESS: u32 = 4;
const HAS_OPACITY: u32 = 8;

#[derive(Clone, Copy, ShaderType)]
pub struct MujocoMaterialUniform {
    flags: u32,
}

/// Only the texture slots that StandardMaterial cannot represent independently.
/// All images are shared with the MuJoCo texture asset; none are packed/resampled.
#[derive(Asset, AsBindGroup, Reflect, Debug, Clone, Default)]
#[data(100, MujocoMaterialUniform)]
pub struct MujocoMaterialExtension {
    /// RGB-role color textures must not contribute their alpha channel.
    pub ignore_color_alpha: bool,
    #[texture(101)]
    #[sampler(102)]
    pub metallic_texture: Option<Handle<Image>>,
    #[texture(103)]
    #[sampler(104)]
    pub roughness_texture: Option<Handle<Image>>,
    #[texture(105)]
    #[sampler(106)]
    pub opacity_texture: Option<Handle<Image>>,
}

impl AsBindGroupShaderType<MujocoMaterialUniform> for MujocoMaterialExtension {
    fn as_bind_group_shader_type(&self, _images: &RenderAssets<GpuImage>) -> MujocoMaterialUniform {
        let mut flags = 0;
        if self.ignore_color_alpha {
            flags |= IGNORE_COLOR_ALPHA;
        }
        if self.metallic_texture.is_some() {
            flags |= HAS_METALLIC;
        }
        if self.roughness_texture.is_some() {
            flags |= HAS_ROUGHNESS;
        }
        if self.opacity_texture.is_some() {
            flags |= HAS_OPACITY;
        }
        MujocoMaterialUniform { flags }
    }
}

impl MaterialExtension for MujocoMaterialExtension {
    fn fragment_shader() -> ShaderRef {
        "embedded://simulator/mujoco_simulation/assets/mujoco_material.wesl".into()
    }

    fn deferred_fragment_shader() -> ShaderRef {
        Self::fragment_shader()
    }

    fn enable_oit() -> bool {
        // Use Bevy's sorted alpha path; this shader does not write OIT storage.
        false
    }
}

pub(super) fn plugin(app: &mut App) {
    embedded_asset!(app, "mujoco_material.wesl");
    app.add_plugins(MaterialPlugin::<MujocoMaterial>::default())
        .register_asset_reflect::<MujocoMaterial>();
}
