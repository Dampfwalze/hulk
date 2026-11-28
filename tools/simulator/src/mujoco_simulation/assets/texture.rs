use bevy::{
    asset::RenderAssetUsages,
    image::{ImageAddressMode, ImageSampler, ImageSamplerDescriptor},
    prelude::*,
    render::render_resource::{Extent3d, TextureDimension, TextureFormat},
};
use mujoco_rs::wrappers::{MjtColorSpace, MjtTexture};

use crate::mujoco_simulation::{
    MujocoSimulationData,
    identification::{MujocoItemId, MujocoItemOf},
    simulation_sync::MujocoSyncData,
};

use super::MujocoAssetHandle;

#[derive(Reflect, Debug, Clone, Copy, PartialEq, Eq)]
pub enum MujocoTextureType {
    Texture2d,
    Cube,
    Skybox,
}

impl From<MjtTexture> for MujocoTextureType {
    fn from(value: MjtTexture) -> Self {
        match value {
            MjtTexture::mjTEXTURE_2D => Self::Texture2d,
            MjtTexture::mjTEXTURE_CUBE => Self::Cube,
            MjtTexture::mjTEXTURE_SKYBOX => Self::Skybox,
        }
    }
}

#[derive(Reflect, Debug, Clone, Copy, PartialEq, Eq)]
pub enum MujocoTextureColorSpace {
    Auto,
    Linear,
    Srgb,
}

impl From<MjtColorSpace> for MujocoTextureColorSpace {
    fn from(value: MjtColorSpace) -> Self {
        match value {
            MjtColorSpace::mjCOLORSPACE_AUTO => Self::Auto,
            MjtColorSpace::mjCOLORSPACE_LINEAR => Self::Linear,
            MjtColorSpace::mjCOLORSPACE_SRGB => Self::Srgb,
        }
    }
}

/// Decoded MuJoCo pixels. Cube/skybox faces remain in MuJoCo's vertical strip;
/// they are retained but are not bound to the material's 2D texture slots.
#[derive(Component, Reflect, Debug)]
#[reflect(Component)]
#[component(immutable)]
pub struct MujocoTextureAsset {
    pub type_: MujocoTextureType,
    pub color_space: MujocoTextureColorSpace,
    pub width: u32,
    pub height: u32,
    pub channels: u32,
    pub data: Vec<u8>,
}

impl MujocoTextureAsset {
    pub(super) fn plugin(app: &mut App) {
        app.register_type::<Self>()
            .register_type::<MujocoAssetHandle<Image>>()
            .add_observer(Self::extract_texture)
            .add_observer(Self::build_image_asset);
    }

    fn extract_texture(
        e: On<MujocoSyncData<Self>>,
        textures: Query<(&MujocoItemId, &MujocoItemOf)>,
        simulations: Query<&MujocoSimulationData>,
        mut commands: Commands,
    ) -> Result {
        let (id, owner) = textures.get(e.entity())?;
        let id = id.id();
        let data = simulations.get(owner.0)?;
        let model = data.model();

        if model.tex_adr()[id] < 0 {
            return Err("By-reference texture has no compiled pixels; embed it through the Bevy MJCF loader".into());
        }

        commands.entity(e.entity()).insert(Self {
            type_: model.tex_type()[id].into(),
            color_space: model.tex_colorspace()[id].into(),
            width: model.tex_width()[id].try_into()?,
            height: model.tex_height()[id].try_into()?,
            channels: model.tex_nchannel()[id].try_into()?,
            data: model.load_texture(id)?.into_owned(),
        });

        Ok(())
    }

    fn build_image_asset(
        e: On<Insert<Self>>,
        textures: Query<(&Self, Option<&MujocoAssetHandle<Image>>)>,
        mut images: ResMut<Assets<Image>>,
        mut commands: Commands,
    ) -> Result {
        let (texture, handle) = textures.get(e.entity)?;

        let image = texture.build_image()?;

        if let Some(handle) = handle {
            images.insert(handle.0.id(), image)?;
        } else {
            commands
                .entity(e.entity)
                .insert(MujocoAssetHandle(images.add(image)));
        }

        Ok(())
    }

    fn build_image(&self) -> Result<Image> {
        let format = match self.channels {
            1 => TextureFormat::R8Unorm,
            2 => TextureFormat::Rg8Unorm,

            // WGPU has no RGB8 format
            3..=4 if self.color_space == MujocoTextureColorSpace::Srgb => {
                TextureFormat::Rgba8UnormSrgb
            }
            3..=4 => TextureFormat::Rgba8Unorm,
            _ => return Err("MuJoCo texture channels must be 1-4".into()),
        };

        let expected_bytes = (self.width as usize)
            .checked_mul(self.height as usize)
            .and_then(|pixels| pixels.checked_mul(self.channels as usize))
            .ok_or("Texture dimensions overflow")?;
        if self.width == 0 || self.height == 0 || self.data.len() != expected_bytes {
            return Err("MuJoCo texture dimensions do not match pixel count".into());
        }

        let data = if self.channels == 3 {
            // Since WGPU has no RGB8 format, we must expand RGB to RGBA.
            self.data
                .chunks_exact(self.channels as usize)
                .flat_map(|pixel| [pixel[0], pixel[1], pixel[2], 255])
                .collect()
        } else {
            self.data.clone()
        };

        let mut image = Image::new(
            Extent3d {
                width: self.width,
                height: self.height,
                depth_or_array_layers: 1,
            },
            TextureDimension::D2,
            data,
            format,
            RenderAssetUsages::default(),
        );

        image.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
            address_mode_u: ImageAddressMode::Repeat,
            address_mode_v: ImageAddressMode::Repeat,
            ..ImageSamplerDescriptor::linear()
        });

        Ok(image)
    }
}
