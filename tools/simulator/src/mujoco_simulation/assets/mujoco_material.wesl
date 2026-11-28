import bevy_pbr::render::{
    pbr_fragment::pbr_input_from_standard_material,
    pbr_functions::alpha_discard,
    pbr_bindings,
    mesh_view_bindings::view,
};

@if(PREPASS_PIPELINE)
import bevy_pbr::{
    prepass::io::{VertexOutput, FragmentOutput},
    deferred::functions::deferred_output,
};
@else
import bevy_pbr::render::{
    forward_io::{VertexOutput, FragmentOutput},
    pbr_functions::{apply_pbr_lighting, main_pass_post_lighting_processing},
    pbr_types::STANDARD_MATERIAL_FLAGS_UNLIT_BIT,
};

struct MujocoMaterialUniform {
    flags: u32,
}

@group(constants::MATERIAL_BIND_GROUP) @binding(100) var<uniform> material_extension: MujocoMaterialUniform;
@group(constants::MATERIAL_BIND_GROUP) @binding(101) var metallic_texture: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(102) var metallic_sampler: sampler;
@group(constants::MATERIAL_BIND_GROUP) @binding(103) var roughness_texture: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(104) var roughness_sampler: sampler;
@group(constants::MATERIAL_BIND_GROUP) @binding(105) var opacity_texture: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(106) var opacity_sampler: sampler;

@fragment
fn fragment(in: VertexOutput, @builtin(front_facing) is_front: bool) -> FragmentOutput {
    var pbr_input = pbr_input_from_standard_material(in, is_front);

    // RGB-role images must not contribute alpha, even when the file has alpha.
    if (material_extension.flags & 1u) != 0u {
        pbr_input.material.base_color.a = pbr_bindings::material.base_color.a;
        @if(VERTEX_COLORS) {
            pbr_input.material.base_color.a *= in.color.a;
        }
    }
    @if(VERTEX_UVS_A) {
        let uv = (pbr_bindings::material.uv_transform * vec3(in.uv, 1.0)).xy;
        // Individual scalar maps override the corresponding ORM channel and
        // multiply the authored coefficient.
        if (material_extension.flags & 2u) != 0u {
            pbr_input.material.metallic = pbr_bindings::material.metallic *
                textureSampleBias(metallic_texture, metallic_sampler, uv, view.mip_bias).r;
        }
        if (material_extension.flags & 4u) != 0u {
            pbr_input.material.perceptual_roughness = pbr_bindings::material.perceptual_roughness *
                textureSampleBias(roughness_texture, roughness_sampler, uv, view.mip_bias).r;
        }
        if (material_extension.flags & 8u) != 0u {
            pbr_input.material.base_color.a *=
                textureSampleBias(opacity_texture, opacity_sampler, uv, view.mip_bias).r;
        }
    }

    pbr_input.material.base_color = alpha_discard(pbr_input.material.flags,
        pbr_input.material.alpha_cutoff, pbr_input.material.base_color);

    var out: FragmentOutput;
    @if(PREPASS_PIPELINE) {
        out = deferred_output(in, pbr_input);
    } @else {
        if (pbr_input.material.flags & STANDARD_MATERIAL_FLAGS_UNLIT_BIT) == 0u {
            out.color = apply_pbr_lighting(pbr_input);
        } else {
            out.color = pbr_input.material.base_color;
        }
        out.color = main_pass_post_lighting_processing(pbr_input, out.color);
    }
    return out;
}
