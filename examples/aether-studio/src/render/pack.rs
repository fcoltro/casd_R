//! Packing numbers the way the shaders read them.

use std::num::NonZeroU64;

use eframe::egui_wgpu::wgpu;
use kernel_math::DVec3;

use crate::render::renderer::UNIFORM_STRIDE;
use crate::view::matrix::Mat4;

pub(crate) fn floats(values: &[[f32; 4]]) -> Vec<u8> {
    values
        .iter()
        .flatten()
        .flat_map(|v| v.to_le_bytes())
        .collect()
}

pub(crate) fn make_dyn_ub(
    device: &wgpu::Device,
    bgl: &wgpu::BindGroupLayout,
    label: &str,
    slots: usize,
    bind_size: u64,
) -> (wgpu::Buffer, wgpu::BindGroup) {
    let buf = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some(label),
        size: (slots * UNIFORM_STRIDE) as u64,
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some(label),
        layout: bgl,
        entries: &[wgpu::BindGroupEntry {
            binding: 0,
            resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                buffer: &buf,
                offset: 0,
                size: NonZeroU64::new(bind_size),
            }),
        }],
    });
    (buf, bg)
}

#[inline]
pub(crate) fn push_f32(out: &mut Vec<u8>, v: f32) {
    out.extend_from_slice(&v.to_le_bytes());
}

#[inline]
fn push_i32(out: &mut Vec<u8>, v: i32) {
    out.extend_from_slice(&v.to_le_bytes());
}

#[inline]
pub(crate) fn push_mat4(out: &mut Vec<u8>, m: &Mat4) {
    for col in m {
        for &v in col {
            push_f32(out, v);
        }
    }
}

#[inline]
pub(crate) fn push_seg(out: &mut Vec<u8>, a: DVec3, b: DVec3) {
    push_f32(out, a.x as f32);
    push_f32(out, a.y as f32);
    push_f32(out, a.z as f32);
    push_f32(out, b.x as f32);
    push_f32(out, b.y as f32);
    push_f32(out, b.z as f32);
}

pub(crate) fn pack_segments(segs: &[[DVec3; 2]]) -> Vec<u8> {
    let mut out = Vec::with_capacity(segs.len() * 24);
    for &[a, b] in segs {
        push_seg(&mut out, a, b);
    }
    out
}

pub(crate) fn pack_points(pts: &[DVec3]) -> Vec<u8> {
    let mut out = Vec::with_capacity(pts.len() * 12);
    for &p in pts {
        push_f32(&mut out, p.x as f32);
        push_f32(&mut out, p.y as f32);
        push_f32(&mut out, p.z as f32);
    }
    out
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn pack_surface_uniform(
    out: &mut Vec<u8>,
    vp: &Mat4,
    model: &Mat4,
    cam_pos: [f32; 3],
    color: [f32; 3],
    tint: [f32; 3],
    alpha: f32,
    mode: i32,
    sel_state: i32,
    clip_axis: i32,
    clip_pos: f32,
    clip_sign: f32,
    draft_min_tenths_deg: i32,
    diag_params: [f32; 4],
    pbr_params: [f32; 4],
) {
    let start = out.len();
    push_mat4(out, vp); // 0..64
    push_mat4(out, model); // 64..128
    push_f32(out, cam_pos[0]);
    push_f32(out, cam_pos[1]);
    push_f32(out, cam_pos[2]);
    push_f32(out, alpha); // 128..144
    push_f32(out, color[0]);
    push_f32(out, color[1]);
    push_f32(out, color[2]);
    push_f32(out, clip_pos); // 144..160
    push_f32(out, tint[0]);
    push_f32(out, tint[1]);
    push_f32(out, tint[2]);
    push_f32(out, clip_sign); // 160..176
    push_i32(out, mode);
    push_i32(out, sel_state);
    push_i32(out, clip_axis);
    push_i32(out, draft_min_tenths_deg); // 176..192
    push_f32(out, diag_params[0]);
    push_f32(out, diag_params[1]);
    push_f32(out, diag_params[2]);
    push_f32(out, diag_params[3]); // 192..208
    push_f32(out, pbr_params[0]);
    push_f32(out, pbr_params[1]);
    push_f32(out, pbr_params[2]);
    push_f32(out, pbr_params[3]); // 208..224
    out.resize(start + UNIFORM_STRIDE, 0);
}

pub(crate) fn pack_line_uniform(
    out: &mut Vec<u8>,
    vp: &Mat4,
    model: &Mat4,
    color: [f32; 4],
    viewport_px: [f32; 2],
    width_px: f32,
) {
    let start = out.len();
    push_mat4(out, vp); // 0..64
    push_mat4(out, model); // 64..128
    for c in color {
        push_f32(out, c);
    } // 128..144
    push_f32(out, viewport_px[0]);
    push_f32(out, viewport_px[1]);
    push_f32(out, width_px);
    push_f32(out, 0.0); // 144..160
    out.resize(start + UNIFORM_STRIDE, 0);
}
