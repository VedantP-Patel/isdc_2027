//! WGPU HUD shader pipeline, uniform buffer, texture upload callback, and auto white-balance.

use bytemuck::{Pod, Zeroable};
use eframe::egui;
use gcs_vision::LiveFrame;
use std::sync::Arc;

pub(crate) fn estimate_wb_gains(frame: &LiveFrame) -> (f32, f32) {
    let w = frame.width as usize;
    let h = frame.height as usize;
    if w < 16 || h < 16 || frame.rgba.len() < w * h * 4 {
        return (1.0, 1.0);
    }
    let mut sr = 0.0f64;
    let mut sg = 0.0f64;
    let mut sb = 0.0f64;
    let mut cnt = 0usize;
    let stride_y = (h / 18).max(8);
    let stride_x = (w / 24).max(8);
    let mut y = stride_y / 2;
    while y < h {
        let mut x = stride_x / 2;
        while x < w {
            let idx = (y * w + x) * 4;
            let r = frame.rgba[idx] as f64;
            let g = frame.rgba[idx + 1] as f64;
            let b = frame.rgba[idx + 2] as f64;
            let lum = r * 0.3 + g * 0.59 + b * 0.11;
            if lum > 18.0 && lum < 242.0 {
                sr += r;
                sg += g;
                sb += b;
                cnt += 1;
            }
            x += stride_x;
        }
        y += stride_y;
    }
    if cnt < 16 || sr < 1.0 || sg < 1.0 || sb < 1.0 {
        return (1.0, 1.0);
    }
    let mr = sr / cnt as f64;
    let mg = sg / cnt as f64;
    let mb = sb / cnt as f64;
    // Gentle 55% Gray-World shift relative to Green channel so indoor greenish casts normalize safely
    let r_gain = (1.0 + ((mg / mr) - 1.0) * 0.55).clamp(0.78, 1.32) as f32;
    let b_gain = (1.0 + ((mg / mb) - 1.0) * 0.55).clamp(0.78, 1.32) as f32;
    (r_gain, b_gain)
}

#[repr(C)]
#[derive(Copy, Clone, Pod, Zeroable)]
pub(crate) struct HudShaderUniforms {
    pub(crate) time_sec: f32,
    pub(crate) width: f32,
    pub(crate) height: f32,
    pub(crate) roll_rad: f32,
    pub(crate) pitch_rad: f32,
    pub(crate) reticle_dx_norm: f32,
    pub(crate) reticle_dy_norm: f32,
    pub(crate) _pad0: f32,
    pub(crate) loupe_roi: [f32; 4],
    pub(crate) pip_rect: [f32; 4],
    pub(crate) show_loupe: f32,
    pub(crate) alert_level: f32,
    pub(crate) has_cam1: f32,
    pub(crate) has_cam2: f32,
    pub(crate) layout_mode: f32,
    pub(crate) vision_lut_mode: f32,
    pub(crate) wb_r_gain: f32,
    pub(crate) wb_b_gain: f32,
}

pub(crate) struct HudShaderResources {
    pipeline: wgpu::RenderPipeline,
    bgl: wgpu::BindGroupLayout,
    hud_bg: wgpu::BindGroup,
    uniform_buffer: wgpu::Buffer,
    sampler: wgpu::Sampler,
    cam_tex_format: wgpu::TextureFormat,
    cam1_tex: wgpu::Texture,
    cam1_size: (u32, u32),
    cam1_seq: u64,
    cam2_tex: wgpu::Texture,
    cam2_size: (u32, u32),
    cam2_seq: u64,
}

impl HudShaderResources {
    pub(crate) fn new(device: &wgpu::Device, target_format: wgpu::TextureFormat) -> Self {
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("ISDC Direct Live Dual-Cam HUD Shader"),
            source: wgpu::ShaderSource::Wgsl(include_str!("shaders/hud_pipeline.wgsl").into()),
        });
        let uniform_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("HUD Uniforms"),
            size: std::mem::size_of::<HudShaderUniforms>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("Cam Sampler"),
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        let cam_tex_format = if target_format.is_srgb() {
            wgpu::TextureFormat::Rgba8UnormSrgb
        } else {
            wgpu::TextureFormat::Rgba8Unorm
        };

        let cam1_tex = Self::create_tex(device, 4, 4, cam_tex_format, "Cam1");
        let cam2_tex = Self::create_tex(device, 4, 4, cam_tex_format, "Cam2");

        let tex_entry = |binding: u32| wgpu::BindGroupLayoutEntry {
            binding,
            visibility: wgpu::ShaderStages::FRAGMENT,
            ty: wgpu::BindingType::Texture {
                sample_type: wgpu::TextureSampleType::Float { filterable: true },
                view_dimension: wgpu::TextureViewDimension::D2,
                multisampled: false,
            },
            count: None,
        };
        let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("HUD BGL"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                tex_entry(1),
                tex_entry(2),
                wgpu::BindGroupLayoutEntry {
                    binding: 3,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });

        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("HUD Pipeline Layout"),
            bind_group_layouts: &[&bgl],
            push_constant_ranges: &[],
        });
        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("HUD Pipeline"),
            layout: Some(&layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: "vs_main",
                buffers: &[],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: "fs_main",
                targets: &[Some(wgpu::ColorTargetState {
                    format: target_format,
                    blend: Some(wgpu::BlendState::REPLACE),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: wgpu::PipelineCompilationOptions::default(),
            }),
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: None,
            multisample: wgpu::MultisampleState::default(),
            multiview: None,
            cache: None,
        });

        let hud_bg = Self::create_hud_bg(
            device,
            &bgl,
            &uniform_buffer,
            &cam1_tex,
            &cam2_tex,
            &sampler,
        );

        Self {
            pipeline,
            bgl,
            hud_bg,
            uniform_buffer,
            sampler,
            cam_tex_format,
            cam1_tex,
            cam1_size: (4, 4),
            cam1_seq: 0,
            cam2_tex,
            cam2_size: (4, 4),
            cam2_seq: 0,
        }
    }

    fn create_tex(
        device: &wgpu::Device,
        width: u32,
        height: u32,
        format: wgpu::TextureFormat,
        label: &str,
    ) -> wgpu::Texture {
        device.create_texture(&wgpu::TextureDescriptor {
            label: Some(label),
            size: wgpu::Extent3d {
                width: width.max(1),
                height: height.max(1),
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            view_formats: &[],
        })
    }

    fn create_hud_bg(
        device: &wgpu::Device,
        bgl: &wgpu::BindGroupLayout,
        uniform_buffer: &wgpu::Buffer,
        t1: &wgpu::Texture,
        t2: &wgpu::Texture,
        sampler: &wgpu::Sampler,
    ) -> wgpu::BindGroup {
        let v1 = t1.create_view(&wgpu::TextureViewDescriptor::default());
        let v2 = t2.create_view(&wgpu::TextureViewDescriptor::default());
        device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("HUD Direct Live BG"),
            layout: bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: uniform_buffer.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(&v1),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::TextureView(&v2),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: wgpu::BindingResource::Sampler(sampler),
                },
            ],
        })
    }

    fn rebuild_bind_group(&mut self, device: &wgpu::Device) {
        self.hud_bg = Self::create_hud_bg(
            device,
            &self.bgl,
            &self.uniform_buffer,
            &self.cam1_tex,
            &self.cam2_tex,
            &self.sampler,
        );
    }
}

pub(crate) struct HudPaintCallback {
    pub(crate) uniforms: HudShaderUniforms,
    pub(crate) cam1_frame: Option<Arc<LiveFrame>>,
    pub(crate) cam2_frame: Option<Arc<LiveFrame>>,
}

impl egui_wgpu::CallbackTrait for HudPaintCallback {
    fn prepare(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        _screen_descriptor: &egui_wgpu::ScreenDescriptor,
        _egui_encoder: &mut wgpu::CommandEncoder,
        resources: &mut egui_wgpu::CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        if let Some(res) = resources.get_mut::<HudShaderResources>() {
            let mut rebound = false;

            if let Some(ref f) = self.cam1_frame {
                if f.seq != res.cam1_seq && f.width > 0 && f.height > 0 {
                    if res.cam1_size != (f.width, f.height) {
                        res.cam1_tex = HudShaderResources::create_tex(
                            device,
                            f.width,
                            f.height,
                            res.cam_tex_format,
                            "Cam1",
                        );
                        res.cam1_size = (f.width, f.height);
                        rebound = true;
                    }
                    queue.write_texture(
                        wgpu::ImageCopyTexture {
                            texture: &res.cam1_tex,
                            mip_level: 0,
                            origin: wgpu::Origin3d::ZERO,
                            aspect: wgpu::TextureAspect::All,
                        },
                        &f.rgba,
                        wgpu::ImageDataLayout {
                            offset: 0,
                            bytes_per_row: Some(4 * f.width),
                            rows_per_image: Some(f.height),
                        },
                        wgpu::Extent3d {
                            width: f.width,
                            height: f.height,
                            depth_or_array_layers: 1,
                        },
                    );
                    res.cam1_seq = f.seq;
                }
            }
            if let Some(ref f) = self.cam2_frame {
                if f.seq != res.cam2_seq && f.width > 0 && f.height > 0 {
                    if res.cam2_size != (f.width, f.height) {
                        res.cam2_tex = HudShaderResources::create_tex(
                            device,
                            f.width,
                            f.height,
                            res.cam_tex_format,
                            "Cam2",
                        );
                        res.cam2_size = (f.width, f.height);
                        rebound = true;
                    }
                    queue.write_texture(
                        wgpu::ImageCopyTexture {
                            texture: &res.cam2_tex,
                            mip_level: 0,
                            origin: wgpu::Origin3d::ZERO,
                            aspect: wgpu::TextureAspect::All,
                        },
                        &f.rgba,
                        wgpu::ImageDataLayout {
                            offset: 0,
                            bytes_per_row: Some(4 * f.width),
                            rows_per_image: Some(f.height),
                        },
                        wgpu::Extent3d {
                            width: f.width,
                            height: f.height,
                            depth_or_array_layers: 1,
                        },
                    );
                    res.cam2_seq = f.seq;
                }
            }
            if rebound {
                res.rebuild_bind_group(device);
            }
            queue.write_buffer(&res.uniform_buffer, 0, bytemuck::bytes_of(&self.uniforms));
        }
        Vec::new()
    }

    fn paint(
        &self,
        _info: egui::PaintCallbackInfo,
        render_pass: &mut wgpu::RenderPass<'static>,
        resources: &egui_wgpu::CallbackResources,
    ) {
        if let Some(res) = resources.get::<HudShaderResources>() {
            render_pass.set_pipeline(&res.pipeline);
            render_pass.set_bind_group(0, &res.hud_bg, &[]);
            render_pass.draw(0..3, 0..1);
        }
    }
}
