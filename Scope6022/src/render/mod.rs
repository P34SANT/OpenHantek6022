use bytemuck::{Pod, Zeroable};
use eframe::egui;
use eframe::egui_wgpu::{self, wgpu};

const MAX_POINTS_PER_TRACE: usize = 4096;
const MAX_ENV_PER_TRACE: usize = 4096;

#[repr(C)]
#[derive(Copy, Clone, Pod, Zeroable)]
struct DecayUniform {
    decay: f32,
    _pad: [f32; 3],
}

#[repr(C)]
#[derive(Copy, Clone, Pod, Zeroable)]
struct TraceUniform {
    color: [f32; 4],
    viewport_px: [f32; 2],
    half_width_px: f32,
    _pad: f32,
}

#[repr(C)]
#[derive(Copy, Clone, Pod, Zeroable)]
struct CompositeUniform {
    viewport_px: [f32; 2],
    exposure: f32,
    _pad: f32,
}

#[derive(Clone)]
pub struct TraceDrawData {
    pub points_ndc: Vec<[f32; 2]>,
    pub envelope_min_max: Vec<[f32; 3]>,
    pub color: [f32; 4],
    pub half_width_px: f32,
}

pub struct ScopePaintCallback {
    pub frame_seq: u64,
    pub traces: Vec<TraceDrawData>,
    pub persistence: f32,
    pub exposure: f32,
    pub clear_persistence: bool,
    pub viewport_px: [u32; 2],
}

struct TraceGpuSlot {
    uniform_buf: wgpu::Buffer,
    points_buf: wgpu::Buffer,
    env_buf: wgpu::Buffer,
    trace_bind_group: wgpu::BindGroup,
    env_bind_group: wgpu::BindGroup,
    segment_count: u32,
    env_segment_count: u32,
}

pub struct ScopeGpuResources {
    decay_pipeline: wgpu::RenderPipeline,
    trace_pipeline: wgpu::RenderPipeline,
    env_pipeline: wgpu::RenderPipeline,
    composite_pipeline: wgpu::RenderPipeline,

    decay_uniform_buf: wgpu::Buffer,
    decay_bind_group: wgpu::BindGroup,

    trace_bgl: wgpu::BindGroupLayout,
    trace_slots: Vec<TraceGpuSlot>,

    comp_uniform_buf: wgpu::Buffer,
    comp_bgl: wgpu::BindGroupLayout,
    comp_sampler: wgpu::Sampler,
    comp_bind_group: Option<wgpu::BindGroup>,

    persist_tex: Option<wgpu::Texture>,
    persist_view: Option<wgpu::TextureView>,
    tex_size: [u32; 2],
    needs_clear: bool,
    last_frame_seq: u64,
}

impl ScopeGpuResources {
    pub fn new(render_state: &egui_wgpu::RenderState) -> Self {
        let device = &render_state.device;
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("scope6022-phosphor"),
            source: wgpu::ShaderSource::Wgsl(include_str!("phosphor.wgsl").into()),
        });
        let env_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("scope6022-env"),
            source: wgpu::ShaderSource::Wgsl(include_str!("env.wgsl").into()),
        });

        let persist_format = wgpu::TextureFormat::Rgba16Float;

        // 1. Decay pipeline
        let decay_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("decay-bgl"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });
        let decay_uniform_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("decay-uniform"),
            size: std::mem::size_of::<DecayUniform>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let decay_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("decay-bg"),
            layout: &decay_bgl,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: decay_uniform_buf.as_entire_binding(),
            }],
        });
        let decay_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("decay-layout"),
            bind_group_layouts: &[Some(&decay_bgl)],
            immediate_size: 0,
        });
        let decay_blend = wgpu::BlendState {
            color: wgpu::BlendComponent {
                src_factor: wgpu::BlendFactor::Zero,
                dst_factor: wgpu::BlendFactor::OneMinusSrcAlpha,
                operation: wgpu::BlendOperation::Add,
            },
            alpha: wgpu::BlendComponent {
                src_factor: wgpu::BlendFactor::Zero,
                dst_factor: wgpu::BlendFactor::OneMinusSrcAlpha,
                operation: wgpu::BlendOperation::Add,
            },
        };
        let decay_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("decay-pipeline"),
            layout: Some(&decay_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_fullscreen"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                buffers: &[],
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_decay"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: persist_format,
                    blend: Some(decay_blend),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: None,
            multisample: wgpu::MultisampleState::default(),
            multiview_mask: None,
            cache: None,
        });

        // 2. Trace & Envelope shared bind group layout
        let trace_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("trace-bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::VERTEX,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: true },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
            ],
        });
        let trace_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("trace-layout"),
            bind_group_layouts: &[Some(&trace_bgl)],
            immediate_size: 0,
        });
        let additive_blend = wgpu::BlendState {
            color: wgpu::BlendComponent {
                src_factor: wgpu::BlendFactor::One,
                dst_factor: wgpu::BlendFactor::One,
                operation: wgpu::BlendOperation::Add,
            },
            alpha: wgpu::BlendComponent {
                src_factor: wgpu::BlendFactor::One,
                dst_factor: wgpu::BlendFactor::One,
                operation: wgpu::BlendOperation::Add,
            },
        };
        let trace_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("trace-pipeline"),
            layout: Some(&trace_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_trace"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                buffers: &[],
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_trace"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: persist_format,
                    blend: Some(additive_blend),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: None,
            multisample: wgpu::MultisampleState::default(),
            multiview_mask: None,
            cache: None,
        });

        let env_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("env-pipeline"),
            layout: Some(&trace_layout),
            vertex: wgpu::VertexState {
                module: &env_shader,
                entry_point: Some("vs_env"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                buffers: &[],
            },
            fragment: Some(wgpu::FragmentState {
                module: &env_shader,
                entry_point: Some("fs_env"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: persist_format,
                    blend: Some(additive_blend),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: None,
            multisample: wgpu::MultisampleState::default(),
            multiview_mask: None,
            cache: None,
        });

        let mut trace_slots = Vec::with_capacity(3);
        for i in 0..3 {
            trace_slots.push(Self::alloc_slot(device, &trace_bgl, i));
        }

        // 3. GPU Graticule + Composite pipeline
        let comp_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("comp-bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });
        let comp_uniform_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("comp-uniform"),
            size: std::mem::size_of::<CompositeUniform>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let comp_sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("comp-sampler"),
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        let comp_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("comp-layout"),
            bind_group_layouts: &[Some(&comp_bgl)],
            immediate_size: 0,
        });
        let composite_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("comp-pipeline"),
            layout: Some(&comp_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_fullscreen"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                buffers: &[],
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_composite"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: render_state.target_format,
                    blend: Some(wgpu::BlendState::REPLACE),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: None,
            multisample: wgpu::MultisampleState::default(),
            multiview_mask: None,
            cache: None,
        });

        Self {
            decay_pipeline,
            trace_pipeline,
            env_pipeline,
            composite_pipeline,
            decay_uniform_buf,
            decay_bind_group,
            trace_bgl,
            trace_slots,
            comp_uniform_buf,
            comp_bgl,
            comp_sampler,
            comp_bind_group: None,
            persist_tex: None,
            persist_view: None,
            tex_size: [0, 0],
            needs_clear: true,
            last_frame_seq: 0,
        }
    }

    fn alloc_slot(device: &wgpu::Device, bgl: &wgpu::BindGroupLayout, i: usize) -> TraceGpuSlot {
        let uniform_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some(&format!("trace-u-{i}")),
            size: std::mem::size_of::<TraceUniform>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let points_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some(&format!("trace-pts-{i}")),
            size: (MAX_POINTS_PER_TRACE * std::mem::size_of::<[f32; 2]>()) as u64,
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let env_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some(&format!("trace-env-{i}")),
            size: (MAX_ENV_PER_TRACE * std::mem::size_of::<[f32; 4]>()) as u64,
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let trace_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some(&format!("trace-bg-{i}")),
            layout: bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: uniform_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: points_buf.as_entire_binding(),
                },
            ],
        });
        let env_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some(&format!("env-bg-{i}")),
            layout: bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: uniform_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: env_buf.as_entire_binding(),
                },
            ],
        });
        TraceGpuSlot {
            uniform_buf,
            points_buf,
            env_buf,
            trace_bind_group,
            env_bind_group,
            segment_count: 0,
            env_segment_count: 0,
        }
    }

    fn ensure_texture(&mut self, device: &wgpu::Device, size: [u32; 2]) {
        let w = size[0].max(1);
        let h = size[1].max(1);
        if self.tex_size == [w, h] && self.persist_tex.is_some() {
            return;
        }
        let tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("scope-persistence-tex"),
            size: wgpu::Extent3d {
                width: w,
                height: h,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba16Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let view = tex.create_view(&wgpu::TextureViewDescriptor::default());
        let comp_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("comp-bg"),
            layout: &self.comp_bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: self.comp_uniform_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(&view),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::Sampler(&self.comp_sampler),
                },
            ],
        });
        self.persist_tex = Some(tex);
        self.persist_view = Some(view);
        self.comp_bind_group = Some(comp_bg);
        self.tex_size = [w, h];
        self.needs_clear = true;
    }

    fn ensure_trace_slots(&mut self, device: &wgpu::Device, count: usize) {
        while self.trace_slots.len() < count {
            let i = self.trace_slots.len();
            let slot = Self::alloc_slot(device, &self.trace_bgl, i);
            self.trace_slots.push(slot);
        }
    }
}

impl egui_wgpu::CallbackTrait for ScopePaintCallback {
    fn prepare(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        _screen_descriptor: &egui_wgpu::ScreenDescriptor,
        egui_encoder: &mut wgpu::CommandEncoder,
        resources: &mut egui_wgpu::CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        let Some(res) = resources.get_mut::<ScopeGpuResources>() else {
            return Vec::new();
        };

        res.ensure_texture(device, self.viewport_px);
        res.ensure_trace_slots(device, self.traces.len());
        if self.clear_persistence {
            res.needs_clear = true;
        }

        let vp = [res.tex_size[0] as f32, res.tex_size[1] as f32];
        queue.write_buffer(
            &res.comp_uniform_buf,
            0,
            bytemuck::bytes_of(&CompositeUniform {
                viewport_px: vp,
                exposure: self.exposure,
                _pad: 0.0,
            }),
        );

        // Only accumulate phosphor when a NEW acquisition arrives or clear is requested!
        let new_acq = self.frame_seq != 0 && self.frame_seq != res.last_frame_seq;
        if !new_acq && !res.needs_clear {
            return Vec::new();
        }
        if self.frame_seq != 0 {
            res.last_frame_seq = self.frame_seq;
        }

        let decay = if res.needs_clear {
            0.0
        } else {
            self.persistence.clamp(0.0, 0.96)
        };
        queue.write_buffer(
            &res.decay_uniform_buf,
            0,
            bytemuck::bytes_of(&DecayUniform {
                decay,
                _pad: [0.0; 3],
            }),
        );

        let mut env_packed: Vec<[f32; 4]> = Vec::new();
        for (idx, trace) in self.traces.iter().enumerate() {
            let slot = &mut res.trace_slots[idx];
            let pts = &trace.points_ndc[..trace.points_ndc.len().min(MAX_POINTS_PER_TRACE)];
            let env_n = trace.envelope_min_max.len().min(MAX_ENV_PER_TRACE);

            if pts.len() >= 2 || env_n >= 2 {
                queue.write_buffer(
                    &slot.uniform_buf,
                    0,
                    bytemuck::bytes_of(&TraceUniform {
                        color: trace.color,
                        viewport_px: vp,
                        half_width_px: trace.half_width_px,
                        _pad: 0.0,
                    }),
                );
            }

            if pts.len() >= 2 {
                queue.write_buffer(&slot.points_buf, 0, bytemuck::cast_slice(pts));
                slot.segment_count = (pts.len() - 1) as u32;
            } else {
                slot.segment_count = 0;
            }

            if env_n >= 2 {
                env_packed.clear();
                env_packed.extend(
                    trace.envelope_min_max[..env_n]
                        .iter()
                        .map(|e| [e[0], e[1], e[2], 0.0]),
                );
                queue.write_buffer(&slot.env_buf, 0, bytemuck::cast_slice(&env_packed));
                slot.env_segment_count = (env_n - 1) as u32;
            } else {
                slot.env_segment_count = 0;
            }
        }
        for slot in res.trace_slots.iter_mut().skip(self.traces.len()) {
            slot.segment_count = 0;
            slot.env_segment_count = 0;
        }

        let Some(persist_view) = &res.persist_view else {
            return Vec::new();
        };

        let load_op = if res.needs_clear {
            res.needs_clear = false;
            wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT)
        } else {
            wgpu::LoadOp::Load
        };

        let mut pass = egui_encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("scope-persist-pass"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: persist_view,
                resolve_target: None,
                ops: wgpu::Operations {
                    load: load_op,
                    store: wgpu::StoreOp::Store,
                },
                depth_slice: None,
            })],
            depth_stencil_attachment: None,
            timestamp_writes: None,
            occlusion_query_set: None,
            multiview_mask: None,
        });

        if decay > 0.0 {
            pass.set_pipeline(&res.decay_pipeline);
            pass.set_bind_group(0, &res.decay_bind_group, &[]);
            pass.draw(0..3, 0..1);
        }

        // Peak-detect min/max envelope shading behind main trace
        pass.set_pipeline(&res.env_pipeline);
        for slot in &res.trace_slots {
            if slot.env_segment_count > 0 {
                pass.set_bind_group(0, &slot.env_bind_group, &[]);
                pass.draw(0..6, 0..slot.env_segment_count);
            }
        }

        // Crisp analytical AA waveform trace
        pass.set_pipeline(&res.trace_pipeline);
        for slot in &res.trace_slots {
            if slot.segment_count > 0 {
                pass.set_bind_group(0, &slot.trace_bind_group, &[]);
                pass.draw(0..6, 0..slot.segment_count);
            }
        }

        Vec::new()
    }

    fn paint(
        &self,
        _info: egui::PaintCallbackInfo,
        render_pass: &mut wgpu::RenderPass<'static>,
        resources: &egui_wgpu::CallbackResources,
    ) {
        let Some(res) = resources.get::<ScopeGpuResources>() else {
            return;
        };
        let Some(comp_bg) = &res.comp_bind_group else {
            return;
        };
        render_pass.set_pipeline(&res.composite_pipeline);
        render_pass.set_bind_group(0, comp_bg, &[]);
        render_pass.draw(0..3, 0..1);
    }
}
