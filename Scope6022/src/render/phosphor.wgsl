struct VertexOutput {
    @builtin(position) pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_fullscreen(@builtin(vertex_index) idx: u32) -> VertexOutput {
    var positions = array<vec2<f32>, 3>(
        vec2<f32>(-1.0, -1.0),
        vec2<f32>(3.0, -1.0),
        vec2<f32>(-1.0, 3.0),
    );
    let p = positions[idx];
    var out: VertexOutput;
    out.pos = vec4<f32>(p, 0.0, 1.0);
    out.uv = vec2<f32>(p.x * 0.5 + 0.5, 0.5 - p.y * 0.5);
    return out;
}

struct DecayUniform {
    decay: f32,
    _pad0: f32,
    _pad1: f32,
    _pad2: f32,
};

@group(0) @binding(0)
var<uniform> decay_u: DecayUniform;

@fragment
fn fs_decay() -> @location(0) vec4<f32> {
    return vec4<f32>(0.0, 0.0, 0.0, 1.0 - clamp(decay_u.decay, 0.0, 0.99));
}

// --- Analytical Anti-Aliased Capsule Trace Segment Renderer ---

struct TraceUniform {
    color: vec4<f32>,
    viewport_px: vec2<f32>,
    half_width_px: f32,
    _pad: f32,
};

@group(0) @binding(0)
var<uniform> trace_u: TraceUniform;

@group(0) @binding(1)
var<storage, read> trace_pts: array<vec2<f32>>;

struct TraceVOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) @interpolate(flat) p0_px: vec2<f32>,
    @location(1) @interpolate(flat) p1_px: vec2<f32>,
};

fn ndc_to_px(ndc: vec2<f32>, vp: vec2<f32>) -> vec2<f32> {
    return vec2<f32>((ndc.x * 0.5 + 0.5) * vp.x, (0.5 - ndc.y * 0.5) * vp.y);
}

fn px_to_ndc(px: vec2<f32>, vp: vec2<f32>) -> vec2<f32> {
    return vec2<f32>((px.x / vp.x) * 2.0 - 1.0, 1.0 - (px.y / vp.y) * 2.0);
}

@vertex
fn vs_trace(
    @builtin(vertex_index) v_idx: u32,
    @builtin(instance_index) inst_idx: u32,
) -> TraceVOut {
    var t_lut = array<f32, 6>(0.0, 1.0, 0.0, 0.0, 1.0, 1.0);
    var s_lut = array<f32, 6>(-1.0, -1.0, 1.0, 1.0, -1.0, 1.0);

    let t = t_lut[v_idx];
    let s = s_lut[v_idx];
    let vp = trace_u.viewport_px;

    let p0_px = ndc_to_px(trace_pts[inst_idx], vp);
    let p1_px = ndc_to_px(trace_pts[inst_idx + 1u], vp);

    let delta = p1_px - p0_px;
    let seg_len = length(delta);
    let dir = select(vec2<f32>(1.0, 0.0), delta / seg_len, seg_len > 1e-4);
    let normal = vec2<f32>(-dir.y, dir.x);

    let pad = trace_u.half_width_px + 1.8;
    // Tiny 0.35px cap overlap eliminates gaps on sharp corners without double-bright vertex dots
    let cap_ext = (t * 2.0 - 1.0) * 0.35;
    let base_px = mix(p0_px, p1_px, t) + dir * cap_ext + normal * (s * pad);

    var out: TraceVOut;
    out.pos = vec4<f32>(px_to_ndc(base_px, vp), 0.0, 1.0);
    out.p0_px = p0_px;
    out.p1_px = p1_px;
    return out;
}

@fragment
fn fs_trace(in: TraceVOut) -> @location(0) vec4<f32> {
    let pa = in.pos.xy - in.p0_px;
    let ba = in.p1_px - in.p0_px;
    let denom = max(dot(ba, ba), 1e-6);
    let h = clamp(dot(pa, ba) / denom, 0.0, 1.0);
    let dist = length(pa - ba * h);

    let sigma = max(trace_u.half_width_px * 0.6, 0.55);
    let glow = exp(-(dist * dist) / (2.0 * sigma * sigma));
    let intensity = glow * trace_u.color.a;
    return vec4<f32>(trace_u.color.rgb * intensity, intensity);
}

// --- 100% GPU Graticule + HDR Phosphor Composite ---

struct CompositeUniform {
    viewport_px: vec2<f32>,
    exposure: f32,
    _pad: f32,
};

@group(0) @binding(0)
var<uniform> comp_u: CompositeUniform;

@group(0) @binding(1)
var persist_tex: texture_2d<f32>;

@group(0) @binding(2)
var persist_sampler: sampler;

@fragment
fn fs_composite(in: VertexOutput) -> @location(0) vec4<f32> {
    let vp = comp_u.viewport_px;
    let px = in.uv * vp;

    // Canvas base background (#080B10)
    var bg = vec3<f32>(0.031, 0.043, 0.063);

    // 10x8 major grid & 50x40 minor grid in pixel space
    let div_px = vp / vec2<f32>(10.0, 8.0);
    let sub_px = vp / vec2<f32>(50.0, 40.0);

    let sub_mod = abs(fract(px / sub_px + 0.5) - 0.5) * sub_px;
    let minor_dist = min(sub_mod.x, sub_mod.y);
    let minor_alpha = 1.0 - smoothstep(0.0, 1.0, minor_dist);
    bg = mix(bg, vec3<f32>(0.075, 0.102, 0.145), minor_alpha * 0.75);

    let maj_mod = abs(fract(px / div_px + 0.5) - 0.5) * div_px;
    let major_dist = min(maj_mod.x, maj_mod.y);
    let major_alpha = 1.0 - smoothstep(0.0, 1.1, major_dist);
    bg = mix(bg, vec3<f32>(0.122, 0.165, 0.227), major_alpha);

    // Center axes & 5x subdivision ticks
    let center_px = vp * 0.5;
    let axis_dist = min(abs(px.x - center_px.x), abs(px.y - center_px.y));
    let axis_alpha = 1.0 - smoothstep(0.0, 1.3, axis_dist);
    bg = mix(bg, vec3<f32>(0.175, 0.235, 0.325), axis_alpha);

    let tick_x = (abs(px.y - center_px.y) <= 3.5) && (sub_mod.x < 0.75);
    let tick_y = (abs(px.x - center_px.x) <= 3.5) && (sub_mod.y < 0.75);
    if tick_x || tick_y {
        bg = vec3<f32>(0.24, 0.32, 0.44);
    }

    // HDR phosphor tone-mapping
    let raw = textureSample(persist_tex, persist_sampler, in.uv).rgb * comp_u.exposure;
    let mapped = vec3<f32>(1.0) - exp(-raw);
    let luma = dot(raw, vec3<f32>(0.299, 0.587, 0.114));
    let hot = clamp((luma - 1.25) * 0.25, 0.0, 0.65);
    let trace_rgb = mix(mapped, vec3<f32>(1.0), hot);
    let trace_alpha = clamp(max(trace_rgb.r, max(trace_rgb.g, trace_rgb.b)), 0.0, 1.0);

    let out_rgb = bg * (1.0 - trace_alpha) + trace_rgb;
    return vec4<f32>(out_rgb, 1.0);
}
