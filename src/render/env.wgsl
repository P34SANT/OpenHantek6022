// --- Peak-Detect Min/Max Envelope Band Renderer ---

struct TraceUniform {
    color: vec4<f32>,
    viewport_px: vec2<f32>,
    half_width_px: f32,
    _pad: f32,
};

@group(0) @binding(0)
var<uniform> trace_u: TraceUniform;

@group(0) @binding(1)
var<storage, read> env_pts: array<vec4<f32>>; // x_ndc, y_min_ndc, y_max_ndc, pad

struct EnvVOut {
    @builtin(position) pos: vec4<f32>,
};

@vertex
fn vs_env(
    @builtin(vertex_index) v_idx: u32,
    @builtin(instance_index) inst_idx: u32,
) -> EnvVOut {
    // 6 vertices forming a quad between bucket inst_idx and inst_idx + 1
    var side_x = array<u32, 6>(0u, 1u, 0u, 0u, 1u, 1u);
    var side_y = array<u32, 6>(0u, 0u, 1u, 1u, 0u, 1u); // 0=min, 1=max

    let e0 = env_pts[inst_idx];
    let e1 = env_pts[inst_idx + 1u];
    let e = select(e0, e1, side_x[v_idx] == 1u);

    let y_min = min(e.y, e.z) - 0.004;
    let y_max = max(e.y, e.z) + 0.004;
    let y = select(y_min, y_max, side_y[v_idx] == 1u);

    var out: EnvVOut;
    out.pos = vec4<f32>(e.x, y, 0.0, 1.0);
    return out;
}

@fragment
fn fs_env() -> @location(0) vec4<f32> {
    let a = 0.24 * trace_u.color.a;
    return vec4<f32>(trace_u.color.rgb * a, a);
}
