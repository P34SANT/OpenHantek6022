use eframe::egui::{self, Color32, CornerRadius, Stroke};

pub const BG_APP: Color32 = Color32::from_rgb(13, 17, 23);
pub const BG_PANEL: Color32 = Color32::from_rgb(19, 25, 34);
pub const BG_CARD: Color32 = Color32::from_rgb(26, 34, 48);
pub const BG_TILE: Color32 = Color32::from_rgb(22, 29, 41);
pub const BG_TILE_ACTIVE: Color32 = Color32::from_rgb(31, 41, 58);
pub const BG_CANVAS: Color32 = Color32::from_rgb(8, 11, 16);
pub const BORDER_SUBTLE: Color32 = Color32::from_rgb(39, 50, 68);
pub const GRID_MINOR: Color32 = Color32::from_rgb(20, 27, 38);
pub const TEXT_PRIMARY: Color32 = Color32::from_rgb(230, 237, 243);
pub const TEXT_MUTED: Color32 = Color32::from_rgb(139, 148, 158);

pub const CH1_COLOR: Color32 = Color32::from_rgb(255, 212, 59); // #FFD43B
pub const CH2_COLOR: Color32 = Color32::from_rgb(34, 211, 238); // #22D3EE
pub const MATH_COLOR: Color32 = Color32::from_rgb(232, 121, 249); // #E879F9
pub const TRIG_COLOR: Color32 = Color32::from_rgb(251, 146, 60); // #FB923C
pub const CURSOR_COLOR: Color32 = Color32::from_rgb(163, 230, 53); // #A3E635

pub const BADGE_GREEN: Color32 = Color32::from_rgb(34, 197, 94);
pub const BADGE_BLUE: Color32 = Color32::from_rgb(59, 130, 246);
pub const BADGE_AMBER: Color32 = Color32::from_rgb(245, 158, 11);
pub const BADGE_RED: Color32 = Color32::from_rgb(239, 68, 68);

pub fn channel_color(ch: usize) -> Color32 {
    match ch {
        0 => CH1_COLOR,
        1 => CH2_COLOR,
        _ => MATH_COLOR,
    }
}

pub fn color_to_linear_rgba(c: Color32, alpha: f32) -> [f32; 4] {
    [
        f32::from(c.r()) / 255.0,
        f32::from(c.g()) / 255.0,
        f32::from(c.b()) / 255.0,
        alpha,
    ]
}

pub fn apply_scope_theme(ctx: &egui::Context) {
    let mut visuals = egui::Visuals::dark();
    visuals.window_fill = BG_PANEL;
    visuals.panel_fill = BG_PANEL;
    visuals.faint_bg_color = BG_CARD;
    visuals.extreme_bg_color = BG_CANVAS;
    visuals.widgets.noninteractive.bg_fill = BG_CARD;
    visuals.widgets.noninteractive.bg_stroke = Stroke::new(1.0, BORDER_SUBTLE);
    visuals.widgets.noninteractive.fg_stroke = Stroke::new(1.0, TEXT_PRIMARY);
    visuals.widgets.inactive.bg_fill = Color32::from_rgb(30, 39, 54);
    visuals.widgets.inactive.bg_stroke = Stroke::new(1.0, BORDER_SUBTLE);
    visuals.widgets.inactive.corner_radius = CornerRadius::same(4);
    visuals.widgets.hovered.bg_fill = Color32::from_rgb(42, 54, 74);
    visuals.widgets.hovered.bg_stroke = Stroke::new(1.0, Color32::from_rgb(88, 166, 255));
    visuals.widgets.hovered.corner_radius = CornerRadius::same(4);
    visuals.widgets.active.bg_fill = Color32::from_rgb(52, 68, 92);
    visuals.widgets.active.corner_radius = CornerRadius::same(4);
    visuals.selection.bg_fill = Color32::from_rgb(37, 99, 235);

    let mut style = (*ctx.global_style()).clone();
    style.visuals = visuals;
    style.spacing.item_spacing = egui::vec2(6.0, 5.0);
    style.spacing.button_padding = egui::vec2(8.0, 4.0);
    ctx.set_global_style(style);
}

pub fn format_volts(v: f64) -> String {
    let abs = v.abs();
    if abs >= 1.0 {
        format!("{v:.2} V")
    } else if abs >= 1e-3 {
        format!("{:.1} mV", v * 1e3)
    } else if abs > 1e-9 {
        format!("{:.1} µV", v * 1e6)
    } else {
        "0.00 V".to_string()
    }
}

pub fn format_vdiv(v: f64) -> String {
    if v >= 1.0 {
        format!("{v:.2} V/div").replace(".00 ", " ")
    } else {
        format!("{:.0} mV/div", v * 1e3)
    }
}

pub fn format_time(t: f64) -> String {
    let abs = t.abs();
    if abs >= 1.0 {
        format!("{t:.2} s")
    } else if abs >= 1e-3 {
        format!("{:.2} ms", t * 1e3)
    } else if abs >= 1e-6 {
        format!("{:.2} µs", t * 1e6)
    } else {
        format!("{:.1} ns", t * 1e9)
    }
}

pub fn format_tdiv(t: f64) -> String {
    if t >= 1.0 {
        format!("{t:.0} s/div")
    } else if t >= 1e-3 {
        format!("{:.0} ms/div", t * 1e3)
    } else if t >= 1e-6 {
        format!("{:.0} µs/div", t * 1e6)
    } else {
        format!("{:.0} ns/div", t * 1e9)
    }
}

pub fn format_freq(f: f64) -> String {
    if f >= 1e6 {
        format!("{:.3} MHz", f / 1e6)
    } else if f >= 1e3 {
        format!("{:.2} kHz", f / 1e3)
    } else {
        format!("{f:.1} Hz")
    }
}

pub fn format_sample_rate(sr_hz: f64) -> String {
    if sr_hz >= 1e6 {
        let m = sr_hz / 1e6;
        if (m - m.round()).abs() < 0.05 {
            format!("{m:.0} MS/s")
        } else {
            format!("{m:.1} MS/s")
        }
    } else if sr_hz >= 1e3 {
        format!("{:.0} kS/s", sr_hz / 1e3)
    } else {
        format!("{sr_hz:.0} S/s")
    }
}
