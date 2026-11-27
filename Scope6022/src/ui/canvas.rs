use crate::config::{
    step_sw_ac_vdiv, AppMode, ChannelConfig, FftSpan, FftSpectrum, MathMode, ScopeConfig,
    ScopeFrame, DIVS_TIME, DIVS_VOLTAGE, GAIN_STEPS, TIMEBASES,
};
use crate::render::{ScopePaintCallback, TraceDrawData};
use crate::ui::theme::{
    color_to_linear_rgba, format_freq, format_sample_rate, format_time, format_volts, BADGE_AMBER,
    BADGE_GREEN, BADGE_RED, BG_CANVAS, BG_CARD, BORDER_SUBTLE, CH1_COLOR, CH2_COLOR, CURSOR_COLOR,
    GRID_MINOR, MATH_COLOR, TEXT_MUTED, TEXT_PRIMARY, TRIG_COLOR,
};
use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, Sense, Shape, Stroke, Vec2};
use eframe::egui_wgpu;

const LEFT_GUTTER: f32 = 26.0;
const RIGHT_GUTTER: f32 = 26.0;
const TOP_GUTTER: f32 = 16.0;
const BOTTOM_GUTTER: f32 = 18.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DragTarget {
    ChannelOffset(usize),
    TriggerLevel,
    TriggerPosition,
    CursorT1,
    CursorT2,
    CursorV1,
    CursorV2,
}

pub struct ScopeCanvasState {
    active_drag: Option<DragTarget>,
    pan_start_pos: Option<(Pos2, f64)>,
    last_scale_hash: u64,
}

impl ScopeCanvasState {
    pub fn new() -> Self {
        Self {
            active_drag: None,
            pan_start_pos: None,
            last_scale_hash: 0,
        }
    }
}

pub struct CanvasInteraction {
    pub config_changed: bool,
    pub clear_persistence: bool,
    pub auto_50_trig: bool,
}

pub fn draw_scope_viewport(
    ui: &mut egui::Ui,
    state: &mut ScopeCanvasState,
    cfg: &mut ScopeConfig,
    frame: Option<&ScopeFrame>,
    active_channel: &mut usize,
    force_clear_persistence: bool,
) -> CanvasInteraction {
    let mut out = CanvasInteraction {
        config_changed: false,
        clear_persistence: force_clear_persistence,
        auto_50_trig: false,
    };

    let avail = ui.available_rect_before_wrap();
    let show_fft = cfg.fft.enabled || cfg.app_mode != AppMode::Scope;
    let (wave_outer, fft_rect) = if show_fft {
        let wave_h = if cfg.app_mode == AppMode::Fft {
            (avail.height() * 0.42).max(150.0)
        } else {
            (avail.height() * 0.62).max(180.0)
        };
        let w_rect = Rect::from_min_max(avail.min, Pos2::new(avail.max.x, avail.min.y + wave_h));
        let f_rect = Rect::from_min_max(
            Pos2::new(avail.min.x, avail.min.y + wave_h + 6.0),
            avail.max,
        );
        (w_rect, Some(f_rect))
    } else {
        (avail, None)
    };

    let scale_hash = compute_scale_hash(cfg);
    if state.last_scale_hash != scale_hash {
        state.last_scale_hash = scale_hash;
        out.clear_persistence = true;
    }

    draw_waveform_area(ui, wave_outer, state, cfg, frame, active_channel, &mut out);

    if let Some(f_rect) = fft_rect {
        draw_fft_panel(ui, f_rect, cfg, frame.and_then(|f| f.fft.as_ref()));
    }

    ui.allocate_rect(avail, Sense::hover());
    out
}

fn compute_scale_hash(cfg: &ScopeConfig) -> u64 {
    let mut h = cfg.timebase_index as u64;
    h = h.wrapping_mul(31) ^ cfg.sync_time_per_div.unwrap_or(0.0).to_bits();
    h = h.wrapping_mul(31) ^ (cfg.channels[0].gain_index as u64);
    h = h.wrapping_mul(31) ^ (cfg.channels[1].gain_index as u64);
    h = h.wrapping_mul(31) ^ (cfg.channels[0].sw_ac_coupling as u64);
    h = h.wrapping_mul(31) ^ (cfg.channels[1].sw_ac_coupling as u64);
    h = h.wrapping_mul(31) ^ cfg.channels[0].sw_ac_v_per_div.unwrap_or(0.0).to_bits();
    h = h.wrapping_mul(31) ^ cfg.channels[1].sw_ac_v_per_div.unwrap_or(0.0).to_bits();
    h = h.wrapping_mul(31) ^ cfg.channels[0].sync_v_per_div.unwrap_or(0.0).to_bits();
    h = h.wrapping_mul(31) ^ cfg.channels[1].sync_v_per_div.unwrap_or(0.0).to_bits();
    h = h.wrapping_mul(31) ^ cfg.channels[0].offset_divs.to_bits();
    h = h.wrapping_mul(31) ^ cfg.channels[1].offset_divs.to_bits();
    h = h.wrapping_mul(31) ^ cfg.trigger.position_frac.to_bits();
    h = h.wrapping_mul(31) ^ (cfg.channels[0].enabled as u64);
    h = h.wrapping_mul(31) ^ (cfg.channels[1].enabled as u64);
    h = h.wrapping_mul(31) ^ (cfg.math.mode as u64);
    h = h.wrapping_mul(31) ^ (cfg.acq_mode as u64);
    h = h.wrapping_mul(31) ^ (cfg.bw_limit as u64);
    h = h.wrapping_mul(31) ^ (cfg.ets_enabled as u64);
    h = h.wrapping_mul(31) ^ (cfg.periodic_sync as u64);
    h
}

fn draw_waveform_area(
    ui: &mut egui::Ui,
    outer_rect: Rect,
    state: &mut ScopeCanvasState,
    cfg: &mut ScopeConfig,
    frame: Option<&ScopeFrame>,
    active_channel: &mut usize,
    out: &mut CanvasInteraction,
) {
    let painter = ui.painter_at(outer_rect);
    painter.rect_filled(outer_rect, 4.0, BG_CANVAS);

    let grid_rect = Rect::from_min_max(
        Pos2::new(outer_rect.min.x + LEFT_GUTTER, outer_rect.min.y + TOP_GUTTER),
        Pos2::new(
            (outer_rect.max.x - RIGHT_GUTTER).max(outer_rect.min.x + LEFT_GUTTER + 40.0),
            (outer_rect.max.y - BOTTOM_GUTTER).max(outer_rect.min.y + TOP_GUTTER + 40.0),
        ),
    );

    // GPU Graticule + Analytical AA Phosphor Waveform Callback
    let (frame_seq, traces) = if let Some(f) = frame {
        let mut t = Vec::with_capacity(11);
        for ch in 0..2 {
            if cfg.channels[ch].enabled && f.display_traces[ch].points_ndc.len() >= 2 {
                let c = if ch == 0 { CH1_COLOR } else { CH2_COLOR };
                for ov in &f.display_traces[ch].overlay_traces {
                    if ov.len() >= 2 {
                        t.push(TraceDrawData {
                            points_ndc: ov.clone(),
                            envelope_min_max: Vec::new(),
                            color: color_to_linear_rgba(c, 0.36),
                            half_width_px: (cfg.display.trace_width * 0.9).max(0.8),
                        });
                    }
                }
                t.push(TraceDrawData {
                    points_ndc: f.display_traces[ch].points_ndc.clone(),
                    envelope_min_max: f.display_traces[ch].envelope_min_max.clone(),
                    color: color_to_linear_rgba(c, 0.92),
                    half_width_px: cfg.display.trace_width,
                });
            }
        }
        if cfg.math.mode != MathMode::Off && f.display_traces[2].points_ndc.len() >= 2 {
            t.push(TraceDrawData {
                points_ndc: f.display_traces[2].points_ndc.clone(),
                envelope_min_max: Vec::new(),
                color: color_to_linear_rgba(MATH_COLOR, 0.90),
                half_width_px: cfg.display.trace_width,
            });
        }
        (f.seq, t)
    } else {
        (0, Vec::new())
    };

    let ppp = ui.ctx().pixels_per_point();
    let vp_w = ((grid_rect.width() * ppp).round() as u32).max(1);
    let vp_h = ((grid_rect.height() * ppp).round() as u32).max(1);

    let cb = egui_wgpu::Callback::new_paint_callback(
        grid_rect,
        ScopePaintCallback {
            frame_seq,
            traces,
            persistence: cfg.display.persistence,
            exposure: cfg.display.glow_intensity,
            clear_persistence: out.clear_persistence,
            viewport_px: [vp_w, vp_h],
        },
    );
    painter.add(cb);

    // Bottom gutter time labels
    if cfg.display.show_grid_labels {
        let t_div = cfg.time_per_div();
        for i in [0, 2, 5, 8, 10] {
            let x = grid_rect.min.x + (i as f32 / 10.0) * grid_rect.width();
            let t = ((i as f64 / 10.0) - cfg.trigger.position_frac) * t_div * DIVS_TIME;
            let align = if i == 0 {
                Align2::LEFT_CENTER
            } else if i == 10 {
                Align2::RIGHT_CENTER
            } else {
                Align2::CENTER_CENTER
            };
            painter.text(
                Pos2::new(x, grid_rect.max.y + BOTTOM_GUTTER * 0.5),
                align,
                format_time(t),
                FontId::monospace(10.0),
                TEXT_MUTED,
            );
        }
    }

    // Interactions across outer_rect
    let resp = ui.interact(outer_rect, ui.scope_id().with("wave_area"), Sense::click_and_drag());

    let div_to_y = |divs: f64| -> f32 {
        let norm = 0.5 - (divs / DIVS_VOLTAGE);
        grid_rect.min.y + (norm as f32) * grid_rect.height()
    };
    let y_to_div = |y: f32| -> f64 {
        let norm = f64::from((y - grid_rect.min.y) / grid_rect.height().max(1.0));
        (0.5 - norm) * DIVS_VOLTAGE
    };
    let frac_to_x = |frac: f64| -> f32 { grid_rect.min.x + (frac as f32) * grid_rect.width() };
    let x_to_frac = |x: f32| -> f64 {
        f64::from((x - grid_rect.min.x) / grid_rect.width().max(1.0)).clamp(0.02, 0.98)
    };

    let calc_flag_pos = |cfg: &ScopeConfig, ch: usize| -> Option<Pos2> {
        if ch < 2 {
            if !cfg.channels[ch].enabled {
                return None;
            }
            let y = div_to_y(cfg.channels[ch].offset_divs).clamp(grid_rect.min.y + 8.0, grid_rect.max.y - 8.0);
            Some(Pos2::new(outer_rect.min.x + LEFT_GUTTER * 0.5, y))
        } else {
            if cfg.math.mode == MathMode::Off {
                return None;
            }
            let y = div_to_y(cfg.math.offset_divs).clamp(grid_rect.min.y + 8.0, grid_rect.max.y - 8.0);
            Some(Pos2::new(outer_rect.min.x + LEFT_GUTTER * 0.5, y))
        }
    };

    let trig_src = cfg.trigger.source.min(1);
    let trig_v_div = cfg.channels[trig_src].display_v_per_div();
    let trig_divs = cfg.trigger.level_volts / trig_v_div + cfg.channels[trig_src].offset_divs;
    let trig_y = div_to_y(trig_divs).clamp(grid_rect.min.y + 8.0, grid_rect.max.y - 8.0);
    let trig_flag_pos = Pos2::new(outer_rect.max.x - RIGHT_GUTTER * 0.5, trig_y);
    let trig_x = frac_to_x(cfg.trigger.position_frac);
    let trig_top_pos = Pos2::new(trig_x, outer_rect.min.y + TOP_GUTTER * 0.55);

    // Double-click quick reset on handles
    if resp.double_clicked() {
        if let Some(pos) = resp.interact_pointer_pos() {
            if pos.distance(trig_flag_pos) < 20.0 {
                out.auto_50_trig = true;
                cfg.clear_auto_modes();
                out.config_changed = true;
            } else if pos.distance(trig_top_pos) < 20.0 {
                cfg.trigger.position_frac = 0.5;
                cfg.clear_auto_modes();
                out.config_changed = true;
            } else {
                for ch in 0..3 {
                    if calc_flag_pos(cfg, ch).is_some_and(|p| pos.distance(p) < 20.0) {
                        if ch < 2 {
                            cfg.channels[ch].offset_divs = 0.0;
                        } else {
                            cfg.math.offset_divs = 0.0;
                        }
                        cfg.clear_auto_modes();
                        out.config_changed = true;
                    }
                }
            }
        }
    }

    if resp.drag_started() {
        if let Some(pos) = resp.interact_pointer_pos() {
            if pos.distance(trig_flag_pos) < 22.0 {
                state.active_drag = Some(DragTarget::TriggerLevel);
            } else if pos.distance(trig_top_pos) < 22.0 {
                state.active_drag = Some(DragTarget::TriggerPosition);
            } else if calc_flag_pos(cfg, 0).is_some_and(|p| pos.distance(p) < 20.0) {
                *active_channel = 0;
                state.active_drag = Some(DragTarget::ChannelOffset(0));
            } else if calc_flag_pos(cfg, 1).is_some_and(|p| pos.distance(p) < 20.0) {
                *active_channel = 1;
                state.active_drag = Some(DragTarget::ChannelOffset(1));
            } else if calc_flag_pos(cfg, 2).is_some_and(|p| pos.distance(p) < 20.0) {
                *active_channel = 2;
                state.active_drag = Some(DragTarget::ChannelOffset(2));
            } else if cfg.cursors.time_enabled {
                let x1 = frac_to_x(0.5 + cfg.cursors.t1_div / DIVS_TIME);
                let x2 = frac_to_x(0.5 + cfg.cursors.t2_div / DIVS_TIME);
                if (pos.x - x1).abs() < 12.0 {
                    state.active_drag = Some(DragTarget::CursorT1);
                } else if (pos.x - x2).abs() < 12.0 {
                    state.active_drag = Some(DragTarget::CursorT2);
                }
            }

            if state.active_drag.is_none() && cfg.cursors.volt_enabled {
                let y1 = div_to_y(cfg.cursors.v1_div);
                let y2 = div_to_y(cfg.cursors.v2_div);
                if (pos.y - y1).abs() < 12.0 {
                    state.active_drag = Some(DragTarget::CursorV1);
                } else if (pos.y - y2).abs() < 12.0 {
                    state.active_drag = Some(DragTarget::CursorV2);
                }
            }

            // Dragging anywhere inside the empty grid pans horizontal trigger position!
            if state.active_drag.is_none() && grid_rect.contains(pos) {
                state.pan_start_pos = Some((pos, cfg.trigger.position_frac));
            }
        }
    }

    if resp.dragged() {
        if let Some(pos) = resp.interact_pointer_pos() {
            if let Some(target) = state.active_drag {
                match target {
                    DragTarget::ChannelOffset(ch) => {
                        let new_div = y_to_div(pos.y).clamp(-4.0, 4.0);
                        if ch < 2 {
                            cfg.channels[ch].offset_divs = (new_div * 20.0).round() / 20.0;
                        } else {
                            cfg.math.offset_divs = (new_div * 20.0).round() / 20.0;
                        }
                        cfg.clear_auto_modes();
                        out.config_changed = true;
                    }
                    DragTarget::TriggerLevel => {
                        let div = y_to_div(pos.y);
                        cfg.trigger.level_volts =
                            (div - cfg.channels[trig_src].offset_divs) * trig_v_div;
                        cfg.clear_auto_modes();
                        out.config_changed = true;
                    }
                    DragTarget::TriggerPosition => {
                        cfg.trigger.position_frac = x_to_frac(pos.x);
                        cfg.clear_auto_modes();
                        out.config_changed = true;
                    }
                    DragTarget::CursorT1 => {
                        let frac = f64::from((pos.x - grid_rect.min.x) / grid_rect.width().max(1.0)).clamp(0.0, 1.0);
                        cfg.cursors.t1_div = (frac - 0.5) * DIVS_TIME;
                    }
                    DragTarget::CursorT2 => {
                        let frac = f64::from((pos.x - grid_rect.min.x) / grid_rect.width().max(1.0)).clamp(0.0, 1.0);
                        cfg.cursors.t2_div = (frac - 0.5) * DIVS_TIME;
                    }
                    DragTarget::CursorV1 => {
                        cfg.cursors.v1_div = y_to_div(pos.y).clamp(-4.0, 4.0);
                    }
                    DragTarget::CursorV2 => {
                        cfg.cursors.v2_div = y_to_div(pos.y).clamp(-4.0, 4.0);
                    }
                }
            } else if let Some((start_p, start_frac)) = state.pan_start_pos {
                let dx_frac = f64::from((pos.x - start_p.x) / grid_rect.width().max(1.0));
                cfg.trigger.position_frac = (start_frac + dx_frac).clamp(0.02, 0.98);
                cfg.clear_auto_modes();
                out.config_changed = true;
            }
        }
    }

    if resp.drag_stopped() {
        state.active_drag = None;
        state.pan_start_pos = None;
    }

    // Mouse wheel zoom
    if resp.hovered() {
        let scroll_y: f32 = ui.input(|i| {
            i.events
                .iter()
                .filter_map(|e| match e {
                    egui::Event::MouseWheel { delta, .. } => Some(delta.y),
                    _ => None,
                })
                .sum()
        });
        if scroll_y.abs() > 0.01 {
            let dir: isize = if scroll_y > 0.0 { -1 } else { 1 };
            let hover_pos = ui.input(|i| i.pointer.hover_pos());
            let hovered_ch = hover_pos.and_then(|hp| {
                (0..2).find(|&ch| calc_flag_pos(cfg, ch).is_some_and(|p| hp.distance(p) < 22.0))
            });
            let ctrl = ui.input(|i| i.modifiers.ctrl);

            if let Some(ch) = hovered_ch {
                step_channel_vertical(&mut cfg.channels[ch], dir);
                *active_channel = ch;
                cfg.clear_auto_modes();
                out.config_changed = true;
            } else if ctrl && *active_channel < 2 {
                step_channel_vertical(&mut cfg.channels[*active_channel], dir);
                cfg.clear_auto_modes();
                out.config_changed = true;
            } else {
                let next = (cfg.timebase_index as isize + dir).clamp(0, (TIMEBASES.len() - 1) as isize);
                cfg.timebase_index = next as usize;
                cfg.clear_auto_modes();
                out.config_changed = true;
            }
        }
    }

    // Minimal crisp trigger overlays
    draw_dashed_vline(&painter, trig_x, grid_rect.min.y, grid_rect.max.y, TRIG_COLOR.linear_multiply(0.35));
    draw_trigger_top_marker(&painter, trig_top_pos);

    if matches!(state.active_drag, Some(DragTarget::TriggerLevel)) {
        draw_dashed_hline(&painter, trig_y, grid_rect.min.x, grid_rect.max.x, TRIG_COLOR.linear_multiply(0.85));
        let label = format!("Trig: {}", format_volts(cfg.trigger.level_volts));
        draw_floating_badge(&painter, Pos2::new(grid_rect.max.x - 106.0, trig_y - 11.0), &label, TRIG_COLOR);
    }
    draw_gutter_flag(&painter, trig_flag_pos, "T", TRIG_COLOR, true);

    // Outer gutter channel flags (never overlap waveform)
    for ch in 0..3 {
        if let Some(p) = calc_flag_pos(cfg, ch) {
            let (tag, col) = match ch {
                0 => ("1", CH1_COLOR),
                1 => ("2", CH2_COLOR),
                _ => ("M", MATH_COLOR),
            };
            draw_gutter_flag(&painter, p, tag, col, false);
        }
    }

    // High-visibility hardware clipping or Power Line ADC resolution notice
    if let Some(f) = frame {
        if let Some(clip_ch) = (0..2).find(|&ch| cfg.channels[ch].enabled && f.measurements[ch].clipped) {
            let hw_gain = GAIN_STEPS[cfg.channels[clip_ch].gain_index.min(GAIN_STEPS.len() - 1)].hw_gain;
            let msg = if hw_gain == 1 {
                format!(
                    "⚠ CH{} INPUT CLIPPED (> ±5.1 V at BNC) — 6022BE max is ±5 V; switch probe to 10× or use a series DC-blocking cap",
                    clip_ch + 1
                )
            } else {
                format!(
                    "⚠ CH{} INPUT CLIPPED — stepping down gain (or click AUTO / scroll V/div)",
                    clip_ch + 1
                )
            };
            let warn_rect = Rect::from_center_size(
                Pos2::new(grid_rect.center().x, grid_rect.min.y + 18.0),
                Vec2::new(660.0_f32.min(grid_rect.width() - 24.0), 24.0),
            );
            painter.rect_filled(warn_rect, 4.0, Color32::from_rgba_unmultiplied(55, 16, 16, 235));
            painter.rect_stroke(warn_rect, 4.0, Stroke::new(1.2, BADGE_RED), egui::StrokeKind::Inside);
            painter.text(
                warn_rect.center(),
                Align2::CENTER_CENTER,
                msg,
                FontId::proportional(11.0),
                BADGE_RED,
            );
        } else if cfg.app_mode == AppMode::PowerLine {
            let ch = cfg.fft.source.min(1);
            let m = f.measurements[ch];
            if m.valid && m.raw_bnc_peak_abs > 0.45 && cfg.channels[ch].gain_index >= 5 {
                let hint_rect = Rect::from_center_size(
                    Pos2::new(grid_rect.center().x, grid_rect.min.y + 18.0),
                    Vec2::new(580.0_f32.min(grid_rect.width() - 24.0), 24.0),
                );
                painter.rect_filled(hint_rect, 4.0, Color32::from_rgba_unmultiplied(40, 28, 10, 225));
                painter.rect_stroke(hint_rect, 4.0, Stroke::new(1.0, BADGE_AMBER), egui::StrokeKind::Inside);
                painter.text(
                    hint_rect.center(),
                    Align2::CENTER_CENTER,
                    "DC rail >0.45 V at BNC limits 8-bit ADC to ~40 mV/LSB — use a 1–10 µF series cap for 10× gain (4 mV/LSB)",
                    FontId::proportional(11.0),
                    BADGE_AMBER,
                );
            }
        }
    }

    if cfg.cursors.time_enabled || cfg.cursors.volt_enabled {
        draw_cursors_and_hud(&painter, grid_rect, cfg, div_to_y, frac_to_x);
    }

    // Top-right Periodic Sync Lock & ETS status pills
    if let Some(f) = frame {
        let mut pill_y = grid_rect.min.y + 10.0;
        if cfg.periodic_sync {
            let (label, accent) = if f.periodicity.is_periodic {
                let freq_str = f
                    .periodicity
                    .freq_hz
                    .map(format_freq)
                    .unwrap_or_else(|| "—".to_string());
                (
                    format!("SYNC LOCK · {freq_str} · {:.0}%", f.periodicity.clarity * 100.0),
                    BADGE_GREEN,
                )
            } else {
                ("SYNC WAIT · Aperiodic".to_string(), BADGE_AMBER)
            };
            let w = (label.len() as f32 * 6.8 + 18.0).min(grid_rect.width() - 24.0);
            let r = Rect::from_min_size(Pos2::new(grid_rect.max.x - w - 10.0, pill_y), Vec2::new(w, 20.0));
            painter.rect_filled(r, 4.0, Color32::from_rgba_unmultiplied(15, 22, 32, 225));
            painter.rect_stroke(r, 4.0, Stroke::new(1.0, accent), egui::StrokeKind::Inside);
            painter.text(r.center(), Align2::CENTER_CENTER, label, FontId::monospace(10.5), accent);
            pill_y += 24.0;
        }
        if f.ets_active {
            let label = format!("ETS {}", format_sample_rate(f.ets_rate_hz));
            let w = (label.len() as f32 * 6.8 + 18.0).min(grid_rect.width() - 24.0);
            let r = Rect::from_min_size(Pos2::new(grid_rect.max.x - w - 10.0, pill_y), Vec2::new(w, 20.0));
            painter.rect_filled(r, 4.0, Color32::from_rgba_unmultiplied(15, 22, 32, 225));
            painter.rect_stroke(r, 4.0, Stroke::new(1.0, Color32::from_rgb(34, 211, 238)), egui::StrokeKind::Inside);
            painter.text(
                r.center(),
                Align2::CENTER_CENTER,
                label,
                FontId::monospace(10.5),
                Color32::from_rgb(34, 211, 238),
            );
        }
    }

    painter.rect_stroke(grid_rect, 0.0, Stroke::new(1.0, BORDER_SUBTLE), egui::StrokeKind::Inside);
    painter.rect_stroke(outer_rect, 4.0, Stroke::new(1.0, BORDER_SUBTLE), egui::StrokeKind::Inside);
}

fn step_channel_vertical(ch_cfg: &mut ChannelConfig, dir: isize) {
    if ch_cfg.sw_ac_coupling {
        let cur = ch_cfg.display_v_per_div();
        ch_cfg.sw_ac_v_per_div = Some(step_sw_ac_vdiv(cur, dir));
    } else {
        let next = (ch_cfg.gain_index as isize + dir).clamp(0, (GAIN_STEPS.len() - 1) as isize);
        ch_cfg.gain_index = next as usize;
    }
}

fn draw_gutter_flag(painter: &egui::Painter, pos: Pos2, text: &str, color: Color32, right_edge: bool) {
    let pts = if right_edge {
        vec![
            Pos2::new(pos.x - 11.0, pos.y),
            Pos2::new(pos.x - 3.0, pos.y - 8.0),
            Pos2::new(pos.x + 11.0, pos.y - 8.0),
            Pos2::new(pos.x + 11.0, pos.y + 8.0),
            Pos2::new(pos.x - 3.0, pos.y + 8.0),
        ]
    } else {
        vec![
            Pos2::new(pos.x + 11.0, pos.y),
            Pos2::new(pos.x + 3.0, pos.y - 8.0),
            Pos2::new(pos.x - 11.0, pos.y - 8.0),
            Pos2::new(pos.x - 11.0, pos.y + 8.0),
            Pos2::new(pos.x + 3.0, pos.y + 8.0),
        ]
    };
    painter.add(Shape::convex_polygon(pts, color, Stroke::NONE));
    painter.text(
        Pos2::new(pos.x + if right_edge { 3.0 } else { -3.0 }, pos.y),
        Align2::CENTER_CENTER,
        text,
        FontId::monospace(11.0),
        Color32::BLACK,
    );
}

fn draw_trigger_top_marker(painter: &egui::Painter, pos: Pos2) {
    let pts = vec![
        Pos2::new(pos.x, pos.y + 6.0),
        Pos2::new(pos.x - 6.0, pos.y - 4.0),
        Pos2::new(pos.x + 6.0, pos.y - 4.0),
    ];
    painter.add(Shape::convex_polygon(pts, TRIG_COLOR, Stroke::NONE));
}

fn draw_dashed_hline(painter: &egui::Painter, y: f32, x0: f32, x1: f32, color: Color32) {
    let mut x = x0;
    while x < x1 {
        let seg_end = (x + 6.0).min(x1);
        painter.line_segment([Pos2::new(x, y), Pos2::new(seg_end, y)], Stroke::new(1.0, color));
        x += 11.0;
    }
}

fn draw_dashed_vline(painter: &egui::Painter, x: f32, y0: f32, y1: f32, color: Color32) {
    let mut y = y0;
    while y < y1 {
        let seg_end = (y + 6.0).min(y1);
        painter.line_segment([Pos2::new(x, y), Pos2::new(x, seg_end)], Stroke::new(1.0, color));
        y += 11.0;
    }
}

fn draw_floating_badge(painter: &egui::Painter, pos: Pos2, text: &str, accent: Color32) {
    let rect = Rect::from_min_size(pos, Vec2::new(98.0, 22.0));
    painter.rect_filled(rect, 4.0, BG_CARD);
    painter.rect_stroke(rect, 4.0, Stroke::new(1.0, accent), egui::StrokeKind::Inside);
    painter.text(rect.center(), Align2::CENTER_CENTER, text, FontId::monospace(11.0), TEXT_PRIMARY);
}

fn draw_cursors_and_hud(
    painter: &egui::Painter,
    rect: Rect,
    cfg: &ScopeConfig,
    div_to_y: impl Fn(f64) -> f32,
    frac_to_x: impl Fn(f64) -> f32,
) {
    let mut lines = Vec::new();
    let t_per_div = cfg.time_per_div();

    if cfg.cursors.time_enabled {
        let x1 = frac_to_x(0.5 + cfg.cursors.t1_div / DIVS_TIME);
        let x2 = frac_to_x(0.5 + cfg.cursors.t2_div / DIVS_TIME);
        draw_dashed_vline(painter, x1, rect.min.y, rect.max.y, CURSOR_COLOR);
        draw_dashed_vline(painter, x2, rect.min.y, rect.max.y, CURSOR_COLOR);
        painter.text(Pos2::new(x1 + 3.0, rect.min.y + 6.0), Align2::LEFT_TOP, "T1", FontId::monospace(10.0), CURSOR_COLOR);
        painter.text(Pos2::new(x2 + 3.0, rect.min.y + 6.0), Align2::LEFT_TOP, "T2", FontId::monospace(10.0), CURSOR_COLOR);

        let dt = (cfg.cursors.t2_div - cfg.cursors.t1_div).abs() * t_per_div;
        let inv_dt = if dt > 1e-12 { format_freq(1.0 / dt) } else { "∞".to_string() };
        lines.push(format!("ΔT: {}  (1/ΔT: {})", format_time(dt), inv_dt));
    }

    if cfg.cursors.volt_enabled {
        let y1 = div_to_y(cfg.cursors.v1_div);
        let y2 = div_to_y(cfg.cursors.v2_div);
        draw_dashed_hline(painter, y1, rect.min.x, rect.max.x, CH2_COLOR);
        draw_dashed_hline(painter, y2, rect.min.x, rect.max.x, CH2_COLOR);
        painter.text(Pos2::new(rect.min.x + 6.0, y1 - 3.0), Align2::LEFT_BOTTOM, "V1", FontId::monospace(10.0), CH2_COLOR);
        painter.text(Pos2::new(rect.min.x + 6.0, y2 - 3.0), Align2::LEFT_BOTTOM, "V2", FontId::monospace(10.0), CH2_COLOR);

        let ch = cfg.cursors.volt_channel.min(1);
        let v_div = cfg.channels[ch].display_v_per_div();
        let v1 = (cfg.cursors.v1_div - cfg.channels[ch].offset_divs) * v_div;
        let v2 = (cfg.cursors.v2_div - cfg.channels[ch].offset_divs) * v_div;
        let dv = (v2 - v1).abs();
        lines.push(format!("CH{} V1: {}  V2: {}  ΔV: {}", ch + 1, format_volts(v1), format_volts(v2), format_volts(dv)));
    }

    if !lines.is_empty() {
        let hud_rect = Rect::from_min_size(
            Pos2::new(rect.min.x + 10.0, rect.min.y + 10.0),
            Vec2::new(285.0, 14.0 + lines.len() as f32 * 16.0),
        );
        painter.rect_filled(hud_rect, 4.0, Color32::from_rgba_unmultiplied(15, 22, 32, 220));
        painter.rect_stroke(hud_rect, 4.0, Stroke::new(1.0, CURSOR_COLOR.linear_multiply(0.6)), egui::StrokeKind::Inside);
        for (i, text) in lines.iter().enumerate() {
            painter.text(
                Pos2::new(hud_rect.min.x + 8.0, hud_rect.min.y + 8.0 + i as f32 * 16.0),
                Align2::LEFT_TOP,
                text,
                FontId::monospace(11.0),
                TEXT_PRIMARY,
            );
        }
    }
}

fn draw_fft_panel(
    ui: &mut egui::Ui,
    rect: Rect,
    cfg: &ScopeConfig,
    spectrum: Option<&FftSpectrum>,
) {
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 4.0, BG_CANVAS);

    let ref_db = cfg.fft.ref_dbv;
    let db_per_div = cfg.fft.db_per_div.max(1.0);
    let min_db = ref_db - 6.0 * db_per_div;
    let span_db = ref_db - min_db;

    for j in 1..6 {
        let y = rect.min.y + (j as f32 / 6.0) * rect.height();
        painter.line_segment([Pos2::new(rect.min.x, y), Pos2::new(rect.max.x, y)], Stroke::new(1.0, GRID_MINOR));
        let db_val = ref_db - (j as f64) * db_per_div;
        painter.text(Pos2::new(rect.min.x + 4.0, y - 2.0), Align2::LEFT_BOTTOM, format!("{db_val:.0} dBV"), FontId::monospace(9.5), TEXT_MUTED);
    }

    let accent = match cfg.fft.source {
        0 => CH1_COLOR,
        1 => CH2_COLOR,
        _ => MATH_COLOR,
    };

    if let Some(spec) = spectrum {
        let nyq = spec.nyquist_hz.max(1.0);
        let f_min = spec.df_hz.max(10.0).min(nyq * 0.25);
        let log_mode = cfg.fft.log_freq && nyq > f_min * 2.0;
        let ln_ratio = (nyq / f_min).ln().max(1e-6);

        let freq_to_fx = |f: f64| -> f32 {
            if log_mode {
                if f <= f_min {
                    0.0
                } else {
                    ((f / f_min).ln() / ln_ratio).clamp(0.0, 1.0) as f32
                }
            } else {
                (f / nyq).clamp(0.0, 1.0) as f32
            }
        };
        let fx_to_freq = |fx: f64| -> f64 {
            if log_mode {
                f_min * (fx.clamp(0.0, 1.0) * ln_ratio).exp()
            } else {
                fx.clamp(0.0, 1.0) * nyq
            }
        };

        if log_mode {
            for &decade_f in &[100.0, 1_000.0, 10_000.0, 100_000.0, 1_000_000.0, 10_000_000.0] {
                if decade_f > f_min * 1.1 && decade_f < nyq * 0.96 {
                    let x = rect.min.x + freq_to_fx(decade_f) * rect.width();
                    painter.line_segment([Pos2::new(x, rect.min.y), Pos2::new(x, rect.max.y)], Stroke::new(1.0, GRID_MINOR));
                    painter.text(Pos2::new(x + 3.0, rect.max.y - 3.0), Align2::LEFT_BOTTOM, format_freq(decade_f), FontId::monospace(9.5), TEXT_MUTED);
                }
            }
        } else {
            for i in 1..10 {
                let x = rect.min.x + (i as f32 / 10.0) * rect.width();
                painter.line_segment([Pos2::new(x, rect.min.y), Pos2::new(x, rect.max.y)], Stroke::new(1.0, GRID_MINOR));
            }
            for i in [2, 5, 8] {
                let x = rect.min.x + (i as f32 / 10.0) * rect.width();
                let f = (i as f64 / 10.0) * nyq;
                painter.text(Pos2::new(x + 3.0, rect.max.y - 3.0), Align2::LEFT_BOTTOM, format_freq(f), FontId::monospace(9.5), TEXT_MUTED);
            }
        }

        // Optional tared baseline reference curve
        if let Some(base_bins) = &spec.baseline_dbv {
            if base_bins.len() >= 2 {
                let max_pts = (rect.width().ceil() as usize).max(64).min(base_bins.len());
                let mut base_pts = Vec::with_capacity(max_pts);
                for px in 0..max_pts {
                    let fx0 = (px as f64) / (max_pts as f64);
                    let fx1 = ((px + 1) as f64) / (max_pts as f64);
                    let f0 = fx_to_freq(fx0);
                    let f1 = fx_to_freq(fx1);
                    let b0 = ((f0 / spec.df_hz).floor() as usize).clamp(1, base_bins.len() - 1);
                    let b1 = ((f1 / spec.df_hz).ceil() as usize).clamp(b0 + 1, base_bins.len());
                    let peak = base_bins[b0..b1].iter().copied().fold(f32::NEG_INFINITY, f32::max);
                    let frac_x = px as f32 / (max_pts - 1).max(1) as f32;
                    let norm_y = ((f64::from(peak) - min_db) / span_db).clamp(0.0, 1.0) as f32;
                    base_pts.push(Pos2::new(rect.min.x + frac_x * rect.width(), rect.max.y - norm_y * rect.height()));
                }
                painter.add(Shape::line(base_pts, Stroke::new(1.0, TEXT_MUTED.linear_multiply(0.35))));
            }
        }

        let bins = &spec.bins_dbv;
        if bins.len() >= 2 {
            let max_pts = (rect.width().ceil() as usize).max(64).min(bins.len());
            let mut pts = Vec::with_capacity(max_pts);
            for px in 0..max_pts {
                let fx0 = (px as f64) / (max_pts as f64);
                let fx1 = ((px + 1) as f64) / (max_pts as f64);
                let f0 = fx_to_freq(fx0);
                let f1 = fx_to_freq(fx1);
                let b0 = ((f0 / spec.df_hz).floor() as usize).clamp(1, bins.len() - 1);
                let b1 = ((f1 / spec.df_hz).ceil() as usize).clamp(b0 + 1, bins.len());
                let peak = bins[b0..b1].iter().copied().fold(f32::NEG_INFINITY, f32::max);
                let frac_x = px as f32 / (max_pts - 1).max(1) as f32;
                let norm_y = ((f64::from(peak) - min_db) / span_db).clamp(0.0, 1.0) as f32;
                let x = rect.min.x + frac_x * rect.width();
                let y = rect.max.y - norm_y * rect.height();
                pts.push(Pos2::new(x, y));
            }
            painter.add(Shape::line(pts, Stroke::new(1.6, accent)));
        }

        // Top peak markers
        for (idx, &(f, db)) in spec.top_peaks.iter().enumerate() {
            let fx = freq_to_fx(f);
            let fy = ((f64::from(db) - min_db) / span_db).clamp(0.0, 1.0) as f32;
            let x = rect.min.x + fx * rect.width();
            let y = rect.max.y - fy * rect.height();
            let col = if idx == 0 { TRIG_COLOR } else { accent.linear_multiply(0.8) };
            painter.circle_filled(Pos2::new(x, y), 3.0, col);
            if idx == 0 || (x - rect.min.x > 60.0 && rect.max.x - x > 80.0) {
                painter.text(
                    Pos2::new(x + 4.0, (y - 4.0).max(rect.min.y + 12.0)),
                    Align2::LEFT_BOTTOM,
                    format!("{} ({db:.0}dB)", format_freq(f)),
                    FontId::monospace(9.5),
                    col,
                );
            }
        }

        let avg_tag = if cfg.fft.averaging { "AVG" } else { "LIVE" };
        let span_tag = match cfg.fft.span {
            FftSpan::Wideband => "WIDE",
            FftSpan::LowFreq25k => "LOW 25k",
        };
        let scale_tag = if log_mode { "LOG" } else { "LIN" };
        let tare_tag = if spec.tare_active { " · TARED" } else { "" };
        let src_tag = match cfg.fft.source {
            0 => "CH1",
            1 => "CH2",
            _ => "MATH",
        };
        let badge = format!(
            "FFT {src_tag} ({}, {}, {}, {}{tare_tag} · {:.1} Hz/bin)  Peak: {} @ {:.1} dBV",
            cfg.fft.window.label(),
            span_tag,
            scale_tag,
            avg_tag,
            spec.df_hz,
            format_freq(spec.peak_freq_hz),
            spec.peak_dbv
        );
        painter.text(Pos2::new(rect.max.x - 10.0, rect.min.y + 6.0), Align2::RIGHT_TOP, badge, FontId::monospace(10.5), accent);

        if spec.peak_dbv < min_db as f32 + 1.0 {
            painter.text(
                rect.center(),
                Align2::CENTER_CENTER,
                "No AC signal above floor (check probe / input clipping)",
                FontId::proportional(11.5),
                TEXT_MUTED,
            );
        }

        let resp = ui.interact(rect, ui.scope_id().with("fft_panel"), Sense::hover());
        if let Some(hp) = resp.hover_pos() {
            let fx = f64::from((hp.x - rect.min.x) / rect.width().max(1.0)).clamp(0.0, 1.0);
            let fy = f64::from((rect.max.y - hp.y) / rect.height().max(1.0)).clamp(0.0, 1.0);
            let hover_f = fx_to_freq(fx);
            let hover_db = min_db + fy * span_db;
            painter.line_segment([Pos2::new(hp.x, rect.min.y), Pos2::new(hp.x, rect.max.y)], Stroke::new(1.0, TEXT_MUTED.linear_multiply(0.45)));
            painter.text(Pos2::new(hp.x + 6.0, rect.min.y + 22.0), Align2::LEFT_TOP, format!("{}  ({:.1} dBV)", format_freq(hover_f), hover_db), FontId::monospace(10.5), TEXT_PRIMARY);
        }
    } else {
        for i in 1..10 {
            let x = rect.min.x + (i as f32 / 10.0) * rect.width();
            painter.line_segment([Pos2::new(x, rect.min.y), Pos2::new(x, rect.max.y)], Stroke::new(1.0, GRID_MINOR));
        }
    }

    painter.rect_stroke(rect, 4.0, Stroke::new(1.0, BORDER_SUBTLE), egui::StrokeKind::Inside);
}
