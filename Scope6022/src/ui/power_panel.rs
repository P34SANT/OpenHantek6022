use crate::config::{PowerEventKind, RailHealth, ScopeConfig, ScopeFrame};
use crate::hardware::AcqCommand;
use crate::ui::theme::{
    format_freq, format_volts, BADGE_AMBER, BADGE_BLUE, BADGE_GREEN, BADGE_RED, BG_CANVAS, BG_CARD,
    BORDER_SUBTLE, TEXT_MUTED, TEXT_PRIMARY, TRIG_COLOR,
};
use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, RichText, Shape, Stroke, Vec2};

pub struct PowerPanelActions {
    pub config_changed: bool,
    pub export_power_csv: bool,
    pub clear_persistence: bool,
}

pub fn draw_power_panel(
    ui: &mut egui::Ui,
    cfg: &mut ScopeConfig,
    frame: Option<&ScopeFrame>,
    acq_tx: &crossbeam_channel::Sender<AcqCommand>,
) -> PowerPanelActions {
    let mut act = PowerPanelActions {
        config_changed: false,
        export_power_csv: false,
        clear_persistence: false,
    };

    let power = frame.and_then(|f| f.power.as_ref());

    egui::ScrollArea::vertical().show(ui, |ui| {
        ui.label(RichText::new("POWER-LINE INTEGRITY").strong().size(12.5).color(BADGE_BLUE));
        ui.add_space(4.0);

        // 1. DMM Rail Readout & Auto-Rail Health Card
        egui::Frame::new()
            .fill(BG_CARD)
            .stroke(Stroke::new(1.0, BORDER_SUBTLE))
            .corner_radius(6.0)
            .inner_margin(egui::Margin::same(10))
            .show(ui, |ui| {
                if let Some(p) = power {
                    let (badge_txt, badge_col) = match (p.rail.nominal_v, p.rail.health) {
                        (_, RailHealth::NoSignal) => ("NO SIGNAL".to_string(), TEXT_MUTED),
                        (Some(nom), RailHealth::Pass) => (format!("{nom:.1}V · PASS"), BADGE_GREEN),
                        (Some(nom), RailHealth::Warn) => (format!("{nom:.1}V · WARN"), BADGE_AMBER),
                        (Some(nom), RailHealth::Fail) => (format!("{nom:.1}V · FAIL"), BADGE_RED),
                        (None, RailHealth::Pass) => ("DC OK".to_string(), BADGE_GREEN),
                        (None, RailHealth::Warn) => ("HIGH RIPPLE".to_string(), BADGE_AMBER),
                        (None, RailHealth::Fail) => ("FAIL".to_string(), BADGE_RED),
                    };

                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(format!("CH{} RAIL", p.channel + 1))
                                .size(10.5)
                                .color(TEXT_MUTED),
                        );
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            egui::Frame::new()
                                .fill(badge_col.linear_multiply(0.20))
                                .stroke(Stroke::new(1.0, badge_col))
                                .corner_radius(4.0)
                                .inner_margin(egui::Margin::symmetric(6, 2))
                                .show(ui, |ui| {
                                    ui.label(RichText::new(badge_txt).strong().size(10.0).color(badge_col));
                                });
                        });
                    });

                    ui.label(
                        RichText::new(format!("{:.3} V", p.rail.stabilized_dc_v))
                            .strong()
                            .monospace()
                            .size(24.0)
                            .color(TEXT_PRIMARY),
                    );

                    if let Some(nom) = p.rail.nominal_v {
                        let _ = nom;
                        let err_col = match p.rail.health {
                            RailHealth::Pass => TEXT_MUTED,
                            RailHealth::Warn => BADGE_AMBER,
                            RailHealth::Fail => BADGE_RED,
                            RailHealth::NoSignal => TEXT_MUTED,
                        };
                        ui.label(
                            RichText::new(format!(
                                "ΔNom: {:+.0} mV ({:+.2}%)",
                                p.rail.error_mv, p.rail.error_pct
                            ))
                            .monospace()
                            .size(11.0)
                            .color(err_col),
                        );
                    }
                    ui.label(
                        RichText::new(format!(
                            "Ripple P1–99: {:.1} mV ({:.2}%)\nSpikes: {:.1} mV · Limit: {:.0} mV",
                            p.rail.ripple_p98_mv,
                            p.rail.ripple_pct,
                            p.rail.peak_spikes_mv,
                            p.rail.ripple_limit_mv
                        ))
                        .monospace()
                        .size(10.5)
                        .color(TEXT_MUTED),
                    );
                } else {
                    ui.label(RichText::new("Acquiring rail telemetry...").color(TEXT_MUTED));
                }

                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    let cal_ch = cfg.fft.source.min(1);
                    if ui
                        .button("Scan 2V Probe")
                        .on_hover_text("Touch CH probe (1× or 10×) to 2V Cal Out: auto-detects 1×/10× & calibrates gain!")
                        .clicked()
                    {
                        let _ = acq_tx.send(AcqCommand::RunGainCalibration(cal_ch));
                    }
                    if ui
                        .button("Power-On")
                        .on_hover_text("Arms DC Single rising trigger (5 ms/div) to measure 10–90% boot rise time & overshoot")
                        .clicked()
                    {
                        let _ = acq_tx.send(AcqCommand::ArmPowerOnCapture);
                        act.clear_persistence = true;
                    }
                });
            });

        ui.add_space(6.0);

        // 2. 4-Band Noise Root-Cause Breakdown
        egui::Frame::new()
            .fill(BG_CARD)
            .stroke(Stroke::new(1.0, BORDER_SUBTLE))
            .corner_radius(6.0)
            .inner_margin(egui::Margin::same(10))
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(RichText::new("NOISE ROOT CAUSE").strong().size(11.0).color(TEXT_PRIMARY));
                    if let Some(p) = power {
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.label(
                                RichText::new(p.bands.dominant_label)
                                    .strong()
                                    .size(10.0)
                                    .color(TRIG_COLOR),
                            );
                        });
                    }
                });
                ui.add_space(4.0);
                if let Some(p) = power {
                    let b = p.bands;
                    let max_mv = b
                        .mains_mv_rms
                        .max(b.loop_mv_rms)
                        .max(b.smps_mv_rms)
                        .max(b.hf_mv_rms)
                        .max(5.0);
                    band_bar(ui, "Mains (40–400Hz)", b.mains_mv_rms, max_mv, Color32::from_rgb(249, 115, 22));
                    band_bar(ui, "Loop (400–20k)", b.loop_mv_rms, max_mv, Color32::from_rgb(250, 204, 21));
                    let smps_lbl = match b.smps_peak_hz {
                        Some(f) => format!("SMPS ({})", format_freq(f)),
                        None => "SMPS (20k–1M)".to_string(),
                    };
                    band_bar(ui, &smps_lbl, b.smps_mv_rms, max_mv, Color32::from_rgb(56, 189, 248));
                    band_bar(ui, "HF Ring (1–12M)", b.hf_mv_rms, max_mv, Color32::from_rgb(192, 132, 252));
                }
            });

        ui.add_space(6.0);

        // 3. Real-Time Strip-Chart Trend Recorder
        egui::Frame::new()
            .fill(BG_CARD)
            .stroke(Stroke::new(1.0, BORDER_SUBTLE))
            .corner_radius(6.0)
            .inner_margin(egui::Margin::same(10))
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(RichText::new("TREND RECORDER").strong().size(11.0).color(TEXT_PRIMARY));
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.small_button("CSV").clicked() {
                            act.export_power_csv = true;
                        }
                        if ui.small_button("Clear").clicked() {
                            let _ = acq_tx.send(AcqCommand::ClearPowerLog);
                        }
                    });
                });

                let chart_w = ui.available_width().max(180.0);
                let (rect, _) = ui.allocate_exact_size(Vec2::new(chart_w, 88.0), egui::Sense::hover());
                let painter = ui.painter_at(rect);
                painter.rect_filled(rect, 4.0, BG_CANVAS);
                painter.rect_stroke(rect, 4.0, Stroke::new(1.0, BORDER_SUBTLE), egui::StrokeKind::Inside);

                if let Some(p) = power {
                    if p.trend.len() >= 2 {
                        let mut lo = f32::INFINITY;
                        let mut hi = f32::NEG_INFINITY;
                        for pt in &p.trend {
                            lo = lo.min(pt.min_v);
                            hi = hi.max(pt.max_v);
                        }
                        if let Some(nom) = p.rail.nominal_v {
                            lo = lo.min(nom as f32);
                            hi = hi.max(nom as f32);
                        }
                        let pad = ((hi - lo) * 0.15).max(0.05);
                        lo -= pad;
                        hi += pad;
                        let span_v = (hi - lo).max(1e-4);

                        let t0 = p.trend.first().unwrap().elapsed_s;
                        let t1 = p.trend.last().unwrap().elapsed_s;
                        let span_t = (t1 - t0).max(0.5);

                        let map_pt = |elapsed: f64, v: f32| -> Pos2 {
                            let fx = ((elapsed - t0) / span_t).clamp(0.0, 1.0) as f32;
                            let fy = ((v - lo) / span_v).clamp(0.0, 1.0);
                            Pos2::new(rect.min.x + fx * rect.width(), rect.max.y - fy * rect.height())
                        };

                        if let Some(nom) = p.rail.nominal_v {
                            let y_nom = map_pt(t0, nom as f32).y;
                            painter.line_segment(
                                [Pos2::new(rect.min.x, y_nom), Pos2::new(rect.max.x, y_nom)],
                                Stroke::new(1.0, BADGE_GREEN.linear_multiply(0.35)),
                            );
                        }

                        // Min/max envelope segments + bright DC curve
                        let mut dc_pts = Vec::with_capacity(p.trend.len());
                        for pt in &p.trend {
                            let p_lo = map_pt(pt.elapsed_s, pt.min_v);
                            let p_hi = map_pt(pt.elapsed_s, pt.max_v);
                            painter.line_segment(
                                [p_lo, p_hi],
                                Stroke::new(1.2, BADGE_BLUE.linear_multiply(0.28)),
                            );
                            dc_pts.push(map_pt(pt.elapsed_s, pt.dc_v));
                        }
                        painter.add(Shape::line(dc_pts, Stroke::new(1.6, BADGE_BLUE)));

                        painter.text(
                            Pos2::new(rect.min.x + 4.0, rect.min.y + 3.0),
                            Align2::LEFT_TOP,
                            format!("{hi:.2}V"),
                            FontId::monospace(9.0),
                            TEXT_MUTED,
                        );
                        painter.text(
                            Pos2::new(rect.min.x + 4.0, rect.max.y - 3.0),
                            Align2::LEFT_BOTTOM,
                            format!("{lo:.2}V"),
                            FontId::monospace(9.0),
                            TEXT_MUTED,
                        );
                    }
                    if p.session_min_v.is_finite() {
                        ui.label(
                            RichText::new(format!(
                                "Min {:.3}V · Max {:.3}V · MaxRip {:.0}mV",
                                p.session_min_v, p.session_max_v, p.session_max_ripple_mv
                            ))
                            .monospace()
                            .size(10.0)
                            .color(TEXT_MUTED),
                        );
                    }
                }
            });

        ui.add_space(6.0);

        // 4. Brownout / Droop Watchdog Event Trap Card
        egui::Frame::new()
            .fill(BG_CARD)
            .stroke(Stroke::new(1.0, BORDER_SUBTLE))
            .corner_radius(6.0)
            .inner_margin(egui::Margin::same(10))
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    if ui
                        .checkbox(&mut cfg.power.watchdog_enabled, "Watchdog")
                        .changed()
                    {
                        act.config_changed = true;
                    }
                    for &tol in &[2.0, 5.0, 10.0] {
                        if ui
                            .selectable_label((cfg.power.watchdog_tol_pct - tol).abs() < 0.1, format!("±{tol:.0}%"))
                            .clicked()
                        {
                            cfg.power.watchdog_tol_pct = tol;
                            act.config_changed = true;
                        }
                    }
                });

                if let Some(p) = power {
                    let cnt_col = if p.total_event_count > 0 { BADGE_RED } else { BADGE_GREEN };
                    ui.label(
                        RichText::new(format!(
                            "Events: {} · Dip: {} · Peak: {}",
                            p.total_event_count,
                            p.worst_dip_v.map(format_volts).unwrap_or_else(|| "—".to_string()),
                            p.worst_peak_v.map(format_volts).unwrap_or_else(|| "—".to_string()),
                        ))
                        .monospace()
                        .size(10.5)
                        .color(cnt_col),
                    );
                    for evt in p.events.iter().rev().take(4) {
                        let (tag, col) = match evt.kind {
                            PowerEventKind::Brownout => ("DROOP", BADGE_RED),
                            PowerEventKind::Overshoot => ("SURGE", BADGE_AMBER),
                        };
                        ui.label(
                            RichText::new(format!(
                                "@{:.1}s {tag} {:.2}V ({:+.0}mV, {:.0}ms)",
                                evt.elapsed_s, evt.peak_v, evt.delta_mv, evt.duration_ms
                            ))
                            .monospace()
                            .size(9.5)
                            .color(col),
                        );
                    }
                }
            });

        // 5. Power-On Ramp Capture Card (shown once triggered)
        if let Some(po) = power.and_then(|p| p.power_on) {
            ui.add_space(6.0);
            egui::Frame::new()
                .fill(BG_CARD)
                .stroke(Stroke::new(1.0, BORDER_SUBTLE))
                .corner_radius(6.0)
                .inner_margin(egui::Margin::same(10))
                .show(ui, |ui| {
                    ui.label(RichText::new("POWER-ON RAMP").strong().size(11.0).color(BADGE_GREEN));
                    let mono_txt = if po.monotonic { "YES" } else { "NO (DIP)" };
                    let mono_col = if po.monotonic { BADGE_GREEN } else { BADGE_RED };
                    ui.label(
                        RichText::new(format!(
                            "{:.2}V -> {:.2}V\nRise (10–90%): {:.2} ms\nOvershoot: {:.1}%",
                            po.v_low, po.v_final, po.rise_time_10_90_ms, po.overshoot_pct
                        ))
                        .monospace()
                        .size(10.5)
                        .color(TEXT_PRIMARY),
                    );
                    ui.label(RichText::new(format!("Monotonic: {mono_txt}")).strong().monospace().size(10.5).color(mono_col));
                });
        }
    });

    act
}

fn band_bar(ui: &mut egui::Ui, label: &str, mv: f64, scale_max: f64, color: Color32) {
    ui.horizontal(|ui| {
        ui.label(RichText::new(label).monospace().size(10.0).color(TEXT_MUTED));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.label(
                RichText::new(format!("{mv:.1} mV"))
                    .strong()
                    .monospace()
                    .size(10.0)
                    .color(TEXT_PRIMARY),
            );
        });
    });
    let w = ui.available_width().max(120.0);
    let (rect, _) = ui.allocate_exact_size(Vec2::new(w, 6.0), egui::Sense::hover());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 3.0, BG_CANVAS);
    let frac = (mv / scale_max.max(1e-3)).clamp(0.0, 1.0) as f32;
    if frac > 0.0 {
        let fill = Rect::from_min_size(rect.min, Vec2::new(rect.width() * frac, rect.height()));
        painter.rect_filled(fill, 3.0, color);
    }
    ui.add_space(3.0);
}
