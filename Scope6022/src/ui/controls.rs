use crate::config::{
    step_sw_ac_vdiv, AcqMode, AppMode, BwLimit, ChannelMeasurements, DemoPreset, DeviceSource,
    FftSpan, FrameAvg, MathMode, SampleRateMode, ScopeConfig, ScopeFrame, TriggerMode,
    TriggerSlope, TriggerStatusBadge, WindowFunction, CAL_FREQ_STEPS, GAIN_STEPS, TIMEBASES,
};
use crate::hardware::AcqCommand;
use crate::ui::theme::{
    channel_color, format_freq, format_sample_rate, format_tdiv, format_vdiv, format_volts,
    BADGE_AMBER, BADGE_BLUE, BADGE_GREEN, BADGE_RED, BG_CARD, BG_PANEL, BG_TILE, BG_TILE_ACTIVE,
    BORDER_SUBTLE, CH1_COLOR, CH2_COLOR, MATH_COLOR, TEXT_MUTED, TEXT_PRIMARY, TRIG_COLOR,
};
use eframe::egui::{self, Color32, CornerRadius, Pos2, Rect, RichText, Sense, Stroke, Vec2};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DockPopover {
    Ch1,
    Ch2,
    Time,
    Trig,
    Tools,
}

pub struct TopBarActions {
    pub config_changed: bool,
    pub clear_persistence: bool,
    pub export_csv: bool,
    pub switched_mode: Option<AppMode>,
}

pub fn draw_top_bar(
    ui: &mut egui::Ui,
    cfg: &mut ScopeConfig,
    frame: Option<&ScopeFrame>,
    fps: f32,
    acq_tx: &crossbeam_channel::Sender<AcqCommand>,
) -> TopBarActions {
    let mut act = TopBarActions {
        config_changed: false,
        clear_persistence: false,
        export_csv: false,
        switched_mode: None,
    };

    ui.horizontal(|ui| {
        ui.label(RichText::new("Scope6022").strong().size(15.0).color(TEXT_PRIMARY));
        ui.add_space(4.0);

        let (dev_label, is_hw, serial, err_msg, mb_s) = match frame {
            Some(f) => (
                f.hw_status.label.as_str(),
                f.hw_status.source == DeviceSource::Hardware6022Be,
                f.hw_status.serial.as_str(),
                f.hw_status.last_error.as_deref(),
                f.raw_mb_per_sec,
            ),
            None => ("Connecting...", false, "", None, 0.0),
        };

        let dev_col = if is_hw { BADGE_GREEN } else { BADGE_BLUE };
        let dev_btn = egui::Button::new(RichText::new(format!("● {dev_label}")).strong().size(12.0).color(dev_col))
            .fill(dev_col.linear_multiply(0.14))
            .stroke(Stroke::new(1.0, dev_col.linear_multiply(0.7)));
        let dev_resp = ui.add(dev_btn).on_hover_text(if is_hw {
            format!("Serial: {serial} | Stream: {mb_s:.1} MB/s\nClick to switch to DEMO")
        } else {
            "DEMO mode active\nClick to connect Hantek 6022BE".to_string()
        });
        if dev_resp.clicked() {
            if is_hw {
                let _ = acq_tx.send(AcqCommand::SwitchToDemo);
            } else {
                let _ = acq_tx.send(AcqCommand::SwitchToHardware);
            }
            act.clear_persistence = true;
        }

        if let Some(err) = err_msg {
            ui.label(RichText::new("⚠").color(BADGE_AMBER)).on_hover_text(err);
        }

        // Trigger Status Badge (never says "AUTO" twice)
        let badge = if !cfg.running {
            TriggerStatusBadge::Stop
        } else {
            frame.map(|f| f.trigger_badge).unwrap_or(TriggerStatusBadge::Free)
        };
        let badge_col = match badge {
            TriggerStatusBadge::Trigd => BADGE_GREEN,
            TriggerStatusBadge::Free | TriggerStatusBadge::Roll => BADGE_BLUE,
            TriggerStatusBadge::Wait => BADGE_AMBER,
            TriggerStatusBadge::Stop => BADGE_RED,
        };
        egui::Frame::new()
            .fill(badge_col)
            .corner_radius(4.0)
            .inner_margin(egui::Margin::symmetric(8, 3))
            .show(ui, |ui| {
                ui.label(RichText::new(badge.label()).strong().size(11.0).color(Color32::BLACK));
            });

        ui.separator();

        // Clean 3-way Mode switcher: Scope | PSU Noise | FFT
        for mode in AppMode::ALL {
            let sel = cfg.app_mode == mode;
            let text = RichText::new(mode.label())
                .strong()
                .size(12.0)
                .color(if sel { Color32::WHITE } else { TEXT_MUTED });
            if ui.selectable_label(sel, text).clicked() && !sel {
                act.switched_mode = Some(mode);
            }
        }

        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let sr_text = frame
                .map(|f| {
                    if f.ets_active {
                        format!("ETS {}", format_sample_rate(f.ets_rate_hz))
                    } else {
                        format_sample_rate(f.hw_sample_rate)
                    }
                })
                .unwrap_or_else(|| "15 MS/s".to_string());
            let wfm_text = frame
                .map(|f| format!("{:.0} wfms/s", f.wfms_per_sec))
                .unwrap_or_else(|| "0 wfms/s".to_string());
            ui.label(
                RichText::new(format!("{sr_text} · {wfm_text} · {fps:.0} FPS"))
                    .monospace()
                    .size(11.5)
                    .color(TEXT_MUTED),
            );

            ui.separator();

            if ui.button("Export CSV").clicked() {
                act.export_csv = true;
            }

            let sync_col = if cfg.periodic_sync {
                Color32::from_rgb(34, 211, 238)
            } else {
                BG_CARD
            };
            let sync_btn = egui::Button::new(
                RichText::new("SYNC FIT")
                    .strong()
                    .color(if cfg.periodic_sync { Color32::BLACK } else { TEXT_PRIMARY }),
            )
            .fill(sync_col);
            if ui
                .add(sync_btn)
                .on_hover_text("Periodic Auto-Sync (MPM/NSDF): auto-detects periodic signals and locks exact V/div & T/div to frame 4 full cycles (Hotkey: L)")
                .clicked()
            {
                let _ = acq_tx.send(AcqCommand::TogglePeriodicSync(!cfg.periodic_sync));
                act.clear_persistence = true;
            }

            let auto_col = if cfg.smart_auto { BADGE_GREEN } else { BG_CARD };
            let auto_btn = egui::Button::new(
                RichText::new("AUTO")
                    .strong()
                    .color(if cfg.smart_auto { Color32::BLACK } else { TEXT_PRIMARY }),
            )
            .fill(auto_col);
            if ui
                .add(auto_btn)
                .on_hover_text("Smart Auto: automatically adjusts V/div, timebase & trigger.\nManual drag/scroll pauses Auto; click AUTO to re-enable.")
                .clicked()
            {
                let _ = acq_tx.send(AcqCommand::AutoSetup);
                act.clear_persistence = true;
            }

            if ui.button("SINGLE").clicked() {
                let _ = acq_tx.send(AcqCommand::ArmSingle);
                act.clear_persistence = true;
            }

            let run_btn = egui::Button::new(
                RichText::new(if cfg.running { "STOP" } else { "RUN" })
                    .strong()
                    .color(if cfg.running { Color32::BLACK } else { TEXT_PRIMARY }),
            )
            .fill(if cfg.running { BADGE_GREEN } else { BADGE_RED });
            if ui.add(run_btn).clicked() {
                cfg.running = !cfg.running;
                let _ = acq_tx.send(AcqCommand::SetRunning(cfg.running));
            }
        });
    });

    act
}

pub fn draw_measurements_strip(ui: &mut egui::Ui, cfg: &ScopeConfig, frame: Option<&ScopeFrame>) {
    egui::ScrollArea::horizontal().show(ui, |ui| {
        ui.horizontal(|ui| {
            let power_mode = cfg.app_mode == AppMode::PowerLine;
            for ch in 0..2 {
                if cfg.channels[ch].enabled {
                    let m = frame.map(|f| f.measurements[ch]).unwrap_or_default();
                    let col = channel_color(ch);
                    draw_channel_meas_group(ui, &format!("CH{}", ch + 1), col, m, power_mode);
                }
            }
            if cfg.math.mode != MathMode::Off {
                let m = frame.map(|f| f.measurements[2]).unwrap_or_default();
                draw_channel_meas_group(ui, "MATH", MATH_COLOR, m, false);
            }
        });
    });
}

fn draw_channel_meas_group(
    ui: &mut egui::Ui,
    tag: &str,
    color: Color32,
    m: ChannelMeasurements,
    psu_mode: bool,
) {
    egui::Frame::new()
        .fill(BG_CARD)
        .stroke(Stroke::new(1.0, BORDER_SUBTLE))
        .corner_radius(5.0)
        .inner_margin(egui::Margin::symmetric(8, 3))
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.vertical(|ui| {
                    ui.label(RichText::new(tag).strong().monospace().size(11.5).color(color));
                    if m.clipped {
                        ui.label(RichText::new("CLIP").strong().size(9.5).color(BADGE_RED));
                    }
                });
                if m.valid {
                    let freq = m.freq_hz.map(format_freq).unwrap_or_else(|| "—".to_string());
                    let duty = m.duty_pct.map(|d| format!("{d:.1}%")).unwrap_or_else(|| "—".to_string());
                    if psu_mode {
                        meas_chip(ui, "Ripple (P1–99)", &format_volts(m.vpp_p98));
                        meas_chip(ui, "Peak Spikes", &format_volts(m.vpp));
                        meas_chip(ui, "AC RMS", &format_volts(m.vac_rms));
                        meas_chip(ui, "DC Rail", &format_volts(m.vmean));
                        meas_chip(ui, "Peak Freq", &freq);
                    } else {
                        meas_chip(ui, "Vpp", &format_volts(m.vpp));
                        meas_chip(ui, "Vrms", &format_volts(m.vrms));
                        meas_chip(ui, "Mean", &format_volts(m.vmean));
                        meas_chip(ui, "Freq", &freq);
                        meas_chip(ui, "Duty", &duty);
                    }
                } else {
                    ui.label(RichText::new("Acquiring...").monospace().size(11.0).color(TEXT_MUTED));
                }
            });
        });
}

fn meas_chip(ui: &mut egui::Ui, label: &str, value: &str) {
    ui.add_space(4.0);
    ui.vertical(|ui| {
        ui.spacing_mut().item_spacing.y = 0.0;
        ui.label(RichText::new(label).size(9.5).color(TEXT_MUTED));
        ui.label(RichText::new(value).strong().monospace().size(11.5).color(TEXT_PRIMARY));
    });
}

pub struct DockActions {
    pub config_changed: bool,
    pub clear_persistence: bool,
    pub active_channel_selected: Option<usize>,
}

pub fn draw_bottom_dock(
    ui: &mut egui::Ui,
    cfg: &mut ScopeConfig,
    frame: Option<&ScopeFrame>,
    open_popover: &mut Option<DockPopover>,
    acq_tx: &crossbeam_channel::Sender<AcqCommand>,
) -> DockActions {
    let mut act = DockActions {
        config_changed: false,
        clear_persistence: false,
        active_channel_selected: None,
    };

    let mut tile_anchors: Vec<(DockPopover, Rect)> = Vec::with_capacity(5);
    let total_w = ui.available_width();
    let tile_w = ((total_w - 24.0) / 5.0).max(115.0);

    ui.horizontal(|ui| {
        // 1. CH1 Tile
        let ch1_sub = if cfg.channels[0].enabled {
            format!(
                "{} · {} · {:.0}×",
                format_vdiv(cfg.channels[0].display_v_per_div()),
                if cfg.channels[0].sw_ac_coupling { "AC" } else { "DC" },
                cfg.channels[0].probe_attn
            )
        } else {
            "OFF (click to enable)".to_string()
        };
        let (r1, scroll1) = dock_tile(
            ui,
            tile_w,
            "CH1",
            &ch1_sub,
            if cfg.channels[0].enabled { CH1_COLOR } else { TEXT_MUTED },
            *open_popover == Some(DockPopover::Ch1),
        );
        tile_anchors.push((DockPopover::Ch1, r1.rect));
        if r1.clicked() {
            toggle_popover(open_popover, DockPopover::Ch1);
            act.active_channel_selected = Some(0);
        }
        if scroll1.abs() > 0.01 {
            let dir = if scroll1 > 0.0 { -1 } else { 1 };
            let c = &mut cfg.channels[0];
            if c.sw_ac_coupling {
                let cur = c.display_v_per_div();
                c.sw_ac_v_per_div = Some(step_sw_ac_vdiv(cur, dir));
            } else {
                let next = (c.gain_index as isize + dir).clamp(0, (GAIN_STEPS.len() - 1) as isize);
                c.gain_index = next as usize;
            }
            cfg.clear_auto_modes();
            cfg.enforce_diff_hum_cancel();
            act.config_changed = true;
        }

        // 2. CH2 Tile
        let ch2_sub = if cfg.channels[1].enabled {
            format!(
                "{} · {} · {:.0}×",
                format_vdiv(cfg.channels[1].display_v_per_div()),
                if cfg.channels[1].sw_ac_coupling { "AC" } else { "DC" },
                cfg.channels[1].probe_attn
            )
        } else {
            "OFF (click to enable)".to_string()
        };
        let (r2, scroll2) = dock_tile(
            ui,
            tile_w,
            "CH2",
            &ch2_sub,
            if cfg.channels[1].enabled { CH2_COLOR } else { TEXT_MUTED },
            *open_popover == Some(DockPopover::Ch2),
        );
        tile_anchors.push((DockPopover::Ch2, r2.rect));
        if r2.clicked() {
            toggle_popover(open_popover, DockPopover::Ch2);
            act.active_channel_selected = Some(1);
        }
        if scroll2.abs() > 0.01 {
            let dir = if scroll2 > 0.0 { -1 } else { 1 };
            let c = &mut cfg.channels[1];
            if c.sw_ac_coupling {
                let cur = c.display_v_per_div();
                c.sw_ac_v_per_div = Some(step_sw_ac_vdiv(cur, dir));
            } else {
                let next = (c.gain_index as isize + dir).clamp(0, (GAIN_STEPS.len() - 1) as isize);
                c.gain_index = next as usize;
            }
            cfg.clear_auto_modes();
            act.config_changed = true;
        }

        // 3. TIMEBASE Tile
        let sr_lbl = frame
            .map(|f| format_sample_rate(f.hw_sample_rate))
            .unwrap_or_else(|| "Max".to_string());
        let time_sub = format!("{} · {} · {}", format_tdiv(cfg.time_per_div()), sr_lbl, cfg.acq_mode.label());
        let (rt, scrollt) = dock_tile(
            ui,
            tile_w,
            "TIMEBASE",
            &time_sub,
            BADGE_BLUE,
            *open_popover == Some(DockPopover::Time),
        );
        tile_anchors.push((DockPopover::Time, rt.rect));
        if rt.clicked() {
            toggle_popover(open_popover, DockPopover::Time);
        }
        if scrollt.abs() > 0.01 {
            let dir = if scrollt > 0.0 { -1 } else { 1 };
            let next = (cfg.timebase_index as isize + dir).clamp(0, (TIMEBASES.len() - 1) as isize);
            cfg.timebase_index = next as usize;
            cfg.clear_auto_modes();
            act.config_changed = true;
        }

        // 4. TRIGGER Tile
        let trig_sub = format!(
            "CH{} {} {} · {}",
            cfg.trigger.source + 1,
            cfg.trigger.slope.symbol(),
            format_volts(cfg.trigger.level_volts),
            cfg.trigger.mode.label()
        );
        let (rtr, scrolltr) = dock_tile(
            ui,
            tile_w,
            "TRIGGER",
            &trig_sub,
            TRIG_COLOR,
            *open_popover == Some(DockPopover::Trig),
        );
        tile_anchors.push((DockPopover::Trig, rtr.rect));
        if rtr.clicked() {
            toggle_popover(open_popover, DockPopover::Trig);
        }
        if scrolltr.abs() > 0.01 {
            let step = cfg.channels[cfg.trigger.source.min(1)].display_v_per_div() * 0.1;
            cfg.trigger.level_volts += if scrolltr > 0.0 { step } else { -step };
            cfg.clear_auto_modes();
            act.config_changed = true;
        }

        // 5. TOOLS / DISPLAY Tile
        let tools_sub = format!(
            "{} · Cal {}",
            if cfg.cursors.time_enabled || cfg.cursors.volt_enabled { "Cursors ON" } else { "Display / FFT" },
            format_freq(cfg.cal_freq_hz())
        );
        let (rto, _) = dock_tile(
            ui,
            tile_w,
            "TOOLS & DISPLAY",
            &tools_sub,
            MATH_COLOR,
            *open_popover == Some(DockPopover::Tools),
        );
        tile_anchors.push((DockPopover::Tools, rto.rect));
        if rto.clicked() {
            toggle_popover(open_popover, DockPopover::Tools);
        }
    });

    // Floating Popover anchored above the clicked bottom tile
    if let Some(pop) = *open_popover {
        if let Some((_, anchor_rect)) = tile_anchors.iter().find(|(p, _)| *p == pop) {
            let pop_w = 300.0f32;
            let x = anchor_rect
                .min
                .x
                .min(ui.ctx().content_rect().max.x - pop_w - 10.0)
                .max(10.0);
            let y_bottom = anchor_rect.min.y - 8.0;

            let area_resp = egui::Area::new(ui.scope_id().with(("dock_popover", pop as u8)))
                .order(egui::Order::Foreground)
                .pivot(egui::Align2::LEFT_BOTTOM)
                .fixed_pos(Pos2::new(x, y_bottom))
                .show(ui.ctx(), |ui| {
                    egui::Frame::new()
                        .fill(BG_PANEL)
                        .stroke(Stroke::new(1.2, BORDER_SUBTLE))
                        .corner_radius(8.0)
                        .inner_margin(egui::Margin::same(12))
                        .show(ui, |ui| {
                            ui.set_width(pop_w - 24.0);
                            draw_popover_contents(ui, pop, cfg, frame, &mut act, acq_tx);
                        });
                });

            // Close popover when clicking outside (and outside the dock tile itself)
            if ui.input(|i| i.pointer.any_pressed()) {
                if let Some(p) = ui.input(|i| i.pointer.interact_pos()) {
                    let on_tile = tile_anchors.iter().any(|(_, r)| r.contains(p));
                    if !area_resp.response.rect.contains(p) && !on_tile {
                        *open_popover = None;
                    }
                }
            }
        }
    }

    act
}

fn toggle_popover(slot: &mut Option<DockPopover>, target: DockPopover) {
    if *slot == Some(target) {
        *slot = None;
    } else {
        *slot = Some(target);
    }
}

fn dock_tile(
    ui: &mut egui::Ui,
    width: f32,
    title: &str,
    subtitle: &str,
    accent: Color32,
    active: bool,
) -> (egui::Response, f32) {
    let desired = Vec2::new(width, 48.0);
    let (rect, resp) = ui.allocate_exact_size(desired, Sense::click());
    let bg = if active {
        BG_TILE_ACTIVE
    } else if resp.hovered() {
        BG_CARD
    } else {
        BG_TILE
    };

    let painter = ui.painter();
    painter.rect_filled(rect, CornerRadius::same(6), bg);
    painter.rect_stroke(
        rect,
        CornerRadius::same(6),
        Stroke::new(1.0, if active { accent } else { BORDER_SUBTLE }),
        egui::StrokeKind::Inside,
    );
    // Crisp 3px colored top accent bar
    let bar = Rect::from_min_size(rect.min, Vec2::new(rect.width(), 3.0));
    painter.rect_filled(bar, CornerRadius { nw: 6, ne: 6, sw: 0, se: 0 }, accent);

    painter.text(
        Pos2::new(rect.min.x + 10.0, rect.min.y + 15.0),
        egui::Align2::LEFT_CENTER,
        title,
        egui::FontId::proportional(11.5),
        accent,
    );
    painter.text(
        Pos2::new(rect.min.x + 10.0, rect.min.y + 34.0),
        egui::Align2::LEFT_CENTER,
        subtitle,
        egui::FontId::monospace(11.5),
        TEXT_PRIMARY,
    );

    let scroll_y = if resp.hovered() {
        ui.input(|i| {
            i.events
                .iter()
                .filter_map(|e| match e {
                    egui::Event::MouseWheel { delta, .. } => Some(delta.y),
                    _ => None,
                })
                .sum()
        })
    } else {
        0.0
    };

    (resp, scroll_y)
}

fn draw_popover_contents(
    ui: &mut egui::Ui,
    pop: DockPopover,
    cfg: &mut ScopeConfig,
    frame: Option<&ScopeFrame>,
    act: &mut DockActions,
    acq_tx: &crossbeam_channel::Sender<AcqCommand>,
) {
    match pop {
        DockPopover::Ch1 | DockPopover::Ch2 => {
            let ch = if pop == DockPopover::Ch1 { 0 } else { 1 };
            let col = channel_color(ch);
            ui.horizontal(|ui| {
                ui.label(RichText::new(format!("CHANNEL {}", ch + 1)).strong().color(col));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.checkbox(&mut cfg.channels[ch].enabled, "Enabled").changed() {
                        act.config_changed = true;
                        act.clear_persistence = true;
                    }
                });
            });
            ui.separator();
            ui.horizontal(|ui| {
                ui.label("Vertical:");
                if ui.button(" − ").clicked() {
                    let c = &mut cfg.channels[ch];
                    if c.sw_ac_coupling {
                        let cur = c.display_v_per_div();
                        c.sw_ac_v_per_div = Some(step_sw_ac_vdiv(cur, -1));
                        cfg.clear_auto_modes();
                        act.config_changed = true;
                    } else if c.gain_index > 0 {
                        c.gain_index -= 1;
                        cfg.clear_auto_modes();
                        act.config_changed = true;
                    }
                }
                ui.label(RichText::new(format_vdiv(cfg.channels[ch].display_v_per_div())).strong().monospace().color(col));
                if ui.button(" + ").clicked() {
                    let c = &mut cfg.channels[ch];
                    if c.sw_ac_coupling {
                        let cur = c.display_v_per_div();
                        c.sw_ac_v_per_div = Some(step_sw_ac_vdiv(cur, 1));
                        cfg.clear_auto_modes();
                        act.config_changed = true;
                    } else if c.gain_index + 1 < GAIN_STEPS.len() {
                        c.gain_index += 1;
                        cfg.clear_auto_modes();
                        act.config_changed = true;
                    }
                }
            });
            ui.horizontal(|ui| {
                ui.label("Probe:");
                for p in [1.0, 10.0, 100.0] {
                    if ui.selectable_label((cfg.channels[ch].probe_attn - p).abs() < 0.01, format!("{p:.0}×")).clicked() {
                        cfg.channels[ch].probe_attn = p;
                        act.config_changed = true;
                    }
                }
            });
            ui.horizontal(|ui| {
                if ui.selectable_label(!cfg.channels[ch].sw_ac_coupling, "DC").clicked() {
                    cfg.channels[ch].sw_ac_coupling = false;
                    cfg.channels[ch].sw_ac_v_per_div = None;
                    act.config_changed = true;
                }
                if ui.selectable_label(cfg.channels[ch].sw_ac_coupling, "SW-AC (Ripple)").clicked() {
                    cfg.channels[ch].sw_ac_coupling = true;
                    act.config_changed = true;
                }
                if ui.checkbox(&mut cfg.channels[ch].inverted, "Invert").changed() {
                    act.config_changed = true;
                }
            });
            if ui
                .checkbox(&mut cfg.channels[ch].hw_ac_coupling, "HW AC Relay (0xE5)")
                .on_hover_text("Hardware AC coupling relay (CMD 0xE5) — requires the 6022BE PhotoMOS AC mod")
                .changed()
            {
                act.config_changed = true;
            }
            if cfg.channels[ch].sw_ac_coupling {
                let cur_hw = GAIN_STEPS[cfg.channels[ch].gain_index.min(GAIN_STEPS.len() - 1)].hw_gain;
                ui.horizontal(|ui| {
                    ui.label("HW Amp:");
                    for (hw_g, idx) in [(10u8, 0usize), (5, 3), (2, 4), (1, 5)] {
                        if ui.selectable_label(cur_hw == hw_g, format!("×{hw_g}")).clicked() {
                            cfg.channels[ch].gain_index = idx;
                            cfg.clear_auto_modes();
                            act.config_changed = true;
                        }
                    }
                });
            }
            ui.horizontal(|ui| {
                let mut off = cfg.channels[ch].offset_divs as f32;
                if ui.add(egui::Slider::new(&mut off, -4.0..=4.0).text("Offset")).changed() {
                    cfg.channels[ch].offset_divs = f64::from(off);
                    cfg.clear_auto_modes();
                    act.config_changed = true;
                }
                if ui.button("Zero").clicked() {
                    cfg.channels[ch].offset_divs = 0.0;
                    cfg.clear_auto_modes();
                    act.config_changed = true;
                }
            });
            if act.config_changed && ch == 0 {
                cfg.enforce_diff_hum_cancel();
            }
        }
        DockPopover::Time => {
            ui.label(RichText::new("TIMEBASE & ACQUISITION").strong().color(BADGE_BLUE));
            ui.separator();
            ui.horizontal(|ui| {
                if ui.button(" − ").clicked() && cfg.timebase_index > 0 {
                    cfg.timebase_index -= 1;
                    cfg.clear_auto_modes();
                    act.config_changed = true;
                }
                ui.label(RichText::new(format_tdiv(cfg.time_per_div())).strong().monospace());
                if ui.button(" + ").clicked() && cfg.timebase_index + 1 < TIMEBASES.len() {
                    cfg.timebase_index += 1;
                    cfg.clear_auto_modes();
                    act.config_changed = true;
                }
            });
            ui.label("Hardware Sample Rate:");
            ui.horizontal_wrapped(|ui| {
                for m in SampleRateMode::ALL {
                    let resp = ui.selectable_label(cfg.sample_rate_mode == m, m.label());
                    let resp = match m {
                        SampleRateMode::CleanMax => resp.on_hover_text(
                            "Exact divisor of 24 MHz crystal — eliminates the 6 MHz FFT clock spur",
                        ),
                        SampleRateMode::Burst48M => resp.on_hover_text(
                            "48 MS/s short burst (6,144 samples, CH1 only; auto-falls back to 15 MS/s if CH2 is enabled)",
                        ),
                        _ => resp,
                    };
                    if resp.clicked() {
                        cfg.sample_rate_mode = m;
                        act.config_changed = true;
                        act.clear_persistence = true;
                    }
                }
            });
            ui.label("Acquisition Mode:");
            ui.horizontal(|ui| {
                for m in AcqMode::ALL {
                    if ui.selectable_label(cfg.acq_mode == m, m.label()).clicked() {
                        cfg.acq_mode = m;
                        act.config_changed = true;
                        act.clear_persistence = true;
                    }
                }
            });
            ui.label("BW Limit (Kaiser ERES):");
            ui.horizontal_wrapped(|ui| {
                for b in BwLimit::ALL {
                    if ui
                        .selectable_label(cfg.bw_limit == b, b.label())
                        .on_hover_text("Zero-phase Kaiser-Bessel FIR low-pass filter (+2–3 ENOB)")
                        .clicked()
                    {
                        cfg.bw_limit = b;
                        act.config_changed = true;
                        act.clear_persistence = true;
                    }
                }
            });
            if ui
                .checkbox(&mut cfg.ets_enabled, "ETS 10× (Repetitive)")
                .on_hover_text("Equivalent-Time Sampling: 10× virtual sample rate (up to 240 MS/s) on fast repetitive triggers (≤ 5 µs/div)")
                .changed()
            {
                act.config_changed = true;
                act.clear_persistence = true;
            }
            ui.horizontal(|ui| {
                ui.label("Frame Avg:");
                for a in FrameAvg::ALL {
                    if ui.selectable_label(cfg.frame_avg == a, a.label()).clicked() {
                        cfg.frame_avg = a;
                        act.config_changed = true;
                    }
                }
            });
        }
        DockPopover::Trig => {
            ui.label(RichText::new("TRIGGER").strong().color(TRIG_COLOR));
            ui.separator();
            ui.horizontal(|ui| {
                for m in TriggerMode::ALL {
                    if ui.selectable_label(cfg.trigger.mode == m, m.label()).clicked() {
                        cfg.trigger.mode = m;
                        act.config_changed = true;
                    }
                }
            });
            ui.horizontal(|ui| {
                ui.label("Src:");
                for ch in 0..2 {
                    if ui.selectable_label(cfg.trigger.source == ch, format!("CH{}", ch + 1)).clicked() {
                        cfg.trigger.source = ch;
                        cfg.clear_auto_modes();
                        act.config_changed = true;
                    }
                }
                ui.separator();
                for s in TriggerSlope::ALL {
                    if ui.selectable_label(cfg.trigger.slope == s, s.symbol()).clicked() {
                        cfg.trigger.slope = s;
                        act.config_changed = true;
                    }
                }
            });
            let src_ch = cfg.trigger.source.min(1);
            let src_vdiv = cfg.channels[src_ch].display_v_per_div();
            let max_lvl = (4.0 * src_vdiv) as f32;
            let mut lvl = cfg.trigger.level_volts as f32;
            ui.horizontal(|ui| {
                if ui.add(egui::Slider::new(&mut lvl, -max_lvl..=max_lvl).text("Level")).changed() {
                    cfg.trigger.level_volts = f64::from(lvl);
                    cfg.clear_auto_modes();
                    act.config_changed = true;
                }
                if ui.button("50%").clicked() {
                    if cfg.channels[src_ch].sw_ac_coupling {
                        cfg.trigger.level_volts = 0.0;
                        cfg.clear_auto_modes();
                        act.config_changed = true;
                    } else if let Some(f) = frame {
                        let m = f.measurements[src_ch];
                        if m.valid {
                            cfg.trigger.level_volts = 0.5 * (m.vmin + m.vmax);
                            cfg.clear_auto_modes();
                            act.config_changed = true;
                        }
                    }
                }
            });
            ui.horizontal(|ui| {
                ui.label("Noise Rej:");
                for (val, lbl) in [(0u8, "Off"), (1u8, "Med"), (2u8, "High")] {
                    if ui.selectable_label(cfg.trigger.smooth == val, lbl).clicked() {
                        cfg.trigger.smooth = val;
                        act.config_changed = true;
                    }
                }
                if ui.button("Center").clicked() {
                    cfg.trigger.position_frac = 0.5;
                    cfg.clear_auto_modes();
                    act.config_changed = true;
                }
            });
        }
        DockPopover::Tools => {
            ui.label(RichText::new("TOOLS, MATH & DISPLAY").strong().color(MATH_COLOR));
            ui.separator();
            ui.horizontal(|ui| {
                ui.checkbox(&mut cfg.cursors.time_enabled, "Time Cursors");
                ui.checkbox(&mut cfg.cursors.volt_enabled, "Volt Cursors");
            });
            ui.horizontal(|ui| {
                ui.label("Math:");
                egui::ComboBox::from_id_salt("pop_math")
                    .selected_text(cfg.math.mode.label())
                    .show_ui(ui, |ui| {
                        for m in MathMode::ALL {
                            if ui.selectable_value(&mut cfg.math.mode, m, m.label()).changed() {
                                if m != MathMode::SubCh1Ch2 {
                                    cfg.diff_hum_cancel = false;
                                }
                                act.config_changed = true;
                            }
                        }
                    });
            });
            if ui
                .checkbox(&mut cfg.diff_hum_cancel, "Diff CH1−CH2 (Hum Cancel)")
                .on_hover_text("Matches CH1/CH2 HW gains & probes, outputting CH1−CH2 to reject common-mode mains/USB hum")
                .changed()
            {
                if cfg.diff_hum_cancel {
                    cfg.enforce_diff_hum_cancel();
                }
                act.config_changed = true;
                act.clear_persistence = true;
            }
            ui.separator();
            ui.horizontal(|ui| {
                ui.label("Phosphor:");
                if ui.button("Clear").clicked() {
                    act.clear_persistence = true;
                }
            });
            ui.add(egui::Slider::new(&mut cfg.display.persistence, 0.0..=0.95).text("Persistence"));
            ui.add(egui::Slider::new(&mut cfg.display.trace_width, 0.8..=3.5).text("Trace Width"));
            ui.add(egui::Slider::new(&mut cfg.display.glow_intensity, 0.5..=3.0).text("Brightness"));
            ui.separator();
            ui.horizontal(|ui| {
                ui.label("FFT:");
                for (src, lbl) in [(0usize, "CH1"), (1, "CH2"), (2, "MATH")] {
                    if ui.selectable_label(cfg.fft.source == src, lbl).clicked() {
                        cfg.fft.source = src;
                        act.config_changed = true;
                    }
                }
                ui.checkbox(&mut cfg.fft.averaging, "Avg");
                ui.checkbox(&mut cfg.fft.log_freq, "Log X");
            });
            ui.horizontal(|ui| {
                ui.label("Span:");
                for sp in FftSpan::ALL {
                    if ui.selectable_label(cfg.fft.span == sp, sp.label()).clicked() {
                        cfg.fft.span = sp;
                        act.config_changed = true;
                    }
                }
            });
            ui.horizontal(|ui| {
                if ui
                    .button("Tare Noise")
                    .on_hover_text("Captures 16 frames with probe on GND and subtracts internal scope/USB spurs from FFT")
                    .clicked()
                {
                    let _ = acq_tx.send(AcqCommand::CaptureNoiseBaseline);
                }
                if ui.button("Clear Tare").clicked() {
                    let _ = acq_tx.send(AcqCommand::ClearNoiseBaseline);
                }
            });
            ui.horizontal(|ui| {
                ui.label("Window:");
                egui::ComboBox::from_id_salt("pop_win")
                    .selected_text(cfg.fft.window.label())
                    .show_ui(ui, |ui| {
                        for w in WindowFunction::ALL {
                            if ui.selectable_value(&mut cfg.fft.window, w, w.label()).changed() {
                                act.config_changed = true;
                            }
                        }
                    });
            });
            ui.horizontal_wrapped(|ui| {
                ui.label("Calibrate:");
                if ui
                    .button("Zero Cal (GND)")
                    .on_hover_text("Connect CH1 & CH2 probes to GND, then click for ~4.5 s 50/60 Hz-canceling Multi-Block Tukey Zero Cal across all 12M & 30M gain ranges.")
                    .clicked()
                {
                    let _ = acq_tx.send(AcqCommand::RunZeroCalibration);
                }
                if ui
                    .button("Scan 2V Cal (Auto 1×/10×)")
                    .on_hover_text("Touch CH probe (1× or 10×) to the 2V Cal Out lug: auto-detects 1× vs 10× and calibrates front-end & probe ratio.")
                    .clicked()
                {
                    let _ = acq_tx.send(AcqCommand::RunGainCalibration(0));
                }
                if ui.button("Reset Cal").clicked() {
                    let _ = acq_tx.send(AcqCommand::ResetZeroCalibration);
                }
            });
            ui.horizontal(|ui| {
                ui.label("Cal Out:");
                egui::ComboBox::from_id_salt("pop_cal")
                    .selected_text(format_freq(cfg.cal_freq_hz()))
                    .show_ui(ui, |ui| {
                        for (idx, &f) in CAL_FREQ_STEPS.iter().enumerate() {
                            if ui.selectable_value(&mut cfg.cal_freq_index, idx, format_freq(f)).changed() {
                                act.config_changed = true;
                            }
                        }
                    });
            });
            let is_demo = frame
                .map(|f| f.hw_status.source == DeviceSource::Demo)
                .unwrap_or(true);
            if is_demo {
                ui.horizontal(|ui| {
                    ui.label("DEMO:");
                    egui::ComboBox::from_id_salt("pop_demo")
                        .selected_text(cfg.demo_preset.label())
                        .show_ui(ui, |ui| {
                            for p in DemoPreset::ALL {
                                if ui.selectable_value(&mut cfg.demo_preset, p, p.label()).changed() {
                                    act.config_changed = true;
                                    act.clear_persistence = true;
                                }
                            }
                        });
                });
            }
        }
    }
}
