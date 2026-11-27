pub mod canvas;
pub mod controls;
pub mod power_panel;
pub mod theme;

use crate::config::{
    step_sw_ac_vdiv, AcqMode, AppMode, DemoPreset, DeviceSource, FftSpan, SampleRateMode,
    ScopeConfig, ScopeFrame, GAIN_STEPS, TIMEBASES,
};
use crate::hardware::{AcqCommand, AcqEvent, AcqHandle};
use crate::render::ScopeGpuResources;
use canvas::{draw_scope_viewport, ScopeCanvasState};
use controls::{draw_bottom_dock, draw_measurements_strip, draw_top_bar, DockPopover};
use eframe::egui;
use power_panel::draw_power_panel;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};
use theme::{apply_scope_theme, BG_APP, BG_PANEL, TEXT_PRIMARY};

pub struct ScopeApp {
    cfg: ScopeConfig,
    acq: AcqHandle,
    latest_frame: Option<Arc<ScopeFrame>>,
    canvas_state: ScopeCanvasState,
    active_channel: usize,
    open_popover: Option<DockPopover>,
    force_clear_persistence: bool,
    fps_counter: u32,
    fps_window_start: Instant,
    fps: f32,
    toast: Option<(String, Instant)>,
}

impl ScopeApp {
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        apply_scope_theme(&cc.egui_ctx);

        if let Some(render_state) = cc.wgpu_render_state.as_ref() {
            let gpu_res = ScopeGpuResources::new(render_state);
            render_state.renderer.write().callback_resources.insert(gpu_res);
        }

        let cfg = ScopeConfig::default();
        let acq = AcqHandle::start(cc.egui_ctx.clone(), cfg.clone());

        Self {
            cfg,
            acq,
            latest_frame: None,
            canvas_state: ScopeCanvasState::new(),
            active_channel: 0,
            open_popover: None,
            force_clear_persistence: true,
            fps_counter: 0,
            fps_window_start: Instant::now(),
            fps: 0.0,
            toast: None,
        }
    }

    fn switch_app_mode(&mut self, mode: AppMode) {
        self.cfg.app_mode = mode;
        let is_demo = self
            .latest_frame
            .as_ref()
            .map(|f| f.hw_status.source == DeviceSource::Demo)
            .unwrap_or(true);

        match mode {
            AppMode::Scope => {
                self.cfg.fft.enabled = false;
                self.cfg.acq_mode = AcqMode::HiRes;
                self.cfg.channels[0].sw_ac_coupling = false;
                self.cfg.channels[1].sw_ac_coupling = false;
                self.cfg.channels[0].sw_ac_v_per_div = None;
                self.cfg.channels[1].sw_ac_v_per_div = None;
                if is_demo && self.cfg.demo_preset == DemoPreset::PsuRippleSpikes {
                    self.cfg.demo_preset = DemoPreset::CalAndSquare;
                }
            }
            AppMode::PowerLine => {
                self.cfg.fft.enabled = true;
                self.cfg.fft.averaging = true;
                self.cfg.fft.log_freq = true;
                self.cfg.acq_mode = AcqMode::PeakDetect;
                self.cfg.sample_rate_mode = SampleRateMode::CleanMax;
                self.cfg.timebase_index = 9; // 50 us/div for power-line switching ripple & transients
                self.cfg.channels[0].sw_ac_coupling = true;
                self.cfg.channels[1].sw_ac_coupling = true;
                self.cfg.clear_auto_modes();
                self.cfg.smart_auto = true;
                if is_demo {
                    self.cfg.demo_preset = DemoPreset::PsuRippleSpikes;
                }
            }
            AppMode::Fft => {
                self.cfg.fft.enabled = true;
                self.cfg.fft.averaging = true;
                self.cfg.fft.span = FftSpan::Wideband;
                self.cfg.sample_rate_mode = SampleRateMode::CleanMax;
            }
        }
        self.force_clear_persistence = true;
    }

    fn handle_shortcuts(&mut self, ctx: &egui::Context) -> (bool, bool) {
        let mut cfg_changed = false;
        let mut clear_pers = false;

        if ctx.egui_wants_keyboard_input() {
            return (false, false);
        }

        ctx.input(|i| {
            if i.key_pressed(egui::Key::Escape) {
                self.open_popover = None;
            }
            if i.key_pressed(egui::Key::Space) {
                self.cfg.running = !self.cfg.running;
                self.acq.send(AcqCommand::SetRunning(self.cfg.running));
            }
            if i.key_pressed(egui::Key::S) {
                self.acq.send(AcqCommand::ArmSingle);
                clear_pers = true;
            }
            if i.key_pressed(egui::Key::A) {
                self.acq.send(AcqCommand::AutoSetup);
                clear_pers = true;
            }
            if i.key_pressed(egui::Key::L) {
                self.acq.send(AcqCommand::TogglePeriodicSync(!self.cfg.periodic_sync));
                clear_pers = true;
            }
            if i.key_pressed(egui::Key::F) {
                self.cfg.fft.enabled = !self.cfg.fft.enabled;
                cfg_changed = true;
            }
            if i.key_pressed(egui::Key::C) {
                let next = !(self.cfg.cursors.time_enabled || self.cfg.cursors.volt_enabled);
                self.cfg.cursors.time_enabled = next;
                self.cfg.cursors.volt_enabled = next;
            }
            if i.key_pressed(egui::Key::Num1) {
                self.active_channel = 0;
            }
            if i.key_pressed(egui::Key::Num2) {
                self.active_channel = 1;
            }
            if i.key_pressed(egui::Key::R) {
                clear_pers = true;
            }
            if i.key_pressed(egui::Key::ArrowLeft) && self.cfg.timebase_index > 0 {
                self.cfg.timebase_index -= 1;
                self.cfg.clear_auto_modes();
                cfg_changed = true;
            }
            if i.key_pressed(egui::Key::ArrowRight) && self.cfg.timebase_index + 1 < TIMEBASES.len() {
                self.cfg.timebase_index += 1;
                self.cfg.clear_auto_modes();
                cfg_changed = true;
            }
            if self.active_channel < 2 {
                let arrow_up = i.key_pressed(egui::Key::ArrowUp);
                let arrow_down = i.key_pressed(egui::Key::ArrowDown);
                if arrow_up {
                    let ch_cfg = &mut self.cfg.channels[self.active_channel];
                    if ch_cfg.sw_ac_coupling {
                        let cur = ch_cfg.display_v_per_div();
                        ch_cfg.sw_ac_v_per_div = Some(step_sw_ac_vdiv(cur, -1));
                    } else if ch_cfg.gain_index > 0 {
                        ch_cfg.gain_index -= 1;
                    }
                    self.cfg.clear_auto_modes();
                    cfg_changed = true;
                }
                if arrow_down {
                    let ch_cfg = &mut self.cfg.channels[self.active_channel];
                    if ch_cfg.sw_ac_coupling {
                        let cur = ch_cfg.display_v_per_div();
                        ch_cfg.sw_ac_v_per_div = Some(step_sw_ac_vdiv(cur, 1));
                    } else if ch_cfg.gain_index + 1 < GAIN_STEPS.len() {
                        ch_cfg.gain_index += 1;
                    }
                    self.cfg.clear_auto_modes();
                    cfg_changed = true;
                }
            }
        });

        (cfg_changed, clear_pers)
    }

    fn export_csv(&mut self) {
        if self.latest_frame.is_none() {
            self.toast = Some(("No waveform data to export".to_string(), Instant::now()));
            return;
        }
        let _ = std::fs::create_dir_all("exports");
        let ts = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_secs())
            .unwrap_or(0);
        let path = PathBuf::from(format!("exports/capture_{ts}.csv"));
        self.acq.send(AcqCommand::ExportCsv(path));
    }

    fn export_power_csv(&mut self) {
        let _ = std::fs::create_dir_all("exports");
        let ts = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_secs())
            .unwrap_or(0);
        let path = PathBuf::from(format!("exports/power_trend_{ts}.csv"));
        self.acq.send(AcqCommand::ExportPowerCsv(path));
    }
}

impl eframe::App for ScopeApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        let mut cfg_changed = false;

        while let Ok(evt) = self.acq.evt_rx.try_recv() {
            match evt {
                AcqEvent::ConfigUpdated(new_cfg) => {
                    self.cfg = new_cfg;
                    self.force_clear_persistence = true;
                }
                AcqEvent::ProbeDetected { ch, attn } => {
                    if ch < 2 {
                        self.cfg.channels[ch].probe_attn = attn;
                        cfg_changed = true;
                    }
                }
                AcqEvent::Toast(msg) => {
                    self.toast = Some((msg, Instant::now()));
                }
            }
        }

        if let Ok(guard) = self.acq.latest_frame.try_lock() {
            if let Some(f) = guard.as_ref() {
                let is_new = self
                    .latest_frame
                    .as_ref()
                    .map(|prev| prev.seq != f.seq)
                    .unwrap_or(true);
                if is_new {
                    self.fps_counter += 1;
                    self.latest_frame = Some(Arc::clone(f));
                }
            }
        }

        let elapsed = self.fps_window_start.elapsed().as_secs_f32();
        if elapsed >= 0.5 {
            self.fps = (self.fps_counter as f32) / elapsed;
            self.fps_counter = 0;
            self.fps_window_start = Instant::now();
        }

        let (sc_changed, mut clear_pers) = self.handle_shortcuts(&ctx);
        cfg_changed |= sc_changed;
        clear_pers |= self.force_clear_persistence;
        self.force_clear_persistence = false;

        let mut do_export = false;
        let mut do_export_power = false;
        let mut switch_mode = None;

        // Top Bar
        {
            let frame_ref = self.latest_frame.as_deref();
            egui::Panel::top("top_bar")
                .frame(egui::Frame::new().fill(BG_PANEL).inner_margin(egui::Margin::symmetric(10, 6)))
                .show(ui, |ui| {
                    let act = draw_top_bar(ui, &mut self.cfg, frame_ref, self.fps, &self.acq.cmd_tx);
                    cfg_changed |= act.config_changed;
                    clear_pers |= act.clear_persistence;
                    do_export = act.export_csv;
                    switch_mode = act.switched_mode;
                });
        }

        if let Some(m) = switch_mode {
            self.switch_app_mode(m);
            cfg_changed = true;
        }

        // Bottom Instrument Dock + Compact Measurement Strip
        {
            let frame_ref = self.latest_frame.as_deref();
            egui::Panel::bottom("bottom_dock")
                .frame(egui::Frame::new().fill(BG_PANEL).inner_margin(egui::Margin::symmetric(10, 6)))
                .show(ui, |ui| {
                    draw_measurements_strip(ui, &self.cfg, frame_ref);
                    ui.add_space(4.0);
                    let act = draw_bottom_dock(ui, &mut self.cfg, frame_ref, &mut self.open_popover, &self.acq.cmd_tx);
                    cfg_changed |= act.config_changed;
                    clear_pers |= act.clear_persistence;
                    if let Some(ch) = act.active_channel_selected {
                        self.active_channel = ch;
                    }
                });
        }

        // Power-Line Integrity Right Panel
        if self.cfg.app_mode == AppMode::PowerLine {
            let frame_ref = self.latest_frame.as_deref();
            egui::Panel::right("power_panel")
                .default_size(282.0)
                .min_size(255.0)
                .max_size(340.0)
                .frame(egui::Frame::new().fill(BG_PANEL).inner_margin(egui::Margin::same(10)))
                .show(ui, |ui| {
                    let act = draw_power_panel(ui, &mut self.cfg, frame_ref, &self.acq.cmd_tx);
                    cfg_changed |= act.config_changed;
                    clear_pers |= act.clear_persistence;
                    do_export_power |= act.export_power_csv;
                });
        }

        // Central Waveform + Optional FFT Viewport (~88% of screen!)
        let mut trigger_auto_50 = false;
        {
            let frame_ref = self.latest_frame.as_deref();
            egui::CentralPanel::default()
                .frame(egui::Frame::new().fill(BG_APP).inner_margin(egui::Margin::same(6)))
                .show(ui, |ui| {
                    let act = draw_scope_viewport(
                        ui,
                        &mut self.canvas_state,
                        &mut self.cfg,
                        frame_ref,
                        &mut self.active_channel,
                        clear_pers,
                    );
                    cfg_changed |= act.config_changed;
                    trigger_auto_50 = act.auto_50_trig;
                });
        }

        if trigger_auto_50 {
            if let Some(f) = self.latest_frame.as_ref() {
                let trig_ch = self.cfg.trigger.source.min(1);
                let m = f.measurements[trig_ch];
                if m.valid {
                    self.cfg.trigger.level_volts = if self.cfg.channels[trig_ch].sw_ac_coupling {
                        0.0
                    } else {
                        0.5 * (m.vmin + m.vmax)
                    };
                    cfg_changed = true;
                }
            }
        }

        if let Some((msg, at)) = &self.toast {
            if at.elapsed().as_secs_f32() < 5.5 {
                egui::Area::new(ui.scope_id().with("toast"))
                    .anchor(egui::Align2::LEFT_BOTTOM, egui::vec2(16.0, -96.0))
                    .show(&ctx, |ui| {
                        egui::Frame::new()
                            .fill(egui::Color32::from_rgb(30, 41, 59))
                            .stroke(egui::Stroke::new(1.0, egui::Color32::from_rgb(56, 189, 248)))
                            .corner_radius(4.0)
                            .inner_margin(egui::Margin::symmetric(10, 6))
                            .show(ui, |ui| {
                                ui.label(egui::RichText::new(msg).color(TEXT_PRIMARY));
                            });
                    });
            } else {
                self.toast = None;
            }
        }

        if cfg_changed {
            self.acq.send(AcqCommand::UpdateConfig(self.cfg.clone()));
        }
        if do_export {
            self.export_csv();
        }
        if do_export_power {
            self.export_power_csv();
        }
        if self.toast.is_some() {
            ctx.request_repaint_after(Duration::from_millis(250));
        }
    }
}
