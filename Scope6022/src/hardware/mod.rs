pub mod demo;
pub mod ezusb;
pub mod hantek6022be;

use crate::config::{
    step_sw_ac_vdiv, AppMode, CalibrationData, DemoPreset, DeviceSource, HardwareStatus,
    ScopeConfig, ScopeFrame, TriggerMode, TriggerSlope, TriggerStatusBadge, DIVS_TIME, GAIN_STEPS,
    SW_AC_VDIV_STEPS, TIMEBASES,
};
use crate::dsp::{build_channel_luts, DspEngine};
use crossbeam_channel::{Receiver, Sender};
use demo::DemoGenerator;
use eframe::egui;
use hantek6022be::Hantek6022Be;
use std::collections::VecDeque;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const RAW_TAIL_CAP_FRAMES: usize = 262_144;
const FFT_TAIL_CAP_FRAMES: usize = 131_072;
const DECIM_RING_CAP: usize = 24_000;

#[derive(Debug, Clone)]
pub enum AcqCommand {
    UpdateConfig(ScopeConfig),
    SetRunning(bool),
    ArmSingle,
    AutoSetup,
    TogglePeriodicSync(bool),
    CaptureNoiseBaseline,
    ClearNoiseBaseline,
    ClearPowerLog,
    ExportPowerCsv(PathBuf),
    ArmPowerOnCapture,
    ExportCsv(PathBuf),
    RunZeroCalibration,
    RunGainCalibration(usize),
    ResetZeroCalibration,
    SwitchToHardware,
    SwitchToDemo,
    Shutdown,
}

#[derive(Debug, Clone)]
pub enum AcqEvent {
    ConfigUpdated(ScopeConfig),
    ProbeDetected { ch: usize, attn: f64 },
    Toast(String),
}

pub struct AcqHandle {
    pub cmd_tx: Sender<AcqCommand>,
    pub evt_rx: Receiver<AcqEvent>,
    pub latest_frame: Arc<Mutex<Option<Arc<ScopeFrame>>>>,
    stop_flag: Arc<AtomicBool>,
    join_usb: Option<std::thread::JoinHandle<()>>,
    join_dsp: Option<std::thread::JoinHandle<()>>,
}

impl AcqHandle {
    pub fn start(ctx: egui::Context, initial_cfg: ScopeConfig) -> Self {
        let (cmd_tx, cmd_rx) = crossbeam_channel::unbounded();
        let (evt_tx, evt_rx) = crossbeam_channel::unbounded();
        let (usb_tx, usb_rx) = crossbeam_channel::unbounded();
        let latest_frame = Arc::new(Mutex::new(None));
        let frame_slot = Arc::clone(&latest_frame);
        let stop_flag = Arc::new(AtomicBool::new(false));
        let stop_usb = Arc::clone(&stop_flag);
        let stop_dsp = Arc::clone(&stop_flag);

        let shared = Arc::new(Mutex::new(SharedStreamState::new()));
        let shared_usb = Arc::clone(&shared);
        let shared_dsp = Arc::clone(&shared);

        let initial_target = UsbTarget::from_cfg(&initial_cfg);
        let ctx_usb = ctx.clone();
        let evt_usb = evt_tx.clone();

        let join_usb = std::thread::Builder::new()
            .name("scope6022-usb".to_string())
            .spawn(move || {
                usb_thread_main(ctx_usb, initial_target, usb_rx, evt_usb, shared_usb, stop_usb);
            })
            .expect("spawn USB reader thread");

        let join_dsp = std::thread::Builder::new()
            .name("scope6022-dsp".to_string())
            .spawn(move || {
                dsp_thread_main(
                    ctx,
                    initial_cfg,
                    cmd_rx,
                    usb_tx,
                    evt_tx,
                    shared_dsp,
                    frame_slot,
                    stop_dsp,
                );
            })
            .expect("spawn DSP processing thread");

        Self {
            cmd_tx,
            evt_rx,
            latest_frame,
            stop_flag,
            join_usb: Some(join_usb),
            join_dsp: Some(join_dsp),
        }
    }

    pub fn send(&self, cmd: AcqCommand) {
        let _ = self.cmd_tx.send(cmd);
    }
}

impl Drop for AcqHandle {
    fn drop(&mut self) {
        self.stop_flag.store(true, Ordering::Relaxed);
        let _ = self.cmd_tx.send(AcqCommand::Shutdown);
        if let Some(j) = self.join_dsp.take() {
            let _ = j.join();
        }
        if let Some(j) = self.join_usb.take() {
            let _ = j.join();
        }
    }
}

struct ByteRing {
    buf: Box<[u8]>,
    mask: usize,
    write_pos: usize,
    len: usize,
}

impl ByteRing {
    fn new(cap_pow2: usize) -> Self {
        assert!(cap_pow2.is_power_of_two() && cap_pow2 > 0);
        Self {
            buf: vec![0u8; cap_pow2].into_boxed_slice(),
            mask: cap_pow2 - 1,
            write_pos: 0,
            len: 0,
        }
    }

    fn clear(&mut self) {
        self.write_pos = 0;
        self.len = 0;
    }

    fn push_slice(&mut self, data: &[u8]) {
        if data.is_empty() {
            return;
        }
        let cap = self.buf.len();
        if data.len() >= cap {
            let tail = &data[data.len() - cap..];
            self.buf.copy_from_slice(tail);
            self.write_pos = 0;
            self.len = cap;
            return;
        }
        let first = (cap - self.write_pos).min(data.len());
        self.buf[self.write_pos..self.write_pos + first].copy_from_slice(&data[..first]);
        let rem = data.len() - first;
        if rem > 0 {
            self.buf[..rem].copy_from_slice(&data[first..]);
        }
        self.write_pos = (self.write_pos + data.len()) & self.mask;
        self.len = (self.len + data.len()).min(cap);
    }

    fn copy_tail_into(&self, max_bytes: usize, out: &mut Vec<u8>) {
        out.clear();
        let want = max_bytes.min(self.len);
        if want == 0 {
            return;
        }
        let cap = self.buf.len();
        let start = (self.write_pos + cap - want) & self.mask;
        let first = (cap - start).min(want);
        out.extend_from_slice(&self.buf[start..start + first]);
        let rem = want - first;
        if rem > 0 {
            out.extend_from_slice(&self.buf[..rem]);
        }
    }
}

#[derive(Clone, Copy, Default)]
struct DecimBucket {
    sum: [u32; 2],
    min: [u8; 2],
    max: [u8; 2],
    clipped: u8,
}

struct StreamIngestor {
    num_channels: usize,
    decimation: usize,
    raw_tail: ByteRing,
    fft_tail: ByteRing,
    decim_ring: VecDeque<DecimBucket>,
    decim_snapshot: Vec<DecimBucket>,
    cur_bucket: DecimBucket,
    cur_count: usize,
    linear_raw: Vec<u8>,
    linear_fft: Vec<u8>,
}

impl StreamIngestor {
    fn new() -> Self {
        Self {
            num_channels: 2,
            decimation: 1,
            raw_tail: ByteRing::new(RAW_TAIL_CAP_FRAMES * 2),
            fft_tail: ByteRing::new(FFT_TAIL_CAP_FRAMES * 2),
            decim_ring: VecDeque::with_capacity(DECIM_RING_CAP),
            decim_snapshot: Vec::with_capacity(18_000),
            cur_bucket: DecimBucket {
                sum: [0; 2],
                min: [255; 2],
                max: [0; 2],
                clipped: 0,
            },
            cur_count: 0,
            linear_raw: Vec::with_capacity(RAW_TAIL_CAP_FRAMES * 2),
            linear_fft: Vec::with_capacity(FFT_TAIL_CAP_FRAMES * 2),
        }
    }

    fn reset(&mut self, num_channels: usize, decimation: usize) {
        self.num_channels = num_channels.clamp(1, 2);
        self.decimation = decimation.max(1);
        self.raw_tail.clear();
        self.fft_tail.clear();
        self.decim_ring.clear();
        self.cur_bucket = DecimBucket {
            sum: [0; 2],
            min: [255; 2],
            max: [0; 2],
            clipped: 0,
        };
        self.cur_count = 0;
    }

    fn set_decimation(&mut self, decimation: usize) {
        let d = decimation.max(1);
        if self.decimation != d {
            self.decimation = d;
            self.decim_ring.clear();
            self.cur_bucket = DecimBucket {
                sum: [0; 2],
                min: [255; 2],
                max: [0; 2],
                clipped: 0,
            };
            self.cur_count = 0;
        }
    }

    fn replace_burst_bytes(&mut self, bytes: &[u8]) {
        self.raw_tail.clear();
        self.fft_tail.clear();
        self.raw_tail.push_slice(bytes);
        self.fft_tail.push_slice(bytes);
    }

    fn push_bytes(&mut self, bytes: &[u8]) {
        let nch = self.num_channels;
        self.fft_tail.push_slice(bytes);

        if self.decimation == 1 {
            self.raw_tail.push_slice(bytes);
        } else {
            for frame in bytes.chunks_exact(nch) {
                for ch in 0..nch {
                    let b = frame[ch];
                    self.cur_bucket.sum[ch] += u32::from(b);
                    if b < self.cur_bucket.min[ch] {
                        self.cur_bucket.min[ch] = b;
                    }
                    if b > self.cur_bucket.max[ch] {
                        self.cur_bucket.max[ch] = b;
                    }
                    if b == 0x00 || b == 0xFF {
                        self.cur_bucket.clipped |= 1 << ch;
                    }
                }
                self.cur_count += 1;
                if self.cur_count >= self.decimation {
                    if self.decim_ring.len() >= DECIM_RING_CAP {
                        self.decim_ring.pop_front();
                    }
                    self.decim_ring.push_back(self.cur_bucket);
                    self.cur_bucket = DecimBucket {
                        sum: [0; 2],
                        min: [255; 2],
                        max: [0; 2],
                        clipped: 0,
                    };
                    self.cur_count = 0;
                }
            }
        }
    }

    fn ready_for_frame(&self, needed_eff_samples: usize) -> bool {
        if self.decimation == 1 {
            self.raw_tail.len / self.num_channels >= needed_eff_samples.min(RAW_TAIL_CAP_FRAMES)
        } else {
            !self.decim_ring.is_empty()
        }
    }

    /// Snapshots only the requested window + FFT tail so callers can release the lock before heavy DSP.
    fn snapshot_window(
        &mut self,
        window_samples: usize,
        out_raw: &mut Vec<u8>,
        out_decim: &mut Vec<DecimBucket>,
        out_fft: &mut Vec<u8>,
    ) -> (usize, usize) {
        let nch = self.num_channels;
        let decim = self.decimation;
        self.fft_tail.copy_tail_into(FFT_TAIL_CAP_FRAMES * nch, out_fft);
        if decim == 1 {
            out_decim.clear();
            let want = window_samples.min(RAW_TAIL_CAP_FRAMES) * nch;
            self.raw_tail.copy_tail_into(want, out_raw);
        } else {
            out_raw.clear();
            out_decim.clear();
            let count = self.decim_ring.len();
            let take = count.min(window_samples);
            let skip = count - take;
            out_decim.reserve(take);
            for b in self.decim_ring.iter().skip(skip) {
                out_decim.push(*b);
            }
        }
        (nch, decim)
    }

    fn decode_decim_buckets(
        buckets: &[DecimBucket],
        num_channels: usize,
        decimation: usize,
        dsp: &mut DspEngine,
        hw_sample_rate: f64,
        gain_indices: [usize; 2],
        cal: &CalibrationData,
        cfg: &ScopeConfig,
    ) {
        let high_speed = hw_sample_rate >= 30e6;
        let inv_d = 1.0 / (decimation.max(1) as f64);
        let take = buckets.len();

        for ch in 0..2 {
            let dst = dsp.channel_input_mut(ch);
            dst.clear();
            if ch >= num_channels || !cfg.channels[ch].enabled || take == 0 {
                continue;
            }
            let g_idx = gain_indices[ch].min(GAIN_STEPS.len() - 1);
            let v_scale = GAIN_STEPS[g_idx].voltage_scale;
            let cal_off = cal.effective_offset(g_idx, ch, high_speed);
            let cal_gain = cal.channel_gain(g_idx, ch) * cal.gain_corr[g_idx][ch];
            let sign = if cfg.channels[ch].inverted { -1.0 } else { 1.0 };
            let bnc_factor = (sign * cal_gain) / v_scale;
            let eff_attn = cal.effective_probe_attn(ch, cfg.channels[ch].probe_attn);
            let factor = bnc_factor * eff_attn;
            let (volt_lut, bnc_abs_lut) = build_channel_luts(cal_off, bnc_factor, eff_attn);

            dst.avg_volts.reserve(take);
            dst.min_volts.reserve(take);
            dst.max_volts.reserve(take);

            let mut sum_all = 0.0f64;
            let mut max_raw_bnc_abs = 0.0f32;
            let mut clipped = false;
            for bucket in buckets {
                if (bucket.clipped & (1 << ch)) != 0 {
                    clipped = true;
                }
                let lo_b = bucket.min[ch] as usize;
                let hi_b = bucket.max[ch] as usize;
                max_raw_bnc_abs = max_raw_bnc_abs
                    .max(bnc_abs_lut[lo_b])
                    .max(bnc_abs_lut[hi_b]);

                let avg_adc = f64::from(bucket.sum[ch]) * inv_d;
                let v_avg = ((avg_adc - cal_off) * factor) as f32;
                let v_a = volt_lut[lo_b];
                let v_b = volt_lut[hi_b];
                let (v_lo, v_hi) = if v_a <= v_b { (v_a, v_b) } else { (v_b, v_a) };
                sum_all += f64::from(v_avg);
                dst.avg_volts.push(v_avg);
                dst.min_volts.push(v_lo);
                dst.max_volts.push(v_hi);
            }
            let mean = sum_all / (take as f64);
            dst.raw_dc_mean = mean;
            dst.raw_bnc_peak_abs = f64::from(max_raw_bnc_abs);
            dst.clipped = clipped;

            if cfg.channels[ch].sw_ac_coupling {
                let m = mean as f32;
                for v in &mut dst.avg_volts {
                    *v -= m;
                }
                for v in &mut dst.min_volts {
                    *v -= m;
                }
                for v in &mut dst.max_volts {
                    *v -= m;
                }
            }
        }
    }

    #[allow(dead_code)]
    fn populate_dsp(
        &mut self,
        dsp: &mut DspEngine,
        hw_sample_rate: f64,
        gain_indices: [usize; 2],
        cal: &CalibrationData,
        cfg: &ScopeConfig,
        window_samples: usize,
    ) {
        let mut raw_buf = std::mem::take(&mut self.linear_raw);
        let mut dec_buf = std::mem::take(&mut self.decim_snapshot);
        let mut fft_buf = std::mem::take(&mut self.linear_fft);
        let (nch, decim) = self.snapshot_window(window_samples, &mut raw_buf, &mut dec_buf, &mut fft_buf);
        if decim == 1 {
            dsp.decode_raw_window(&raw_buf, nch, hw_sample_rate, gain_indices, cal, cfg);
        } else {
            Self::decode_decim_buckets(&dec_buf, nch, decim, dsp, hw_sample_rate, gain_indices, cal, cfg);
        }
        self.linear_raw = raw_buf;
        self.decim_snapshot = dec_buf;
        self.linear_fft = fft_buf;
    }
}

#[derive(Debug, Clone)]
struct UsbTarget {
    active: bool,
    single_ch: bool,
    gain_indices: [usize; 2],
    hw_ac: [bool; 2],
    sample_id: u8,
    hw_sr: f64,
    cal_freq_hz: f64,
    demo_preset: DemoPreset,
    decimation: usize,
}

impl UsbTarget {
    fn from_cfg(cfg: &ScopeConfig) -> Self {
        let single_ch = cfg.is_single_channel();
        let (hw_sr, sample_id) = cfg.hw_sample_rate();
        let raw_vis = cfg.screen_duration() * hw_sr;
        let decimation = if raw_vis > 220_000.0 && !(sample_id == 48 && single_ch) {
            (raw_vis / 12_000.0).ceil().max(2.0) as usize
        } else {
            1
        };
        Self {
            active: cfg.running,
            single_ch,
            gain_indices: [cfg.channels[0].gain_index, cfg.channels[1].gain_index],
            hw_ac: [cfg.channels[0].hw_ac_coupling, cfg.channels[1].hw_ac_coupling],
            sample_id,
            hw_sr,
            cal_freq_hz: cfg.cal_freq_hz(),
            demo_preset: cfg.demo_preset,
            decimation,
        }
    }
}

enum UsbControlMsg {
    UpdateTarget(UsbTarget),
    SwitchToHardware,
    SwitchToDemo,
    RunZeroCalibration,
    RunGainCalibration(usize),
    ResetZeroCalibration,
    Shutdown,
}

struct SharedStreamState {
    ingest: StreamIngestor,
    hw_status: HardwareStatus,
    calibration: CalibrationData,
    byte_counter: u64,
    dirty: bool,
}

impl SharedStreamState {
    fn new() -> Self {
        Self {
            ingest: StreamIngestor::new(),
            hw_status: HardwareStatus::default(),
            calibration: CalibrationData::default(),
            byte_counter: 0,
            dirty: false,
        }
    }
}

fn usb_thread_main(
    ctx: egui::Context,
    mut target: UsbTarget,
    usb_rx: Receiver<UsbControlMsg>,
    evt_tx: Sender<AcqEvent>,
    shared: Arc<Mutex<SharedStreamState>>,
    stop_flag: Arc<AtomicBool>,
) {
    let mut demo = DemoGenerator::new();
    let mut burst_buf = Vec::with_capacity(8192);
    let mut hw = match Hantek6022Be::connect_or_upload() {
        Ok(dev) => {
            let status = HardwareStatus {
                source: DeviceSource::Hardware6022Be,
                connected: true,
                label: "Hantek 6022BE".to_string(),
                serial: dev.serial.clone(),
                last_error: None,
            };
            let mut g = shared.lock().unwrap();
            g.hw_status = status;
            g.calibration = dev.calibration.clone();
            Some(dev)
        }
        Err(_) => None,
    };

    while !stop_flag.load(Ordering::Relaxed) {
        if !target.active {
            if let Some(dev) = hw.as_mut() {
                dev.stop_stream();
            }
            match usb_rx.recv_timeout(Duration::from_millis(50)) {
                Ok(msg) => {
                    if !handle_usb_msg(msg, &mut target, &mut hw, &shared, &evt_tx, &ctx) {
                        break;
                    }
                }
                Err(crossbeam_channel::RecvTimeoutError::Timeout) => {}
                Err(_) => break,
            }
            continue;
        }

        while let Ok(msg) = usb_rx.try_recv() {
            if !handle_usb_msg(msg, &mut target, &mut hw, &shared, &evt_tx, &ctx) {
                if let Some(mut dev) = hw.take() {
                    dev.stop_stream();
                }
                return;
            }
        }
        if !target.active {
            continue;
        }

        let num_channels = if target.single_ch { 1 } else { 2 };
        {
            let mut g = shared.lock().unwrap();
            g.ingest.set_decimation(target.decimation);
            if g.ingest.num_channels != num_channels {
                g.ingest.reset(num_channels, target.decimation);
            }
        }

        if let Some(dev) = hw.as_mut() {
            if target.sample_id == 48 && target.single_ch {
                match dev.capture_burst_48m(
                    target.gain_indices[0],
                    target.hw_ac[0],
                    target.cal_freq_hz,
                    &mut burst_buf,
                ) {
                    Ok(n) if n > 0 => {
                        let mut g = shared.lock().unwrap();
                        g.byte_counter += n as u64;
                        g.ingest.replace_burst_bytes(&burst_buf);
                        g.dirty = true;
                    }
                    Ok(_) => {}
                    Err(err) => {
                        log::warn!("USB 48M burst failed: {err}");
                        hw = None;
                        let mut g = shared.lock().unwrap();
                        g.hw_status = HardwareStatus {
                            source: DeviceSource::Demo,
                            connected: true,
                            label: "DEMO (HW error)".to_string(),
                            serial: "SIM-6022BE".to_string(),
                            last_error: Some(err),
                        };
                        g.calibration = CalibrationData::default();
                    }
                }
                std::thread::sleep(Duration::from_millis(14));
            } else {
                if dev.needs_stream_restart(
                    target.gain_indices,
                    target.hw_ac,
                    target.sample_id,
                    num_channels,
                    target.cal_freq_hz,
                ) {
                    {
                        let mut g = shared.lock().unwrap();
                        g.ingest.reset(num_channels, target.decimation);
                    }
                    if let Err(err) = dev.start_stream(
                        target.gain_indices,
                        target.hw_ac,
                        target.sample_id,
                        num_channels,
                        target.cal_freq_hz,
                    ) {
                        log::warn!("USB start_stream failed: {err}");
                        hw = None;
                        let mut g = shared.lock().unwrap();
                        g.hw_status = HardwareStatus {
                            source: DeviceSource::Demo,
                            connected: true,
                            label: "DEMO (HW error)".to_string(),
                            serial: "SIM-6022BE".to_string(),
                            last_error: Some(err),
                        };
                        g.calibration = CalibrationData::default();
                        continue;
                    }
                }

                match dev.poll_chunk(Duration::from_millis(8), |chunk| {
                    let mut g = shared.lock().unwrap();
                    g.byte_counter += chunk.len() as u64;
                    g.ingest.push_bytes(chunk);
                    g.dirty = true;
                }) {
                    Ok(_) => {}
                    Err(err) => {
                        log::warn!("USB stream error: {err}");
                        hw = None;
                        let mut g = shared.lock().unwrap();
                        g.hw_status = HardwareStatus {
                            source: DeviceSource::Demo,
                            connected: true,
                            label: "DEMO (HW disconnected)".to_string(),
                            serial: "SIM-6022BE".to_string(),
                            last_error: Some(err),
                        };
                        g.calibration = CalibrationData::default();
                    }
                }
            }
        } else {
            let chunk_samples = if target.sample_id == 48 && target.single_ch {
                6_144
            } else if target.decimation == 1 {
                32_768
            } else {
                (target.decimation * 350).clamp(16_384, 98_304)
            };
            let chunk = demo.generate_chunk(
                target.demo_preset,
                num_channels,
                target.hw_sr,
                target.gain_indices,
                chunk_samples,
            );
            {
                let mut g = shared.lock().unwrap();
                g.byte_counter += chunk.len() as u64;
                if target.sample_id == 48 && target.single_ch {
                    g.ingest.replace_burst_bytes(chunk);
                } else {
                    g.ingest.push_bytes(chunk);
                }
                g.dirty = true;
            }
            std::thread::sleep(Duration::from_millis(12));
        }
    }

    if let Some(mut dev) = hw.take() {
        dev.stop_stream();
    }
}

fn handle_usb_msg(
    msg: UsbControlMsg,
    target: &mut UsbTarget,
    hw: &mut Option<Hantek6022Be>,
    shared: &Arc<Mutex<SharedStreamState>>,
    evt_tx: &Sender<AcqEvent>,
    ctx: &egui::Context,
) -> bool {
    match msg {
        UsbControlMsg::UpdateTarget(t) => {
            *target = t;
        }
        UsbControlMsg::SwitchToHardware => {
            if hw.is_none() {
                match Hantek6022Be::connect_or_upload() {
                    Ok(dev) => {
                        let status = HardwareStatus {
                            source: DeviceSource::Hardware6022Be,
                            connected: true,
                            label: "Hantek 6022BE".to_string(),
                            serial: dev.serial.clone(),
                            last_error: None,
                        };
                        let mut g = shared.lock().unwrap();
                        g.hw_status = status;
                        g.calibration = dev.calibration.clone();
                        g.ingest.reset(if target.single_ch { 1 } else { 2 }, target.decimation);
                        *hw = Some(dev);
                    }
                    Err(err) => {
                        let mut g = shared.lock().unwrap();
                        g.hw_status.last_error = Some(err.clone());
                        let _ = evt_tx.send(AcqEvent::Toast(err));
                        ctx.request_repaint();
                    }
                }
            }
        }
        UsbControlMsg::SwitchToDemo => {
            if let Some(mut dev) = hw.take() {
                dev.stop_stream();
            }
            let mut g = shared.lock().unwrap();
            g.hw_status = HardwareStatus::default();
            g.calibration = CalibrationData::default();
            g.ingest.reset(if target.single_ch { 1 } else { 2 }, target.decimation);
        }
        UsbControlMsg::RunZeroCalibration => {
            if let Some(dev) = hw.as_mut() {
                let _ = evt_tx.send(AcqEvent::Toast(
                    "Running ~4.5 s Multi-Block Zero Cal (keep probes on GND)...".to_string(),
                ));
                ctx.request_repaint();
                match dev.run_zero_calibration() {
                    Ok(msg) => {
                        {
                            let mut g = shared.lock().unwrap();
                            g.calibration = dev.calibration.clone();
                        }
                        let _ = evt_tx.send(AcqEvent::Toast(msg));
                    }
                    Err(err) => {
                        let _ = evt_tx.send(AcqEvent::Toast(format!("Zero Cal failed: {err}")));
                    }
                }
            } else {
                let _ = evt_tx.send(AcqEvent::Toast(
                    "Connect a physical Hantek 6022BE (probe to GND) to run Zero Cal".to_string(),
                ));
            }
            ctx.request_repaint();
        }
        UsbControlMsg::RunGainCalibration(ch) => {
            if let Some(dev) = hw.as_mut() {
                let _ = evt_tx.send(AcqEvent::Toast(format!(
                    "Running Multi-Block Gain Cal on CH{} (2V Cal Out)...",
                    ch + 1
                )));
                ctx.request_repaint();
                match dev.run_gain_calibration(ch) {
                    Ok((detected_attn, msg)) => {
                        {
                            let mut g = shared.lock().unwrap();
                            g.calibration = dev.calibration.clone();
                        }
                        let _ = evt_tx.send(AcqEvent::ProbeDetected {
                            ch,
                            attn: detected_attn,
                        });
                        let _ = evt_tx.send(AcqEvent::Toast(msg));
                    }
                    Err(err) => {
                        let _ = evt_tx.send(AcqEvent::Toast(format!("Gain Cal failed: {err}")));
                    }
                }
            } else {
                let _ = evt_tx.send(AcqEvent::Toast(
                    "Connect a physical Hantek 6022BE (probe on 1× to 2V Cal Out) to run Gain Cal".to_string(),
                ));
            }
            ctx.request_repaint();
        }
        UsbControlMsg::ResetZeroCalibration => {
            if let Some(dev) = hw.as_mut() {
                dev.calibration.reset_user_overrides();
                let _ = dev.calibration.save_toml_override(Some(&dev.serial));
                let mut g = shared.lock().unwrap();
                g.calibration = dev.calibration.clone();
                let _ = evt_tx.send(AcqEvent::Toast("Zero calibration offsets reset to 0".to_string()));
            } else {
                let mut g = shared.lock().unwrap();
                g.calibration.reset_user_overrides();
                let _ = evt_tx.send(AcqEvent::Toast("Calibration overrides cleared".to_string()));
            }
            ctx.request_repaint();
        }
        UsbControlMsg::Shutdown => return false,
    }
    true
}

#[allow(clippy::too_many_arguments)]
fn dsp_thread_main(
    ctx: egui::Context,
    mut cfg: ScopeConfig,
    cmd_rx: Receiver<AcqCommand>,
    usb_tx: Sender<UsbControlMsg>,
    evt_tx: Sender<AcqEvent>,
    shared: Arc<Mutex<SharedStreamState>>,
    frame_slot: Arc<Mutex<Option<Arc<ScopeFrame>>>>,
    stop_flag: Arc<AtomicBool>,
) {
    let mut dsp = DspEngine::new();
    let mut single_armed = false;
    let mut wfm_counter: u32 = 0;
    let mut wfms_per_sec: f32 = 0.0;
    let mut raw_mb_per_sec: f32 = 0.0;
    let mut stat_window_start = Instant::now();
    let mut last_publish = Instant::now();
    let mut last_auto_tick = Instant::now();
    let mut last_frame: Option<Arc<ScopeFrame>> = None;

    let mut scratch_raw = Vec::with_capacity(RAW_TAIL_CAP_FRAMES * 2);
    let mut scratch_decim = Vec::with_capacity(18_000);
    let mut scratch_fft = Vec::with_capacity(FFT_TAIL_CAP_FRAMES * 2);

    while !stop_flag.load(Ordering::Relaxed) {
        let block_wait = !cfg.running && !(cfg.trigger.mode == TriggerMode::Single && single_armed);
        if block_wait {
            match cmd_rx.recv() {
                Ok(cmd) => {
                    if !handle_dsp_command(
                        cmd,
                        &mut cfg,
                        &mut dsp,
                        &usb_tx,
                        &evt_tx,
                        &mut single_armed,
                        last_frame.as_deref(),
                        &ctx,
                    ) {
                        let _ = usb_tx.send(UsbControlMsg::Shutdown);
                        break;
                    }
                }
                Err(_) => break,
            }
        }

        while let Ok(cmd) = cmd_rx.try_recv() {
            if !handle_dsp_command(
                cmd,
                &mut cfg,
                &mut dsp,
                &usb_tx,
                &evt_tx,
                &mut single_armed,
                last_frame.as_deref(),
                &ctx,
            ) {
                let _ = usb_tx.send(UsbControlMsg::Shutdown);
                return;
            }
        }

        let should_acquire =
            cfg.running || (cfg.trigger.mode == TriggerMode::Single && single_armed);
        if !should_acquire {
            let mut usb_t = UsbTarget::from_cfg(&cfg);
            usb_t.active = false;
            let _ = usb_tx.send(UsbControlMsg::UpdateTarget(usb_t));
            if let Some(mut f) = last_frame.as_ref().map(|arc| (**arc).clone()) {
                f.trigger_badge = TriggerStatusBadge::Stop;
                let g = shared.lock().unwrap();
                f.hw_status = g.hw_status.clone();
                drop(g);
                let arc = Arc::new(f);
                last_frame = Some(Arc::clone(&arc));
                *frame_slot.lock().unwrap() = Some(arc);
                ctx.request_repaint();
            }
            continue;
        }

        let mut target = UsbTarget::from_cfg(&cfg);
        target.active = true;
        let hw_sr = target.hw_sr;
        let decimation = target.decimation;
        let eff_sr = hw_sr / (decimation as f64);
        let raw_vis = cfg.screen_duration() * hw_sr;
        let burst_48 = target.sample_id == 48 && target.single_ch;
        let window_samples = if burst_48 {
            6_144
        } else if decimation == 1 {
            ((raw_vis * 2.4).ceil() as usize).clamp(16_384, RAW_TAIL_CAP_FRAMES)
        } else {
            18_000
        };
        let min_needed = if burst_48 {
            (raw_vis.ceil() as usize).clamp(256, 6_000)
        } else {
            (raw_vis.ceil() as usize / decimation).clamp(256, window_samples)
        };

        // Snapshot data quickly under lock if ready & cadence elapsed
        let elapsed_since_pub = last_publish.elapsed();
        if elapsed_since_pub < Duration::from_millis(14) {
            std::thread::sleep(Duration::from_millis(2));
            continue;
        }

        let snapshot_opt = {
            let mut g = shared.lock().unwrap();
            if g.dirty && g.ingest.ready_for_frame(min_needed) {
                g.dirty = false;
                let (nch, snap_decim) = g.ingest.snapshot_window(
                    window_samples,
                    &mut scratch_raw,
                    &mut scratch_decim,
                    &mut scratch_fft,
                );
                let stat_elapsed = stat_window_start.elapsed().as_secs_f32();
                if stat_elapsed >= 0.5 {
                    wfms_per_sec = (wfm_counter as f32) / stat_elapsed;
                    raw_mb_per_sec = (g.byte_counter as f32) / (1024.0 * 1024.0 * stat_elapsed);
                    wfm_counter = 0;
                    g.byte_counter = 0;
                    stat_window_start = Instant::now();
                }
                Some((nch, snap_decim, g.calibration.clone(), g.hw_status.clone()))
            } else {
                None
            }
        };

        let Some((nch, snap_decim, cal, hw_status)) = snapshot_opt else {
            std::thread::sleep(Duration::from_millis(3));
            continue;
        };

        let gain_indices = [cfg.channels[0].gain_index, cfg.channels[1].gain_index];
        if snap_decim == 1 {
            dsp.decode_raw_window(&scratch_raw, nch, hw_sr, gain_indices, &cal, &cfg);
        } else {
            StreamIngestor::decode_decim_buckets(
                &scratch_decim,
                nch,
                snap_decim,
                &mut dsp,
                hw_sr,
                gain_indices,
                &cal,
                &cfg,
            );
        }

        let frame = dsp.process_prepared(
            &scratch_fft,
            nch,
            hw_sr,
            eff_sr,
            snap_decim,
            gain_indices,
            &cal,
            &cfg,
            wfms_per_sec,
            raw_mb_per_sec,
            hw_status,
            single_armed,
        );
        wfm_counter += frame.overlay_wfms.max(1);

        if dsp.take_tare_finished() {
            let _ = evt_tx.send(AcqEvent::Toast("FFT noise baseline tared!".to_string()));
        }

        if cfg.periodic_sync && last_auto_tick.elapsed() >= Duration::from_millis(200) {
            last_auto_tick = Instant::now();
            if apply_periodic_sync(&mut cfg, &frame, false) {
                let next_target = UsbTarget::from_cfg(&cfg);
                let _ = usb_tx.send(UsbControlMsg::UpdateTarget(next_target));
                let _ = evt_tx.send(AcqEvent::ConfigUpdated(cfg.clone()));
            }
        } else if cfg.smart_auto && last_auto_tick.elapsed() >= Duration::from_millis(380) {
            last_auto_tick = Instant::now();
            if apply_smart_auto(&mut cfg, &frame) {
                let next_target = UsbTarget::from_cfg(&cfg);
                let _ = usb_tx.send(UsbControlMsg::UpdateTarget(next_target));
                let _ = evt_tx.send(AcqEvent::ConfigUpdated(cfg.clone()));
            }
        }

        if frame.single_fired {
            single_armed = false;
            cfg.running = false;
            let mut next_target = UsbTarget::from_cfg(&cfg);
            next_target.active = false;
            let _ = usb_tx.send(UsbControlMsg::UpdateTarget(next_target));
            let _ = evt_tx.send(AcqEvent::ConfigUpdated(cfg.clone()));
        }

        let arc = Arc::new(frame);
        last_frame = Some(Arc::clone(&arc));
        *frame_slot.lock().unwrap() = Some(arc);
        last_publish = Instant::now();
        ctx.request_repaint();
    }
}

#[allow(clippy::too_many_arguments)]
fn handle_dsp_command(
    cmd: AcqCommand,
    cfg: &mut ScopeConfig,
    dsp: &mut DspEngine,
    usb_tx: &Sender<UsbControlMsg>,
    evt_tx: &Sender<AcqEvent>,
    single_armed: &mut bool,
    last_frame: Option<&ScopeFrame>,
    ctx: &egui::Context,
) -> bool {
    match cmd {
        AcqCommand::UpdateConfig(mut new_cfg) => {
            if new_cfg.diff_hum_cancel {
                new_cfg.enforce_diff_hum_cancel();
            }
            if new_cfg.fft.source != cfg.fft.source
                || new_cfg.fft.window != cfg.fft.window
                || new_cfg.fft.span != cfg.fft.span
            {
                dsp.reset_fft();
            }
            *cfg = new_cfg;
            let mut t = UsbTarget::from_cfg(cfg);
            t.active = cfg.running || (cfg.trigger.mode == TriggerMode::Single && *single_armed);
            let _ = usb_tx.send(UsbControlMsg::UpdateTarget(t));
        }
        AcqCommand::SetRunning(run) => {
            cfg.running = run;
            if !run {
                *single_armed = false;
            }
            let mut t = UsbTarget::from_cfg(cfg);
            t.active = run;
            let _ = usb_tx.send(UsbControlMsg::UpdateTarget(t));
        }
        AcqCommand::ArmSingle => {
            cfg.clear_auto_modes();
            cfg.trigger.mode = TriggerMode::Single;
            cfg.running = true;
            *single_armed = true;
            dsp.clear_history();
            let mut t = UsbTarget::from_cfg(cfg);
            t.active = true;
            let _ = usb_tx.send(UsbControlMsg::UpdateTarget(t));
            let _ = evt_tx.send(AcqEvent::ConfigUpdated(cfg.clone()));
        }
        AcqCommand::AutoSetup => {
            cfg.clear_auto_modes();
            cfg.smart_auto = true;
            if let Some(frame) = last_frame {
                apply_auto_setup_force(cfg, frame);
                let mut t = UsbTarget::from_cfg(cfg);
                t.active = cfg.running || *single_armed;
                let _ = usb_tx.send(UsbControlMsg::UpdateTarget(t));
                let _ = evt_tx.send(AcqEvent::ConfigUpdated(cfg.clone()));
            }
        }
        AcqCommand::TogglePeriodicSync(enable) => {
            cfg.periodic_sync = enable;
            if enable {
                cfg.smart_auto = false;
                if let Some(frame) = last_frame {
                    apply_periodic_sync(cfg, frame, true);
                }
            } else {
                cfg.sync_time_per_div = None;
                for c in &mut cfg.channels {
                    c.sync_v_per_div = None;
                }
            }
            let mut t = UsbTarget::from_cfg(cfg);
            t.active = cfg.running || *single_armed;
            let _ = usb_tx.send(UsbControlMsg::UpdateTarget(t));
            let _ = evt_tx.send(AcqEvent::ConfigUpdated(cfg.clone()));
        }
        AcqCommand::CaptureNoiseBaseline => {
            dsp.start_fft_tare();
            let _ = evt_tx.send(AcqEvent::Toast(
                "Capturing FFT noise baseline (keep probe grounded)...".to_string(),
            ));
            ctx.request_repaint();
        }
        AcqCommand::ClearNoiseBaseline => {
            dsp.clear_fft_tare();
            let _ = evt_tx.send(AcqEvent::Toast("FFT noise tare cleared".to_string()));
            ctx.request_repaint();
        }
        AcqCommand::ClearPowerLog => {
            dsp.clear_power_log();
            let _ = evt_tx.send(AcqEvent::Toast("Power trend & watchdog log cleared".to_string()));
            ctx.request_repaint();
        }
        AcqCommand::ExportPowerCsv(path) => {
            match dsp.write_power_csv(&path) {
                Ok(n) => {
                    let _ = evt_tx.send(AcqEvent::Toast(format!(
                        "Exported Power Trend {} ({n} points)",
                        path.display()
                    )));
                }
                Err(err) => {
                    let _ = evt_tx.send(AcqEvent::Toast(err));
                }
            }
            ctx.request_repaint();
        }
        AcqCommand::ArmPowerOnCapture => {
            cfg.clear_auto_modes();
            cfg.app_mode = AppMode::PowerLine;
            let ch = cfg.fft.source.min(1);
            cfg.channels[ch].enabled = true;
            cfg.channels[ch].sw_ac_coupling = false;
            cfg.channels[ch].sw_ac_v_per_div = None;
            cfg.channels[ch].gain_index = 5; // 1.0 V/div (or 10 V/div on 10x probe)
            cfg.channels[ch].offset_divs = -2.0;
            cfg.timebase_index = 15; // 5 ms/div -> 50 ms capture window
            cfg.trigger.mode = TriggerMode::Single;
            cfg.trigger.source = ch;
            cfg.trigger.slope = TriggerSlope::Rising;
            cfg.trigger.position_frac = 0.2;
            cfg.trigger.level_volts = if cfg.channels[ch].probe_attn >= 9.0 { 2.5 } else { 1.0 };
            cfg.running = true;
            *single_armed = true;
            dsp.clear_history();
            let mut t = UsbTarget::from_cfg(cfg);
            t.active = true;
            let _ = usb_tx.send(UsbControlMsg::UpdateTarget(t));
            let _ = evt_tx.send(AcqEvent::ConfigUpdated(cfg.clone()));
            let _ = evt_tx.send(AcqEvent::Toast(
                "Power-On Capture armed (DC rising trigger) — turn on your power supply!".to_string(),
            ));
        }
        AcqCommand::ExportCsv(path) => {
            let (hw_sr, eff_sr, prefer_held) = match last_frame {
                Some(f) => (
                    f.hw_sample_rate,
                    f.effective_sample_rate,
                    cfg.trigger.mode == TriggerMode::Normal || cfg.trigger.mode == TriggerMode::Single,
                ),
                None => (cfg.hw_sample_rate().0, cfg.hw_sample_rate().0, false),
            };
            match dsp.write_csv_snapshot(&path, hw_sr, eff_sr, prefer_held) {
                Ok(n) => {
                    let _ = evt_tx.send(AcqEvent::Toast(format!(
                        "Exported {} ({n} samples)",
                        path.display()
                    )));
                }
                Err(err) => {
                    let _ = evt_tx.send(AcqEvent::Toast(err));
                }
            }
            ctx.request_repaint();
        }
        AcqCommand::RunZeroCalibration => {
            dsp.clear_history();
            let _ = usb_tx.send(UsbControlMsg::RunZeroCalibration);
        }
        AcqCommand::RunGainCalibration(ch) => {
            dsp.clear_history();
            let _ = usb_tx.send(UsbControlMsg::RunGainCalibration(ch));
        }
        AcqCommand::ResetZeroCalibration => {
            dsp.clear_history();
            let _ = usb_tx.send(UsbControlMsg::ResetZeroCalibration);
        }
        AcqCommand::SwitchToHardware => {
            dsp.clear_history();
            let _ = usb_tx.send(UsbControlMsg::SwitchToHardware);
        }
        AcqCommand::SwitchToDemo => {
            dsp.clear_history();
            let _ = usb_tx.send(UsbControlMsg::SwitchToDemo);
        }
        AcqCommand::Shutdown => return false,
    }
    true
}

fn step_gain_down_on_clip(cur_idx: usize) -> usize {
    match cur_idx {
        0..=2 => 3, // hw_gain 10 -> 5
        3 => 4,     // hw_gain 5 -> 2
        4 => 5,     // hw_gain 2 -> 1
        _ => 7,     // already at hw_gain 1, go to max 5 V/div
    }
}

fn min_unclipped_gain_index(raw_bnc_peak_abs: f64) -> usize {
    GAIN_STEPS
        .iter()
        .position(|g| g.bnc_full_scale() >= raw_bnc_peak_abs * 1.18)
        .unwrap_or(GAIN_STEPS.len() - 1)
}

fn pick_sw_ac_vdiv(vpp: f64, gain_idx: usize, attn: f64) -> f64 {
    let lsb_volts = attn / GAIN_STEPS[gain_idx.min(GAIN_STEPS.len() - 1)].voltage_scale;
    let min_vdiv = (0.45 * lsb_volts).max(0.005 * attn);
    let target = (vpp / 3.8).max(min_vdiv);
    SW_AC_VDIV_STEPS
        .iter()
        .copied()
        .find(|&step| step >= target)
        .unwrap_or_else(|| *SW_AC_VDIV_STEPS.last().unwrap_or(&50.0))
}

fn auto_range_channel(cfg: &mut ScopeConfig, ch: usize, frame: &ScopeFrame, force: bool) -> bool {
    let m = frame.measurements[ch];
    if !cfg.channels[ch].enabled || !m.valid {
        return false;
    }

    let mut changed = false;
    let attn = cfg.channels[ch].probe_attn;

    if m.clipped {
        let next_idx = step_gain_down_on_clip(cfg.channels[ch].gain_index);
        if next_idx != cfg.channels[ch].gain_index {
            cfg.channels[ch].gain_index = next_idx;
            changed = true;
        }
        if cfg.channels[ch].sw_ac_coupling && cfg.channels[ch].sw_ac_v_per_div.is_some() {
            cfg.channels[ch].sw_ac_v_per_div = None;
            changed = true;
        }
    } else {
        let min_safe_idx = min_unclipped_gain_index(m.raw_bnc_peak_abs);

        if cfg.channels[ch].sw_ac_coupling {
            if cfg.channels[ch].gain_index != min_safe_idx {
                cfg.channels[ch].gain_index = min_safe_idx;
                changed = true;
            }
            let desired_vdiv = pick_sw_ac_vdiv(m.vpp, cfg.channels[ch].gain_index, attn);
            let cur_disp = cfg.channels[ch].display_v_per_div();
            let occ = m.vpp / cur_disp;
            if force || cfg.channels[ch].sw_ac_v_per_div.is_none() || occ > 6.5 || occ < 1.2 {
                if cfg.channels[ch].sw_ac_v_per_div != Some(desired_vdiv) {
                    cfg.channels[ch].sw_ac_v_per_div = Some(desired_vdiv);
                    changed = true;
                }
            }
        } else {
            if cfg.channels[ch].sw_ac_v_per_div.is_some() {
                cfg.channels[ch].sw_ac_v_per_div = None;
                changed = true;
            }
            let vpp = m.vpp.max(0.02);
            let target_v_div = (vpp / 4.2).max(m.vmean.abs() / 3.2);
            let fit_idx = GAIN_STEPS
                .iter()
                .position(|g| g.v_per_div * attn >= target_v_div)
                .unwrap_or(GAIN_STEPS.len() - 1);
            let best_idx = fit_idx.max(min_safe_idx);

            let cur_vdiv = cfg.channels[ch].effective_v_per_div();
            let divs_occupied = vpp / cur_vdiv;
            let dc_divs = m.vmean.abs() / cur_vdiv;

            if force
                || cfg.channels[ch].gain_index < min_safe_idx
                || divs_occupied > 6.8
                || dc_divs > 3.5
                || (divs_occupied < 1.4 && best_idx < cfg.channels[ch].gain_index)
            {
                if best_idx != cfg.channels[ch].gain_index {
                    cfg.channels[ch].gain_index = best_idx;
                    changed = true;
                }
            }
        }
    }

    let v_div = cfg.channels[ch].display_v_per_div();
    let center_mean = if cfg.channels[ch].sw_ac_coupling {
        0.0
    } else {
        m.vmean
    };
    let desired_off = if cfg.channels[0].enabled
        && cfg.channels[1].enabled
        && cfg.app_mode == AppMode::Scope
    {
        let lane = if ch == 0 { 1.6 } else { -1.6 };
        (lane - center_mean / v_div).clamp(-3.2, 3.2)
    } else {
        (-center_mean / v_div).clamp(-3.2, 3.2)
    };
    let rounded_off = (desired_off * 10.0).round() / 10.0;
    if force || (rounded_off - cfg.channels[ch].offset_divs).abs() > 0.35 {
        if (rounded_off - cfg.channels[ch].offset_divs).abs() > 1e-6 {
            cfg.channels[ch].offset_divs = rounded_off;
            changed = true;
        }
    }

    changed
}

fn select_primary_channel(cfg: &ScopeConfig, frame: &ScopeFrame) -> Option<usize> {
    let mut fallback = None;
    for ch in 0..2 {
        let m = frame.measurements[ch];
        if cfg.channels[ch].enabled && m.valid {
            if fallback.is_none() {
                fallback = Some(ch);
            }
            if !m.clipped && m.vpp > 1e-4 {
                return Some(ch);
            }
        }
    }
    fallback
}

fn apply_auto_common(cfg: &mut ScopeConfig, frame: &ScopeFrame, force: bool) -> bool {
    let mut changed = false;

    for ch in 0..2 {
        changed |= auto_range_channel(cfg, ch, frame, force);
    }

    if let Some(ch) = select_primary_channel(cfg, frame) {
        let m = frame.measurements[ch];
        if cfg.trigger.source != ch {
            cfg.trigger.source = ch;
            changed = true;
        }
        let target_lvl = if cfg.channels[ch].sw_ac_coupling {
            0.0
        } else {
            0.5 * (m.vmin + m.vmax)
        };
        let threshold = cfg.channels[ch].display_v_per_div() * 0.15;
        if force || (target_lvl - cfg.trigger.level_volts).abs() > threshold {
            if (target_lvl - cfg.trigger.level_volts).abs() > 1e-9 {
                cfg.trigger.level_volts = target_lvl;
                changed = true;
            }
        }
        if force && cfg.trigger.mode == TriggerMode::Roll {
            cfg.trigger.mode = TriggerMode::Auto;
            changed = true;
        }
        if let Some(freq) = m.freq_hz {
            if freq > 0.5 {
                let cycles_on_screen = cfg.screen_duration() * freq;
                if force || !(1.5..=12.0).contains(&cycles_on_screen) {
                    let desired_t_div = (3.5 / freq) / 10.0;
                    let tb_idx = TIMEBASES
                        .iter()
                        .position(|&tb| tb >= desired_t_div)
                        .unwrap_or(TIMEBASES.len() - 1);
                    if tb_idx != cfg.timebase_index {
                        cfg.timebase_index = tb_idx;
                        changed = true;
                    }
                }
            }
        }
    }
    let _ = step_sw_ac_vdiv;
    changed
}

fn apply_smart_auto(cfg: &mut ScopeConfig, frame: &ScopeFrame) -> bool {
    apply_auto_common(cfg, frame, false)
}

fn apply_auto_setup_force(cfg: &mut ScopeConfig, frame: &ScopeFrame) {
    let _ = apply_auto_common(cfg, frame, true);
}

/// Continuously & cleanly locks both Vertical V/div and Horizontal T/div to exact MPM-detected periodic signals.
pub fn apply_periodic_sync(cfg: &mut ScopeConfig, frame: &ScopeFrame, force: bool) -> bool {
    let mut changed = false;

    // 1. Always protect against ADC hardware clipping first
    for ch in 0..2 {
        let m = frame.measurements[ch];
        if cfg.channels[ch].enabled && m.valid && m.clipped {
            let next_idx = step_gain_down_on_clip(cfg.channels[ch].gain_index);
            if next_idx != cfg.channels[ch].gain_index {
                cfg.channels[ch].gain_index = next_idx;
                changed = true;
            }
            cfg.channels[ch].sync_v_per_div = None;
        }
    }

    // 2. Only adjust T/div and exact V/div zoom when MPM confirms true periodicity
    if !frame.periodicity.is_periodic {
        return changed;
    }
    let Some(freq) = frame.periodicity.freq_hz else {
        return changed;
    };
    if !freq.is_finite() || freq <= 0.5 {
        return changed;
    }

    // Horizontal T-Sync: exact span framing 4 full cycles across the 10-div grid (2 for very slow waves)
    let target_cycles = if freq < 20.0 { 2.0 } else { 4.0 };
    let max_tb = *TIMEBASES.last().unwrap_or(&0.5);
    let desired_t_div = ((target_cycles / freq) / DIVS_TIME).clamp(TIMEBASES[0], max_tb);
    let t_changed = match cfg.sync_time_per_div {
        Some(prev) if prev > 0.0 => ((desired_t_div - prev).abs() / prev) > 0.03,
        _ => true,
    };
    if force || t_changed {
        if cfg.sync_time_per_div != Some(desired_t_div) {
            cfg.sync_time_per_div = Some(desired_t_div);
            changed = true;
        }
    }
    let enclosing_tb = TIMEBASES
        .iter()
        .position(|&tb| tb >= desired_t_div)
        .unwrap_or(TIMEBASES.len() - 1);
    if cfg.timebase_index != enclosing_tb {
        cfg.timebase_index = enclosing_tb;
        changed = true;
    }

    // Vertical V-Sync: frame signal cleanly to ~65% height without clipping ADC
    let dual_scope =
        cfg.channels[0].enabled && cfg.channels[1].enabled && cfg.app_mode == AppMode::Scope && !cfg.diff_hum_cancel;
    for ch in 0..2 {
        let m = frame.measurements[ch];
        if !cfg.channels[ch].enabled || !m.valid || m.clipped {
            continue;
        }
        let attn = cfg.channels[ch].probe_attn;
        let min_safe_idx = min_unclipped_gain_index(m.raw_bnc_peak_abs);
        if cfg.channels[ch].gain_index != min_safe_idx {
            cfg.channels[ch].gain_index = min_safe_idx;
            changed = true;
        }

        let body_vpp = m.vpp_p98.max(m.vpp * 0.75).max(1e-3);
        let lsb_volts = attn / GAIN_STEPS[cfg.channels[ch].gain_index.min(GAIN_STEPS.len() - 1)].voltage_scale;
        let min_vdiv = (0.45 * lsb_volts).max(0.005 * attn);
        let mut desired_vdiv = (body_vpp / 5.2).max(min_vdiv);
        if m.vpp / desired_vdiv > 7.2 {
            desired_vdiv = (m.vpp / 6.8).max(min_vdiv);
        }

        let v_changed = match cfg.channels[ch].sync_v_per_div {
            Some(prev) if prev > 0.0 => ((desired_vdiv - prev).abs() / prev) > 0.04,
            _ => true,
        };
        if force || v_changed {
            cfg.channels[ch].sync_v_per_div = Some(desired_vdiv);
            changed = true;
        }

        let center = if cfg.channels[ch].sw_ac_coupling {
            0.0
        } else {
            0.5 * (m.vmin + m.vmax)
        };
        let lane = if dual_scope {
            if ch == 0 { 1.8 } else { -1.8 }
        } else {
            0.0
        };
        let desired_off = (lane - center / desired_vdiv).clamp(-3.2, 3.2);
        let rounded_off = (desired_off * 20.0).round() / 20.0;
        if force || (rounded_off - cfg.channels[ch].offset_divs).abs() > 0.15 {
            if (rounded_off - cfg.channels[ch].offset_divs).abs() > 1e-6 {
                cfg.channels[ch].offset_divs = rounded_off;
                changed = true;
            }
        }
    }

    if cfg.diff_hum_cancel && frame.measurements[2].valid {
        let dm = frame.measurements[2];
        let body = dm.vpp_p98.max(dm.vpp * 0.8).max(1e-3);
        let dv = (body / 5.2).max(0.005 * cfg.channels[0].probe_attn);
        if (cfg.math.v_per_div - dv).abs() / cfg.math.v_per_div.max(1e-6) > 0.05 {
            cfg.math.v_per_div = dv;
            changed = true;
        }
    }

    // Trigger lock to periodic source midpoint
    let p_ch = frame.periodicity.channel.min(1);
    if cfg.channels[p_ch].enabled {
        if cfg.trigger.source != p_ch {
            cfg.trigger.source = p_ch;
            changed = true;
        }
        if cfg.trigger.mode == TriggerMode::Roll {
            cfg.trigger.mode = TriggerMode::Auto;
            changed = true;
        }
        let pm = frame.measurements[p_ch];
        if pm.valid {
            let target_lvl = if cfg.channels[p_ch].sw_ac_coupling {
                0.0
            } else {
                0.5 * (pm.vmin + pm.vmax)
            };
            let vdiv = cfg.channels[p_ch].display_v_per_div();
            if force || (target_lvl - cfg.trigger.level_volts).abs() > vdiv * 0.12 {
                if (target_lvl - cfg.trigger.level_volts).abs() > 1e-9 {
                    cfg.trigger.level_volts = target_lvl;
                    changed = true;
                }
            }
        }
        if force && (cfg.trigger.position_frac - 0.2).abs() > 1e-6 {
            cfg.trigger.position_frac = 0.2;
            changed = true;
        }
    }

    changed
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::{ChannelMeasurements, DisplayTrace, PeriodicityInfo};

    fn dummy_frame(ch0_meas: ChannelMeasurements) -> ScopeFrame {
        ScopeFrame {
            seq: 1,
            display_traces: [
                DisplayTrace::default(),
                DisplayTrace::default(),
                DisplayTrace::default(),
            ],
            hw_sample_rate: 15_000_000.0,
            effective_sample_rate: 15_000_000.0,
            decimation: 1,
            raw_mb_per_sec: 30.0,
            trigger_index_frac: 0.0,
            triggered: false,
            trigger_badge: TriggerStatusBadge::Free,
            measurements: [
                ch0_meas,
                ChannelMeasurements::default(),
                ChannelMeasurements::default(),
            ],
            fft: None,
            wfms_per_sec: 60.0,
            overlay_wfms: 1,
            clipped_mask: if ch0_meas.clipped { 1 } else { 0 },
            hw_status: HardwareStatus::default(),
            single_fired: false,
            periodicity: PeriodicityInfo::default(),
            ets_active: false,
            ets_rate_hz: 0.0,
            power: None,
        }
    }

    #[test]
    fn smart_auto_backs_off_gain_when_clipped() {
        let mut cfg = ScopeConfig::default();
        cfg.channels[0].gain_index = 0;
        cfg.channels[1].enabled = false;

        let clipped_meas = ChannelMeasurements {
            valid: true,
            vmin: 0.508,
            vmax: 0.508,
            vpp: 0.0,
            vpp_p98: 0.0,
            vmean: 0.508,
            vrms: 0.508,
            vac_rms: 0.0,
            raw_bnc_peak_abs: 0.508,
            freq_hz: None,
            period_s: None,
            duty_pct: None,
            clipped: true,
        };
        let frame = dummy_frame(clipped_meas);

        assert!(apply_smart_auto(&mut cfg, &frame));
        assert_eq!(cfg.channels[0].gain_index, 3);
        assert!(apply_smart_auto(&mut cfg, &frame));
        assert_eq!(cfg.channels[0].gain_index, 4);
        assert!(apply_smart_auto(&mut cfg, &frame));
        assert_eq!(cfg.channels[0].gain_index, 5);
        assert!(apply_smart_auto(&mut cfg, &frame));
        assert_eq!(cfg.channels[0].gain_index, 7);
    }

    #[test]
    fn smart_auto_handles_12v_rail_on_10x_probe_scope_and_power_line() {
        let meas_12v_10x = ChannelMeasurements {
            valid: true,
            vmin: 11.925,
            vmax: 12.075,
            vpp: 0.15,
            vpp_p98: 0.145,
            vmean: 12.0,
            vrms: 12.0,
            vac_rms: 0.053,
            raw_bnc_peak_abs: 1.21,
            freq_hz: Some(120_000.0),
            period_s: Some(1.0 / 120_000.0),
            duty_pct: Some(50.0),
            clipped: false,
        };
        let frame = dummy_frame(meas_12v_10x);

        // 1. Scope mode (DC) with CH1 only at 10x probe
        let mut cfg_scope = ScopeConfig::default();
        cfg_scope.channels[0].probe_attn = 10.0;
        cfg_scope.channels[0].gain_index = 5;
        cfg_scope.channels[1].enabled = false;
        apply_smart_auto(&mut cfg_scope, &frame);
        assert_eq!(cfg_scope.channels[0].gain_index, 4);
        assert_eq!(GAIN_STEPS[cfg_scope.channels[0].gain_index].hw_gain, 2);
        assert!((cfg_scope.channels[0].offset_divs - (-2.4)).abs() < 0.15);

        // 2. Power Line mode (SW-AC) zooms onto ripple without clipping ADC
        let mut cfg_power = ScopeConfig::default();
        cfg_power.app_mode = AppMode::PowerLine;
        cfg_power.channels[0].probe_attn = 10.0;
        cfg_power.channels[0].sw_ac_coupling = true;
        cfg_power.channels[1].enabled = false;
        apply_smart_auto(&mut cfg_power, &frame);
        assert_eq!(cfg_power.channels[0].gain_index, 4);
        assert_eq!(GAIN_STEPS[cfg_power.channels[0].gain_index].hw_gain, 2);
        assert!(cfg_power.channels[0].display_v_per_div() <= 0.1 + 1e-9);
    }

    #[test]
    fn byte_ring_wraparound_and_tail_copy_exact() {
        let mut ring = ByteRing::new(16);
        let p1: Vec<u8> = (0u8..10).collect();
        let p2: Vec<u8> = (10u8..22).collect();
        ring.push_slice(&p1);
        ring.push_slice(&p2); // wraps around 16-byte buffer
        let mut out = Vec::new();
        ring.copy_tail_into(12, &mut out);
        assert_eq!(out, (10u8..22).collect::<Vec<u8>>());

        // Overwrite > cap keeps exact last 16 bytes
        let big: Vec<u8> = (100u8..140).collect();
        ring.push_slice(&big);
        ring.copy_tail_into(16, &mut out);
        assert_eq!(out, (124u8..140).collect::<Vec<u8>>());
    }

    #[test]
    fn u32_decimation_preserves_min_max_mean_and_clip() {
        let mut ingest = StreamIngestor::new();
        ingest.reset(1, 100);
        let mut bytes = vec![128u8; 100];
        bytes[37] = 255; // single spike hits clip + max
        bytes[82] = 10;  // min
        ingest.push_bytes(&bytes);
        let mut raw = Vec::new();
        let mut dec = Vec::new();
        let mut fft = Vec::new();
        let (_, d) = ingest.snapshot_window(10, &mut raw, &mut dec, &mut fft);
        assert_eq!(d, 100);
        assert_eq!(dec.len(), 1);
        assert_eq!(dec[0].min[0], 10);
        assert_eq!(dec[0].max[0], 255);
        assert_eq!(dec[0].clipped, 1);
        let expected_sum: u32 = 98 * 128 + 255 + 10;
        assert_eq!(dec[0].sum[0], expected_sum);
    }

    #[test]
    fn end_to_end_pipeline_smoke_all_modes_and_48m_burst() {
        use crate::config::{FftSpan, SampleRateMode};

        let mut demo = DemoGenerator::new();
        let cal = CalibrationData::default();
        let mut ingest = StreamIngestor::new();
        let mut dsp = DspEngine::new();
        let mut raw = Vec::new();
        let mut dec = Vec::new();
        let mut fft = Vec::new();

        // 1. Default CleanMax mode @ 12 MS/s dual-channel (1 kHz sine + 500 Hz square)
        let mut cfg = ScopeConfig::default();
        cfg.timebase_index = 11; // 200 us/div => 2 ms screen
        let (hw_sr, sample_id) = cfg.hw_sample_rate();
        assert_eq!((hw_sr, sample_id), (12_000_000.0, 12));
        ingest.reset(2, 1);
        for _ in 0..4 {
            let chunk = demo.generate_chunk(cfg.demo_preset, 2, hw_sr, [5, 5], 32_768);
            ingest.push_bytes(chunk);
        }
        let (nch, decim) = ingest.snapshot_window(65_536, &mut raw, &mut dec, &mut fft);
        dsp.decode_raw_window(&raw, nch, hw_sr, [5, 5], &cal, &cfg);
        let scope_frame = dsp.process_prepared(
            &fft,
            nch,
            hw_sr,
            hw_sr,
            decim,
            [5, 5],
            &cal,
            &cfg,
            60.0,
            24.0,
            HardwareStatus::default(),
            false,
        );
        assert!(scope_frame.triggered, "Scope mode must trigger on 1kHz demo");
        assert!(scope_frame.display_traces[0].points_ndc.len() >= 2);
        assert!(scope_frame.display_traces[1].points_ndc.len() >= 2);
        let f0 = scope_frame.measurements[0].freq_hz.unwrap();
        assert!((f0 - 1000.0).abs() < 20.0, "CH1 freq expected ~1kHz, got {f0}");

        // 2. Power Line mode (CleanMax 24 MS/s single-ch Wideband 65k + LowFreq25k + PeakDetect + SW-AC)
        cfg.app_mode = AppMode::PowerLine;
        cfg.fft.enabled = true;
        cfg.fft.span = crate::config::FftSpan::Wideband;
        cfg.channels[0].sw_ac_coupling = true;
        cfg.channels[1].enabled = false;
        let (hw_sr_1ch, id_1ch) = cfg.hw_sample_rate();
        assert_eq!((hw_sr_1ch, id_1ch), (24_000_000.0, 24));
        ingest.reset(1, 1);
        for _ in 0..4 {
            let chunk = demo.generate_chunk(DemoPreset::PsuRippleSpikes, 1, hw_sr_1ch, [0, 0], 32_768);
            ingest.push_bytes(chunk);
        }
        let (nch, decim) = ingest.snapshot_window(65_536, &mut raw, &mut dec, &mut fft);
        dsp.decode_raw_window(&raw, nch, hw_sr_1ch, [0, 0], &cal, &cfg);
        let pl_wide = dsp.process_prepared(
            &fft,
            nch,
            hw_sr_1ch,
            hw_sr_1ch,
            decim,
            [0, 0],
            &cal,
            &cfg,
            60.0,
            30.0,
            HardwareStatus::default(),
            false,
        );
        let fft_wide = pl_wide.fft.expect("Power Line wideband FFT present");
        let near_fund_or_2h = (fft_wide.peak_freq_hz - 120_000.0).abs() < 800.0
            || (fft_wide.peak_freq_hz - 240_000.0).abs() < 800.0;
        assert!(
            near_fund_or_2h,
            "Wideband FFT peak expected ~120 kHz switching freq (or 240 kHz bipolar-spike 2nd harmonic), got {}",
            fft_wide.peak_freq_hz
        );

        // Switch span to LowFreq25k
        cfg.fft.span = FftSpan::LowFreq25k;
        dsp.reset_fft();
        ingest.reset(1, 1);
        for _ in 0..4 {
            let chunk = demo.generate_chunk(DemoPreset::CalAndSquare, 1, hw_sr_1ch, [5, 5], 65_536);
            ingest.push_bytes(chunk);
        }
        let (nch, decim) = ingest.snapshot_window(65_536, &mut raw, &mut dec, &mut fft);
        dsp.decode_raw_window(&raw, nch, hw_sr_1ch, [5, 5], &cal, &cfg);
        let pl_low = dsp.process_prepared(
            &fft,
            nch,
            hw_sr_1ch,
            hw_sr_1ch,
            decim,
            [5, 5],
            &cal,
            &cfg,
            60.0,
            30.0,
            HardwareStatus::default(),
            false,
        );
        let fft_low = pl_low.fft.expect("LowFreq25k FFT present");
        assert!(
            (fft_low.peak_freq_hz - 1000.0).abs() < 60.0,
            "LowFreq25k FFT peak expected ~1 kHz, got {}",
            fft_low.peak_freq_hz
        );

        // 3. 48M Burst mode (CH1 only)
        cfg.app_mode = AppMode::Scope;
        cfg.sample_rate_mode = SampleRateMode::Burst48M;
        cfg.timebase_index = 2; // 200 ns/div
        cfg.channels[0].sw_ac_coupling = false;
        let (sr_48, id_48) = cfg.hw_sample_rate();
        assert_eq!((sr_48, id_48), (48_000_000.0, 48));
        ingest.reset(1, 1);
        let burst = demo.generate_chunk(DemoPreset::CalAndSquare, 1, sr_48, [5, 5], 6_144);
        ingest.replace_burst_bytes(burst);
        let (nch, decim) = ingest.snapshot_window(6_144, &mut raw, &mut dec, &mut fft);
        dsp.decode_raw_window(&raw, nch, sr_48, [5, 5], &cal, &cfg);
        let f_48 = dsp.process_prepared(
            &fft,
            nch,
            sr_48,
            sr_48,
            decim,
            [5, 5],
            &cal,
            &cfg,
            60.0,
            48.0,
            HardwareStatus::default(),
            false,
        );
        assert_eq!(f_48.hw_sample_rate, 48_000_000.0);
        assert!(f_48.display_traces[0].points_ndc.len() >= 2);
    }

    #[test]
    fn periodic_sync_frames_4_cycles_and_65pct_height_without_clipping() {
        let mut cfg = ScopeConfig::default();
        cfg.periodic_sync = true;
        cfg.smart_auto = false;
        cfg.channels[1].enabled = false;

        let m = ChannelMeasurements {
            valid: true,
            vmin: 0.5,
            vmax: 2.5,
            vpp: 2.0,
            vpp_p98: 1.98,
            vmean: 1.5,
            vrms: 1.66,
            vac_rms: 0.707,
            raw_bnc_peak_abs: 2.5,
            freq_hz: Some(3_700.0),
            period_s: Some(1.0 / 3_700.0),
            duty_pct: Some(50.0),
            clipped: false,
        };
        let mut frame = dummy_frame(m);
        frame.periodicity = PeriodicityInfo {
            is_periodic: true,
            freq_hz: Some(3_700.0),
            period_s: Some(1.0 / 3_700.0),
            clarity: 0.96,
            channel: 0,
        };

        assert!(apply_periodic_sync(&mut cfg, &frame, true));
        let cycles = cfg.screen_duration() * 3_700.0;
        assert!(
            (cycles - 4.0).abs() < 0.05,
            "expected exact 4.0 cycles on screen, got {cycles:.3}"
        );
        let height_divs = m.vpp / cfg.channels[0].display_v_per_div();
        assert!(
            (4.5..=6.2).contains(&height_divs),
            "expected ~5.2 divs vertical fill (~65% of 8 divs), got {height_divs:.2}"
        );
        assert_eq!(GAIN_STEPS[cfg.channels[0].gain_index].hw_gain, 1);
    }

    #[test]
    fn periodic_sync_ignores_aperiodic_noise_without_thrashing() {
        let mut cfg = ScopeConfig::default();
        cfg.periodic_sync = true;
        cfg.smart_auto = false;
        cfg.timebase_index = 11;
        cfg.channels[0].gain_index = 5;

        let m = ChannelMeasurements {
            valid: true,
            vmin: -0.4,
            vmax: 0.4,
            vpp: 0.8,
            vpp_p98: 0.55,
            vmean: 0.0,
            vrms: 0.15,
            vac_rms: 0.15,
            raw_bnc_peak_abs: 0.4,
            freq_hz: None,
            period_s: None,
            duty_pct: None,
            clipped: false,
        };
        let mut frame = dummy_frame(m);
        frame.periodicity = PeriodicityInfo {
            is_periodic: false,
            freq_hz: None,
            period_s: None,
            clarity: 0.21,
            channel: 0,
        };

        assert!(!apply_periodic_sync(&mut cfg, &frame, true));
        assert_eq!(cfg.timebase_index, 11);
        assert!(cfg.sync_time_per_div.is_none());
        assert!(cfg.channels[0].sync_v_per_div.is_none());
    }
}
