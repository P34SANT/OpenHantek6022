pub mod ets;
pub mod fft;
pub mod filter;
pub mod measurements;
pub mod periodicity;
pub mod power;
pub mod trigger;

use crate::config::{
    AcqMode, AppMode, CalibrationData, ChannelMeasurements, DisplayTrace, FftSpan, FrameAvg,
    HardwareStatus, MathMode, PeriodicityInfo, ScopeConfig, ScopeFrame, TriggerMode,
    TriggerStatusBadge, GAIN_STEPS,
};
use ets::{refine_trigger_lanczos4, EtsAccumulator, EtsKey};
use fft::FftProcessor;
use filter::KaiserFilter;
use measurements::compute_measurements;
use periodicity::PeriodicityDetector;
use power::PowerAnalyzer;
use std::io::Write;
use trigger::{find_trigger, TriggerResult};

#[derive(Clone, Default)]
pub struct ChannelInput {
    pub avg_volts: Vec<f32>,
    pub min_volts: Vec<f32>,
    pub max_volts: Vec<f32>,
    pub raw_dc_mean: f64,
    pub raw_bnc_peak_abs: f64,
    pub clipped: bool,
}

impl ChannelInput {
    pub fn clear(&mut self) {
        self.avg_volts.clear();
        self.min_volts.clear();
        self.max_volts.clear();
        self.raw_dc_mean = 0.0;
        self.raw_bnc_peak_abs = 0.0;
        self.clipped = false;
    }
}

/// Precomputes 256-entry voltage and raw BNC |V| lookup tables for an 8-bit ADC channel.
pub fn build_channel_luts(
    cal_off: f64,
    bnc_factor: f64,
    probe_attn: f64,
) -> ([f32; 256], [f32; 256]) {
    let mut volt_lut = [0.0f32; 256];
    let mut bnc_abs_lut = [0.0f32; 256];
    let factor = bnc_factor * probe_attn;
    for b in 0..256usize {
        let centered = (b as f64) - cal_off;
        volt_lut[b] = (centered * factor) as f32;
        bnc_abs_lut[b] = (centered * bnc_factor).abs() as f32;
    }
    (volt_lut, bnc_abs_lut)
}

#[inline]
pub fn lanczos4_eval(samples: &[f32], x: f64) -> f32 {
    if samples.is_empty() {
        return 0.0;
    }
    let last = (samples.len() - 1) as isize;
    let center = x.floor() as isize;
    let a = 4.0f64;
    let mut sum = 0.0f64;
    let mut w_sum = 0.0f64;

    for j in (center - 3)..=(center + 4) {
        let t = x - (j as f64);
        let w = if t.abs() < 1e-9 {
            1.0
        } else if t.abs() >= a {
            0.0
        } else {
            let pit = std::f64::consts::PI * t;
            let pit_a = pit / a;
            (pit.sin() / pit) * (pit_a.sin() / pit_a)
        };
        let idx = j.clamp(0, last) as usize;
        sum += f64::from(samples[idx]) * w;
        w_sum += w;
    }

    if w_sum.abs() > 1e-12 {
        (sum / w_sum) as f32
    } else {
        samples[center.clamp(0, last) as usize]
    }
}

fn extract_aligned_window(
    samples: &[f32],
    start_f: f64,
    step: f64,
    out_len: usize,
    out: &mut Vec<f32>,
) {
    out.clear();
    if samples.is_empty() || out_len == 0 {
        return;
    }
    out.reserve(out_len);
    let max_idx = (samples.len() - 1) as f64;
    for k in 0..out_len {
        let pos = (start_f + (k as f64) * step).clamp(0.0, max_idx);
        let i0 = pos.floor() as usize;
        let i1 = (i0 + 1).min(samples.len() - 1);
        let frac = (pos - (i0 as f64)) as f32;
        let v0 = samples[i0];
        let v1 = samples[i1];
        out.push(v0 + (v1 - v0) * frac);
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
struct AvgKey {
    timebase_index: usize,
    hw_sr_bits: u64,
    gains: [usize; 2],
    sw_ac: [bool; 2],
    trig_ch: usize,
    trig_slope: u8,
    trig_pos_bits: u64,
    acq_mode: u8,
}

pub struct DspEngine {
    ch: [ChannelInput; 2],
    math_volts: Vec<f32>,
    fft_tail_volts: Vec<f32>,
    fft_low_volts: Vec<f32>,
    hires_tmp: Vec<f32>,
    aligned_tmp: Vec<f32>,
    ets_out_tmp: [Vec<f32>; 2],
    kaiser: [KaiserFilter; 2],
    ets: EtsAccumulator,
    periodicity: PeriodicityDetector,
    power: PowerAnalyzer,
    fft: FftProcessor,
    alternating_rising: bool,
    seq: u64,

    // Trigger-aligned coherent frame averaging state (per channel)
    avg_buf: [Vec<f32>; 2],
    avg_frames: usize,
    last_avg_key: Option<AvgKey>,

    // Held trigger state for Normal / Single
    held_ch: [ChannelInput; 2],
    held_math: Vec<f32>,
    held_trig_idx: f64,
    held_eff_sr: f64,
    held_meas: [ChannelMeasurements; 3],
    held_clipped: u8,
}

impl DspEngine {
    pub fn new() -> Self {
        Self {
            ch: [ChannelInput::default(), ChannelInput::default()],
            math_volts: Vec::with_capacity(32_000),
            fft_tail_volts: Vec::with_capacity(131_072),
            fft_low_volts: Vec::with_capacity(16_384),
            hires_tmp: Vec::with_capacity(65_536),
            aligned_tmp: Vec::with_capacity(4096),
            ets_out_tmp: [Vec::with_capacity(4096), Vec::with_capacity(4096)],
            kaiser: [KaiserFilter::new(), KaiserFilter::new()],
            ets: EtsAccumulator::new(),
            periodicity: PeriodicityDetector::new(),
            power: PowerAnalyzer::new(),
            fft: FftProcessor::new(),
            alternating_rising: true,
            seq: 1,
            avg_buf: [Vec::new(), Vec::new()],
            avg_frames: 0,
            last_avg_key: None,
            held_ch: [ChannelInput::default(), ChannelInput::default()],
            held_math: Vec::new(),
            held_trig_idx: 0.0,
            held_eff_sr: 0.0,
            held_meas: [ChannelMeasurements::default(); 3],
            held_clipped: 0,
        }
    }

    pub fn clear_history(&mut self) {
        self.held_ch[0].clear();
        self.held_ch[1].clear();
        self.held_math.clear();
        self.held_trig_idx = 0.0;
        self.avg_buf[0].clear();
        self.avg_buf[1].clear();
        self.avg_frames = 0;
        self.last_avg_key = None;
        self.ets.reset();
        self.fft.reset_avg();
    }

    pub fn reset_fft(&mut self) {
        self.fft.reset_avg();
    }

    pub fn start_fft_tare(&mut self) {
        self.fft.start_tare(16);
    }

    pub fn clear_fft_tare(&mut self) {
        self.fft.clear_tare();
    }

    pub fn take_tare_finished(&mut self) -> bool {
        self.fft.take_tare_finished()
    }

    pub fn clear_power_log(&mut self) {
        self.power.clear();
    }

    pub fn write_power_csv(&self, path: &std::path::Path) -> Result<usize, String> {
        self.power.write_trend_csv(path)
    }

    /// Writes the most recently held/live capture directly to CSV without per-frame heap clones.
    pub fn write_csv_snapshot(
        &self,
        path: &std::path::Path,
        hw_sr: f64,
        eff_sr: f64,
        prefer_held: bool,
    ) -> Result<usize, String> {
        let (ch0, ch1, math) = if prefer_held && !self.held_ch[0].avg_volts.is_empty() {
            (&self.held_ch[0].avg_volts, &self.held_ch[1].avg_volts, &self.held_math)
        } else {
            (&self.ch[0].avg_volts, &self.ch[1].avg_volts, &self.math_volts)
        };
        let len = ch0.len().max(ch1.len()).max(math.len());
        if len == 0 {
            return Err("No captured waveform samples available".to_string());
        }
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                let _ = std::fs::create_dir_all(parent);
            }
        }
        let mut file = std::fs::File::create(path).map_err(|e| format!("Export failed: {e}"))?;
        let _ = writeln!(file, "# hw_sample_rate_hz={hw_sr}");
        let _ = writeln!(file, "# effective_sample_rate_hz={eff_sr}");
        let _ = writeln!(file, "index,time_s,ch1_v,ch2_v,math_v");
        let dt = 1.0 / eff_sr.max(1.0);
        for i in 0..len {
            let t = (i as f64) * dt;
            let c1 = ch0.get(i).copied().unwrap_or(0.0);
            let c2 = ch1.get(i).copied().unwrap_or(0.0);
            let cm = math.get(i).copied().unwrap_or(0.0);
            let _ = writeln!(file, "{i},{t:.9},{c1:.6},{c2:.6},{cm:.6}");
        }
        Ok(len)
    }

    /// Converts interleaved raw bytes directly into volts for a single channel at decimation == 1 using a 256-entry LUT.
    pub fn decode_raw_window(
        &mut self,
        raw: &[u8],
        num_channels: usize,
        hw_sample_rate: f64,
        gain_indices: [usize; 2],
        cal: &CalibrationData,
        cfg: &ScopeConfig,
    ) {
        let num_channels = num_channels.clamp(1, 2);
        let frames = raw.len() / num_channels;
        let high_speed = hw_sample_rate >= 30e6;

        for ch in 0..2 {
            self.ch[ch].clear();
            if ch >= num_channels || !cfg.channels[ch].enabled || frames == 0 {
                continue;
            }
            let g_idx = gain_indices[ch].min(GAIN_STEPS.len() - 1);
            let v_scale = GAIN_STEPS[g_idx].voltage_scale;
            let cal_off = cal.effective_offset(g_idx, ch, high_speed);
            let cal_gain = cal.channel_gain(g_idx, ch) * cal.gain_corr[g_idx][ch];
            let sign = if cfg.channels[ch].inverted { -1.0 } else { 1.0 };
            let bnc_factor = (sign * cal_gain) / v_scale;
            let eff_attn = cal.effective_probe_attn(ch, cfg.channels[ch].probe_attn);
            let (volt_lut, bnc_abs_lut) = build_channel_luts(cal_off, bnc_factor, eff_attn);

            let dst = &mut self.ch[ch].avg_volts;
            dst.reserve(frames);
            let mut sum = 0.0f64;
            let mut max_raw_bnc_abs = 0.0f32;
            let mut clipped = false;

            if num_channels == 1 {
                for &b in raw {
                    if b == 0x00 || b == 0xFF {
                        clipped = true;
                    }
                    let bnc_abs = bnc_abs_lut[b as usize];
                    if bnc_abs > max_raw_bnc_abs {
                        max_raw_bnc_abs = bnc_abs;
                    }
                    let v = volt_lut[b as usize];
                    sum += f64::from(v);
                    dst.push(v);
                }
            } else {
                for pair in raw.chunks_exact(2) {
                    let b = pair[ch];
                    if b == 0x00 || b == 0xFF {
                        clipped = true;
                    }
                    let bnc_abs = bnc_abs_lut[b as usize];
                    if bnc_abs > max_raw_bnc_abs {
                        max_raw_bnc_abs = bnc_abs;
                    }
                    let v = volt_lut[b as usize];
                    sum += f64::from(v);
                    dst.push(v);
                }
            }

            let mean = sum / (dst.len().max(1) as f64);
            self.ch[ch].raw_dc_mean = mean;
            self.ch[ch].raw_bnc_peak_abs = f64::from(max_raw_bnc_abs);
            self.ch[ch].clipped = clipped;

            if cfg.channels[ch].sw_ac_coupling {
                let m = mean as f32;
                for v in dst.iter_mut() {
                    *v -= m;
                }
            }
        }
    }

    pub fn channel_input_mut(&mut self, ch: usize) -> &mut ChannelInput {
        &mut self.ch[ch]
    }

    #[allow(clippy::too_many_arguments)]
    pub fn process_prepared(
        &mut self,
        fft_tail_raw: &[u8],
        num_channels: usize,
        hw_sample_rate: f64,
        eff_sample_rate: f64,
        decimation: usize,
        gain_indices: [usize; 2],
        cal: &CalibrationData,
        cfg: &ScopeConfig,
        wfms_per_sec: f32,
        raw_mb_per_sec: f32,
        hw_status: HardwareStatus,
        single_armed: bool,
    ) -> ScopeFrame {
        let roll = cfg.trigger.mode == TriggerMode::Roll;
        let trig_ch = cfg.trigger.source.min(1);
        let mut work_sr = eff_sample_rate.max(1.0);

        // 0. Fast/Mid-timebase Hi-Res boxcar bit enrichment when multiple samples map to one screen column
        if cfg.acq_mode == AcqMode::HiRes && decimation == 1 {
            let boxcar_k = ((cfg.screen_duration() * work_sr) / 1800.0).floor() as usize;
            if boxcar_k >= 4 {
                let k = boxcar_k.min(64);
                let inv_k = 1.0f32 / (k as f32);
                for ch in 0..2 {
                    if self.ch[ch].avg_volts.len() >= k * 16 {
                        self.hires_tmp.clear();
                        self.hires_tmp
                            .reserve(self.ch[ch].avg_volts.len() / k);
                        for blk in self.ch[ch].avg_volts.chunks_exact(k) {
                            let s: f32 = blk.iter().copied().sum();
                            self.hires_tmp.push(s * inv_k);
                        }
                        self.ch[ch].avg_volts.clear();
                        self.ch[ch].avg_volts.extend_from_slice(&self.hires_tmp);
                    }
                }
                work_sr /= k as f64;
            }
        }

        // 0b. Zero-phase Kaiser-Bessel FIR "ERES" bandwidth limit
        if let Some(cutoff) = cfg.bw_limit.cutoff_hz() {
            for ch in 0..2 {
                if !self.ch[ch].avg_volts.is_empty() {
                    self.kaiser[ch].apply_in_place(&mut self.ch[ch].avg_volts, cutoff, work_sr);
                    self.ch[ch].min_volts.clear();
                    self.ch[ch].max_volts.clear();
                }
            }
        }

        let display_samples = (cfg.screen_duration() * work_sr).round().max(8.0) as usize;

        // 1. Software trigger search
        let mut trig_res = if roll {
            TriggerResult {
                triggered: false,
                index_frac: 0.0,
                pulse_width_1_s: None,
                pulse_width_2_s: None,
            }
        } else if !self.ch[trig_ch].avg_volts.is_empty() {
            find_trigger(
                &self.ch[trig_ch].avg_volts,
                work_sr,
                display_samples,
                &cfg.trigger,
                cfg.channels[trig_ch].display_v_per_div(),
                &mut self.alternating_rising,
            )
        } else {
            TriggerResult::default()
        };

        // 1b. Lanczos-4 sub-sample trigger refinement for fast-edge Equivalent-Time Sampling
        let ets_eligible = cfg.ets_enabled
            && trig_res.triggered
            && !roll
            && decimation == 1
            && cfg.time_per_div() <= 5e-6;
        if ets_eligible && !self.ch[trig_ch].avg_volts.is_empty() {
            trig_res.index_frac = refine_trigger_lanczos4(
                &self.ch[trig_ch].avg_volts,
                trig_res.index_frac,
                cfg.trigger.level_volts as f32,
            );
        }

        // 2. Coherent Trigger-Aligned Frame Averaging OR 10x Equivalent-Time Sampling (ETS)
        let mut ets_active = false;
        let mut ets_rate_hz = work_sr;
        if ets_eligible {
            let key = EtsKey {
                timebase_bits: cfg.time_per_div().to_bits(),
                hw_sr_bits: hw_sample_rate.to_bits(),
                gains: gain_indices,
                sw_ac: [
                    cfg.channels[0].sw_ac_coupling,
                    cfg.channels[1].sw_ac_coupling,
                ],
                trig_ch,
                trig_slope: cfg.trigger.slope as u8,
                trig_lvl_q: (cfg.trigger.level_volts * 1000.0).round() as i32,
                trig_pos_bits: cfg.trigger.position_frac.to_bits(),
                bw_limit: cfg.bw_limit as u8,
            };
            let (mut out0, mut out1) = {
                let [a, b] = &mut self.ets_out_tmp;
                (std::mem::take(a), std::mem::take(b))
            };
            if let Some((ets_sr, ets_trig_idx)) = self.ets.accumulate_and_reconstruct(
                key,
                &self.ch[0].avg_volts,
                &self.ch[1].avg_volts,
                trig_res.index_frac,
                cfg.trigger.position_frac,
                cfg.screen_duration(),
                work_sr,
                &mut out0,
                &mut out1,
            ) {
                if !out0.is_empty() {
                    self.ch[0].avg_volts.clear();
                    self.ch[0].avg_volts.extend_from_slice(&out0);
                    self.ch[0].min_volts.clear();
                    self.ch[0].max_volts.clear();
                }
                if !out1.is_empty() {
                    self.ch[1].avg_volts.clear();
                    self.ch[1].avg_volts.extend_from_slice(&out1);
                    self.ch[1].min_volts.clear();
                    self.ch[1].max_volts.clear();
                }
                work_sr = ets_sr;
                trig_res.index_frac = ets_trig_idx;
                ets_active = true;
                ets_rate_hz = ets_sr;
            }
            self.ets_out_tmp[0] = out0;
            self.ets_out_tmp[1] = out1;
        } else if cfg.frame_avg != FrameAvg::Off && trig_res.triggered && !roll {
            let key = AvgKey {
                timebase_index: cfg.timebase_index,
                hw_sr_bits: hw_sample_rate.to_bits(),
                gains: [cfg.channels[0].gain_index, cfg.channels[1].gain_index],
                sw_ac: [
                    cfg.channels[0].sw_ac_coupling,
                    cfg.channels[1].sw_ac_coupling,
                ],
                trig_ch,
                trig_slope: cfg.trigger.slope as u8,
                trig_pos_bits: cfg.trigger.position_frac.to_bits(),
                acq_mode: cfg.acq_mode as u8,
            };
            if self.last_avg_key != Some(key) {
                self.avg_buf[0].clear();
                self.avg_buf[1].clear();
                self.avg_frames = 0;
                self.last_avg_key = Some(key);
            }
            self.avg_frames = (self.avg_frames + 1).min(cfg.frame_avg.count());
            let alpha = 1.0f32 / (self.avg_frames as f32);
            let screen_dur = cfg.screen_duration().max(1e-12);
            let total_vis = screen_dur * work_sr;
            let aligned_len = display_samples.clamp(256, 4096);
            let step = total_vis / (aligned_len as f64);
            let start_f = trig_res.index_frac - cfg.trigger.position_frac * total_vis;

            for ch in 0..2 {
                if self.ch[ch].avg_volts.is_empty() {
                    continue;
                }
                extract_aligned_window(
                    &self.ch[ch].avg_volts,
                    start_f,
                    step,
                    aligned_len,
                    &mut self.aligned_tmp,
                );
                if self.avg_buf[ch].len() != aligned_len {
                    self.avg_buf[ch].clear();
                    self.avg_buf[ch].extend_from_slice(&self.aligned_tmp);
                } else {
                    for (acc, &cur) in self.avg_buf[ch].iter_mut().zip(&self.aligned_tmp) {
                        *acc += (cur - *acc) * alpha;
                    }
                }
                self.ch[ch].avg_volts.clear();
                self.ch[ch].avg_volts.extend_from_slice(&self.avg_buf[ch]);
                self.ch[ch].min_volts.clear();
                self.ch[ch].max_volts.clear();
            }

            work_sr = (aligned_len as f64) / screen_dur;
            trig_res.index_frac = (aligned_len as f64) * cfg.trigger.position_frac;
        }

        let display_samples = (cfg.screen_duration() * work_sr).round().max(8.0) as usize;

        // 3. Math Channel
        self.math_volts.clear();
        if cfg.math.mode != MathMode::Off
            && !self.ch[0].avg_volts.is_empty()
            && !self.ch[1].avg_volts.is_empty()
        {
            let len = self.ch[0].avg_volts.len().min(self.ch[1].avg_volts.len());
            self.math_volts.reserve(len);
            let a = &self.ch[0].avg_volts[..len];
            let b = &self.ch[1].avg_volts[..len];
            match cfg.math.mode {
                MathMode::Off => {}
                MathMode::Add => {
                    for i in 0..len {
                        self.math_volts.push(a[i] + b[i]);
                    }
                }
                MathMode::SubCh1Ch2 => {
                    for i in 0..len {
                        self.math_volts.push(a[i] - b[i]);
                    }
                }
                MathMode::SubCh2Ch1 => {
                    for i in 0..len {
                        self.math_volts.push(b[i] - a[i]);
                    }
                }
                MathMode::Mul => {
                    for i in 0..len {
                        self.math_volts.push(a[i] * b[i]);
                    }
                }
            }
        }

        // 3b. Cutting-edge FFT-accelerated MPM / NSDF Periodicity Detector
        let p_ch = if cfg.channels[trig_ch].enabled && !self.ch[trig_ch].avg_volts.is_empty() {
            trig_ch
        } else if cfg.channels[0].enabled && !self.ch[0].avg_volts.is_empty() {
            0
        } else {
            1
        };
        let mut periodicity = if cfg.diff_hum_cancel && !self.math_volts.is_empty() {
            self.periodicity.detect(&self.math_volts, work_sr, 0)
        } else if p_ch < 2 && !self.ch[p_ch].avg_volts.is_empty() {
            self.periodicity.detect(&self.ch[p_ch].avg_volts, work_sr, p_ch)
        } else {
            PeriodicityInfo::default()
        };

        // 4. Welch 50%-Overlapping FFT + Hann IpDFT + Noise-Floor Tare (CH1, CH2, or MATH)
        let fft_enabled = cfg.fft.enabled || cfg.app_mode != AppMode::Scope;
        let fft_ch = cfg.fft.source.min(2);
        let mut decoded_tail_ch: Option<usize> = None;
        let fft_spec = if fft_enabled {
            let (fft_raw_slice, fft_raw_sr): (&[f32], f64) = if fft_ch == 2 {
                (&self.math_volts, work_sr)
            } else if !fft_tail_raw.is_empty() && fft_ch < num_channels {
                decode_single_channel_tail(
                    fft_tail_raw,
                    num_channels,
                    fft_ch,
                    hw_sample_rate,
                    gain_indices[fft_ch],
                    cal,
                    cfg.channels[fft_ch].probe_attn,
                    cfg.channels[fft_ch].inverted,
                    &mut self.fft_tail_volts,
                );
                decoded_tail_ch = Some(fft_ch);
                (&self.fft_tail_volts, hw_sample_rate)
            } else if !self.ch[fft_ch].avg_volts.is_empty() {
                (&self.ch[fft_ch].avg_volts, work_sr)
            } else {
                (&[], hw_sample_rate)
            };

            match cfg.fft.span {
                FftSpan::Wideband => {
                    if fft_raw_slice.len() >= 16 {
                        self.fft
                            .compute(fft_raw_slice, fft_raw_sr, cfg.fft.window, cfg.fft.averaging)
                    } else {
                        None
                    }
                }
                FftSpan::LowFreq25k => {
                    let (src_slice, src_sr): (&[f32], f64) = if fft_ch == 2 {
                        (&self.math_volts, work_sr)
                    } else {
                        let ch_dur = self.ch[fft_ch].avg_volts.len() as f64 / work_sr.max(1.0);
                        let raw_frames = fft_tail_raw.len() / num_channels.max(1);
                        let tail_dur = raw_frames as f64 / hw_sample_rate.max(1.0);
                        if !fft_tail_raw.is_empty()
                            && fft_ch < num_channels
                            && tail_dur > ch_dur * 1.15
                        {
                            (fft_raw_slice, fft_raw_sr)
                        } else {
                            (&self.ch[fft_ch].avg_volts, work_sr)
                        }
                    };

                    if src_slice.len() >= 16 {
                        if src_sr > 75_000.0 {
                            let k = (src_sr / 50_000.0).round().max(1.0) as usize;
                            self.fft_low_volts.clear();
                            let inv_k = 1.0f32 / (k as f32);
                            for blk in src_slice.chunks_exact(k) {
                                let s: f32 = blk.iter().copied().sum();
                                self.fft_low_volts.push(s * inv_k);
                            }
                            let low_sr = src_sr / (k as f64);
                            if self.fft_low_volts.len() >= 16 {
                                self.fft.compute(
                                    &self.fft_low_volts,
                                    low_sr,
                                    cfg.fft.window,
                                    cfg.fft.averaging,
                                )
                            } else {
                                self.fft.compute(
                                    src_slice,
                                    src_sr,
                                    cfg.fft.window,
                                    cfg.fft.averaging,
                                )
                            }
                        } else {
                            self.fft
                                .compute(src_slice, src_sr, cfg.fft.window, cfg.fft.averaging)
                        }
                    } else {
                        None
                    }
                }
            }
        } else {
            None
        };

        // If zoomed in too closely on a slow waveform for ch[p_ch] to hold 2 cycles, scan the long FFT tail
        if !periodicity.is_periodic
            && !cfg.diff_hum_cancel
            && p_ch < num_channels
            && !fft_tail_raw.is_empty()
        {
            if decoded_tail_ch != Some(p_ch) {
                decode_single_channel_tail(
                    fft_tail_raw,
                    num_channels,
                    p_ch,
                    hw_sample_rate,
                    gain_indices[p_ch],
                    cal,
                    cfg.channels[p_ch].probe_attn,
                    cfg.channels[p_ch].inverted,
                    &mut self.fft_tail_volts,
                );
            }
            if !self.fft_tail_volts.is_empty() {
                let tail_p = self.periodicity.detect(&self.fft_tail_volts, hw_sample_rate, p_ch);
                if tail_p.is_periodic || tail_p.clarity > periodicity.clarity {
                    periodicity = tail_p;
                }
            }
        }

        // 5. Measurements
        let mut clipped_mask = 0u8;
        let mut meas = [ChannelMeasurements::default(); 3];
        for ch in 0..2 {
            if !self.ch[ch].avg_volts.is_empty() {
                if self.ch[ch].clipped {
                    clipped_mask |= 1 << ch;
                }
                let trig_for_ch = if ch == trig_ch && trig_res.triggered {
                    Some(trig_res)
                } else {
                    None
                };
                let fft_peak = if fft_enabled && ch == fft_ch {
                    fft_spec.as_ref().map(|f| f.peak_freq_hz)
                } else {
                    None
                };
                let dc_override = if cfg.channels[ch].sw_ac_coupling {
                    Some(self.ch[ch].raw_dc_mean)
                } else {
                    None
                };
                let min_env = (!self.ch[ch].min_volts.is_empty()).then_some(self.ch[ch].min_volts.as_slice());
                let max_env = (!self.ch[ch].max_volts.is_empty()).then_some(self.ch[ch].max_volts.as_slice());
                meas[ch] = compute_measurements(
                    &self.ch[ch].avg_volts,
                    min_env,
                    max_env,
                    dc_override,
                    self.ch[ch].raw_bnc_peak_abs,
                    work_sr,
                    trig_for_ch,
                    fft_peak,
                    self.ch[ch].clipped,
                );
                if meas[ch].freq_hz.is_none() && periodicity.is_periodic && periodicity.channel == ch {
                    meas[ch].freq_hz = periodicity.freq_hz;
                    meas[ch].period_s = periodicity.period_s;
                }
            }
        }
        if !self.math_volts.is_empty() {
            meas[2] = compute_measurements(
                &self.math_volts,
                None,
                None,
                None,
                0.0,
                work_sr,
                None,
                None,
                (clipped_mask & 0x03) != 0,
            );
            if meas[2].freq_hz.is_none() && cfg.diff_hum_cancel && periodicity.is_periodic {
                meas[2].freq_hz = periodicity.freq_hz;
                meas[2].period_s = periodicity.period_s;
            }
        }

        // 6. Trigger Mode State Machine (Auto / Normal / Single / Roll)
        let mut single_fired = false;
        let (use_held, badge, trig_idx, active_sr, active_meas, active_clipped) = match cfg.trigger.mode {
            TriggerMode::Roll => (false, TriggerStatusBadge::Roll, 0.0, work_sr, meas, clipped_mask),
            TriggerMode::Auto => {
                let badge = if trig_res.triggered {
                    TriggerStatusBadge::Trigd
                } else {
                    TriggerStatusBadge::Free
                };
                let len = self.ch[trig_ch].avg_volts.len().max(self.ch[0].avg_volts.len());
                let idx = if trig_res.triggered {
                    trig_res.index_frac
                } else {
                    (display_samples as f64 * cfg.trigger.position_frac)
                        .min(len.saturating_sub(1) as f64)
                };
                (false, badge, idx, work_sr, meas, clipped_mask)
            }
            TriggerMode::Normal => {
                if trig_res.triggered {
                    self.held_ch = self.ch.clone();
                    self.held_math = self.math_volts.clone();
                    self.held_trig_idx = trig_res.index_frac;
                    self.held_eff_sr = work_sr;
                    self.held_meas = meas;
                    self.held_clipped = clipped_mask;
                    (false, TriggerStatusBadge::Trigd, trig_res.index_frac, work_sr, meas, clipped_mask)
                } else {
                    (
                        true,
                        TriggerStatusBadge::Wait,
                        self.held_trig_idx,
                        if self.held_eff_sr > 0.0 { self.held_eff_sr } else { work_sr },
                        self.held_meas,
                        self.held_clipped,
                    )
                }
            }
            TriggerMode::Single => {
                if single_armed && trig_res.triggered {
                    single_fired = true;
                    self.held_ch = self.ch.clone();
                    self.held_math = self.math_volts.clone();
                    self.held_trig_idx = trig_res.index_frac;
                    self.held_eff_sr = work_sr;
                    self.held_meas = meas;
                    self.held_clipped = clipped_mask;
                    (false, TriggerStatusBadge::Trigd, trig_res.index_frac, work_sr, meas, clipped_mask)
                } else {
                    (
                        true,
                        if single_armed { TriggerStatusBadge::Wait } else { TriggerStatusBadge::Stop },
                        self.held_trig_idx,
                        if self.held_eff_sr > 0.0 { self.held_eff_sr } else { work_sr },
                        self.held_meas,
                        self.held_clipped,
                    )
                }
            }
        };

        let (src_ch0, src_ch1, src_math) = if use_held {
            (&self.held_ch[0], &self.held_ch[1], &self.held_math)
        } else {
            (&self.ch[0], &self.ch[1], &self.math_volts)
        };

        // 7. Build pre-decimated GPU-ready NDC traces + Peak Detect envelopes + Multi-Trigger overlays
        let peak_detect = cfg.acq_mode == AcqMode::PeakDetect;
        let screen_dur = cfg.screen_duration();

        let mut extra_trigs = Vec::new();
        if !use_held
            && decimation == 1
            && trig_res.triggered
            && !roll
            && cfg.frame_avg == FrameAvg::Off
            && !ets_active
            && !peak_detect
        {
            let trig_src = &self.ch[trig_ch].avg_volts;
            let disp_work = (screen_dur * active_sr).round().max(8.0) as usize;
            let pre_samples = (cfg.trigger.position_frac.clamp(0.0, 1.0) * disp_work as f64).round() as usize;
            let mut next_anchor = trig_idx + (disp_work as f64 * 0.55).max(32.0);
            let mut alt_dummy = self.alternating_rising;
            while extra_trigs.len() < 4 {
                let s0 = (next_anchor as usize).saturating_sub(pre_samples.max(16));
                if s0 + disp_work + 16 >= trig_src.len() {
                    break;
                }
                let sub = find_trigger(
                    &trig_src[s0..],
                    active_sr,
                    disp_work,
                    &cfg.trigger,
                    cfg.channels[trig_ch].display_v_per_div(),
                    &mut alt_dummy,
                );
                if sub.triggered {
                    let abs_pos = (s0 as f64) + sub.index_frac;
                    extra_trigs.push(abs_pos);
                    next_anchor = abs_pos + (disp_work as f64 * 0.55).max(32.0);
                } else {
                    break;
                }
            }
        }
        let overlay_wfms = 1 + extra_trigs.len() as u32;

        let mut trace0 = if cfg.channels[0].enabled {
            let mut t = build_display_trace(
                src_ch0,
                active_sr,
                trig_idx,
                cfg.trigger.position_frac,
                screen_dur,
                cfg.channels[0].display_v_per_div(),
                cfg.channels[0].offset_divs,
                roll,
                peak_detect,
            );
            for &et in &extra_trigs {
                let ov = build_display_trace(
                    src_ch0,
                    active_sr,
                    et,
                    cfg.trigger.position_frac,
                    screen_dur,
                    cfg.channels[0].display_v_per_div(),
                    cfg.channels[0].offset_divs,
                    false,
                    false,
                );
                if ov.points_ndc.len() >= 2 {
                    t.overlay_traces.push(ov.points_ndc);
                }
            }
            t
        } else {
            DisplayTrace::default()
        };
        let _ = &mut trace0;

        let trace1 = if cfg.channels[1].enabled {
            let mut t = build_display_trace(
                src_ch1,
                active_sr,
                trig_idx,
                cfg.trigger.position_frac,
                screen_dur,
                cfg.channels[1].display_v_per_div(),
                cfg.channels[1].offset_divs,
                roll,
                peak_detect,
            );
            for &et in &extra_trigs {
                let ov = build_display_trace(
                    src_ch1,
                    active_sr,
                    et,
                    cfg.trigger.position_frac,
                    screen_dur,
                    cfg.channels[1].display_v_per_div(),
                    cfg.channels[1].offset_divs,
                    false,
                    false,
                );
                if ov.points_ndc.len() >= 2 {
                    t.overlay_traces.push(ov.points_ndc);
                }
            }
            t
        } else {
            DisplayTrace::default()
        };

        let trace_m = if cfg.math.mode != MathMode::Off && !src_math.is_empty() {
            let tmp = ChannelInput {
                avg_volts: src_math.clone(),
                min_volts: Vec::new(),
                max_volts: Vec::new(),
                raw_dc_mean: 0.0,
                raw_bnc_peak_abs: 0.0,
                clipped: false,
            };
            build_display_trace(
                &tmp,
                active_sr,
                trig_idx,
                cfg.trigger.position_frac,
                screen_dur,
                cfg.math.v_per_div,
                cfg.math.offset_divs,
                roll,
                false,
            )
        } else {
            DisplayTrace::default()
        };

        let power_report = if cfg.app_mode == AppMode::PowerLine {
            let p_ch = if cfg.channels[cfg.fft.source.min(1)].enabled {
                cfg.fft.source.min(1)
            } else if cfg.channels[trig_ch].enabled {
                trig_ch
            } else if cfg.channels[0].enabled {
                0
            } else {
                1
            };
            let ramp_arg = if single_fired && !self.ch[p_ch].avg_volts.is_empty() {
                Some((self.ch[p_ch].avg_volts.as_slice(), work_sr))
            } else {
                None
            };
            Some(self.power.update(
                p_ch,
                active_meas[p_ch],
                cfg.channels[p_ch].sw_ac_coupling,
                fft_spec.as_ref(),
                cfg.fft.window,
                cfg.power,
                ramp_arg,
            ))
        } else {
            None
        };

        self.seq = self.seq.wrapping_add(1);

        ScopeFrame {
            seq: self.seq,
            display_traces: [trace0, trace1, trace_m],
            hw_sample_rate,
            effective_sample_rate: active_sr,
            decimation,
            raw_mb_per_sec,
            trigger_index_frac: trig_idx,
            triggered: trig_res.triggered,
            trigger_badge: badge,
            measurements: active_meas,
            fft: fft_spec,
            wfms_per_sec,
            overlay_wfms,
            clipped_mask: active_clipped,
            hw_status,
            single_fired,
            periodicity,
            ets_active,
            ets_rate_hz,
            power: power_report,
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn decode_single_channel_tail(
    raw: &[u8],
    num_channels: usize,
    ch: usize,
    hw_sample_rate: f64,
    gain_idx: usize,
    cal: &CalibrationData,
    probe_attn: f64,
    inverted: bool,
    out: &mut Vec<f32>,
) {
    out.clear();
    let nch = num_channels.max(1);
    let frames = raw.len() / nch;
    let take = frames.min(131_072);
    let start_frame = frames - take;
    let g_idx = gain_idx.min(GAIN_STEPS.len() - 1);
    let high_speed = hw_sample_rate >= 30e6;
    let v_scale = GAIN_STEPS[g_idx].voltage_scale;
    let cal_off = cal.effective_offset(g_idx, ch, high_speed);
    let cal_gain = cal.channel_gain(g_idx, ch) * cal.gain_corr[g_idx][ch];
    let sign = if inverted { -1.0 } else { 1.0 };
    let bnc_factor = (sign * cal_gain) / v_scale;
    let eff_attn = cal.effective_probe_attn(ch, probe_attn);
    let (volt_lut, _) = build_channel_luts(cal_off, bnc_factor, eff_attn);

    out.reserve(take);
    for f in start_frame..frames {
        let b = raw[f * nch + ch];
        out.push(volt_lut[b as usize]);
    }
}

#[allow(clippy::too_many_arguments)]
pub fn build_display_trace(
    input: &ChannelInput,
    sample_rate: f64,
    trigger_index_frac: f64,
    trigger_pos_frac: f64,
    screen_duration: f64,
    v_per_div: f64,
    offset_divs: f64,
    roll_mode: bool,
    peak_detect: bool,
) -> DisplayTrace {
    let avg = &input.avg_volts;
    if avg.len() < 2 || sample_rate <= 0.0 || screen_duration <= 0.0 || v_per_div <= 0.0 {
        return DisplayTrace::default();
    }

    let total_vis_samples = screen_duration * sample_rate;
    let (start_f, end_f) = if roll_mode {
        let end = (avg.len() - 1) as f64;
        let start = (end - total_vis_samples).max(0.0);
        (start, end)
    } else {
        let start = trigger_index_frac - trigger_pos_frac * total_vis_samples;
        let end = start + total_vis_samples;
        (start, end)
    };

    let i_start = (start_f.floor() as isize).max(0) as usize;
    let i_end = (end_f.ceil() as usize + 1).min(avg.len());
    if i_end <= i_start + 1 {
        return DisplayTrace::default();
    }

    let y_scale = 1.0 / (4.0 * v_per_div);
    let y_off = offset_divs / 4.0;
    let map_x = |idx: f64| -> f32 { (((idx - start_f) / total_vis_samples) * 2.0 - 1.0) as f32 };
    let map_y = |v: f32| -> f32 { ((f64::from(v) * y_scale) + y_off) as f32 };

    let slice = &avg[i_start..i_end];
    let has_env = input.min_volts.len() == avg.len() && input.max_volts.len() == avg.len();
    let max_buckets = 1800usize;

    if slice.len() >= 4 && slice.len() < 240 && !peak_detect {
        let n_out = 600usize;
        let vis_span = (end_f - start_f).max(1.0);
        let mut points_ndc = Vec::with_capacity(n_out);
        for k in 0..n_out {
            let u = (k as f64) / ((n_out - 1) as f64);
            let x_idx = start_f + u * vis_span;
            let v = lanczos4_eval(avg, x_idx);
            points_ndc.push([map_x(x_idx), map_y(v)]);
        }
        DisplayTrace {
            points_ndc,
            envelope_min_max: Vec::new(),
            overlay_traces: Vec::new(),
        }
    } else if slice.len() <= max_buckets {
        let mut points_ndc = Vec::with_capacity(slice.len());
        let mut envelope_min_max = if peak_detect && has_env {
            Vec::with_capacity(slice.len())
        } else {
            Vec::new()
        };

        for (k, &v) in slice.iter().enumerate() {
            let x = map_x((i_start + k) as f64);
            points_ndc.push([x, map_y(v)]);
            if peak_detect && has_env {
                let y_lo = map_y(input.min_volts[i_start + k]);
                let y_hi = map_y(input.max_volts[i_start + k]);
                envelope_min_max.push([x, y_lo, y_hi]);
            }
        }
        DisplayTrace {
            points_ndc,
            envelope_min_max,
            overlay_traces: Vec::new(),
        }
    } else {
        let mut points_ndc = Vec::with_capacity(max_buckets);
        let mut envelope_min_max = if peak_detect {
            Vec::with_capacity(max_buckets)
        } else {
            Vec::new()
        };
        let step = (slice.len() as f64) / (max_buckets as f64);
        for b in 0..max_buckets {
            let b0 = ((b as f64) * step) as usize;
            let b1 = ((((b + 1) as f64) * step) as usize).min(slice.len()).max(b0 + 1);
            let mut sum = 0.0f32;
            let mut lo = f32::INFINITY;
            let mut hi = f32::NEG_INFINITY;
            for j in b0..b1 {
                let v = slice[j];
                sum += v;
                let v_lo = if has_env { input.min_volts[i_start + j] } else { v };
                let v_hi = if has_env { input.max_volts[i_start + j] } else { v };
                if v_lo < lo {
                    lo = v_lo;
                }
                if v_hi > hi {
                    hi = v_hi;
                }
            }
            let mean = sum / ((b1 - b0) as f32);
            let x = map_x((i_start + (b0 + b1) / 2) as f64);
            points_ndc.push([x, map_y(mean)]);
            if peak_detect {
                envelope_min_max.push([x, map_y(lo), map_y(hi)]);
            }
        }
        DisplayTrace {
            points_ndc,
            envelope_min_max,
            overlay_traces: Vec::new(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn peak_detect_preserves_single_sample_spike_in_envelope() {
        let mut ch = ChannelInput {
            avg_volts: vec![0.0; 4000],
            min_volts: Vec::new(),
            max_volts: Vec::new(),
            raw_dc_mean: 0.0,
            raw_bnc_peak_abs: 0.0,
            clipped: false,
        };
        // Inject a single 1-sample +3.5V spike
        ch.avg_volts[2005] = 3.5;

        let trace = build_display_trace(&ch, 15_000_000.0, 2000.0, 0.5, 4000.0 / 15_000_000.0, 1.0, 0.0, false, true);
        let max_y = trace
            .envelope_min_max
            .iter()
            .map(|e| e[2])
            .fold(f32::NEG_INFINITY, f32::max);
        assert!(max_y > 0.8, "single spike should map to >0.8 NDC, got {max_y}");
    }

    #[test]
    fn lut_decode_matches_f64_reference_exact() {
        let cal_off = 126.5;
        let bnc_factor = 1.01 / 49.5;
        let attn = 10.0;
        let (volt_lut, bnc_abs_lut) = build_channel_luts(cal_off, bnc_factor, attn);
        for b in 0..256usize {
            let expected_v = (((b as f64) - cal_off) * bnc_factor * attn) as f32;
            let expected_bnc = (((b as f64) - cal_off) * bnc_factor).abs() as f32;
            assert!((volt_lut[b] - expected_v).abs() <= 1e-6);
            assert!((bnc_abs_lut[b] - expected_bnc).abs() <= 1e-6);
        }
    }

    #[test]
    fn coherent_frame_avg_reduces_noise_without_phase_smearing() {
        let mut dsp = DspEngine::new();
        let mut cfg = ScopeConfig::default();
        cfg.frame_avg = FrameAvg::Avg16;
        cfg.acq_mode = AcqMode::Normal;
        cfg.channels[0].enabled = true;
        cfg.channels[0].gain_index = 4; // 0.5 V/div
        cfg.channels[1].enabled = false;
        cfg.timebase_index = 8; // 20 us/div => 200 us screen = 6000 samples @ 30 MS/s

        let fs = 30_000_000.0;
        let f = 100_000.0;
        let cal = CalibrationData::default();
        let n = 12_000usize;
        let mut rng = 0x1234_5678_9ABC_DEF0u64;
        let mut last_vac = 0.0;

        for frame_i in 0..16 {
            let phase_shift = ((frame_i * 17) as f64) * 0.13; // random trigger arrival phase per capture
            let mut raw = Vec::with_capacity(n);
            for i in 0..n {
                rng ^= rng >> 12;
                rng ^= rng << 25;
                rng ^= rng >> 27;
                let n_u = ((rng.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 40) as f64) / 16_777_216.0;
                let noise = (n_u - 0.5) * 0.25;
                let v = 1.0 * (2.0 * std::f64::consts::PI * f * (i as f64) / fs + phase_shift).sin()
                    + noise;
                let code = (128.0 + v * GAIN_STEPS[4].voltage_scale).round().clamp(0.0, 255.0) as u8;
                raw.push(code);
            }
            dsp.decode_raw_window(&raw, 1, fs, [4, 4], &cal, &cfg);
            let out = dsp.process_prepared(
                &raw,
                1,
                fs,
                fs,
                1,
                [4, 4],
                &cal,
                &cfg,
                60.0,
                30.0,
                HardwareStatus::default(),
                false,
            );
            last_vac = out.measurements[0].vac_rms;
        }
        // True 1.0V sine RMS is 0.7071V; coherent averaging must preserve amplitude without smearing!
        assert!((last_vac - 0.7071).abs() < 0.05, "expected ~0.7071V RMS, got {last_vac}");
    }

    #[test]
    fn hires_oversampling_improves_8bit_quantization_snr() {
        let mut dsp = DspEngine::new();
        let mut cfg = ScopeConfig::default();
        cfg.acq_mode = AcqMode::HiRes;
        cfg.channels[0].enabled = true;
        cfg.channels[0].gain_index = 5; // 1.0 V/div => 40.4 mV/LSB!
        cfg.channels[1].enabled = false;
        cfg.timebase_index = 12; // 500 us/div => 5 ms screen @ 30 MS/s = 150,000 samples (decimation==1, boxcar k=64)

        let fs = 30_000_000.0;
        let cal = CalibrationData::default();
        let n = 160_000usize;
        // Inject tiny 0.200 V DC offset (<5 LSB) + triangular/noise dither
        let mut rng = 0xCAFE_BABE_1234_5678u64;
        let mut raw = Vec::with_capacity(n);
        for _ in 0..n {
            rng ^= rng >> 12;
            rng ^= rng << 25;
            rng ^= rng >> 27;
            let n_u = ((rng.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 40) as f64) / 16_777_216.0;
            let v = 0.200 + (n_u - 0.5) * 0.16; // +-2 LSB dither
            let code = (128.0 + v * GAIN_STEPS[5].voltage_scale).round().clamp(0.0, 255.0) as u8;
            raw.push(code);
        }

        dsp.decode_raw_window(&raw, 1, fs, [5, 5], &cal, &cfg);
        let frame = dsp.process_prepared(
            &raw,
            1,
            fs,
            fs,
            1,
            [5, 5],
            &cal,
            &cfg,
            60.0,
            30.0,
            HardwareStatus::default(),
            false,
        );
        // Quantization/noise stddev before HiRes is >45 mVrms; after 64x boxcar HiRes it drops <12 mVrms!
        assert!(frame.measurements[0].vac_rms < 0.012, "vac_rms should drop <12 mV with HiRes, got {}", frame.measurements[0].vac_rms);
        assert!((frame.measurements[0].vmean - 0.200).abs() < 0.015);
    }

    #[test]
    fn lanczos4_sinc_recovers_7_5mhz_peak_at_30msps() {
        let fs = 30_000_000.0;
        let f = 7_500_000.0; // Nyquist / 2: sample grid offset by 0.5 sample hits only 0.7071 V
        let samples: Vec<f32> = (0..64)
            .map(|i| {
                let t = ((i as f64) + 0.5) / fs;
                (2.0 * std::f64::consts::PI * f * t).sin() as f32
            })
            .collect();
        let ch = ChannelInput {
            avg_volts: samples,
            min_volts: Vec::new(),
            max_volts: Vec::new(),
            raw_dc_mean: 0.0,
            raw_bnc_peak_abs: 1.0,
            clipped: false,
        };
        let trace = build_display_trace(&ch, fs, 32.0, 0.5, 500e-9, 0.25, 0.0, false, false);
        assert_eq!(trace.points_ndc.len(), 600);
        // Full scale is +-1.0V (0.25 V/div * 4), so max NDC >= 0.97 means true 1.0V peak recovered!
        let max_ndc = trace
            .points_ndc
            .iter()
            .map(|p| p[1])
            .fold(f32::NEG_INFINITY, f32::max);
        assert!(max_ndc > 0.97, "Lanczos-4 must recover >=0.97V peak from 0.707V samples, got {max_ndc}");
    }

    #[test]
    fn diff_hum_cancel_rejects_common_mode_interference() {
        let mut dsp = DspEngine::new();
        let mut cfg = ScopeConfig::default();
        cfg.diff_hum_cancel = true;
        cfg.enforce_diff_hum_cancel();
        cfg.channels[0].gain_index = 4; // 0.5 V/div -> 49.5 scale, +-2.56V range
        cfg.enforce_diff_hum_cancel();

        let fs = 12_000_000.0;
        let cal = CalibrationData::default();
        let n = 48_000usize;
        let mut raw = Vec::with_capacity(n * 2);
        let scale = GAIN_STEPS[4].voltage_scale;
        for i in 0..n {
            let t = (i as f64) / fs;
            let hum = 1.0 * (2.0 * std::f64::consts::PI * 100.0 * t).sin()
                + 0.3 * (2.0 * std::f64::consts::PI * 200_000.0 * t).sin();
            let diff_sig = 0.025 * (2.0 * std::f64::consts::PI * 50_000.0 * t).sin(); // 50 mVpp clean
            let v1 = hum + diff_sig;
            let v2 = hum;
            let b1 = (128.0 + v1 * scale).round().clamp(0.0, 255.0) as u8;
            let b2 = (128.0 + v2 * scale).round().clamp(0.0, 255.0) as u8;
            raw.push(b1);
            raw.push(b2);
        }

        dsp.decode_raw_window(&raw, 2, fs, [4, 4], &cal, &cfg);
        let frame = dsp.process_prepared(
            &raw,
            2,
            fs,
            fs,
            1,
            [4, 4],
            &cal,
            &cfg,
            60.0,
            24.0,
            HardwareStatus::default(),
            false,
        );

        let math_vpp = frame.measurements[2].vpp_p98;
        assert!(
            (math_vpp - 0.050).abs() < 0.020,
            "Differential CH1-CH2 should cancel >2.6 Vpp common-mode hum and recover ~0.050 Vpp, got {math_vpp:.4}"
        );
    }
}
