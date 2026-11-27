use crate::config::{FftSpectrum, WindowFunction};
use realfft::num_complex::Complex32;
use realfft::{RealFftPlanner, RealToComplex};
use std::f32::consts::PI;
use std::sync::Arc;

pub struct FftProcessor {
    planner: RealFftPlanner<f32>,
    cached_len: usize,
    cached_window_fn: WindowFunction,
    cached_sr: f64,
    plan: Option<Arc<dyn RealToComplex<f32>>>,
    window: Vec<f32>,
    input: Vec<f32>,
    output: Vec<Complex32>,
    scratch: Vec<Complex32>,
    seg_power: Vec<f64>,
    avg_power: Vec<f64>,
    avg_count: usize,
    noise_baseline_pow: Option<Vec<f64>>,
    noise_baseline_sr: f64,
    noise_baseline_len: usize,
    tare_remaining: usize,
    tare_accum: Vec<f64>,
    tare_collected: usize,
    tare_just_done: bool,
}

impl FftProcessor {
    pub fn new() -> Self {
        Self {
            planner: RealFftPlanner::new(),
            cached_len: 0,
            cached_window_fn: WindowFunction::Hann,
            cached_sr: 0.0,
            plan: None,
            window: Vec::new(),
            input: Vec::new(),
            output: Vec::new(),
            scratch: Vec::new(),
            seg_power: Vec::new(),
            avg_power: Vec::new(),
            avg_count: 0,
            noise_baseline_pow: None,
            noise_baseline_sr: 0.0,
            noise_baseline_len: 0,
            tare_remaining: 0,
            tare_accum: Vec::new(),
            tare_collected: 0,
            tare_just_done: false,
        }
    }

    pub fn reset_avg(&mut self) {
        self.avg_power.clear();
        self.avg_count = 0;
    }

    pub fn start_tare(&mut self, frames: usize) {
        self.tare_accum.clear();
        self.tare_collected = 0;
        self.tare_remaining = frames.max(1);
        self.tare_just_done = false;
    }

    pub fn clear_tare(&mut self) {
        self.noise_baseline_pow = None;
        self.noise_baseline_sr = 0.0;
        self.noise_baseline_len = 0;
        self.tare_remaining = 0;
        self.tare_accum.clear();
        self.tare_collected = 0;
        self.tare_just_done = false;
    }

    #[allow(dead_code)]
    pub fn is_tare_active(&self) -> bool {
        self.noise_baseline_pow.is_some()
    }

    pub fn take_tare_finished(&mut self) -> bool {
        let done = self.tare_just_done;
        self.tare_just_done = false;
        done
    }

    fn ensure_plan(&mut self, len: usize, window_fn: WindowFunction, sample_rate: f64) {
        if self.cached_len != len || self.plan.is_none() {
            let plan = self.planner.plan_fft_forward(len);
            self.input.resize(len, 0.0);
            self.output = plan.make_output_vec();
            self.scratch = plan.make_scratch_vec();
            self.plan = Some(plan);
            self.cached_len = len;
            self.build_window(len, window_fn);
            self.reset_avg();
        } else if self.cached_window_fn != window_fn {
            self.build_window(len, window_fn);
            self.reset_avg();
        }
        if (self.cached_sr - sample_rate).abs() > 1.0 {
            self.cached_sr = sample_rate;
            self.reset_avg();
        }
    }

    fn build_window(&mut self, len: usize, window_fn: WindowFunction) {
        self.cached_window_fn = window_fn;
        self.window.resize(len, 1.0);
        let n_f = (len.saturating_sub(1)).max(1) as f32;
        let mut area = 0.0f64;

        match window_fn {
            WindowFunction::Hann => {
                for (i, w) in self.window.iter_mut().enumerate() {
                    let v = 0.5 * (1.0 - (2.0 * PI * (i as f32) / n_f).cos());
                    *w = v;
                    area += f64::from(v);
                }
            }
            WindowFunction::Hamming => {
                let a0 = 0.54f32;
                for (i, w) in self.window.iter_mut().enumerate() {
                    let v = a0 - (1.0 - a0) * (2.0 * PI * (i as f32) / n_f).cos();
                    *w = v;
                    area += f64::from(v);
                }
            }
            WindowFunction::BlackmanHarris => {
                for (i, w) in self.window.iter_mut().enumerate() {
                    let t = 2.0 * PI * (i as f32) / n_f;
                    let v = 0.35875 - 0.48829 * t.cos() + 0.14128 * (2.0 * t).cos()
                        - 0.01168 * (3.0 * t).cos();
                    *w = v;
                    area += f64::from(v);
                }
            }
            WindowFunction::FlatTop => {
                for (i, w) in self.window.iter_mut().enumerate() {
                    let t = 2.0 * PI * (i as f32) / n_f;
                    let v = 0.21557895 - 0.41663158 * t.cos() + 0.277263158 * (2.0 * t).cos()
                        - 0.083578947 * (3.0 * t).cos()
                        + 0.006947368 * (4.0 * t).cos();
                    *w = v;
                    area += f64::from(v);
                }
            }
            WindowFunction::Rectangular => {
                for w in &mut self.window {
                    *w = 1.0;
                }
                area = len as f64;
            }
        }

        let scale = ((len as f64) / area.max(1e-12) * std::f64::consts::FRAC_1_SQRT_2) as f32;
        for w in &mut self.window {
            *w *= scale;
        }
    }

    pub fn compute(
        &mut self,
        samples: &[f32],
        sample_rate: f64,
        window_fn: WindowFunction,
        averaging: bool,
    ) -> Option<FftSpectrum> {
        let seg_len = samples.len().min(65_536) & !1;
        if seg_len < 16 || sample_rate <= 0.0 {
            return None;
        }

        self.ensure_plan(seg_len, window_fn, sample_rate);
        let out_bins = self.output.len();
        self.seg_power.clear();
        self.seg_power.resize(out_bins, 0.0);

        // Welch 50%-overlapping segments across available capture tail
        let hop = (seg_len / 2).max(1);
        let avail_segs = 1 + (samples.len() - seg_len) / hop;
        let num_segs = avail_segs.min(8);
        let first_start = samples.len() - (seg_len + (num_segs - 1) * hop);
        let norm_sq = 4.0f64 / ((seg_len as f64) * (seg_len as f64));

        for seg_idx in 0..num_segs {
            let s0 = first_start + seg_idx * hop;
            let slice = &samples[s0..s0 + seg_len];
            let mean = (slice.iter().map(|&x| f64::from(x)).sum::<f64>() / (seg_len as f64)) as f32;
            for ((dst, &src), &w) in self.input.iter_mut().zip(slice).zip(&self.window) {
                *dst = (src - mean) * w;
            }

            if let Some(plan) = &self.plan {
                let _ =
                    plan.process_with_scratch(&mut self.input, &mut self.output, &mut self.scratch);
            }

            for (acc, c) in self.seg_power.iter_mut().zip(&self.output) {
                let p = (f64::from(c.re) * f64::from(c.re) + f64::from(c.im) * f64::from(c.im))
                    * norm_sq;
                *acc += p;
            }
        }

        let inv_segs = 1.0 / (num_segs as f64);
        for acc in &mut self.seg_power {
            *acc *= inv_segs;
        }

        if !averaging {
            self.avg_count = 0;
        }
        if self.avg_power.len() != out_bins {
            self.avg_power.resize(out_bins, 0.0);
            self.avg_count = 0;
        }

        self.avg_count = (self.avg_count + 1).min(12);
        let alpha = if averaging {
            1.0 / (self.avg_count as f64)
        } else {
            1.0
        };

        for (avg_p, &inst_p) in self.avg_power.iter_mut().zip(&self.seg_power) {
            *avg_p = if alpha >= 1.0 || self.avg_count == 1 {
                inst_p
            } else {
                *avg_p * (1.0 - alpha) + inst_p * alpha
            };
        }

        // Accumulate Noise-Floor Tare capture if requested
        if self.tare_remaining > 0 {
            if self.tare_accum.len() != out_bins {
                self.tare_accum.clear();
                self.tare_accum.resize(out_bins, 0.0);
                self.tare_collected = 0;
            }
            for (dst, &inst_p) in self.tare_accum.iter_mut().zip(&self.seg_power) {
                *dst += inst_p;
            }
            self.tare_collected += 1;
            self.tare_remaining -= 1;
            if self.tare_remaining == 0 && self.tare_collected > 0 {
                let inv_c = 1.0 / (self.tare_collected as f64);
                let baseline: Vec<f64> = self.tare_accum.iter().map(|&v| v * inv_c).collect();
                self.noise_baseline_pow = Some(baseline);
                self.noise_baseline_sr = sample_rate;
                self.noise_baseline_len = out_bins;
                self.tare_just_done = true;
            }
        }

        let tare_matches = self.noise_baseline_pow.as_ref().is_some_and(|b| {
            b.len() == out_bins && self.noise_baseline_len == out_bins
                && (self.noise_baseline_sr - sample_rate).abs() <= 1.0
        });

        let mut disp_power = Vec::with_capacity(out_bins);
        let mut bins_dbv = Vec::with_capacity(out_bins);
        let mut baseline_dbv = if tare_matches {
            Some(Vec::with_capacity(out_bins))
        } else {
            None
        };

        let mut peak_idx = 1usize;
        let mut peak_pow = -1.0f64;

        for i in 0..out_bins {
            let p_raw = self.avg_power[i];
            let p_disp = if tare_matches {
                let base = self.noise_baseline_pow.as_ref().unwrap()[i];
                if let Some(ref mut bdb) = baseline_dbv {
                    bdb.push((10.0 * base.max(1e-14).log10()) as f32);
                }
                (p_raw - 1.05 * base).max(0.01 * base).max(1e-14)
            } else {
                p_raw
            };
            disp_power.push(p_disp);
            bins_dbv.push((10.0 * p_disp.max(1e-14).log10()) as f32);

            if i >= 1 && i + 1 < out_bins && p_disp > peak_pow {
                peak_pow = p_disp;
                peak_idx = i;
            }
        }

        let df_hz = sample_rate / (seg_len as f64);
        let nyquist_hz = sample_rate * 0.5;

        let (peak_freq_hz, peak_dbv) =
            interpolate_peak(peak_idx, &disp_power, &bins_dbv, df_hz, window_fn);

        // Find top 3 distinct local maxima with exact sub-bin IpDFT refinement
        let mut local_peaks: Vec<(usize, f32)> = Vec::new();
        for i in 2..bins_dbv.len().saturating_sub(2) {
            let v = bins_dbv[i];
            if v > bins_dbv[i - 1] && v >= bins_dbv[i + 1] && v > -100.0 {
                local_peaks.push((i, v));
            }
        }
        local_peaks.sort_by(|a, b| b.1.total_cmp(&a.1));
        let mut top_peaks = Vec::new();
        for (idx, _) in local_peaks {
            let (f, db) = interpolate_peak(idx, &disp_power, &bins_dbv, df_hz, window_fn);
            if top_peaks
                .iter()
                .all(|&(pf, _): &(f64, f32)| (pf - f).abs() > df_hz * 4.0)
            {
                top_peaks.push((f, db));
                if top_peaks.len() >= 3 {
                    break;
                }
            }
        }

        Some(FftSpectrum {
            bins_dbv,
            df_hz,
            nyquist_hz,
            peak_freq_hz,
            peak_dbv,
            top_peaks,
            tare_active: tare_matches,
            baseline_dbv,
        })
    }
}

/// Grandke-Belega closed-form Interpolated DFT (IpDFT) for Hann windows, with scalloping-loss compensation.
/// Falls back to 3-point dB parabolic interpolation for other window shapes.
fn interpolate_peak(
    idx: usize,
    power: &[f64],
    bins_dbv: &[f32],
    df_hz: f64,
    window_fn: WindowFunction,
) -> (f64, f32) {
    if idx == 0 || idx + 1 >= power.len() {
        return (
            (idx as f64) * df_hz,
            bins_dbv.get(idx).copied().unwrap_or(-140.0),
        );
    }

    if matches!(window_fn, WindowFunction::Hann) {
        let m0 = power[idx].max(1e-18).sqrt();
        let ml = power[idx - 1].max(0.0).sqrt();
        let mr = power[idx + 1].max(0.0).sqrt();
        let (dir, neighbor) = if mr >= ml { (1.0, mr) } else { (-1.0, ml) };
        let alpha = neighbor / m0.max(1e-15);
        let delta = (dir * (2.0 * alpha - 1.0) / (alpha + 1.0)).clamp(-0.5, 0.5);
        let sc = if delta.abs() > 1e-6 {
            let d = std::f64::consts::PI * delta;
            (d.sin() / (d * (1.0 - delta * delta))).abs().max(0.25)
        } else {
            1.0
        };
        let true_pow = (power[idx] / (sc * sc)).max(1e-14);
        let freq = ((idx as f64) + delta) * df_hz;
        let dbv = (10.0 * true_pow.log10()) as f32;
        (freq, dbv)
    } else {
        let alpha_v = f64::from(bins_dbv[idx - 1]);
        let beta_v = f64::from(bins_dbv[idx]);
        let gamma_v = f64::from(bins_dbv[idx + 1]);
        let denom = alpha_v - 2.0 * beta_v + gamma_v;
        let delta = if denom.abs() > 1e-9 {
            (0.5 * (alpha_v - gamma_v) / denom).clamp(-0.5, 0.5)
        } else {
            0.0
        };
        (
            ((idx as f64) + delta) * df_hz,
            bins_dbv.get(idx).copied().unwrap_or(-140.0),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fft_detects_120khz_ripple_at_15msps_with_averaging() {
        let fs = 15_000_000.0;
        let freq = 120_000.0;
        let n = 16_384;
        let amp = std::f64::consts::SQRT_2 * 0.1; // 0.1 Vrms => -20.0 dBV
        let samples: Vec<f32> = (0..n)
            .map(|i| (amp * (2.0 * std::f64::consts::PI * freq * (i as f64) / fs).sin()) as f32)
            .collect();

        let mut proc = FftProcessor::new();
        let _ = proc.compute(&samples, fs, WindowFunction::Hann, true);
        let spec = proc.compute(&samples, fs, WindowFunction::Hann, true).unwrap();

        assert!(
            (spec.peak_freq_hz - freq).abs() < 600.0,
            "expected ~120kHz, got {}",
            spec.peak_freq_hz
        );
        assert!(
            (spec.peak_dbv - (-20.0)).abs() < 1.5,
            "expected ~-20 dBV, got {} dBV",
            spec.peak_dbv
        );
    }

    #[test]
    fn fft_65k_wideband_high_precision() {
        let fs = 15_000_000.0;
        let freq = 120_000.0;
        let n = 65_536;
        let amp = std::f64::consts::SQRT_2 * 0.1; // 0.1 Vrms => -20.0 dBV
        let samples: Vec<f32> = (0..n)
            .map(|i| (amp * (2.0 * std::f64::consts::PI * freq * (i as f64) / fs).sin()) as f32)
            .collect();

        let mut proc = FftProcessor::new();
        let spec = proc.compute(&samples, fs, WindowFunction::Hann, false).unwrap();
        assert_eq!(spec.bins_dbv.len(), n / 2 + 1);
        assert!(
            (spec.peak_freq_hz - freq).abs() < 150.0,
            "expected ~120kHz within 150 Hz, got {}",
            spec.peak_freq_hz
        );
        assert!(
            (spec.peak_dbv - (-20.0)).abs() < 1.0,
            "expected ~-20 dBV, got {} dBV",
            spec.peak_dbv
        );
    }

    #[test]
    fn fft_low_freq_detects_100hz_mains_ripple() {
        let fs = 50_000.0;
        let freq = 100.0;
        let n = 8_192;
        let amp = std::f64::consts::SQRT_2 * 0.1; // 0.1 Vrms => -20.0 dBV
        let samples: Vec<f32> = (0..n)
            .map(|i| (amp * (2.0 * std::f64::consts::PI * freq * (i as f64) / fs).sin()) as f32)
            .collect();

        let mut proc = FftProcessor::new();
        let spec = proc.compute(&samples, fs, WindowFunction::Hann, false).unwrap();
        assert!(
            (spec.peak_freq_hz - freq).abs() < 3.0,
            "expected ~100Hz within 3 Hz, got {}",
            spec.peak_freq_hz
        );
        assert!(
            (spec.peak_dbv - (-20.0)).abs() < 1.0,
            "expected ~-20 dBV, got {} dBV",
            spec.peak_dbv
        );
    }

    #[test]
    fn hann_ipdft_sub_bin_frequency_and_scalloping_accuracy() {
        let fs = 12_000_000.0;
        let n = 65_536;
        let df = fs / (n as f64); // 183.105 Hz/bin
        let exact_freq = 655.4 * df; // ~120,007.3 Hz (+0.4 bin off-grid!)
        let amp = std::f64::consts::SQRT_2 * 0.1; // -20.0 dBV
        let samples: Vec<f32> = (0..n)
            .map(|i| (amp * (2.0 * std::f64::consts::PI * exact_freq * (i as f64) / fs).sin()) as f32)
            .collect();

        let mut proc = FftProcessor::new();
        let spec = proc.compute(&samples, fs, WindowFunction::Hann, false).unwrap();
        assert!(
            (spec.peak_freq_hz - exact_freq).abs() < 2.0,
            "Grandke-Belega Hann IpDFT should recover <2 Hz error (vs 183 Hz bin width), got err={}",
            (spec.peak_freq_hz - exact_freq).abs()
        );
        assert!(
            (spec.peak_dbv - (-20.0)).abs() < 0.2,
            "Scalloping correction should recover -20.0 dBV within 0.2 dB, got {} dBV",
            spec.peak_dbv
        );
    }

    #[test]
    fn welch_overlapping_reduces_noise_variance() {
        let fs = 12_000_000.0;
        let mut rng = 0xCAFE_1234_5678_ABCDu64;
        let noise: Vec<f32> = (0..131_072)
            .map(|_| {
                rng ^= rng >> 12;
                rng ^= rng << 25;
                rng ^= rng >> 27;
                let u = ((rng.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 40) as f64) / 16_777_216.0;
                ((u - 0.5) * 0.2) as f32
            })
            .collect();

        let mut p_single = FftProcessor::new();
        let spec_single = p_single
            .compute(&noise[..65_536], fs, WindowFunction::Hann, false)
            .unwrap();

        let mut p_welch = FftProcessor::new();
        let spec_welch = p_welch
            .compute(&noise, fs, WindowFunction::Hann, false)
            .unwrap();

        let variance_db = |bins: &[f32]| -> f64 {
            let sub = &bins[1000..10_000];
            let mean = sub.iter().map(|&v| f64::from(v)).sum::<f64>() / (sub.len() as f64);
            sub.iter()
                .map(|&v| (f64::from(v) - mean).powi(2))
                .sum::<f64>()
                / (sub.len() as f64)
        };

        let var_s = variance_db(&spec_single.bins_dbv);
        let var_w = variance_db(&spec_welch.bins_dbv);
        assert!(
            var_w < var_s * 0.65,
            "Welch 50%-overlap must cut spectral variance significantly; single={var_s:.2}, welch={var_w:.2}"
        );
    }

    #[test]
    fn noise_floor_tare_suppresses_fixed_spur_and_keeps_signal() {
        let fs = 12_000_000.0;
        let n = 65_536;
        let f_spur = 2_400_000.0;
        let f_sig = 120_000.0;
        let amp_spur = std::f64::consts::SQRT_2 * 0.03162; // -30.0 dBV
        let amp_sig = std::f64::consts::SQRT_2 * 0.1; // -20.0 dBV

        let spur_only: Vec<f32> = (0..n)
            .map(|i| (amp_spur * (2.0 * std::f64::consts::PI * f_spur * (i as f64) / fs).sin()) as f32)
            .collect();
        let combined: Vec<f32> = (0..n)
            .map(|i| {
                let t = (i as f64) / fs;
                (amp_spur * (2.0 * std::f64::consts::PI * f_spur * t).sin()
                    + amp_sig * (2.0 * std::f64::consts::PI * f_sig * t).sin()) as f32
            })
            .collect();

        let mut proc = FftProcessor::new();
        proc.start_tare(4);
        for _ in 0..4 {
            let _ = proc.compute(&spur_only, fs, WindowFunction::Hann, false);
        }
        assert!(proc.take_tare_finished());

        let spec = proc.compute(&combined, fs, WindowFunction::Hann, false).unwrap();
        assert!(spec.tare_active);
        assert!(spec.baseline_dbv.is_some());

        let spur_bin = (f_spur / spec.df_hz).round() as usize;
        let spur_db = spec.bins_dbv[spur_bin];
        assert!(
            spur_db <= -48.0,
            "expected tared 2.4 MHz spur <= -48 dBV (>=18 dB suppression), got {spur_db:.1} dBV"
        );
        assert!(
            (spec.peak_freq_hz - f_sig).abs() < 50.0 && (spec.peak_dbv - (-20.0)).abs() < 0.5,
            "120 kHz signal peak should stay ~-20 dBV, got {} Hz @ {} dBV",
            spec.peak_freq_hz,
            spec.peak_dbv
        );
    }
}
