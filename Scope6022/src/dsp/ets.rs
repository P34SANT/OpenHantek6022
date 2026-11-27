use crate::dsp::lanczos4_eval;

pub const ETS_FACTOR: usize = 10;

/// Refines a linear-crossing trigger index to sub-sample accuracy using Lanczos-4 sin(x)/x interpolation.
pub fn refine_trigger_lanczos4(samples: &[f32], coarse_idx: f64, level: f32) -> f64 {
    if samples.len() < 12 || !coarse_idx.is_finite() {
        return coarse_idx;
    }
    let lo_bound = 0.0f64;
    let hi_bound = (samples.len() - 1) as f64;
    let mut a = (coarse_idx - 0.85).clamp(lo_bound, hi_bound);
    let mut b = (coarse_idx + 0.85).clamp(lo_bound, hi_bound);
    let mut fa = f64::from(lanczos4_eval(samples, a) - level);
    let fb = f64::from(lanczos4_eval(samples, b) - level);
    if fa * fb > 0.0 {
        return coarse_idx;
    }

    for _ in 0..5 {
        let mid = 0.5 * (a + b);
        let fm = f64::from(lanczos4_eval(samples, mid) - level);
        if fa * fm <= 0.0 {
            b = mid;
        } else {
            a = mid;
            fa = fm;
        }
    }
    0.5 * (a + b)
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub struct EtsKey {
    pub timebase_bits: u64,
    pub hw_sr_bits: u64,
    pub gains: [usize; 2],
    pub sw_ac: [bool; 2],
    pub trig_ch: usize,
    pub trig_slope: u8,
    pub trig_lvl_q: i32,
    pub trig_pos_bits: u64,
    pub bw_limit: u8,
}

pub struct EtsAccumulator {
    val_sum: [Vec<f32>; 2],
    w_sum: [Vec<f32>; 2],
    frames: usize,
    last_key: Option<EtsKey>,
}

impl EtsAccumulator {
    pub fn new() -> Self {
        Self {
            val_sum: [Vec::with_capacity(4096), Vec::with_capacity(4096)],
            w_sum: [Vec::with_capacity(4096), Vec::with_capacity(4096)],
            frames: 0,
            last_key: None,
        }
    }

    pub fn reset(&mut self) {
        self.val_sum[0].clear();
        self.val_sum[1].clear();
        self.w_sum[0].clear();
        self.w_sum[1].clear();
        self.frames = 0;
        self.last_key = None;
    }

    /// Accumulates asynchronous triggered captures into a 10x virtual grid using Gaussian kernel splatting.
    /// Returns `(ets_sample_rate, ets_trig_index_frac)` when successful.
    #[allow(clippy::too_many_arguments)]
    pub fn accumulate_and_reconstruct(
        &mut self,
        key: EtsKey,
        ch0_samples: &[f32],
        ch1_samples: &[f32],
        trig_idx: f64,
        trig_pos_frac: f64,
        screen_dur: f64,
        native_sr: f64,
        out_ch0: &mut Vec<f32>,
        out_ch1: &mut Vec<f32>,
    ) -> Option<(f64, f64)> {
        if screen_dur <= 0.0 || native_sr <= 0.0 || !trig_idx.is_finite() {
            return None;
        }
        let raw_ets_len = (screen_dur * native_sr * (ETS_FACTOR as f64)).round();
        if raw_ets_len < 64.0 {
            return None;
        }
        let ets_len = (raw_ets_len as usize).clamp(64, 4096);
        let ets_sr = (ets_len as f64) / screen_dur;
        let virtual_factor = ets_sr / native_sr;

        let key_changed = self.last_key != Some(key) || self.val_sum[0].len() != ets_len;
        if key_changed {
            for ch in 0..2 {
                self.val_sum[ch].clear();
                self.val_sum[ch].resize(ets_len, 0.0);
                self.w_sum[ch].clear();
                self.w_sum[ch].resize(ets_len, 0.0);
            }
            self.frames = 0;
            self.last_key = Some(key);
        } else if self.frames >= 4 {
            for ch in 0..2 {
                for v in &mut self.val_sum[ch] {
                    *v *= 0.94;
                }
                for w in &mut self.w_sum[ch] {
                    *w *= 0.94;
                }
            }
        }
        self.frames = (self.frames + 1).min(64);

        let start_native = trig_idx - trig_pos_frac * (screen_dur * native_sr);
        let end_native = start_native + screen_dur * native_sr;
        let inv_2sigma2 = -0.5 / (0.48 * 0.48);

        let srcs = [ch0_samples, ch1_samples];
        for (ch, src) in srcs.iter().enumerate() {
            if src.is_empty() {
                continue;
            }
            let i0 = ((start_native.floor() as isize) - 2).max(0) as usize;
            let i1 = ((end_native.ceil() as isize) + 3).clamp(0, src.len() as isize) as usize;
            for i in i0..i1 {
                let g = ((i as f64) - start_native) * virtual_factor;
                let k_center = g.round() as isize;
                let v = src[i];
                for dk in -2..=2isize {
                    let k = k_center + dk;
                    if k >= 0 && (k as usize) < ets_len {
                        let d = (k as f64) - g;
                        let w = (d * d * inv_2sigma2).exp() as f32;
                        let ku = k as usize;
                        self.val_sum[ch][ku] += v * w;
                        self.w_sum[ch][ku] += w;
                    }
                }
            }
        }

        reconstruct_channel(&self.val_sum[0], &self.w_sum[0], !ch0_samples.is_empty(), out_ch0);
        reconstruct_channel(&self.val_sum[1], &self.w_sum[1], !ch1_samples.is_empty(), out_ch1);

        Some((ets_sr, (ets_len as f64) * trig_pos_frac))
    }
}

fn reconstruct_channel(val_sum: &[f32], w_sum: &[f32], active: bool, out: &mut Vec<f32>) {
    out.clear();
    if !active || val_sum.is_empty() {
        return;
    }
    let len = val_sum.len();
    out.resize(len, 0.0);

    let mut valid = Vec::with_capacity(len);
    for i in 0..len {
        if w_sum[i] > 1e-4 {
            out[i] = val_sum[i] / w_sum[i];
            valid.push(true);
        } else {
            valid.push(false);
        }
    }

    // Linearly interpolate any sparse bins before all 10 sub-phases fill in
    let mut prev_idx: Option<usize> = None;
    let mut i = 0usize;
    while i < len {
        if valid[i] {
            prev_idx = Some(i);
            i += 1;
            continue;
        }
        let mut next = i + 1;
        while next < len && !valid[next] {
            next += 1;
        }
        match (prev_idx, next < len) {
            (Some(p), true) => {
                let v0 = out[p];
                let v1 = out[next];
                let span = (next - p) as f32;
                for k in (p + 1)..next {
                    let t = ((k - p) as f32) / span;
                    out[k] = v0 + (v1 - v0) * t;
                }
            }
            (Some(p), false) => {
                for k in (p + 1)..len {
                    out[k] = out[p];
                }
            }
            (None, true) => {
                for k in 0..next {
                    out[k] = out[next];
                }
            }
            (None, false) => {}
        }
        i = next;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn analytic_fast_wave(t: f64) -> f64 {
        // 2 MHz steep switching wave (1st+3rd+5th harmonics) + 8 MHz damped ringing (<12 MHz Nyquist)
        let freq = 2_000_000.0;
        let phase = (t * freq).rem_euclid(1.0);
        let w = 2.0 * PI * phase;
        let base = w.sin() + (1.0 / 3.0) * (3.0 * w).sin() + (1.0 / 5.0) * (5.0 * w).sin();
        let ring = if phase < 0.5 {
            0.40 * (-7.0 * phase).exp() * (2.0 * PI * 4.0 * phase).sin()
        } else {
            -0.40 * (-7.0 * (phase - 0.5)).exp() * (2.0 * PI * 4.0 * (phase - 0.5)).sin()
        };
        base + ring
    }

    #[test]
    fn ets_10x_reconstructs_5mhz_ringing_edge_at_24msps() {
        let fs: f64 = 24_000_000.0;
        let screen_dur = 500e-9; // 50 ns/div * 10 = 500 ns = 12 native samples -> 120 ETS bins
        let key = EtsKey {
            timebase_bits: 50e-9f64.to_bits(),
            hw_sr_bits: fs.to_bits(),
            gains: [5, 5],
            sw_ac: [false, false],
            trig_ch: 0,
            trig_slope: 0,
            trig_lvl_q: 0,
            trig_pos_bits: 0.5f64.to_bits(),
            bw_limit: 0,
        };

        let mut ets = EtsAccumulator::new();
        let mut out0 = Vec::new();
        let mut out1 = Vec::new();
        let mut single_err_sq = 0.0f64;
        let mut last_sr = fs;
        let mut last_trig = 0.0;

        let n = 64;
        for cap in 0..n {
            // Asynchronous phase offset per trigger arrival across a 2 MHz period
            let phase_t = ((cap as f64) * 0.618_033_988_7) % (1.0 / 2_000_000.0);
            let samples: Vec<f32> = (0..96)
                .map(|i| analytic_fast_wave((i as f64) / fs + phase_t) as f32)
                .collect();

            // Find exact rising crossing near center and refine with Lanczos-4
            let mut coarse = 48.0;
            for i in 30..70 {
                if samples[i - 1] < 0.0 && samples[i] >= 0.0 {
                    let denom = (samples[i] - samples[i - 1]).max(1e-6);
                    coarse = (i - 1) as f64 + f64::from(-samples[i - 1] / denom);
                    break;
                }
            }
            let trig_refined = refine_trigger_lanczos4(&samples, coarse, 0.0);

            if cap == 0 {
                // Linear interpolation error of a single native 24 MS/s capture at the 120-bin ETS grid
                let start_native = trig_refined - 0.5 * (screen_dur * fs);
                for k in 0..120 {
                    let dt = ((k as f64) / 120.0 - 0.5) * screen_dur;
                    let idx_n = start_native + (k as f64) / (ETS_FACTOR as f64);
                    let i0 = (idx_n.floor() as usize).clamp(0, samples.len() - 2);
                    let f = (idx_n - i0 as f64) as f32;
                    let interp = f64::from(samples[i0] + (samples[i0 + 1] - samples[i0]) * f);
                    let truth = analytic_fast_wave(dt);
                    single_err_sq += (interp - truth).powi(2);
                }
            }

            if let Some((sr, ti)) = ets.accumulate_and_reconstruct(
                key,
                &samples,
                &[],
                trig_refined,
                0.5,
                screen_dur,
                fs,
                &mut out0,
                &mut out1,
            ) {
                last_sr = sr;
                last_trig = ti;
            }
        }

        assert!(last_sr > fs * 5.0);
        let mut ets_err_sq = 0.0f64;
        for (k, &v) in out0.iter().enumerate() {
            let dt = ((k as f64) - last_trig) / last_sr;
            let truth = analytic_fast_wave(dt);
            ets_err_sq += (f64::from(v) - truth).powi(2);
        }

        let single_rmse = (single_err_sq / 120.0).sqrt();
        let ets_rmse = (ets_err_sq / (out0.len() as f64)).sqrt();
        assert!(
            ets_rmse < 0.06 && single_rmse / ets_rmse.max(1e-6) > 2.5,
            "expected ETS RMSE <0.06V and >2.5x better than single capture; single={single_rmse:.4}, ets={ets_rmse:.4}"
        );
    }
}
