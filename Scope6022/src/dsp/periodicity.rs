use crate::config::PeriodicityInfo;
use realfft::num_complex::Complex32;
use realfft::{ComplexToReal, RealFftPlanner, RealToComplex};
use std::collections::HashMap;
use std::sync::Arc;

struct PlanPair {
    fwd: Arc<dyn RealToComplex<f32>>,
    inv: Arc<dyn ComplexToReal<f32>>,
    fwd_scratch: Vec<Complex32>,
    inv_scratch: Vec<Complex32>,
}

pub struct PeriodicityDetector {
    planner: RealFftPlanner<f32>,
    plans: HashMap<usize, PlanPair>,
    zm: Vec<f32>,
    buf_time: Vec<f32>,
    buf_freq: Vec<Complex32>,
    nsdf: Vec<f32>,
    decim_buf: Vec<f32>,
}

impl PeriodicityDetector {
    pub fn new() -> Self {
        Self {
            planner: RealFftPlanner::new(),
            plans: HashMap::new(),
            zm: Vec::with_capacity(4096),
            buf_time: Vec::with_capacity(8192),
            buf_freq: Vec::with_capacity(4097),
            nsdf: Vec::with_capacity(4096),
            decim_buf: Vec::with_capacity(4096),
        }
    }

    fn get_or_create_plan(&mut self, fft_len: usize) {
        if !self.plans.contains_key(&fft_len) {
            let fwd = self.planner.plan_fft_forward(fft_len);
            let inv = self.planner.plan_fft_inverse(fft_len);
            let fwd_scratch = fwd.make_scratch_vec();
            let inv_scratch = inv.make_scratch_vec();
            self.plans.insert(
                fft_len,
                PlanPair {
                    fwd,
                    inv,
                    fwd_scratch,
                    inv_scratch,
                },
            );
        }
    }

    /// FFT-accelerated McLeod Pitch Method (MPM / NSDF).
    /// Returns `(best_lag_samples, clarity)` where `clarity` is in `[0.0, 1.0]`.
    pub fn compute_nsdf_fft(&mut self, x: &[f32]) -> (Option<f64>, f32) {
        let w = x.len();
        if w < 32 {
            return (None, 0.0);
        }

        let mean = (x.iter().map(|&v| f64::from(v)).sum::<f64>() / (w as f64)) as f32;
        self.zm.clear();
        self.zm.reserve(w);
        let mut e0 = 0.0f64;
        for &v in x {
            let z = v - mean;
            self.zm.push(z);
            e0 += f64::from(z) * f64::from(z);
        }

        let rms = (e0 / (w as f64)).sqrt();
        if !rms.is_finite() || rms < 1e-4 {
            return (None, 0.0);
        }

        let fft_len = (2 * w).next_power_of_two().max(64);
        self.get_or_create_plan(fft_len);
        self.buf_time.resize(fft_len, 0.0);
        self.buf_time[..w].copy_from_slice(&self.zm);
        self.buf_time[w..].fill(0.0);

        let nyq = fft_len / 2;
        {
            let pair = self.plans.get_mut(&fft_len).unwrap();
            if self.buf_freq.len() != nyq + 1 {
                self.buf_freq.resize(nyq + 1, Complex32::ZERO);
            }
            let _ = pair.fwd.process_with_scratch(
                &mut self.buf_time,
                &mut self.buf_freq,
                &mut pair.fwd_scratch,
            );
            for c in &mut self.buf_freq {
                let p = c.re * c.re + c.im * c.im;
                *c = Complex32::new(p, 0.0);
            }
            self.buf_freq[0].im = 0.0;
            self.buf_freq[nyq].im = 0.0;
            let _ = pair.inv.process_with_scratch(
                &mut self.buf_freq,
                &mut self.buf_time,
                &mut pair.inv_scratch,
            );
        }

        let inv_n = 1.0f64 / (fft_len as f64);
        let max_lag = w / 2;
        if max_lag < 6 {
            return (None, 0.0);
        }

        self.nsdf.clear();
        self.nsdf.reserve(max_lag);
        self.nsdf.push(1.0); // tau = 0
        let mut m = 2.0 * e0;
        for tau in 1..max_lag {
            let a = f64::from(self.zm[w - tau]);
            let b = f64::from(self.zm[tau - 1]);
            m -= a * a + b * b;
            let r = f64::from(self.buf_time[tau]) * inv_n;
            let val = if m > 1e-12 {
                (2.0 * r / m).clamp(-1.0, 1.0)
            } else {
                0.0
            };
            self.nsdf.push(val as f32);
        }

        // Key-maximum picking across positive NSDF lobes after the first negative-going zero crossing
        let mut tau = 1usize;
        while tau < max_lag && self.nsdf[tau] > 0.0 {
            tau += 1;
        }
        if tau >= max_lag - 3 {
            return (None, 0.0);
        }

        let mut lobes: Vec<(usize, f32)> = Vec::new();
        while tau < max_lag {
            while tau < max_lag && self.nsdf[tau] <= 0.0 {
                tau += 1;
            }
            if tau >= max_lag {
                break;
            }
            let mut best_t = tau;
            let mut best_v = self.nsdf[tau];
            while tau < max_lag && self.nsdf[tau] > 0.0 {
                if self.nsdf[tau] > best_v {
                    best_v = self.nsdf[tau];
                    best_t = tau;
                }
                tau += 1;
            }
            if best_t >= 4 && best_t + 1 < max_lag {
                lobes.push((best_t, best_v));
            }
        }

        let Some(&(_, n_max)) = lobes
            .iter()
            .max_by(|a, b| a.1.total_cmp(&b.1))
        else {
            return (None, 0.0);
        };
        if n_max <= 0.0 {
            return (None, 0.0);
        }

        let thresh = 0.85 * n_max;
        let &(pk, _) = lobes
            .iter()
            .find(|&&(_, v)| v >= thresh)
            .unwrap_or(&lobes[0]);

        // Parabolic interpolation around peak lag `pk`
        let yl = f64::from(self.nsdf[pk - 1]);
        let yc = f64::from(self.nsdf[pk]);
        let yr = f64::from(self.nsdf[pk + 1]);
        let denom = yl - 2.0 * yc + yr;
        let delta = if denom.abs() > 1e-12 {
            (0.5 * (yl - yr) / denom).clamp(-0.5, 0.5)
        } else {
            0.0
        };
        let lag = (pk as f64) + delta;
        let clarity = (yc - 0.25 * (yl - yr) * delta).clamp(0.0, 1.0) as f32;
        (Some(lag), clarity)
    }

    /// Multi-scale periodicity detector covering ~20 Hz to ~3 MHz.
    pub fn detect(&mut self, samples: &[f32], sample_rate: f64, channel: usize) -> PeriodicityInfo {
        if samples.len() < 64 || sample_rate <= 0.0 {
            return PeriodicityInfo {
                channel,
                ..Default::default()
            };
        }

        let mut candidates: Vec<(usize, f64, f32)> = Vec::with_capacity(3);

        // Scale 1: Full sample rate on tail (up to 4096 samples)
        let s1_len = samples.len().min(4096);
        let s1 = &samples[samples.len() - s1_len..];
        let (lag1, cl1) = self.compute_nsdf_fft(s1);
        if let Some(l) = lag1 {
            if l >= 4.0 && l <= (s1_len as f64) * 0.65 {
                candidates.push((1, l / sample_rate, cl1));
            }
        }

        // Scale 2: 16x boxcar-decimated (up to 4096 bins = 65,536 native samples)
        if samples.len() >= 16 * 64 {
            let k = 16usize;
            let take = (samples.len() / k).min(4096) * k;
            let tail = &samples[samples.len() - take..];
            self.decim_buf.clear();
            self.decim_buf.reserve(take / k);
            let inv_k = 1.0f32 / (k as f32);
            for blk in tail.chunks_exact(k) {
                let s: f32 = blk.iter().copied().sum();
                self.decim_buf.push(s * inv_k);
            }
            let buf = std::mem::take(&mut self.decim_buf);
            let (lag2, cl2) = self.compute_nsdf_fft(&buf);
            let bin_len = buf.len();
            self.decim_buf = buf;
            if let Some(l) = lag2 {
                if l >= 4.0 && l <= (bin_len as f64) * 0.65 {
                    candidates.push((2, (l * (k as f64)) / sample_rate, cl2));
                }
            }
        }

        // Scale 3: 128x boxcar-decimated (up to 2048 bins = 262,144 native samples)
        if samples.len() >= 128 * 64 {
            let k = 128usize;
            let take = (samples.len() / k).min(2048) * k;
            let tail = &samples[samples.len() - take..];
            self.decim_buf.clear();
            self.decim_buf.reserve(take / k);
            let inv_k = 1.0f32 / (k as f32);
            for blk in tail.chunks_exact(k) {
                let s: f32 = blk.iter().copied().sum();
                self.decim_buf.push(s * inv_k);
            }
            let buf = std::mem::take(&mut self.decim_buf);
            let (lag3, cl3) = self.compute_nsdf_fft(&buf);
            let bin_len = buf.len();
            self.decim_buf = buf;
            if let Some(l) = lag3 {
                if l >= 4.0 && l <= (bin_len as f64) * 0.65 {
                    candidates.push((3, (l * (k as f64)) / sample_rate, cl3));
                }
            }
        }

        if candidates.is_empty() {
            return PeriodicityInfo {
                channel,
                ..Default::default()
            };
        }

        // Pick highest clarity candidate, preferring finer resolution when clarities are within 0.04
        let max_clarity = candidates
            .iter()
            .map(|c| c.2)
            .fold(0.0f32, f32::max);
        let chosen = candidates
            .iter()
            .find(|c| c.2 >= max_clarity - 0.04)
            .copied()
            .unwrap_or(candidates[0]);

        let clarity = chosen.2;
        let is_periodic = clarity >= 0.62;
        let period_s = is_periodic.then_some(chosen.1);
        let freq_hz = period_s.and_then(|p| (p > 0.0).then_some(1.0 / p));

        PeriodicityInfo {
            is_periodic,
            freq_hz,
            period_s,
            clarity,
            channel,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mpm_detects_1khz_and_120khz_under_noise() {
        let fs = 12_000_000.0;
        let mut det = PeriodicityDetector::new();

        // 1. 120 kHz sine with ~10 dB SNR (and 0 dB-class peaky additive noise)
        let f_hi = 120_000.0;
        let mut rng = 0xDEAD_BEEF_CAFE_BABEu64;
        let s_hi: Vec<f32> = (0..8192)
            .map(|i| {
                rng ^= rng >> 12;
                rng ^= rng << 25;
                rng ^= rng >> 27;
                let u1 = ((rng.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 40) as f64) / 16_777_216.0;
                let noise = (u1 - 0.5) * 1.4; // rms ~ 0.40V vs sine rms 0.707V
                let s = 1.0 * (2.0 * std::f64::consts::PI * f_hi * (i as f64) / fs).sin();
                (s + noise) as f32
            })
            .collect();
        let info_hi = det.detect(&s_hi, fs, 0);
        assert!(
            info_hi.is_periodic && info_hi.clarity >= 0.65,
            "120 kHz should be periodic: clarity={}",
            info_hi.clarity
        );
        let est_hi = info_hi.freq_hz.unwrap();
        assert!(
            (est_hi - f_hi).abs() / f_hi < 0.005,
            "expected ~120kHz, got {est_hi}"
        );

        // 2. 1 kHz ringing square at 12 MS/s (needs scale 2 or 3!)
        let f_lo = 1_000.0;
        let s_lo: Vec<f32> = (0..65_536)
            .map(|i| {
                let phase = ((i as f64) * f_lo / fs).fract();
                let sq = if phase < 0.5 { 1.0 } else { -1.0 };
                let ring = 0.25 * (-40.0 * phase).exp() * (2.0 * std::f64::consts::PI * 25.0 * phase).sin();
                (sq + ring) as f32
            })
            .collect();
        let info_lo = det.detect(&s_lo, fs, 0);
        assert!(
            info_lo.is_periodic && info_lo.clarity >= 0.75,
            "1 kHz ringing square should be periodic: clarity={}",
            info_lo.clarity
        );
        let est_lo = info_lo.freq_hz.unwrap();
        assert!(
            (est_lo - f_lo).abs() / f_lo < 0.005,
            "expected ~1kHz, got {est_lo}"
        );
    }

    #[test]
    fn mpm_rejects_white_noise_and_flat_dc() {
        let fs = 12_000_000.0;
        let mut det = PeriodicityDetector::new();

        let mut rng = 0x1234_5678_90AB_CDEFu64;
        let noise: Vec<f32> = (0..8192)
            .map(|_| {
                rng ^= rng >> 12;
                rng ^= rng << 25;
                rng ^= rng >> 27;
                let u = ((rng.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 40) as f64) / 16_777_216.0;
                ((u - 0.5) * 2.0) as f32
            })
            .collect();
        let info_n = det.detect(&noise, fs, 0);
        assert!(
            !info_n.is_periodic && info_n.clarity < 0.35,
            "white noise must not trigger periodic sync: clarity={}",
            info_n.clarity
        );

        let dc = vec![5.0f32; 8192];
        let info_dc = det.detect(&dc, fs, 0);
        assert!(
            !info_dc.is_periodic && info_dc.clarity < 0.1,
            "flat DC must not trigger periodic sync: clarity={}",
            info_dc.clarity
        );
    }
}
