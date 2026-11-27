use realfft::num_complex::Complex32;
use realfft::{ComplexToReal, RealFftPlanner, RealToComplex};
use std::f64::consts::PI;
use std::sync::Arc;

/// Zeroth-order modified Bessel function of the first kind I_0(x).
#[inline]
pub fn bessel_i0(x: f64) -> f64 {
    let ax = x.abs();
    let half_x_sq = 0.25 * ax * ax;
    let mut sum = 1.0f64;
    let mut term = 1.0f64;
    for k in 1..=25 {
        let kf = k as f64;
        term *= half_x_sq / (kf * kf);
        sum += term;
        if term < 1e-16 * sum {
            break;
        }
    }
    sum
}

/// Designs an odd-length symmetric zero-phase Kaiser-windowed sinc low-pass FIR filter.
pub fn design_kaiser_lowpass(cutoff_hz: f64, sample_rate: f64) -> Vec<f32> {
    let fc = (cutoff_hz / sample_rate).clamp(1e-4, 0.48);
    let beta = 6.76f64; // ~70 dB stopband attenuation
    let df = (0.65 * fc).clamp(0.004, 0.08);
    let mut taps = ((4.3 / df).ceil() as usize) | 1;
    let max_taps = if fc < 0.004 { 1025 } else { 513 };
    taps = taps.clamp(31, max_taps);

    let half = taps / 2;
    let half_f = half as f64;
    let inv_i0 = 1.0 / bessel_i0(beta);
    let mut coeffs = Vec::with_capacity(taps);
    let mut sum = 0.0f64;

    for i in 0..taps {
        let n = (i as f64) - half_f;
        let sinc = if n.abs() < 1e-12 {
            2.0 * fc
        } else {
            (2.0 * PI * fc * n).sin() / (PI * n)
        };
        let ratio = (n / half_f).clamp(-1.0, 1.0);
        let arg = beta * (1.0 - ratio * ratio).max(0.0).sqrt();
        let w = bessel_i0(arg) * inv_i0;
        let h = sinc * w;
        coeffs.push(h);
        sum += h;
    }

    let norm = if sum.abs() > 1e-12 { 1.0 / sum } else { 1.0 };
    coeffs.into_iter().map(|c| (c * norm) as f32).collect()
}

pub struct KaiserFilter {
    planner: RealFftPlanner<f32>,
    cached_cutoff_bits: u64,
    cached_sr_bits: u64,
    coeffs: Vec<f32>,
    fft_len: usize,
    fwd_plan: Option<Arc<dyn RealToComplex<f32>>>,
    inv_plan: Option<Arc<dyn ComplexToReal<f32>>>,
    kernel_freq: Vec<Complex32>,
    time_buf: Vec<f32>,
    freq_buf: Vec<Complex32>,
    fwd_scratch: Vec<Complex32>,
    inv_scratch: Vec<Complex32>,
    padded: Vec<f32>,
    out_accum: Vec<f32>,
}

impl KaiserFilter {
    pub fn new() -> Self {
        Self {
            planner: RealFftPlanner::new(),
            cached_cutoff_bits: 0,
            cached_sr_bits: 0,
            coeffs: Vec::new(),
            fft_len: 0,
            fwd_plan: None,
            inv_plan: None,
            kernel_freq: Vec::new(),
            time_buf: Vec::new(),
            freq_buf: Vec::new(),
            fwd_scratch: Vec::new(),
            inv_scratch: Vec::new(),
            padded: Vec::new(),
            out_accum: Vec::new(),
        }
    }

    fn ensure_kernel(&mut self, cutoff_hz: f64, sample_rate: f64) {
        let c_bits = cutoff_hz.to_bits();
        let s_bits = sample_rate.to_bits();
        if self.cached_cutoff_bits == c_bits && self.cached_sr_bits == s_bits && !self.coeffs.is_empty() {
            return;
        }
        self.cached_cutoff_bits = c_bits;
        self.cached_sr_bits = s_bits;
        self.coeffs = design_kaiser_lowpass(cutoff_hz, sample_rate);

        if self.coeffs.len() > 65 {
            let fft_len = 4096usize;
            if self.fft_len != fft_len || self.fwd_plan.is_none() {
                let fwd = self.planner.plan_fft_forward(fft_len);
                let inv = self.planner.plan_fft_inverse(fft_len);
                self.fwd_scratch = fwd.make_scratch_vec();
                self.inv_scratch = inv.make_scratch_vec();
                self.freq_buf = fwd.make_output_vec();
                self.kernel_freq = fwd.make_output_vec();
                self.time_buf.resize(fft_len, 0.0);
                self.fwd_plan = Some(fwd);
                self.inv_plan = Some(inv);
                self.fft_len = fft_len;
            }
            self.time_buf.fill(0.0);
            for (dst, &c) in self.time_buf.iter_mut().zip(&self.coeffs) {
                *dst = c;
            }
            if let Some(fwd) = &self.fwd_plan {
                let _ = fwd.process_with_scratch(
                    &mut self.time_buf,
                    &mut self.kernel_freq,
                    &mut self.fwd_scratch,
                );
            }
        }
    }

    /// Applies zero-phase Kaiser-Bessel FIR low-pass filtering in place.
    pub fn apply_in_place(&mut self, samples: &mut [f32], cutoff_hz: f64, sample_rate: f64) {
        let len = samples.len();
        if len < 16 || sample_rate <= 2.2 * cutoff_hz || cutoff_hz <= 0.0 {
            return;
        }

        self.ensure_kernel(cutoff_hz, sample_rate);
        let taps = self.coeffs.len();
        if taps < 3 {
            return;
        }
        let half = taps / 2;

        if taps <= 65 {
            self.padded.clear();
            self.padded.extend_from_slice(samples);
            let max_i = (len - 1) as isize;
            for (n, dst) in samples.iter_mut().enumerate() {
                let mut acc = 0.0f32;
                let ni = n as isize;
                for (m, &h) in self.coeffs.iter().enumerate() {
                    let k = m as isize - half as isize;
                    let idx = reflect_index(ni + k, max_i);
                    acc += h * self.padded[idx];
                }
                *dst = acc;
            }
            return;
        }

        // High-order path: Overlap-Add FFT linear convolution with exact zero-phase alignment.
        let fft_len = self.fft_len;
        let step = fft_len.saturating_sub(taps - 1).max(1);
        let padded_len = len + 2 * half;
        self.padded.clear();
        self.padded.reserve(padded_len);
        let max_i = (len - 1) as isize;
        for p in 0..padded_len {
            let src_i = (p as isize) - (half as isize);
            self.padded.push(samples[reflect_index(src_i, max_i)]);
        }

        let conv_len = padded_len + taps - 1;
        self.out_accum.clear();
        self.out_accum.resize(conv_len + fft_len, 0.0);

        let inv_fft = 1.0f32 / (fft_len as f32);
        let nyq_idx = fft_len / 2;
        let fwd = self.fwd_plan.as_ref().unwrap();
        let inv = self.inv_plan.as_ref().unwrap();

        let mut offset = 0usize;
        while offset < padded_len {
            let take = (padded_len - offset).min(step);
            self.time_buf.fill(0.0);
            self.time_buf[..take].copy_from_slice(&self.padded[offset..offset + take]);

            let _ = fwd.process_with_scratch(
                &mut self.time_buf,
                &mut self.freq_buf,
                &mut self.fwd_scratch,
            );

            for (f, &h) in self.freq_buf.iter_mut().zip(&self.kernel_freq) {
                *f = Complex32::new(f.re * h.re - f.im * h.im, f.re * h.im + f.im * h.re);
            }
            if !self.freq_buf.is_empty() {
                self.freq_buf[0].im = 0.0;
            }
            if nyq_idx < self.freq_buf.len() {
                self.freq_buf[nyq_idx].im = 0.0;
            }

            let _ = inv.process_with_scratch(
                &mut self.freq_buf,
                &mut self.time_buf,
                &mut self.inv_scratch,
            );

            let valid_out = (take + taps - 1).min(fft_len);
            for j in 0..valid_out {
                self.out_accum[offset + j] += self.time_buf[j] * inv_fft;
            }
            offset += step;
        }

        // Index 2*half + i aligns causal convolution shift (+half) with left padding (-half).
        let start = 2 * half;
        samples.copy_from_slice(&self.out_accum[start..start + len]);
    }
}

#[inline]
fn reflect_index(idx: isize, max_i: isize) -> usize {
    if max_i <= 0 {
        return 0;
    }
    let mut i = idx;
    while i < 0 || i > max_i {
        if i < 0 {
            i = -i;
        }
        if i > max_i {
            i = 2 * max_i - i;
        }
    }
    i as usize
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn kaiser_eres_rejects_4mhz_hash_and_passes_100khz_zero_phase() {
        let fs = 24_000_000.0;
        let cutoff = 200_000.0;
        let n = 16_384;
        let f_pass = 100_000.0;
        let f_stop = 4_000_000.0;

        let mut clean_pass = Vec::with_capacity(n);
        let mut mixed = Vec::with_capacity(n);
        for i in 0..n {
            let t = (i as f64) / fs;
            let p = (2.0 * PI * f_pass * t).sin() as f32;
            let s = 0.5 * (2.0 * PI * f_stop * t).sin() as f32;
            clean_pass.push(p);
            mixed.push(p + s);
        }

        let mut stop_only: Vec<f32> = (0..n)
            .map(|i| 0.5 * (2.0 * PI * f_stop * (i as f64) / fs).sin() as f32)
            .collect();

        let mut filt = KaiserFilter::new();
        filt.apply_in_place(&mut mixed, cutoff, fs);
        filt.apply_in_place(&mut stop_only, cutoff, fs);

        // Check interior [1500..n-1500] to avoid edge transients
        let i0 = 1500;
        let i1 = n - 1500;
        let mut pass_err_sq = 0.0f64;
        let mut ref_sq = 0.0f64;
        let mut stop_sq = 0.0f64;
        for i in i0..i1 {
            let d = f64::from(mixed[i] - clean_pass[i]);
            pass_err_sq += d * d;
            ref_sq += f64::from(clean_pass[i]) * f64::from(clean_pass[i]);
            stop_sq += f64::from(stop_only[i]) * f64::from(stop_only[i]);
        }
        let pass_rms = (pass_err_sq / ((i1 - i0) as f64)).sqrt();
        let ref_rms = (ref_sq / ((i1 - i0) as f64)).sqrt();
        let stop_rms = (stop_sq / ((i1 - i0) as f64)).sqrt();
        let stop_atten_db = 20.0 * (0.5 * std::f64::consts::FRAC_1_SQRT_2 / stop_rms.max(1e-12)).log10();

        assert!(
            pass_rms / ref_rms < 0.03,
            "100 kHz passband/zero-phase error too large: {}",
            pass_rms / ref_rms
        );
        assert!(
            stop_atten_db > 60.0,
            "4 MHz stopband attenuation expected >60 dB, got {stop_atten_db:.1} dB"
        );
    }

    #[test]
    fn kaiser_eres_recovers_enob_on_dithered_8bit_signal() {
        let fs = 12_000_000.0;
        let f_sig = 50_000.0;
        let n = 12_000;
        let lsb = 0.04; // ~1 V/div LSB on 8-bit 6022BE
        let mut rng = 0x9E37_79B9_7F4A_7C15u64;

        let mut truth = Vec::with_capacity(n);
        let mut quant_noisy = Vec::with_capacity(n);
        for i in 0..n {
            let t = (i as f64) / fs;
            let s = 0.25 * (2.0 * PI * f_sig * t).sin();
            truth.push(s as f32);
            rng ^= rng >> 12;
            rng ^= rng << 25;
            rng ^= rng >> 27;
            let u = ((rng.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 40) as f64) / 16_777_216.0;
            let dither = (u - 0.5) * 3.0 * lsb;
            let q = ((s + dither) / lsb).round() * lsb;
            quant_noisy.push(q as f32);
        }

        let err_before: f64 = quant_noisy[1500..n - 1500]
            .iter()
            .zip(&truth[1500..n - 1500])
            .map(|(&a, &b)| f64::from(a - b).powi(2))
            .sum();

        let mut filtered = quant_noisy.clone();
        let mut filt = KaiserFilter::new();
        filt.apply_in_place(&mut filtered, 200_000.0, fs);

        let err_after: f64 = filtered[1500..n - 1500]
            .iter()
            .zip(&truth[1500..n - 1500])
            .map(|(&a, &b)| f64::from(a - b).powi(2))
            .sum();

        let snr_gain_db = 10.0 * (err_before / err_after.max(1e-18)).log10();
        assert!(
            snr_gain_db > 12.0,
            "expected >12 dB (+2 ENOB) improvement from Kaiser ERES, got {snr_gain_db:.2} dB"
        );
    }
}
