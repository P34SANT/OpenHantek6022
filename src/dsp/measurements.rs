use crate::config::ChannelMeasurements;
use crate::dsp::trigger::TriggerResult;

pub fn compute_measurements(
    samples: &[f32],
    min_envelope: Option<&[f32]>,
    max_envelope: Option<&[f32]>,
    true_dc_mean_override: Option<f64>,
    raw_bnc_peak_abs: f64,
    sample_rate: f64,
    trig: Option<TriggerResult>,
    fft_peak_hz: Option<f64>,
    clipped: bool,
) -> ChannelMeasurements {
    if samples.is_empty() {
        return ChannelMeasurements::default();
    }

    let mut vmin = f64::INFINITY;
    let mut vmax = f64::NEG_INFINITY;
    for &s in samples {
        let v = f64::from(s);
        if v < vmin {
            vmin = v;
        }
        if v > vmax {
            vmax = v;
        }
    }

    if let (Some(mins), Some(maxs)) = (min_envelope, max_envelope) {
        for &v in mins {
            let f = f64::from(v);
            if f < vmin {
                vmin = f;
            }
        }
        for &v in maxs {
            let f = f64::from(v);
            if f > vmax {
                vmax = f;
            }
        }
    }

    let vpp = (vmax - vmin).max(0.0);

    // Exact O(N) P1-P99 quantile ripple (rejects rare 1-sample switching spikes)
    let vpp_p98 = compute_p1_p99_vpp(samples);

    let mut freq_hz = None;
    let mut period_s = None;
    let mut duty_pct = None;
    let mut cycle_slice: &[f32] = samples;

    // Multi-cycle Schmitt rising-crossing scan for low-jitter frequency, duty, and integer-cycle RMS/mean
    if vpp > 1e-4 && sample_rate > 0.0 && samples.len() >= 8 {
        let mid = ((vmin + vmax) * 0.5) as f32;
        let hyst = (vpp * 0.08).max(1e-4) as f32;
        let low_th = mid - hyst;
        let mut armed = samples[0] <= low_th;
        let mut rise_count = 0usize;
        let mut first_rise_frac = 0.0f64;
        let mut last_rise_frac = 0.0f64;
        let mut first_rise_idx = 0usize;
        let mut last_rise_idx = 0usize;

        for i in 1..samples.len() {
            let prev = samples[i - 1];
            let curr = samples[i];
            if curr <= low_th {
                armed = true;
            }
            if armed && prev < mid && curr >= mid {
                let denom = curr - prev;
                let frac = if denom.abs() > 1e-12 {
                    ((mid - prev) / denom).clamp(0.0, 1.0) as f64
                } else {
                    0.5
                };
                let pos = (i - 1) as f64 + frac;
                if rise_count == 0 {
                    first_rise_frac = pos;
                    first_rise_idx = i;
                }
                last_rise_frac = pos;
                last_rise_idx = i;
                rise_count += 1;
                armed = false;
            }
        }

        if rise_count >= 2 && last_rise_frac > first_rise_frac && last_rise_idx > first_rise_idx {
            let avg_period =
                ((last_rise_frac - first_rise_frac) / ((rise_count - 1) as f64)) / sample_rate;
            if avg_period > 0.0 {
                period_s = Some(avg_period);
                freq_hz = Some(1.0 / avg_period);
                cycle_slice = &samples[first_rise_idx..last_rise_idx];
                let high_cnt = cycle_slice.iter().filter(|&&v| v >= mid).count();
                duty_pct = Some((high_cnt as f64 / cycle_slice.len() as f64) * 100.0);
            }
        }
    }

    let n = cycle_slice.len() as f64;
    let sum: f64 = cycle_slice.iter().map(|&s| f64::from(s)).sum();
    let local_mean = sum / n;
    let vmean = true_dc_mean_override.unwrap_or(local_mean);

    let mut ac_sq_sum = 0.0f64;
    for &s in cycle_slice {
        let ac = f64::from(s) - local_mean;
        ac_sq_sum += ac * ac;
    }

    let ac_var = ac_sq_sum / n;
    let vac_rms = ac_var.sqrt();
    let vrms = (vmean * vmean + ac_var).sqrt();

    if freq_hz.is_none() {
        if let Some(t) = trig {
            if let (Some(pw1), Some(pw2)) = (t.pulse_width_1_s, t.pulse_width_2_s) {
                let period = pw1 + pw2;
                if period > 0.0 {
                    period_s = Some(period);
                    freq_hz = Some(1.0 / period);
                    duty_pct = Some((pw1 / period) * 100.0);
                }
            }
        }
    }

    if freq_hz.is_none() && vpp > 1e-4 && sample_rate > 0.0 {
        if let Some(f_peak) = fft_peak_hz {
            if f_peak > 0.0 {
                freq_hz = Some(f_peak);
                period_s = Some(1.0 / f_peak);
            }
        }
    }

    ChannelMeasurements {
        valid: true,
        vmin,
        vmax,
        vpp,
        vpp_p98,
        vmean,
        vrms,
        vac_rms,
        raw_bnc_peak_abs,
        freq_hz,
        period_s,
        duty_pct,
        clipped,
    }
}

fn compute_p1_p99_vpp(samples: &[f32]) -> f64 {
    if samples.len() < 4 {
        return 0.0;
    }
    let max_pts = 16_384usize;
    let step = (samples.len() / max_pts).max(1);
    let mut vals: Vec<f32> = samples
        .iter()
        .step_by(step)
        .copied()
        .filter(|v| v.is_finite())
        .collect();
    if vals.len() < 4 {
        return 0.0;
    }
    let len = vals.len();
    let idx_p1 = (len / 100).min(len - 1);
    let idx_p99 = ((len * 99) / 100).clamp(idx_p1, len - 1);
    let (_, p1, _) = vals.select_nth_unstable_by(idx_p1, |a, b| a.total_cmp(b));
    let p1_val = *p1;
    let (_, p99, _) = vals.select_nth_unstable_by(idx_p99, |a, b| a.total_cmp(b));
    let p99_val = *p99;
    (f64::from(p99_val) - f64::from(p1_val)).max(0.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn measures_dc_rail_and_ac_ripple() {
        let fs = 1_000_000.0;
        let f = 10_000.0;
        let n = 1000;
        // Simulate SW-AC stripped samples (centered around 0) with true DC rail override = 5.0V
        let samples: Vec<f32> = (0..n)
            .map(|i| (0.05 * (2.0 * std::f64::consts::PI * f * (i as f64) / fs).sin()) as f32)
            .collect();

        let m = compute_measurements(&samples, None, None, Some(5.0), 0.505, fs, None, None, false);
        assert!(m.valid);
        assert!((m.vmean - 5.0).abs() < 1e-6);
        assert!((m.vpp - 0.10).abs() < 1e-2);
        let expected_vac = 0.05 / std::f64::consts::SQRT_2;
        assert!((m.vac_rms - expected_vac).abs() < 1e-3);
    }

    #[test]
    fn multi_cycle_square_wave_accuracy() {
        let fs = 15_000_000.0;
        let f = 1_000.0;
        let duty = 0.30;
        let n = 45_000; // 3 full cycles at 15 MS/s
        let samples: Vec<f32> = (0..n)
            .map(|i| {
                let phase = ((i as f64) * f / fs).fract();
                if phase < duty { 2.0 } else { 0.0 }
            })
            .collect();

        let m = compute_measurements(&samples, None, None, None, 2.0, fs, None, None, false);
        assert!(m.valid);
        let meas_f = m.freq_hz.unwrap();
        let meas_d = m.duty_pct.unwrap();
        assert!((meas_f - f).abs() / f < 0.001, "freq err: {meas_f}");
        assert!((meas_d - 30.0).abs() < 0.5, "duty err: {meas_d}");
        assert!((m.vmean - 0.6).abs() < 0.015, "vmean: {}", m.vmean);
        let expected_vrms = (4.0 * 0.30f64).sqrt();
        assert!((m.vrms - expected_vrms).abs() < 0.02, "vrms: {}", m.vrms);
    }

    #[test]
    fn integer_cycle_ac_rms_accuracy_on_12v_rail() {
        let fs: f64 = 15_000_000.0;
        let f: f64 = 120_000.0;
        let amp = std::f64::consts::SQRT_2 * 0.5; // 0.500 Vrms ripple
        // Non-integer cycle count (10.37 cycles)
        let n = (10.37 * fs / f).round() as usize;
        let samples: Vec<f32> = (0..n)
            .map(|i| (12.0 + amp * (2.0 * std::f64::consts::PI * f * (i as f64) / fs).sin()) as f32)
            .collect();

        let m = compute_measurements(&samples, None, None, None, 1.27, fs, None, None, false);
        assert!(m.valid);
        let meas_f = m.freq_hz.unwrap();
        assert!((meas_f - f).abs() / f < 0.001, "freq err: {meas_f}");
        assert!((m.vac_rms - 0.5).abs() / 0.5 < 0.01, "vac_rms: {}", m.vac_rms);
        assert!((m.vmean - 12.0).abs() < 0.01, "vmean: {}", m.vmean);
    }

    #[test]
    fn p1_p99_ripple_rejects_outlier_spikes() {
        let fs = 12_000_000.0;
        let f = 120_000.0;
        let n = 10_000usize;
        let mut samples: Vec<f32> = (0..n)
            .map(|i| (0.05 * (2.0 * std::f64::consts::PI * f * (i as f64) / fs).sin()) as f32)
            .collect();
        // Inject 0.5% sharp +0.85 V switching spikes (50 samples out of 10,000)
        for i in (0..n).step_by(200) {
            samples[i] = 0.85;
        }
        let m = compute_measurements(&samples, None, None, None, 0.85, fs, None, None, false);
        assert!(m.vpp > 0.85, "raw Peak Vpp must catch full +0.85V spike, got {}", m.vpp);
        assert!(
            (m.vpp_p98 - 0.100).abs() < 0.005,
            "P1-P99 ripple should reject rare spikes and read ~0.100 Vpp, got {}",
            m.vpp_p98
        );
    }
}
