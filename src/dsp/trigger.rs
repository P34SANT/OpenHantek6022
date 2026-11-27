use crate::config::{TriggerConfig, TriggerSlope};

#[derive(Debug, Clone, Copy, Default)]
pub struct TriggerResult {
    pub triggered: bool,
    pub index_frac: f64,
    pub pulse_width_1_s: Option<f64>,
    pub pulse_width_2_s: Option<f64>,
}

fn smooth_window_width(smooth: u8) -> usize {
    match smooth {
        0 => 1,
        1 => 16,
        _ => 128,
    }
}

#[inline]
fn interpolate_crossing(prev: f32, curr: f32, idx: usize, level: f32) -> f64 {
    let denom = curr - prev;
    let frac = if denom.abs() > 1e-12 {
        ((level - prev) / denom).clamp(0.0, 1.0) as f64
    } else {
        0.5
    };
    (idx - 1) as f64 + frac
}

/// Scans `samples` using a Schmitt-trigger state machine so slow ramps and small ripple trigger reliably.
fn find_first_schmitt_edge(
    samples: &[f32],
    level: f32,
    hyst: f32,
    rising: bool,
    search_begin: usize,
    search_end: usize,
) -> Option<(usize, f64)> {
    if samples.len() < 2 || search_begin >= search_end || search_end > samples.len() {
        return None;
    }

    let low_thresh = level - hyst;
    let high_thresh = level + hyst;
    let mut armed = if rising {
        samples[0] <= low_thresh
    } else {
        samples[0] >= high_thresh
    };

    for i in 1..search_end {
        let prev = samples[i - 1];
        let curr = samples[i];
        if rising {
            if curr <= low_thresh {
                armed = true;
            }
            if i >= search_begin && armed && prev < level && curr >= level {
                return Some((i, interpolate_crossing(prev, curr, i, level)));
            }
            if curr >= level && i < search_begin {
                armed = false;
            }
        } else {
            if curr >= high_thresh {
                armed = true;
            }
            if i >= search_begin && armed && prev > level && curr <= level {
                return Some((i, interpolate_crossing(prev, curr, i, level)));
            }
            if curr <= level && i < search_begin {
                armed = false;
            }
        }
    }

    None
}

/// Finds the next opposite or matching Schmitt edge starting at `start_idx` for pulse width / period tracking.
fn find_next_schmitt_edge(
    samples: &[f32],
    start_idx: usize,
    level: f32,
    hyst: f32,
    rising: bool,
    max_end: usize,
) -> Option<(usize, f64)> {
    let end = max_end.min(samples.len());
    if start_idx + 1 >= end {
        return None;
    }

    let low_thresh = level - hyst;
    let high_thresh = level + hyst;
    let mut armed = if rising {
        samples[start_idx] <= low_thresh
    } else {
        samples[start_idx] >= high_thresh
    };

    for i in (start_idx + 1)..end {
        let prev = samples[i - 1];
        let curr = samples[i];
        if rising {
            if curr <= low_thresh {
                armed = true;
            }
            if armed && prev < level && curr >= level {
                return Some((i, interpolate_crossing(prev, curr, i, level)));
            }
        } else {
            if curr >= high_thresh {
                armed = true;
            }
            if armed && prev > level && curr <= level {
                return Some((i, interpolate_crossing(prev, curr, i, level)));
            }
        }
    }

    None
}

fn boxcar_smooth(samples: &[f32], width: usize) -> Vec<f32> {
    let mut out = Vec::with_capacity(samples.len());
    let mut acc = 0.0f64;
    let half = width / 2;
    // Causal sliding sum shifted by half window width for zero phase lag
    for i in 0..samples.len() {
        acc += f64::from(samples[i]);
        if i >= width {
            acc -= f64::from(samples[i - width]);
        }
        let denom = (i + 1).min(width) as f64;
        out.push((acc / denom) as f32);
    }
    if half > 0 && out.len() > half {
        out.copy_within(half.., 0);
        let tail = *out.get(out.len() - half - 1).unwrap_or(&0.0);
        for v in &mut out[samples.len() - half..] {
            *v = tail;
        }
    }
    out
}

pub fn find_trigger(
    samples: &[f32],
    sample_rate: f64,
    display_samples: usize,
    cfg: &TriggerConfig,
    v_per_div: f64,
    alternating_rising: &mut bool,
) -> TriggerResult {
    if samples.len() < 8 || sample_rate <= 0.0 {
        return TriggerResult::default();
    }

    let mut vmin = f32::INFINITY;
    let mut vmax = f32::NEG_INFINITY;
    for &s in samples {
        if s < vmin {
            vmin = s;
        }
        if s > vmax {
            vmax = s;
        }
    }
    let signal_vpp = f64::from((vmax - vmin).max(0.0));
    let level = cfg.level_volts as f32;
    let base_hyst = (0.015 * v_per_div).max(signal_vpp * 0.08) as f32;
    let hyst = if signal_vpp > 0.0 {
        base_hyst.min((signal_vpp * 0.18) as f32).max(1e-4)
    } else {
        base_hyst.max(1e-4)
    };

    let width = smooth_window_width(cfg.smooth);
    let smoothed;
    let scan_buf: &[f32] = if width > 1 {
        smoothed = boxcar_smooth(samples, width);
        &smoothed
    } else {
        samples
    };

    let disp = display_samples.min(scan_buf.len());
    let pre_samples = ((cfg.position_frac.clamp(0.0, 1.0)) * (disp as f64)).round() as usize;
    let post_samples = disp.saturating_sub(pre_samples);

    let min_margin = (width / 2).max(4);
    let search_begin = pre_samples.max(min_margin).max(1);
    let search_end = scan_buf.len().saturating_sub(post_samples.max(min_margin));

    if search_begin >= search_end {
        return TriggerResult::default();
    }

    let rising = match cfg.slope {
        TriggerSlope::Rising => true,
        TriggerSlope::Falling => false,
        TriggerSlope::Both => *alternating_rising,
    };

    let Some((first_idx, first_pos)) =
        find_first_schmitt_edge(scan_buf, level, hyst, rising, search_begin, search_end)
    else {
        return TriggerResult::default();
    };

    if cfg.slope == TriggerSlope::Both {
        *alternating_rising = !*alternating_rising;
    }

    let mut pw1 = None;
    let mut pw2 = None;
    let max_pulse_end = scan_buf.len().saturating_sub(min_margin);

    if let Some((idx2, pos2)) =
        find_next_schmitt_edge(scan_buf, first_idx, level, hyst, !rising, max_pulse_end)
    {
        pw1 = Some((pos2 - first_pos) / sample_rate);
        if let Some((_, pos3)) =
            find_next_schmitt_edge(scan_buf, idx2, level, hyst, rising, max_pulse_end)
        {
            pw2 = Some((pos3 - pos2) / sample_rate);
        }
    }

    TriggerResult {
        triggered: true,
        index_frac: first_pos,
        pulse_width_1_s: pw1,
        pulse_width_2_s: pw2,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::TriggerMode;

    #[test]
    fn subsample_trigger_accuracy_on_sine() {
        let fs = 15_000_000.0;
        let f = 120_000.0;
        let n = 4000;
        let phase_offset = -2.0 * std::f64::consts::PI * f * (500.37 / fs);
        let samples: Vec<f32> = (0..n)
            .map(|i| {
                let t = (i as f64) / fs;
                (2.0 * std::f64::consts::PI * f * t + phase_offset).sin() as f32
            })
            .collect();

        let cfg = TriggerConfig {
            mode: TriggerMode::Auto,
            source: 0,
            slope: TriggerSlope::Rising,
            level_volts: 0.0,
            position_frac: 0.45,
            smooth: 0,
        };
        let mut alt = true;
        let res = find_trigger(&samples, fs, 1000, &cfg, 1.0, &mut alt);
        assert!(res.triggered);
        assert!(
            (res.index_frac - 500.37).abs() < 0.05,
            "expected ~500.37, got {}",
            res.index_frac
        );
    }

    #[test]
    fn triggers_on_slow_1khz_sine_at_15msps() {
        let fs = 15_000_000.0;
        let f = 1_000.0;
        let n = 60_000; // 4 full cycles at 15 MS/s
        let samples: Vec<f32> = (0..n)
            .map(|i| {
                let t = (i as f64) / fs;
                (0.5 * (2.0 * std::f64::consts::PI * f * t).sin()) as f32
            })
            .collect();

        let cfg = TriggerConfig {
            mode: TriggerMode::Auto,
            source: 0,
            slope: TriggerSlope::Rising,
            level_volts: 0.0,
            position_frac: 0.25,
            smooth: 0,
        };
        let mut alt = true;
        let res = find_trigger(&samples, fs, 30_000, &cfg, 1.0, &mut alt);
        assert!(res.triggered, "slow 1kHz sine at 15 MS/s must trigger");
    }

    #[test]
    fn triggers_on_50mvpp_120khz_psu_ripple_at_15msps() {
        let fs = 15_000_000.0;
        let f = 120_000.0;
        let n = 16_384;
        let samples: Vec<f32> = (0..n)
            .map(|i| {
                let t = (i as f64) / fs;
                (0.025 * (2.0 * std::f64::consts::PI * f * t).sin()) as f32
            })
            .collect();

        let cfg = TriggerConfig {
            mode: TriggerMode::Auto,
            source: 0,
            slope: TriggerSlope::Rising,
            level_volts: 0.0,
            position_frac: 0.25,
            smooth: 0,
        };
        let mut alt = true;
        let res = find_trigger(&samples, fs, 2000, &cfg, 1.0, &mut alt);
        assert!(res.triggered, "50mVpp 120kHz ripple at 15 MS/s must trigger");
        let freq = 1.0 / (res.pulse_width_1_s.unwrap() + res.pulse_width_2_s.unwrap());
        assert!((freq - f).abs() < 1000.0, "expected ~120kHz, got {freq}");
    }

    #[test]
    fn triggers_with_noise_reject_smoothing() {
        let fs = 15_000_000.0;
        let f = 1_000.0;
        let n = 60_000;
        let samples: Vec<f32> = (0..n)
            .map(|i| {
                let t = (i as f64) / fs;
                let ripple = (0.5 * (2.0 * std::f64::consts::PI * f * t).sin()) as f32;
                let noise = if i % 2 == 0 { 0.01 } else { -0.01 };
                ripple + noise
            })
            .collect();

        for smooth in [1u8, 2u8] {
            let cfg = TriggerConfig {
                mode: TriggerMode::Auto,
                source: 0,
                slope: TriggerSlope::Rising,
                level_volts: 0.0,
                position_frac: 0.25,
                smooth,
            };
            let mut alt = true;
            let res = find_trigger(&samples, fs, 30_000, &cfg, 1.0, &mut alt);
            assert!(res.triggered, "smooth={smooth} must trigger on 1kHz sine");
        }
    }
}
