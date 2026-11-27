use crate::config::{
    ChannelMeasurements, FftSpectrum, NoiseBands, PowerConfig, PowerEvent, PowerEventKind,
    PowerOnAnalysis, PowerReport, RailHealth, RailSummary, TrendPoint, WindowFunction,
};
use std::collections::VecDeque;
use std::io::Write;
use std::time::{Duration, Instant};

const STANDARD_RAILS: &[(f64, f64)] = &[
    (1.0, 30.0),
    (1.2, 30.0),
    (1.5, 40.0),
    (1.8, 40.0),
    (2.5, 50.0),
    (3.3, 50.0),
    (5.0, 50.0),
    (9.0, 90.0),
    (12.0, 120.0),
    (15.0, 150.0),
    (19.0, 190.0),
    (20.0, 200.0),
    (24.0, 240.0),
    (48.0, 480.0),
];

/// Classifies a DC voltage to the nearest standard DC power rail `(signed_nominal_v, ripple_limit_mv)`.
pub fn classify_standard_rail(dc_v: f64) -> Option<(f64, f64)> {
    let mag = dc_v.abs();
    if !mag.is_finite() || mag < 0.6 {
        return None;
    }
    let sign = if dc_v < 0.0 { -1.0 } else { 1.0 };
    let mut best: Option<(f64, f64, f64)> = None;
    for &(nom, rip_mv) in STANDARD_RAILS {
        let rel = (mag - nom).abs() / nom;
        if rel <= 0.15 && best.is_none_or(|(_, _, br)| rel < br) {
            best = Some((sign * nom, rip_mv, rel));
        }
    }
    best.map(|(n, r, _)| (n, r))
}

/// Equivalent Noise Bandwidth (in FFT bins) matching `FftProcessor::build_window`.
pub const fn window_enbw(w: WindowFunction) -> f64 {
    match w {
        WindowFunction::Hann => 1.500,
        WindowFunction::Hamming => 1.363,
        WindowFunction::BlackmanHarris => 2.004,
        WindowFunction::FlatTop => 3.770,
        WindowFunction::Rectangular => 1.000,
    }
}

/// Integrates a Welch FFT spectrum into 4 Parseval-calibrated diagnostic noise bands.
pub fn compute_noise_bands(spec: &FftSpectrum, window: WindowFunction) -> NoiseBands {
    let mut p_mains = 0.0f64;
    let mut p_loop = 0.0f64;
    let mut p_smps = 0.0f64;
    let mut p_hf = 0.0f64;
    let mut smps_best_pow = -1.0f64;
    let mut smps_peak_hz = None;

    for (i, &dbv) in spec.bins_dbv.iter().enumerate().skip(1) {
        let f = (i as f64) * spec.df_hz;
        if f < 40.0 || f > 12_000_000.0 {
            continue;
        }
        let p = 10.0f64.powf(f64::from(dbv) / 10.0);
        if f < 400.0 {
            p_mains += p;
        } else if f < 20_000.0 {
            p_loop += p;
        } else if f < 1_000_000.0 {
            p_smps += p;
            if dbv > -85.0 && p > smps_best_pow {
                smps_best_pow = p;
                smps_peak_hz = Some(f);
            }
        } else {
            p_hf += p;
        }
    }

    let inv_enbw = 1.0 / window_enbw(window);
    let mains_mv_rms = (p_mains * inv_enbw).sqrt() * 1000.0;
    let loop_mv_rms = (p_loop * inv_enbw).sqrt() * 1000.0;
    let smps_mv_rms = (p_smps * inv_enbw).sqrt() * 1000.0;
    let hf_mv_rms = (p_hf * inv_enbw).sqrt() * 1000.0;

    let candidates = [
        (mains_mv_rms, "Mains Hum"),
        (loop_mv_rms, "Control Loop"),
        (smps_mv_rms, "SMPS Ripple"),
        (hf_mv_rms, "HF Ringing"),
    ];
    let (top_val, top_lbl) = candidates
        .into_iter()
        .max_by(|a, b| a.0.total_cmp(&b.0))
        .unwrap_or((0.0, "Quiet"));
    let dominant_label = if top_val < 0.5 { "Quiet" } else { top_lbl };

    NoiseBands {
        mains_mv_rms,
        loop_mv_rms,
        smps_mv_rms,
        hf_mv_rms,
        smps_peak_hz,
        dominant_label,
    }
}

/// Analyzes a DC power-on turn-on ramp capture for 10%->90% rise time, overshoot %, and monotonicity.
pub fn analyze_power_on_ramp(samples: &[f32], sample_rate: f64) -> Option<PowerOnAnalysis> {
    if samples.len() < 64 || sample_rate <= 0.0 {
        return None;
    }
    let pre_n = (samples.len() / 10).clamp(6, samples.len() / 3);
    let post_n = ((samples.len() * 15) / 100).clamp(8, samples.len() / 3);
    let mut pre: Vec<f32> = samples[..pre_n].to_vec();
    let mut post: Vec<f32> = samples[samples.len() - post_n..].to_vec();
    pre.sort_by(|a, b| a.total_cmp(b));
    post.sort_by(|a, b| a.total_cmp(b));
    let v_low = f64::from(pre[pre.len() / 2]);
    let v_final = f64::from(post[post.len() / 2]);
    let dv = v_final - v_low;
    if dv < 0.4 {
        return None;
    }

    let v10 = (v_low + 0.10 * dv) as f32;
    let v90 = (v_low + 0.90 * dv) as f32;
    let i10 = samples.iter().position(|&v| v >= v10)?;
    let i90 = i10 + samples[i10..].iter().position(|&v| v >= v90)?;

    let frac10 = if i10 > 0 {
        let d = (samples[i10] - samples[i10 - 1]).max(1e-6);
        ((i10 - 1) as f64) + f64::from((v10 - samples[i10 - 1]) / d).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let frac90 = if i90 > 0 {
        let d = (samples[i90] - samples[i90 - 1]).max(1e-6);
        ((i90 - 1) as f64) + f64::from((v90 - samples[i90 - 1]) / d).clamp(0.0, 1.0)
    } else {
        i90 as f64
    };
    let rise_time_10_90_ms = (((frac90 - frac10).max(0.0)) / sample_rate) * 1000.0;

    let mut vmax = v_final;
    for &s in &samples[i10..] {
        let v = f64::from(s);
        if v > vmax {
            vmax = v;
        }
    }
    let overshoot_pct = ((vmax - v_final).max(0.0) / dv) * 100.0;

    let dip_tol = 0.04 * dv;
    let mut run_hi = f64::from(samples[i10]);
    let mut monotonic = true;
    for &s in &samples[i10..=i90] {
        let v = f64::from(s);
        if v > run_hi {
            run_hi = v;
        } else if v < run_hi - dip_tol {
            monotonic = false;
            break;
        }
    }

    Some(PowerOnAnalysis {
        v_low,
        v_final,
        rise_time_10_90_ms,
        overshoot_pct,
        monotonic,
    })
}

struct ActiveWatchdogEvent {
    kind: PowerEventKind,
    started_at: Instant,
    peak_v: f64,
    ref_v: f64,
}

pub struct PowerAnalyzer {
    started_at: Instant,
    dc_window: VecDeque<(Instant, f64)>,
    bucket_start: Instant,
    b_dc_sum: f64,
    b_dc_cnt: usize,
    b_min_v: f64,
    b_max_v: f64,
    b_rip_max: f64,
    b_ac_rms_max: f64,
    trend: VecDeque<TrendPoint>,
    session_min_v: f64,
    session_max_v: f64,
    session_max_ripple_mv: f64,
    events: VecDeque<PowerEvent>,
    total_event_count: u32,
    worst_dip_v: Option<f64>,
    worst_peak_v: Option<f64>,
    active_evt: Option<ActiveWatchdogEvent>,
    last_power_on: Option<PowerOnAnalysis>,
}

impl PowerAnalyzer {
    pub fn new() -> Self {
        let now = Instant::now();
        Self {
            started_at: now,
            dc_window: VecDeque::with_capacity(64),
            bucket_start: now,
            b_dc_sum: 0.0,
            b_dc_cnt: 0,
            b_min_v: f64::INFINITY,
            b_max_v: f64::NEG_INFINITY,
            b_rip_max: 0.0,
            b_ac_rms_max: 0.0,
            trend: VecDeque::with_capacity(3600),
            session_min_v: f64::INFINITY,
            session_max_v: f64::NEG_INFINITY,
            session_max_ripple_mv: 0.0,
            events: VecDeque::with_capacity(32),
            total_event_count: 0,
            worst_dip_v: None,
            worst_peak_v: None,
            active_evt: None,
            last_power_on: None,
        }
    }

    pub fn clear(&mut self) {
        let now = Instant::now();
        self.started_at = now;
        self.dc_window.clear();
        self.bucket_start = now;
        self.b_dc_sum = 0.0;
        self.b_dc_cnt = 0;
        self.b_min_v = f64::INFINITY;
        self.b_max_v = f64::NEG_INFINITY;
        self.b_rip_max = 0.0;
        self.b_ac_rms_max = 0.0;
        self.trend.clear();
        self.session_min_v = f64::INFINITY;
        self.session_max_v = f64::NEG_INFINITY;
        self.session_max_ripple_mv = 0.0;
        self.events.clear();
        self.total_event_count = 0;
        self.worst_dip_v = None;
        self.worst_peak_v = None;
        self.active_evt = None;
        self.last_power_on = None;
    }

    #[allow(clippy::too_many_arguments)]
    pub fn update(
        &mut self,
        channel: usize,
        m: ChannelMeasurements,
        sw_ac_coupling: bool,
        fft: Option<&FftSpectrum>,
        window: WindowFunction,
        power_cfg: PowerConfig,
        single_ramp_samples: Option<(&[f32], f64)>,
    ) -> PowerReport {
        let now = Instant::now();
        if !m.valid {
            return PowerReport {
                channel,
                ..Default::default()
            };
        }

        let true_min = if sw_ac_coupling { m.vmean + m.vmin } else { m.vmin };
        let true_max = if sw_ac_coupling { m.vmean + m.vmax } else { m.vmax };
        self.step_at(
            now,
            channel,
            m.vmean,
            true_min,
            true_max,
            m.vpp_p98,
            m.vpp,
            m.vac_rms,
            fft,
            window,
            power_cfg,
            single_ramp_samples,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn step_at(
        &mut self,
        now: Instant,
        channel: usize,
        dc_v: f64,
        true_min_v: f64,
        true_max_v: f64,
        ripple_p98_v: f64,
        peak_spikes_v: f64,
        ac_rms_v: f64,
        fft: Option<&FftSpectrum>,
        window: WindowFunction,
        power_cfg: PowerConfig,
        single_ramp_samples: Option<(&[f32], f64)>,
    ) -> PowerReport {
        // 1. 500 ms rolling DMM average for jitter-free rail voltage readout
        self.dc_window.push_back((now, dc_v));
        while self
            .dc_window
            .front()
            .is_some_and(|(t, _)| now.saturating_duration_since(*t) > Duration::from_millis(500))
        {
            self.dc_window.pop_front();
        }
        let stabilized_dc_v = if self.dc_window.is_empty() {
            dc_v
        } else {
            self.dc_window.iter().map(|(_, v)| *v).sum::<f64>() / (self.dc_window.len() as f64)
        };

        // 2. Auto-rail classification + Pass/Warn/Fail health
        let (nominal_v, ripple_limit_mv) = match classify_standard_rail(stabilized_dc_v) {
            Some((n, r)) => (Some(n), r),
            None => (None, (stabilized_dc_v.abs() * 0.01 * 1000.0).max(50.0)),
        };
        let ripple_p98_mv = ripple_p98_v * 1000.0;
        let peak_spikes_mv = peak_spikes_v * 1000.0;
        let ripple_pct = if stabilized_dc_v.abs() > 0.1 {
            (ripple_p98_v / stabilized_dc_v.abs()) * 100.0
        } else {
            0.0
        };
        let (error_mv, error_pct) = match nominal_v {
            Some(nom) if nom.abs() > 1e-6 => {
                let err = stabilized_dc_v - nom;
                (err * 1000.0, (err / nom) * 100.0)
            }
            _ => (0.0, 0.0),
        };
        let health = if stabilized_dc_v.abs() < 0.2 && ac_rms_v < 0.01 {
            RailHealth::NoSignal
        } else if nominal_v.is_some() {
            if error_pct.abs() > 5.0 || ripple_p98_mv > ripple_limit_mv * 1.5 {
                RailHealth::Fail
            } else if error_pct.abs() > 2.5 || ripple_p98_mv > ripple_limit_mv {
                RailHealth::Warn
            } else {
                RailHealth::Pass
            }
        } else if ripple_p98_mv > ripple_limit_mv {
            RailHealth::Warn
        } else {
            RailHealth::Pass
        };

        // 3. Session bounds & 100 ms strip-chart logger
        self.session_min_v = self.session_min_v.min(true_min_v);
        self.session_max_v = self.session_max_v.max(true_max_v);
        self.session_max_ripple_mv = self.session_max_ripple_mv.max(ripple_p98_mv);

        self.b_dc_sum += dc_v;
        self.b_dc_cnt += 1;
        self.b_min_v = self.b_min_v.min(true_min_v);
        self.b_max_v = self.b_max_v.max(true_max_v);
        self.b_rip_max = self.b_rip_max.max(ripple_p98_v);
        self.b_ac_rms_max = self.b_ac_rms_max.max(ac_rms_v);

        if now.saturating_duration_since(self.bucket_start) >= Duration::from_millis(100)
            || self.trend.is_empty()
        {
            let elapsed_s = now.saturating_duration_since(self.started_at).as_secs_f64();
            let pt = TrendPoint {
                elapsed_s,
                dc_v: (self.b_dc_sum / (self.b_dc_cnt.max(1) as f64)) as f32,
                min_v: self.b_min_v as f32,
                max_v: self.b_max_v as f32,
                ripple_p98_v: self.b_rip_max as f32,
                ac_rms_v: self.b_ac_rms_max as f32,
            };
            if self.trend.len() >= 3600 {
                self.trend.pop_front();
            }
            self.trend.push_back(pt);
            self.bucket_start = now;
            self.b_dc_sum = 0.0;
            self.b_dc_cnt = 0;
            self.b_min_v = f64::INFINITY;
            self.b_max_v = f64::NEG_INFINITY;
            self.b_rip_max = 0.0;
            self.b_ac_rms_max = 0.0;
        }

        // 4. Watchdog Event Trap (Brownout / Overshoot)
        if power_cfg.watchdog_enabled {
            let ref_v = nominal_v.unwrap_or(stabilized_dc_v);
            if ref_v.abs() >= 0.5 {
                let tol = (power_cfg.watchdog_tol_pct.clamp(0.5, 50.0) / 100.0) * ref_v.abs();
                let lo_thresh = ref_v - tol;
                let hi_thresh = ref_v + tol;

                let breach = if true_min_v < lo_thresh {
                    Some((PowerEventKind::Brownout, true_min_v))
                } else if true_max_v > hi_thresh {
                    Some((PowerEventKind::Overshoot, true_max_v))
                } else {
                    None
                };

                if let Some((kind, extreme_v)) = breach {
                    self.worst_dip_v = Some(self.worst_dip_v.map_or(true_min_v, |w| w.min(true_min_v)));
                    self.worst_peak_v = Some(self.worst_peak_v.map_or(true_max_v, |w| w.max(true_max_v)));
                    match &mut self.active_evt {
                        Some(act) if act.kind == kind => {
                            if kind == PowerEventKind::Brownout {
                                act.peak_v = act.peak_v.min(extreme_v);
                            } else {
                                act.peak_v = act.peak_v.max(extreme_v);
                            }
                        }
                        Some(_) => {
                            if let Some(prev) = self.active_evt.take() {
                                self.push_finished_event(prev, now);
                            }
                            self.active_evt = Some(ActiveWatchdogEvent {
                                kind,
                                started_at: now,
                                peak_v: extreme_v,
                                ref_v,
                            });
                        }
                        None => {
                            self.active_evt = Some(ActiveWatchdogEvent {
                                kind,
                                started_at: now,
                                peak_v: extreme_v,
                                ref_v,
                            });
                        }
                    }
                } else if let Some(prev) = self.active_evt.take() {
                    self.push_finished_event(prev, now);
                }
            }
        } else if let Some(prev) = self.active_evt.take() {
            self.push_finished_event(prev, now);
        }

        // 5. 4-Band Noise Root-Cause Breakdown
        let bands = fft
            .map(|spec| compute_noise_bands(spec, window))
            .unwrap_or_default();

        // 6. Power-On Ramp Analysis (when a Single capture just fired)
        if let Some((samples, sr)) = single_ramp_samples {
            if let Some(pa) = analyze_power_on_ramp(samples, sr) {
                self.last_power_on = Some(pa);
            }
        }

        let skip = self.trend.len().saturating_sub(600);
        let trend_tail: Vec<TrendPoint> = self.trend.iter().skip(skip).copied().collect();

        PowerReport {
            channel,
            rail: RailSummary {
                stabilized_dc_v,
                nominal_v,
                error_mv,
                error_pct,
                ripple_p98_mv,
                peak_spikes_mv,
                ripple_pct,
                ripple_limit_mv,
                health,
            },
            bands,
            trend: trend_tail,
            session_min_v: self.session_min_v,
            session_max_v: self.session_max_v,
            session_max_ripple_mv: self.session_max_ripple_mv,
            events: self.events.iter().copied().collect(),
            total_event_count: self.total_event_count,
            worst_dip_v: self.worst_dip_v,
            worst_peak_v: self.worst_peak_v,
            power_on: self.last_power_on,
        }
    }

    fn push_finished_event(&mut self, act: ActiveWatchdogEvent, now: Instant) {
        let elapsed_s = act.started_at.saturating_duration_since(self.started_at).as_secs_f64();
        let duration_ms = now
            .saturating_duration_since(act.started_at)
            .as_secs_f64()
            .max(0.016)
            * 1000.0;
        let evt = PowerEvent {
            elapsed_s,
            kind: act.kind,
            peak_v: act.peak_v,
            ref_v: act.ref_v,
            delta_mv: (act.peak_v - act.ref_v) * 1000.0,
            duration_ms,
        };
        if self.events.len() >= 32 {
            self.events.pop_front();
        }
        self.events.push_back(evt);
        self.total_event_count = self.total_event_count.saturating_add(1);
    }

    pub fn write_trend_csv(&self, path: &std::path::Path) -> Result<usize, String> {
        if self.trend.is_empty() {
            return Err("No power-line trend samples recorded yet".to_string());
        }
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                let _ = std::fs::create_dir_all(parent);
            }
        }
        let mut file = std::fs::File::create(path).map_err(|e| format!("Export failed: {e}"))?;
        let _ = writeln!(file, "elapsed_s,dc_v,min_v,max_v,ripple_p98_v,ac_rms_v");
        for p in &self.trend {
            let _ = writeln!(
                file,
                "{:.3},{:.5},{:.5},{:.5},{:.5},{:.5}",
                p.elapsed_s, p.dc_v, p.min_v, p.max_v, p.ripple_p98_v, p.ac_rms_v
            );
        }
        Ok(self.trend.len())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::fft::FftProcessor;
    use std::f64::consts::PI;

    #[test]
    fn classifies_standard_rails_and_atx_health() {
        assert_eq!(classify_standard_rail(11.94).unwrap().0, 12.0);
        assert_eq!(classify_standard_rail(3.31).unwrap().0, 3.3);
        assert_eq!(classify_standard_rail(19.12).unwrap().0, 19.0);
        assert!(classify_standard_rail(0.25).is_none());

        let mut pa = PowerAnalyzer::new();
        let m_ok = ChannelMeasurements {
            valid: true,
            vmin: 11.90,
            vmax: 11.98,
            vpp: 0.08,
            vpp_p98: 0.04,
            vmean: 11.94,
            vrms: 11.94,
            vac_rms: 0.015,
            raw_bnc_peak_abs: 1.2,
            freq_hz: None,
            period_s: None,
            duty_pct: None,
            clipped: false,
        };
        let r_ok = pa.update(0, m_ok, false, None, WindowFunction::Hann, PowerConfig::default(), None);
        assert_eq!(r_ok.rail.health, RailHealth::Pass);

        let mut pa_fail = PowerAnalyzer::new();
        let m_bad = ChannelMeasurements {
            valid: true,
            vmin: 4.55,
            vmax: 4.75,
            vpp: 0.20,
            vpp_p98: 0.04,
            vmean: 4.65, // -7% undervolt on 5V rail
            vrms: 4.65,
            vac_rms: 0.015,
            raw_bnc_peak_abs: 4.75,
            freq_hz: None,
            period_s: None,
            duty_pct: None,
            clipped: false,
        };
        let r_bad = pa_fail.update(0, m_bad, false, None, WindowFunction::Hann, PowerConfig::default(), None);
        assert_eq!(r_bad.rail.nominal_v, Some(5.0));
        assert_eq!(r_bad.rail.health, RailHealth::Fail);
    }

    #[test]
    fn noise_bands_parseval_accuracy_across_4_bands() {
        // Test Mains (100Hz = 10mVrms) + Loop (5kHz = 20mVrms) at 50kS/s
        let fs_lo = 50_000.0;
        let s_lo: Vec<f32> = (0..16_384)
            .map(|i| {
                let t = (i as f64) / fs_lo;
                (0.010 * std::f64::consts::SQRT_2 * (2.0 * PI * 100.0 * t).sin()
                    + 0.020 * std::f64::consts::SQRT_2 * (2.0 * PI * 5_000.0 * t).sin()) as f32
            })
            .collect();
        let mut fft = FftProcessor::new();
        let spec_lo = fft.compute(&s_lo, fs_lo, WindowFunction::Hann, false).unwrap();
        let bands_lo = compute_noise_bands(&spec_lo, WindowFunction::Hann);
        assert!(
            (bands_lo.mains_mv_rms - 10.0).abs() < 1.5,
            "expected ~10.0 mVrms Mains, got {:.2}",
            bands_lo.mains_mv_rms
        );
        assert!(
            (bands_lo.loop_mv_rms - 20.0).abs() < 3.0,
            "expected ~20.0 mVrms Loop, got {:.2}",
            bands_lo.loop_mv_rms
        );

        // Test SMPS (120kHz = 50mVrms) + HF (3MHz = 15mVrms) at 12MS/s
        let fs_hi = 12_000_000.0;
        let s_hi: Vec<f32> = (0..65_536)
            .map(|i| {
                let t = (i as f64) / fs_hi;
                (0.050 * std::f64::consts::SQRT_2 * (2.0 * PI * 120_000.0 * t).sin()
                    + 0.015 * std::f64::consts::SQRT_2 * (2.0 * PI * 3_000_000.0 * t).sin()) as f32
            })
            .collect();
        fft.reset_avg();
        let spec_hi = fft.compute(&s_hi, fs_hi, WindowFunction::Hann, false).unwrap();
        let bands_hi = compute_noise_bands(&spec_hi, WindowFunction::Hann);
        assert!(
            (bands_hi.smps_mv_rms - 50.0).abs() < 7.0,
            "expected ~50.0 mVrms SMPS, got {:.2}",
            bands_hi.smps_mv_rms
        );
        assert!(
            (bands_hi.hf_mv_rms - 15.0).abs() < 2.5,
            "expected ~15.0 mVrms HF, got {:.2}",
            bands_hi.hf_mv_rms
        );
        assert!(
            (bands_hi.smps_peak_hz.unwrap() - 120_000.0).abs() < 500.0,
            "expected SMPS peak ~120kHz, got {:?}",
            bands_hi.smps_peak_hz
        );
    }

    #[test]
    fn watchdog_traps_brownout_and_overshoot_events() {
        let mut pa = PowerAnalyzer::new();
        let cfg = PowerConfig {
            watchdog_enabled: true,
            watchdog_tol_pct: 5.0, // +-0.6V on 12V
        };
        let t0 = Instant::now();
        let _ = pa.step_at(t0, 0, 12.0, 11.95, 12.05, 0.05, 0.08, 0.02, None, WindowFunction::Hann, cfg, None);
        // Dip below 11.4 V
        let _ = pa.step_at(
            t0 + Duration::from_millis(50),
            0, 11.6, 10.90, 12.02, 0.05, 1.1, 0.2, None, WindowFunction::Hann, cfg, None,
        );
        // Recover -> pushes Brownout event
        let _ = pa.step_at(
            t0 + Duration::from_millis(80),
            0, 12.0, 11.96, 12.04, 0.04, 0.08, 0.02, None, WindowFunction::Hann, cfg, None,
        );
        // Overshoot above 12.6 V
        let _ = pa.step_at(
            t0 + Duration::from_millis(120),
            0, 12.4, 11.98, 13.10, 0.05, 1.1, 0.2, None, WindowFunction::Hann, cfg, None,
        );
        // Recover -> pushes Overshoot event
        let rep = pa.step_at(
            t0 + Duration::from_millis(160),
            0, 12.0, 11.96, 12.04, 0.04, 0.08, 0.02, None, WindowFunction::Hann, cfg, None,
        );
        assert_eq!(rep.total_event_count, 2);
        assert!((rep.worst_dip_v.unwrap() - 10.90).abs() < 0.01);
        assert!((rep.worst_peak_v.unwrap() - 13.10).abs() < 0.01);
        assert_eq!(rep.events[0].kind, PowerEventKind::Brownout);
        assert_eq!(rep.events[1].kind, PowerEventKind::Overshoot);
    }

    #[test]
    fn power_on_ramp_measures_rise_time_overshoot_and_monotonicity() {
        let fs = 100_000.0; // 50 ms capture = 5000 samples
        let n = 5000usize;
        // 0V for 10 ms, 5.0 ms linear rise to 5.0V with 6% overshoot (5.30V) decaying back to 5.0V
        let mut ramp = Vec::with_capacity(n);
        for i in 0..n {
            let t_ms = (i as f64 / fs) * 1000.0;
            let v = if t_ms < 10.0 {
                0.0
            } else if t_ms < 15.0 {
                let u = (t_ms - 10.0) / 5.0; // 10->90% = 4.0 ms
                5.0 * u + if u > 0.9 { 0.30 * (u - 0.9) / 0.1 } else { 0.0 }
            } else {
                5.0 + 0.30 * (-(t_ms - 15.0) / 3.0).exp()
            };
            ramp.push(v as f32);
        }

        let res = analyze_power_on_ramp(&ramp, fs).unwrap();
        assert!((res.v_final - 5.0).abs() < 0.08, "v_final={}", res.v_final);
        assert!(
            (res.rise_time_10_90_ms - 4.0).abs() < 0.3,
            "expected ~4.0 ms rise time, got {}",
            res.rise_time_10_90_ms
        );
        assert!(
            (res.overshoot_pct - 6.0).abs() < 1.5,
            "expected ~6% overshoot, got {}",
            res.overshoot_pct
        );
        assert!(res.monotonic, "clean ramp must be monotonic");

        // Inject a mid-ramp boot droop -> non-monotonic!
        ramp[1250] -= 0.50;
        let res_dip = analyze_power_on_ramp(&ramp, fs).unwrap();
        assert!(!res_dip.monotonic, "boot dip must flag monotonic=false");
    }
}
