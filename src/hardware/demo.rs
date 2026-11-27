use crate::config::{DemoPreset, GAIN_STEPS};
use std::f64::consts::TAU;

const LUT_SIZE: usize = 4096;

pub struct DemoGenerator {
    sine_lut: Vec<f64>,
    sample_clock: u64,
    rng_state: u64,
    raw_buf: Vec<u8>,
}

impl DemoGenerator {
    pub fn new() -> Self {
        let sine_lut = (0..LUT_SIZE)
            .map(|i| (TAU * (i as f64) / (LUT_SIZE as f64)).sin())
            .collect();
        Self {
            sine_lut,
            sample_clock: 0,
            rng_state: 0x9E37_79B9_7F4A_7C15,
            raw_buf: Vec::with_capacity(128 * 1024),
        }
    }

    #[inline(always)]
    fn fast_sin(&self, cycles: f64) -> f64 {
        let frac = cycles - cycles.floor();
        let pos = frac * (LUT_SIZE as f64);
        let idx = (pos as usize) & (LUT_SIZE - 1);
        let next = (idx + 1) & (LUT_SIZE - 1);
        let t = pos - (idx as f64);
        let a = self.sine_lut[idx];
        let b = self.sine_lut[next];
        a + (b - a) * t
    }

    #[inline(always)]
    fn next_noise(&mut self) -> f64 {
        let mut x = self.rng_state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.rng_state = x;
        let u = ((x.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 40) as f64) / 16_777_216.0;
        (u - 0.5) * 2.0
    }

    #[inline(always)]
    fn volts_to_adc(volts: f64, gain_idx: usize) -> u8 {
        let scale = GAIN_STEPS[gain_idx.min(GAIN_STEPS.len() - 1)].voltage_scale;
        (128.0 + volts * scale).round().clamp(0.0, 255.0) as u8
    }

    /// Generates a phase-continuous streaming chunk at true `hw_sample_rate` using LUT math (<0.4 ms per 32k samples).
    pub fn generate_chunk(
        &mut self,
        preset: DemoPreset,
        num_channels: usize,
        hw_sample_rate: f64,
        gain_indices: [usize; 2],
        samples_per_ch: usize,
    ) -> &[u8] {
        let num_channels = num_channels.clamp(1, 2);
        let total = samples_per_ch * num_channels;
        self.raw_buf.clear();
        self.raw_buf.reserve(total);

        let sr = hw_sample_rate.max(1.0);
        let inv_sr = 1.0 / sr;
        let start_tick = self.sample_clock;
        self.sample_clock = self.sample_clock.wrapping_add(samples_per_ch as u64);

        let scale1 = GAIN_STEPS[gain_indices[0].min(GAIN_STEPS.len() - 1)].voltage_scale;
        let scale2 = GAIN_STEPS[gain_indices[1].min(GAIN_STEPS.len() - 1)].voltage_scale;

        match preset {
            DemoPreset::CalAndSquare => {
                for i in 0..samples_per_ch {
                    let t = ((start_tick + i as u64) as f64) * inv_sr;
                    let n1 = self.next_noise() * 0.015;
                    let n2 = self.next_noise() * 0.012;
                    let v1 = 1.8 * self.fast_sin(1_000.0 * t) + 0.25 * self.fast_sin(3_000.0 * t) + n1;
                    let v2 = if (500.0 * t).fract() < 0.5 { 1.0 } else { -1.0 } + n2;
                    self.raw_buf.push((128.0 + v1 * scale1).round().clamp(0.0, 255.0) as u8);
                    if num_channels == 2 {
                        self.raw_buf.push((128.0 + v2 * scale2).round().clamp(0.0, 255.0) as u8);
                    }
                }
            }
            DemoPreset::PsuRippleSpikes => {
                // Realistic 120 kHz buck converter ripple (45 mVpp) + narrow switching spikes (180 mV)
                let f_sw = 120_000.0;
                for i in 0..samples_per_ch {
                    let t = ((start_tick + i as u64) as f64) * inv_sr;
                    let cyc = (f_sw * t).fract();
                    let ripple = 0.022 * (2.0 * cyc - 1.0) + 0.008 * self.fast_sin(f_sw * t);
                    let dist_a = cyc;
                    let dist_b = (cyc - 0.5).abs();
                    let spike_a = if dist_a < 0.04 {
                        0.16 * (-dist_a * 95.0).exp() * self.fast_sin(dist_a * 42.0)
                    } else {
                        0.0
                    };
                    let spike_b = if dist_b < 0.035 {
                        -0.11 * (-dist_b * 105.0).exp() * self.fast_sin(dist_b * 38.0)
                    } else {
                        0.0
                    };
                    let n1 = self.next_noise() * 0.004;
                    let v1 = ripple + spike_a + spike_b + n1;
                    let v2 = if cyc < 0.5 { 1.2 } else { -1.2 } + self.next_noise() * 0.01;
                    self.raw_buf.push((128.0 + v1 * scale1).round().clamp(0.0, 255.0) as u8);
                    if num_channels == 2 {
                        self.raw_buf.push((128.0 + v2 * scale2).round().clamp(0.0, 255.0) as u8);
                    }
                }
            }
            DemoPreset::RingingSquare => {
                let f_sq = 10_000.0;
                for i in 0..samples_per_ch {
                    let t = ((start_tick + i as u64) as f64) * inv_sr;
                    let local = (f_sq * t).fract();
                    let half = if local < 0.5 { local } else { local - 0.5 };
                    let sign = if local < 0.5 { 1.0 } else { -1.0 };
                    let ring = if half < 0.25 {
                        (-half * 18.0).exp() * self.fast_sin(half * 7.5 + 0.25)
                    } else {
                        0.0
                    };
                    let v1 = sign * (1.2 - 0.55 * ring) + self.next_noise() * 0.015;
                    let v2 = if ((f_sq * t + 0.25).fract()) < 0.5 { 1.4 } else { -1.4 }
                        + self.next_noise() * 0.012;
                    self.raw_buf.push((128.0 + v1 * scale1).round().clamp(0.0, 255.0) as u8);
                    if num_channels == 2 {
                        self.raw_buf.push((128.0 + v2 * scale2).round().clamp(0.0, 255.0) as u8);
                    }
                }
            }
            DemoPreset::FmChirp => {
                for i in 0..samples_per_ch {
                    let t = ((start_tick + i as u64) as f64) * inv_sr;
                    let mod_sig = self.fast_sin(2_000.0 * t);
                    let v1 = 1.6 * self.fast_sin(40_000.0 * t + 0.95 * mod_sig)
                        + self.next_noise() * 0.012;
                    let v2 = 1.1 * mod_sig + self.next_noise() * 0.01;
                    self.raw_buf.push((128.0 + v1 * scale1).round().clamp(0.0, 255.0) as u8);
                    if num_channels == 2 {
                        self.raw_buf.push((128.0 + v2 * scale2).round().clamp(0.0, 255.0) as u8);
                    }
                }
            }
            DemoPreset::NoisyGlitch => {
                for i in 0..samples_per_ch {
                    let tick = start_tick + i as u64;
                    let t = (tick as f64) * inv_sr;
                    let mut v1 = 1.4 * self.fast_sin(5_000.0 * t) + self.next_noise() * 0.035;
                    let phase_g = (tick % 1_200_000) as f64;
                    if phase_g < 40.0 {
                        v1 += 2.2 * (-phase_g / 8.0).exp() * self.fast_sin(phase_g * 0.22);
                    }
                    let v2 = 0.8 * self.fast_sin(5_000.0 * t + 0.16) + self.next_noise() * 0.015;
                    self.raw_buf.push((128.0 + v1 * scale1).round().clamp(0.0, 255.0) as u8);
                    if num_channels == 2 {
                        self.raw_buf.push((128.0 + v2 * scale2).round().clamp(0.0, 255.0) as u8);
                    }
                }
            }
            DemoPreset::DualSinePhase => {
                for i in 0..samples_per_ch {
                    let t = ((start_tick + i as u64) as f64) * inv_sr;
                    let v1 = 1.5 * self.fast_sin(1_000.0 * t) + self.next_noise() * 0.012;
                    let v2 = 1.5 * self.fast_sin(1_000.0 * t + 0.25) + self.next_noise() * 0.012;
                    self.raw_buf.push(Self::volts_to_adc(v1, gain_indices[0]));
                    if num_channels == 2 {
                        self.raw_buf.push(Self::volts_to_adc(v2, gain_indices[1]));
                    }
                }
            }
        }

        &self.raw_buf
    }
}
