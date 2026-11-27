use serde::{Deserialize, Serialize};
use std::path::PathBuf;

// Hantek DSO-6022BE USB IDs & firmware constants (from OpenHantek6022 modelDSO6022.cpp)
pub const VID_LOADER: u16 = 0x04B4;
pub const PID_6022BE: u16 = 0x6022;
pub const PID_DSO2020: u16 = 0x2020;

pub const VID_ACTIVE: u16 = 0x04B5;
pub const PID_ACTIVE: u16 = 0x6022;
pub const MIN_FW_VER: u16 = 0x0210;

pub const EP_BULK_IN: u8 = 0x86;

pub const DIVS_TIME: f64 = 10.0;
pub const DIVS_VOLTAGE: f64 = 8.0;

#[derive(Debug, Clone, Copy)]
pub struct GainStep {
    pub hw_gain: u8,
    pub v_per_div: f64,
    pub voltage_scale: f64,
}

impl GainStep {
    /// Physical BNC full-scale peak voltage before 8-bit ADC saturation (0x00 / 0xFF).
    pub const fn bnc_full_scale(self) -> f64 {
        127.0 / self.voltage_scale
    }
}

pub const SW_AC_VDIV_STEPS: &[f64] = &[
    0.005, 0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1.0, 2.0, 5.0, 10.0, 20.0, 50.0,
];

/// Step through software-AC vertical scale presets (used when digital ripple zoom is active).
pub fn step_sw_ac_vdiv(current: f64, dir: isize) -> f64 {
    let cur_idx = SW_AC_VDIV_STEPS
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| {
            ((*a - current).abs())
                .partial_cmp(&((*b - current).abs()))
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .map(|(i, _)| i)
        .unwrap_or(0);
    let next = (cur_idx as isize + dir).clamp(0, (SW_AC_VDIV_STEPS.len() - 1) as isize);
    SW_AC_VDIV_STEPS[next as usize]
}

pub const GAIN_STEPS: [GainStep; 8] = [
    GainStep { hw_gain: 10, v_per_div: 0.02, voltage_scale: 250.0 },
    GainStep { hw_gain: 10, v_per_div: 0.05, voltage_scale: 250.0 },
    GainStep { hw_gain: 10, v_per_div: 0.10, voltage_scale: 250.0 },
    GainStep { hw_gain: 5, v_per_div: 0.20, voltage_scale: 126.25 },
    GainStep { hw_gain: 2, v_per_div: 0.50, voltage_scale: 49.50 },
    GainStep { hw_gain: 1, v_per_div: 1.00, voltage_scale: 24.75 },
    GainStep { hw_gain: 1, v_per_div: 2.00, voltage_scale: 24.75 },
    GainStep { hw_gain: 1, v_per_div: 5.00, voltage_scale: 24.75 },
];

pub const MAX_SR_SINGLE_CH: f64 = 30_000_000.0;
pub const MAX_SR_DUAL_CH: f64 = 15_000_000.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum SampleRateMode {
    CleanMax,
    Max,
    Burst48M,
    Rate10M,
    Rate5M,
    Rate1M,
}

impl SampleRateMode {
    pub const ALL: [Self; 6] = [
        Self::CleanMax,
        Self::Max,
        Self::Burst48M,
        Self::Rate10M,
        Self::Rate5M,
        Self::Rate1M,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::CleanMax => "Clean (24M / 12M)",
            Self::Max => "Max (30M / 15M)",
            Self::Burst48M => "48M Burst (CH1)",
            Self::Rate10M => "10 MS/s",
            Self::Rate5M => "5 MS/s",
            Self::Rate1M => "1 MS/s",
        }
    }
}

pub fn resolve_hw_sample_rate(mode: SampleRateMode, single_ch: bool) -> (f64, u8) {
    match mode {
        SampleRateMode::CleanMax => {
            if single_ch {
                (24_000_000.0, 24)
            } else {
                (12_000_000.0, 12)
            }
        }
        SampleRateMode::Max => {
            if single_ch {
                (MAX_SR_SINGLE_CH, 30)
            } else {
                (MAX_SR_DUAL_CH, 15)
            }
        }
        SampleRateMode::Burst48M => {
            if single_ch {
                (48_000_000.0, 48)
            } else {
                (MAX_SR_DUAL_CH, 15)
            }
        }
        SampleRateMode::Rate10M => (10_000_000.0, 10),
        SampleRateMode::Rate5M => (5_000_000.0, 5),
        SampleRateMode::Rate1M => (1_000_000.0, 1),
    }
}

/// Encodes hardware AC/DC PhotoMOS coupling byte for `CMD_SETCOUPLING` (`0xE5`).
/// Matches `OpenHantek6022` `ControlSetCoupling`: bit 0 = CH1 DC (1) / AC (0), bit 4 = CH2 DC (1) / AC (0).
pub const fn encode_hw_coupling(ch1_ac: bool, ch2_ac: bool) -> u8 {
    let ch1 = if ch1_ac { 0x00 } else { 0x01 };
    let ch2 = if ch2_ac { 0x00 } else { 0x10 };
    ch1 | ch2
}

pub const TIMEBASES: &[f64] = &[
    50e-9, 100e-9, 200e-9, 500e-9, 1e-6, 2e-6, 5e-6, 10e-6, 20e-6, 50e-6, 100e-6, 200e-6, 500e-6,
    1e-3, 2e-3, 5e-3, 10e-3, 20e-3, 50e-3, 100e-3, 200e-3, 500e-3,
];

pub const CAL_FREQ_STEPS: &[f64] = &[
    32.0, 40.0, 50.0, 60.0, 80.0, 100.0, 120.0, 160.0, 200.0, 250.0, 300.0, 400.0, 440.0, 500.0,
    600.0, 660.0, 800.0, 1000.0, 1200.0, 1600.0, 2000.0, 2500.0, 3000.0, 4000.0, 5000.0, 6000.0,
    8000.0, 10e3, 12e3, 16e3, 20e3, 25e3, 30e3, 40e3, 50e3, 60e3, 80e3, 100e3,
];

pub fn encode_cal_freq(calfreq: f64) -> u8 {
    if calfreq < 1000.0 {
        let cf = 100 + (calfreq / 10.0).round() as u32;
        if cf == 110 {
            0
        } else {
            cf.min(255) as u8
        }
    } else if calfreq <= 5500.0 && (calfreq.round() as u32) % 1000 != 0 {
        (200 + (calfreq / 100.0).round() as u32).min(255) as u8
    } else {
        (calfreq / 1000.0).round().clamp(1.0, 100.0) as u8
    }
}

/// 80-byte EEPROM calibration layout matching openhantek/src/hantekprotocol/definitions.h
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CalibrationData {
    pub off_ls: [[u8; 2]; 8],
    pub off_hs: [[u8; 2]; 8],
    pub gain: [[u8; 2]; 8],
    pub fine_ls: [[u8; 2]; 8],
    pub fine_hs: [[u8; 2]; 8],
    #[serde(default)]
    pub offset_corr: [[f64; 2]; 8],
    #[serde(default)]
    pub offset_corr_hs: [[f64; 2]; 8],
    #[serde(default = "default_gain_corr")]
    pub gain_corr: [[f64; 2]; 8],
    #[serde(default = "default_probe_10x_corr")]
    pub probe_10x_corr: [f64; 2],
}

fn default_gain_corr() -> [[f64; 2]; 8] {
    [[1.0; 2]; 8]
}

fn default_probe_10x_corr() -> [f64; 2] {
    [1.0; 2]
}

impl Default for CalibrationData {
    fn default() -> Self {
        Self {
            off_ls: [[0xFF; 2]; 8],
            off_hs: [[0xFF; 2]; 8],
            gain: [[0xFF; 2]; 8],
            fine_ls: [[0xFF; 2]; 8],
            fine_hs: [[0xFF; 2]; 8],
            offset_corr: [[0.0; 2]; 8],
            offset_corr_hs: [[0.0; 2]; 8],
            gain_corr: default_gain_corr(),
            probe_10x_corr: default_probe_10x_corr(),
        }
    }
}

impl CalibrationData {
    pub fn from_eeprom_bytes(buf: &[u8]) -> Self {
        let mut cal = Self::default();
        if buf.len() < 80 {
            return cal;
        }
        let mut idx = 0usize;
        for g in 0..8 {
            for ch in 0..2 {
                cal.off_ls[g][ch] = buf[idx];
                idx += 1;
            }
        }
        for g in 0..8 {
            for ch in 0..2 {
                cal.off_hs[g][ch] = buf[idx];
                idx += 1;
            }
        }
        for g in 0..8 {
            for ch in 0..2 {
                cal.gain[g][ch] = buf[idx];
                idx += 1;
            }
        }
        for g in 0..8 {
            for ch in 0..2 {
                cal.fine_ls[g][ch] = buf[idx];
                idx += 1;
            }
        }
        for g in 0..8 {
            for ch in 0..2 {
                cal.fine_hs[g][ch] = buf[idx];
                idx += 1;
            }
        }
        cal
    }

    pub fn bytes_to_offset(offset_raw: u8, offset_fine: u8) -> f64 {
        if offset_raw != 0 && offset_raw != 255 {
            let fine = if offset_fine != 0 && offset_fine != 255 {
                (f64::from(offset_fine) - 128.0) / 250.0
            } else {
                0.0
            };
            f64::from(offset_raw) + fine
        } else {
            128.0
        }
    }

    pub fn byte_to_gain(gain_byte: u8) -> f64 {
        if gain_byte != 0 && gain_byte != 255 {
            1.0 + (f64::from(gain_byte) - 128.0) / 500.0
        } else {
            1.0
        }
    }

    pub fn channel_offset(&self, gain_idx: usize, ch: usize, high_speed: bool) -> f64 {
        let (raw, fine) = if high_speed {
            (self.off_hs[gain_idx][ch], self.fine_hs[gain_idx][ch])
        } else {
            (self.off_ls[gain_idx][ch], self.fine_ls[gain_idx][ch])
        };
        Self::bytes_to_offset(raw, fine)
    }

    pub fn effective_offset(&self, gain_idx: usize, ch: usize, high_speed: bool) -> f64 {
        let base = self.channel_offset(gain_idx, ch, high_speed);
        let corr = if high_speed {
            self.offset_corr_hs[gain_idx][ch]
        } else {
            self.offset_corr[gain_idx][ch]
        };
        base + corr
    }

    pub fn channel_gain(&self, gain_idx: usize, ch: usize) -> f64 {
        Self::byte_to_gain(self.gain[gain_idx][ch])
    }

    pub fn effective_probe_attn(&self, ch: usize, probe_attn: f64) -> f64 {
        if (probe_attn - 10.0).abs() < 0.1 {
            10.0 * self.probe_10x_corr[ch.min(1)]
        } else {
            probe_attn
        }
    }

    pub fn apply_toml_override(&mut self, serial: Option<&str>) {
        let Some(path) = calibration_file_path(serial) else {
            return;
        };
        let _ = self.load_toml_from_path(&path);
    }

    pub fn load_toml_from_path(&mut self, path: &std::path::Path) -> Result<(), String> {
        let text = std::fs::read_to_string(path).map_err(|e| format!("Calibration read failed: {e}"))?;
        let parsed = toml::from_str::<CalibrationOverrideFile>(&text)
            .map_err(|e| format!("Calibration parse failed: {e}"))?;
        if let Some(off) = parsed.offset_corr {
            self.offset_corr = off;
        }
        if let Some(off_hs) = parsed.offset_corr_hs {
            self.offset_corr_hs = off_hs;
        }
        if let Some(gain) = parsed.gain_corr {
            self.gain_corr = gain;
        }
        if let Some(p10) = parsed.probe_10x_corr {
            self.probe_10x_corr = p10;
        }
        Ok(())
    }

    pub fn save_toml_to_path(&self, path: &std::path::Path) -> Result<(), String> {
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent)
                .map_err(|e| format!("Could not create calibration directory: {e}"))?;
        }
        let file = CalibrationOverrideFile {
            offset_corr: Some(self.offset_corr),
            offset_corr_hs: Some(self.offset_corr_hs),
            gain_corr: Some(self.gain_corr),
            probe_10x_corr: Some(self.probe_10x_corr),
        };
        let text =
            toml::to_string_pretty(&file).map_err(|e| format!("Calibration encode failed: {e}"))?;
        std::fs::write(path, text).map_err(|e| format!("Calibration write failed: {e}"))
    }

    pub fn save_toml_override(&self, serial: Option<&str>) -> Result<PathBuf, String> {
        let path = calibration_file_path(serial)
            .ok_or_else(|| "APPDATA environment variable not set".to_string())?;
        self.save_toml_to_path(&path)?;
        Ok(path)
    }

    pub fn reset_user_overrides(&mut self) {
        self.offset_corr = [[0.0; 2]; 8];
        self.offset_corr_hs = [[0.0; 2]; 8];
        self.gain_corr = default_gain_corr();
        self.probe_10x_corr = default_probe_10x_corr();
    }
}

#[derive(Debug, Serialize, Deserialize)]
struct CalibrationOverrideFile {
    offset_corr: Option<[[f64; 2]; 8]>,
    offset_corr_hs: Option<[[f64; 2]; 8]>,
    gain_corr: Option<[[f64; 2]; 8]>,
    probe_10x_corr: Option<[f64; 2]>,
}

fn calibration_file_path(serial: Option<&str>) -> Option<PathBuf> {
    let appdata = std::env::var_os("APPDATA")?;
    let mut dir = PathBuf::from(appdata);
    dir.push("Scope6022");
    let filename = match serial {
        Some(s) if !s.is_empty() => format!("DSO-6022BE_{s}_calibration.toml"),
        _ => "DSO-6022BE_calibration.toml".to_string(),
    };
    dir.push(filename);
    Some(dir)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum AppMode {
    Scope,
    #[serde(alias = "PsuNoise")]
    PowerLine,
    Fft,
}

impl AppMode {
    pub const ALL: [Self; 3] = [Self::Scope, Self::PowerLine, Self::Fft];

    pub fn label(self) -> &'static str {
        match self {
            Self::Scope => "Scope",
            Self::PowerLine => "Power Line",
            Self::Fft => "FFT",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum AcqMode {
    HiRes,
    PeakDetect,
    Normal,
}

impl AcqMode {
    pub const ALL: [Self; 3] = [Self::HiRes, Self::PeakDetect, Self::Normal];

    pub fn label(self) -> &'static str {
        match self {
            Self::HiRes => "Hi-Res",
            Self::PeakDetect => "Peak Detect",
            Self::Normal => "Normal",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum FrameAvg {
    Off,
    Avg4,
    Avg16,
    Avg32,
}

impl FrameAvg {
    pub const ALL: [Self; 4] = [Self::Off, Self::Avg4, Self::Avg16, Self::Avg32];

    pub fn label(self) -> &'static str {
        match self {
            Self::Off => "Off",
            Self::Avg4 => "4×",
            Self::Avg16 => "16×",
            Self::Avg32 => "32×",
        }
    }

    pub fn count(self) -> usize {
        match self {
            Self::Off => 1,
            Self::Avg4 => 4,
            Self::Avg16 => 16,
            Self::Avg32 => 32,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum BwLimit {
    #[default]
    Full,
    Bw2M,
    Bw1M,
    Bw200k,
    Bw50k,
}

impl BwLimit {
    pub const ALL: [Self; 5] = [Self::Full, Self::Bw2M, Self::Bw1M, Self::Bw200k, Self::Bw50k];

    pub fn label(self) -> &'static str {
        match self {
            Self::Full => "Full",
            Self::Bw2M => "2 MHz",
            Self::Bw1M => "1 MHz",
            Self::Bw200k => "200 kHz",
            Self::Bw50k => "50 kHz",
        }
    }

    pub fn cutoff_hz(self) -> Option<f64> {
        match self {
            Self::Full => None,
            Self::Bw2M => Some(2_000_000.0),
            Self::Bw1M => Some(1_000_000.0),
            Self::Bw200k => Some(200_000.0),
            Self::Bw50k => Some(50_000.0),
        }
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct PeriodicityInfo {
    pub is_periodic: bool,
    pub freq_hz: Option<f64>,
    pub period_s: Option<f64>,
    pub clarity: f32,
    pub channel: usize,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ChannelConfig {
    pub enabled: bool,
    pub gain_index: usize,
    pub offset_divs: f64,
    pub probe_attn: f64,
    pub inverted: bool,
    pub sw_ac_coupling: bool,
    #[serde(default)]
    pub hw_ac_coupling: bool,
    #[serde(default)]
    pub sw_ac_v_per_div: Option<f64>,
    #[serde(default)]
    pub sync_v_per_div: Option<f64>,
}

impl ChannelConfig {
    pub fn effective_v_per_div(&self) -> f64 {
        GAIN_STEPS[self.gain_index.min(GAIN_STEPS.len() - 1)].v_per_div * self.probe_attn
    }

    /// Vertical display scale in V/div, honoring Periodic Sync and software-AC digital zoom when enabled.
    pub fn display_v_per_div(&self) -> f64 {
        if let Some(v) = self.sync_v_per_div {
            if v.is_finite() && v > 0.0 {
                return v;
            }
        }
        if self.sw_ac_coupling {
            if let Some(v) = self.sw_ac_v_per_div {
                if v.is_finite() && v > 0.0 {
                    return v;
                }
            }
        }
        self.effective_v_per_div()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum MathMode {
    Off,
    Add,
    SubCh1Ch2,
    SubCh2Ch1,
    Mul,
}

impl MathMode {
    pub const ALL: [MathMode; 5] = [
        MathMode::Off,
        MathMode::Add,
        MathMode::SubCh1Ch2,
        MathMode::SubCh2Ch1,
        MathMode::Mul,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::Off => "Off",
            Self::Add => "CH1 + CH2",
            Self::SubCh1Ch2 => "CH1 - CH2",
            Self::SubCh2Ch1 => "CH2 - CH1",
            Self::Mul => "CH1 × CH2",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MathConfig {
    pub mode: MathMode,
    pub v_per_div: f64,
    pub offset_divs: f64,
}

impl Default for MathConfig {
    fn default() -> Self {
        Self {
            mode: MathMode::Off,
            v_per_div: 1.0,
            offset_divs: 0.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum TriggerMode {
    Auto,
    Normal,
    Single,
    Roll,
}

impl TriggerMode {
    pub const ALL: [TriggerMode; 4] = [Self::Auto, Self::Normal, Self::Single, Self::Roll];

    pub fn label(self) -> &'static str {
        match self {
            Self::Auto => "Auto",
            Self::Normal => "Normal",
            Self::Single => "Single",
            Self::Roll => "Roll",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum TriggerSlope {
    Rising,
    Falling,
    Both,
}

impl TriggerSlope {
    pub const ALL: [TriggerSlope; 3] = [Self::Rising, Self::Falling, Self::Both];

    pub fn symbol(self) -> &'static str {
        match self {
            Self::Rising => "↗",
            Self::Falling => "↘",
            Self::Both => "⇅",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TriggerConfig {
    pub mode: TriggerMode,
    pub source: usize,
    pub slope: TriggerSlope,
    pub level_volts: f64,
    pub position_frac: f64,
    pub smooth: u8,
}

impl Default for TriggerConfig {
    fn default() -> Self {
        Self {
            mode: TriggerMode::Auto,
            source: 0,
            slope: TriggerSlope::Rising,
            level_volts: 0.0,
            position_frac: 0.25,
            smooth: 0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum WindowFunction {
    Hann,
    Hamming,
    BlackmanHarris,
    FlatTop,
    Rectangular,
}

impl WindowFunction {
    pub const ALL: [WindowFunction; 5] = [
        Self::Hann,
        Self::Hamming,
        Self::BlackmanHarris,
        Self::FlatTop,
        Self::Rectangular,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::Hann => "Hann",
            Self::Hamming => "Hamming",
            Self::BlackmanHarris => "Blackman-Harris",
            Self::FlatTop => "Flat Top",
            Self::Rectangular => "Rectangular",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum FftSpan {
    Wideband,
    LowFreq25k,
}

impl FftSpan {
    pub const ALL: [Self; 2] = [Self::Wideband, Self::LowFreq25k];

    pub fn label(self) -> &'static str {
        match self {
            Self::Wideband => "Wideband",
            Self::LowFreq25k => "Low 0–25 kHz",
        }
    }
}

impl Default for FftSpan {
    fn default() -> Self {
        Self::Wideband
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct FftConfig {
    pub enabled: bool,
    pub source: usize,
    pub window: WindowFunction,
    pub ref_dbv: f64,
    pub db_per_div: f64,
    pub averaging: bool,
    #[serde(default)]
    pub span: FftSpan,
    #[serde(default)]
    pub log_freq: bool,
}

impl Default for FftConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            source: 0,
            window: WindowFunction::Hann,
            ref_dbv: 20.0,
            db_per_div: 20.0,
            averaging: true,
            span: FftSpan::Wideband,
            log_freq: false,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct CursorState {
    pub time_enabled: bool,
    pub volt_enabled: bool,
    pub t1_div: f64,
    pub t2_div: f64,
    pub v1_div: f64,
    pub v2_div: f64,
    pub volt_channel: usize,
}

impl Default for CursorState {
    fn default() -> Self {
        Self {
            time_enabled: false,
            volt_enabled: false,
            t1_div: -2.0,
            t2_div: 2.0,
            v1_div: 1.5,
            v2_div: -1.5,
            volt_channel: 0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct DisplayConfig {
    pub persistence: f32,
    pub trace_width: f32,
    pub glow_intensity: f32,
    pub show_grid_labels: bool,
}

impl Default for DisplayConfig {
    fn default() -> Self {
        Self {
            persistence: 0.45,
            trace_width: 1.6,
            glow_intensity: 1.35,
            show_grid_labels: true,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DemoPreset {
    CalAndSquare,
    PsuRippleSpikes,
    RingingSquare,
    FmChirp,
    NoisyGlitch,
    DualSinePhase,
}

impl DemoPreset {
    pub const ALL: [DemoPreset; 6] = [
        Self::CalAndSquare,
        Self::PsuRippleSpikes,
        Self::RingingSquare,
        Self::FmChirp,
        Self::NoisyGlitch,
        Self::DualSinePhase,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::CalAndSquare => "1 kHz Sine + 500 Hz Square",
            Self::PsuRippleSpikes => "PSU 120 kHz Ripple + Spikes",
            Self::RingingSquare => "10 kHz Ringing Square",
            Self::FmChirp => "FM Modulated Carrier",
            Self::NoisyGlitch => "2 kHz Sine + Rare Glitch",
            Self::DualSinePhase => "1 kHz Quadrature I/Q",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DeviceSource {
    Demo,
    Hardware6022Be,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct PowerConfig {
    pub watchdog_enabled: bool,
    pub watchdog_tol_pct: f64,
}

impl Default for PowerConfig {
    fn default() -> Self {
        Self {
            watchdog_enabled: true,
            watchdog_tol_pct: 5.0,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ScopeConfig {
    pub app_mode: AppMode,
    pub acq_mode: AcqMode,
    pub sample_rate_mode: SampleRateMode,
    pub frame_avg: FrameAvg,
    pub smart_auto: bool,
    pub channels: [ChannelConfig; 2],
    pub math: MathConfig,
    pub timebase_index: usize,
    pub trigger: TriggerConfig,
    pub fft: FftConfig,
    pub cursors: CursorState,
    pub display: DisplayConfig,
    pub demo_preset: DemoPreset,
    pub cal_freq_index: usize,
    pub running: bool,
    #[serde(default)]
    pub bw_limit: BwLimit,
    #[serde(default)]
    pub ets_enabled: bool,
    #[serde(default)]
    pub diff_hum_cancel: bool,
    #[serde(default)]
    pub periodic_sync: bool,
    #[serde(default)]
    pub sync_time_per_div: Option<f64>,
    #[serde(default)]
    pub power: PowerConfig,
}

impl Default for ScopeConfig {
    fn default() -> Self {
        Self {
            app_mode: AppMode::Scope,
            acq_mode: AcqMode::HiRes,
            sample_rate_mode: SampleRateMode::CleanMax,
            frame_avg: FrameAvg::Off,
            smart_auto: true,
            channels: [
                ChannelConfig {
                    enabled: true,
                    gain_index: 5, // 1.0 V/div
                    offset_divs: 0.0,
                    probe_attn: 1.0,
                    inverted: false,
                    sw_ac_coupling: false,
                    hw_ac_coupling: false,
                    sw_ac_v_per_div: None,
                    sync_v_per_div: None,
                },
                ChannelConfig {
                    enabled: true,
                    gain_index: 5, // 1.0 V/div
                    offset_divs: -1.5,
                    probe_attn: 1.0,
                    inverted: false,
                    sw_ac_coupling: false,
                    hw_ac_coupling: false,
                    sw_ac_v_per_div: None,
                    sync_v_per_div: None,
                },
            ],
            math: MathConfig::default(),
            timebase_index: 11, // 200 us/div
            trigger: TriggerConfig::default(),
            fft: FftConfig::default(),
            cursors: CursorState::default(),
            display: DisplayConfig::default(),
            demo_preset: DemoPreset::CalAndSquare,
            cal_freq_index: 17, // 1000 Hz
            running: true,
            bw_limit: BwLimit::Full,
            ets_enabled: false,
            diff_hum_cancel: false,
            periodic_sync: false,
            sync_time_per_div: None,
            power: PowerConfig::default(),
        }
    }
}

impl ScopeConfig {
    pub fn time_per_div(&self) -> f64 {
        if self.periodic_sync {
            if let Some(t) = self.sync_time_per_div {
                if t.is_finite() && t > 0.0 {
                    return t;
                }
            }
        }
        TIMEBASES[self.timebase_index.min(TIMEBASES.len() - 1)]
    }

    pub fn clear_auto_modes(&mut self) {
        self.smart_auto = false;
        self.periodic_sync = false;
        self.sync_time_per_div = None;
        for c in &mut self.channels {
            c.sync_v_per_div = None;
        }
    }

    pub fn enforce_diff_hum_cancel(&mut self) {
        if !self.diff_hum_cancel {
            return;
        }
        self.channels[0].enabled = true;
        self.channels[1].enabled = true;
        self.channels[1].gain_index = self.channels[0].gain_index;
        self.channels[1].probe_attn = self.channels[0].probe_attn;
        self.channels[1].sw_ac_coupling = self.channels[0].sw_ac_coupling;
        self.channels[1].hw_ac_coupling = self.channels[0].hw_ac_coupling;
        self.math.mode = MathMode::SubCh1Ch2;
        self.math.v_per_div = self.channels[0].display_v_per_div();
    }

    pub fn screen_duration(&self) -> f64 {
        self.time_per_div() * DIVS_TIME
    }

    pub fn is_single_channel(&self) -> bool {
        self.channels[0].enabled && !self.channels[1].enabled
    }

    pub fn cal_freq_hz(&self) -> f64 {
        CAL_FREQ_STEPS[self.cal_freq_index.min(CAL_FREQ_STEPS.len() - 1)]
    }

    pub fn hw_sample_rate(&self) -> (f64, u8) {
        resolve_hw_sample_rate(self.sample_rate_mode, self.is_single_channel())
    }
}

#[derive(Debug, Clone, Copy, Default)]
#[allow(dead_code)]
pub struct ChannelMeasurements {
    pub valid: bool,
    pub vmin: f64,
    pub vmax: f64,
    pub vpp: f64,
    pub vpp_p98: f64,
    pub vmean: f64,
    pub vrms: f64,
    pub vac_rms: f64,
    pub raw_bnc_peak_abs: f64,
    pub freq_hz: Option<f64>,
    pub period_s: Option<f64>,
    pub duty_pct: Option<f64>,
    pub clipped: bool,
}

#[derive(Debug, Clone)]
#[allow(dead_code)]
pub struct FftSpectrum {
    pub bins_dbv: Vec<f32>,
    pub df_hz: f64,
    pub nyquist_hz: f64,
    pub peak_freq_hz: f64,
    pub peak_dbv: f32,
    pub top_peaks: Vec<(f64, f32)>,
    pub tare_active: bool,
    pub baseline_dbv: Option<Vec<f32>>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TriggerStatusBadge {
    Trigd,
    Free,
    Wait,
    Roll,
    Stop,
}

impl TriggerStatusBadge {
    pub fn label(self) -> &'static str {
        match self {
            Self::Trigd => "TRIG'D",
            Self::Free => "FREE",
            Self::Wait => "WAIT",
            Self::Roll => "ROLL",
            Self::Stop => "STOP",
        }
    }
}

#[derive(Debug, Clone)]
#[allow(dead_code)]
pub struct HardwareStatus {
    pub source: DeviceSource,
    pub connected: bool,
    pub label: String,
    pub serial: String,
    pub last_error: Option<String>,
}

impl Default for HardwareStatus {
    fn default() -> Self {
        Self {
            source: DeviceSource::Demo,
            connected: true,
            label: "DEMO".to_string(),
            serial: "SIM-6022BE".to_string(),
            last_error: None,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct DisplayTrace {
    pub points_ndc: Vec<[f32; 2]>,
    pub envelope_min_max: Vec<[f32; 3]>,
    pub overlay_traces: Vec<Vec<[f32; 2]>>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RailHealth {
    #[default]
    NoSignal,
    Pass,
    Warn,
    Fail,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct RailSummary {
    pub stabilized_dc_v: f64,
    pub nominal_v: Option<f64>,
    pub error_mv: f64,
    pub error_pct: f64,
    pub ripple_p98_mv: f64,
    pub peak_spikes_mv: f64,
    pub ripple_pct: f64,
    pub ripple_limit_mv: f64,
    pub health: RailHealth,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct NoiseBands {
    pub mains_mv_rms: f64,
    pub loop_mv_rms: f64,
    pub smps_mv_rms: f64,
    pub hf_mv_rms: f64,
    pub smps_peak_hz: Option<f64>,
    pub dominant_label: &'static str,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct TrendPoint {
    pub elapsed_s: f64,
    pub dc_v: f32,
    pub min_v: f32,
    pub max_v: f32,
    pub ripple_p98_v: f32,
    pub ac_rms_v: f32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PowerEventKind {
    Brownout,
    Overshoot,
}

#[derive(Debug, Clone, Copy)]
#[allow(dead_code)]
pub struct PowerEvent {
    pub elapsed_s: f64,
    pub kind: PowerEventKind,
    pub peak_v: f64,
    pub ref_v: f64,
    pub delta_mv: f64,
    pub duration_ms: f64,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct PowerOnAnalysis {
    pub v_low: f64,
    pub v_final: f64,
    pub rise_time_10_90_ms: f64,
    pub overshoot_pct: f64,
    pub monotonic: bool,
}

#[derive(Debug, Clone, Default)]
#[allow(dead_code)]
pub struct PowerReport {
    pub channel: usize,
    pub rail: RailSummary,
    pub bands: NoiseBands,
    pub trend: Vec<TrendPoint>,
    pub session_min_v: f64,
    pub session_max_v: f64,
    pub session_max_ripple_mv: f64,
    pub events: Vec<PowerEvent>,
    pub total_event_count: u32,
    pub worst_dip_v: Option<f64>,
    pub worst_peak_v: Option<f64>,
    pub power_on: Option<PowerOnAnalysis>,
}

#[derive(Debug, Clone)]
#[allow(dead_code)]
pub struct ScopeFrame {
    pub seq: u64,
    pub display_traces: [DisplayTrace; 3],
    pub hw_sample_rate: f64,
    pub effective_sample_rate: f64,
    pub decimation: usize,
    pub raw_mb_per_sec: f32,
    pub trigger_index_frac: f64,
    pub triggered: bool,
    pub trigger_badge: TriggerStatusBadge,
    pub measurements: [ChannelMeasurements; 3],
    pub fft: Option<FftSpectrum>,
    pub wfms_per_sec: f32,
    pub overlay_wfms: u32,
    pub clipped_mask: u8,
    pub hw_status: HardwareStatus,
    pub single_fired: bool,
    pub periodicity: PeriodicityInfo,
    pub ets_active: bool,
    pub ets_rate_hz: f64,
    pub power: Option<PowerReport>,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn calibration_eeprom_decoding() {
        let mut raw = [0xFFu8; 80];
        raw[0] = 126;
        raw[48] = 253;
        raw[32] = 133;

        let cal = CalibrationData::from_eeprom_bytes(&raw);
        assert!((cal.channel_offset(0, 0, false) - 126.5).abs() < 1e-9);
        assert!((cal.channel_gain(0, 0) - 1.01).abs() < 1e-9);
        assert!((cal.channel_offset(0, 1, false) - 128.0).abs() < 1e-9);
        assert!((cal.channel_gain(0, 1) - 1.0).abs() < 1e-9);
    }

    #[test]
    fn cal_freq_encoding_matches_reference() {
        assert_eq!(encode_cal_freq(1000.0), 1);
        assert_eq!(encode_cal_freq(100_000.0), 100);
        assert_eq!(encode_cal_freq(100.0), 0);
        assert_eq!(encode_cal_freq(32.0), 103);
        assert_eq!(encode_cal_freq(1200.0), 212);
    }

    #[test]
    fn max_sample_rate_respects_channel_count() {
        assert_eq!(resolve_hw_sample_rate(SampleRateMode::Max, true), (30_000_000.0, 30));
        assert_eq!(resolve_hw_sample_rate(SampleRateMode::Max, false), (15_000_000.0, 15));
        assert_eq!(resolve_hw_sample_rate(SampleRateMode::Rate10M, true), (10_000_000.0, 10));
    }

    #[test]
    fn burst_48m_uses_48m_on_ch1_and_falls_back_on_dual_ch() {
        assert_eq!(resolve_hw_sample_rate(SampleRateMode::Burst48M, true), (48_000_000.0, 48));
        assert_eq!(resolve_hw_sample_rate(SampleRateMode::Burst48M, false), (15_000_000.0, 15));
    }

    #[test]
    fn bytes_to_offset_uses_factory_coarse_when_fine_is_ff() {
        assert_eq!(CalibrationData::bytes_to_offset(125, 0xFF), 125.0);
        assert_eq!(CalibrationData::bytes_to_offset(125, 0), 125.0);
        assert_eq!(CalibrationData::bytes_to_offset(0xFF, 128), 128.0);
    }

    #[test]
    fn clean_max_rate_divides_24mhz_crystal() {
        assert_eq!(resolve_hw_sample_rate(SampleRateMode::CleanMax, true), (24_000_000.0, 24));
        assert_eq!(resolve_hw_sample_rate(SampleRateMode::CleanMax, false), (12_000_000.0, 12));
    }

    #[test]
    fn coupling_byte_matches_openhantek_protocol() {
        assert_eq!(encode_hw_coupling(false, false), 0x11);
        assert_eq!(encode_hw_coupling(true, false), 0x10);
        assert_eq!(encode_hw_coupling(false, true), 0x01);
        assert_eq!(encode_hw_coupling(true, true), 0x00);
    }

    #[test]
    fn calibration_toml_save_and_load_roundtrip() {
        let mut cal = CalibrationData::default();
        cal.offset_corr[0][0] = -2.35;
        cal.offset_corr_hs[0][0] = -1.15;
        cal.offset_corr[4][1] = 1.75;
        cal.gain_corr[3][0] = 1.012;

        let path = std::env::temp_dir().join("scope6022_cal_roundtrip_test.toml");
        cal.save_toml_to_path(&path).expect("save cal toml");

        let mut loaded = CalibrationData::default();
        loaded.load_toml_from_path(&path).expect("load cal toml");
        let _ = std::fs::remove_file(&path);

        assert!((loaded.offset_corr[0][0] - (-2.35)).abs() < 1e-9);
        assert!((loaded.offset_corr_hs[0][0] - (-1.15)).abs() < 1e-9);
        assert!((loaded.offset_corr[4][1] - 1.75).abs() < 1e-9);
        assert!((loaded.gain_corr[3][0] - 1.012).abs() < 1e-9);
    }
}
