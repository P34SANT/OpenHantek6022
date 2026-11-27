use crate::config::{
    encode_cal_freq, encode_hw_coupling, CalibrationData, EP_BULK_IN, GAIN_STEPS, MIN_FW_VER,
    PID_6022BE, PID_ACTIVE, PID_DSO2020, VID_ACTIVE, VID_LOADER,
};
use crate::hardware::ezusb::upload_fx2lp_firmware;
use nusb::transfer::{Bulk, ControlIn, ControlOut, ControlType, In, Recipient, TransferError};
use nusb::{DeviceInfo, Endpoint, Interface, MaybeFuture};
use std::time::{Duration, Instant};

const FIRMWARE_HEX: &str = include_str!("../../assets/dso6022be-firmware.hex");

const CMD_SETGAIN_CH1: u8 = 0xE0;
const CMD_SETGAIN_CH2: u8 = 0xE1;
const CMD_SETSAMPLERATE: u8 = 0xE2;
const CMD_STARTSAMPLING: u8 = 0xE3;
const CMD_SETNUMCHANNELS: u8 = 0xE4;
const CMD_SETCOUPLING: u8 = 0xE5;
const CMD_SETCALFREQ: u8 = 0xE6;
const CMD_EEPROM: u8 = 0xA2;

const STREAM_URB_COUNT: usize = 20;
const STREAM_URB_SIZE: usize = 65_536;
const BURST_48M_SIZE: usize = 8192;

#[derive(Default, PartialEq, Eq)]
struct CachedHwState {
    gain_ch1: Option<u8>,
    gain_ch2: Option<u8>,
    sample_id: Option<u8>,
    num_channels: Option<u8>,
    coupling: Option<u8>,
    cal_freq: Option<u8>,
}

pub struct Hantek6022Be {
    interface: Interface,
    pub serial: String,
    pub calibration: CalibrationData,
    cached: CachedHwState,
    stream_ep: Endpoint<Bulk, In>,
    streaming: bool,
    active_num_channels: usize,
    settle_bytes_remaining: usize,
}

impl Hantek6022Be {
    pub fn connect_or_upload() -> Result<Self, String> {
        let devices: Vec<DeviceInfo> = nusb::list_devices()
            .wait()
            .map_err(|e| format!("USB enumeration failed: {e}"))?
            .collect();

        if let Some(dev_info) = devices.iter().find(|d| {
            d.vendor_id() == VID_ACTIVE
                && d.product_id() == PID_ACTIVE
                && d.device_version() >= MIN_FW_VER
        }) {
            return Self::open_active(dev_info);
        }

        let loader_info = devices.iter().find(|d| {
            (d.vendor_id() == VID_LOADER
                && (d.product_id() == PID_6022BE || d.product_id() == PID_DSO2020))
                || (d.vendor_id() == VID_ACTIVE
                    && d.product_id() == PID_ACTIVE
                    && d.device_version() < MIN_FW_VER)
        });

        let Some(loader) = loader_info else {
            return Err("No Hantek DSO-6022BE found (ensure WinUSB driver is installed)".to_string());
        };

        log::info!(
            "Uploading FX2LP firmware to {:04X}:{:04X}",
            loader.vendor_id(),
            loader.product_id()
        );

        {
            let dev = loader
                .open()
                .wait()
                .map_err(|e| format!("Failed to open loader device: {e}"))?;
            let iface = dev
                .claim_interface(0)
                .wait()
                .map_err(|e| format!("Failed to claim loader interface 0: {e}"))?;
            upload_fx2lp_firmware(&iface, FIRMWARE_HEX)?;
        }

        let deadline = Instant::now() + Duration::from_millis(3500);
        while Instant::now() < deadline {
            std::thread::sleep(Duration::from_millis(120));
            let list = nusb::list_devices()
                .wait()
                .map_err(|e| format!("USB re-enumeration poll failed: {e}"))?;
            if let Some(active) = list.into_iter().find(|d| {
                d.vendor_id() == VID_ACTIVE
                    && d.product_id() == PID_ACTIVE
                    && d.device_version() >= MIN_FW_VER
            }) {
                return Self::open_active(&active);
            }
        }

        Err("Timed out waiting for 6022BE to re-enumerate after firmware upload".to_string())
    }

    fn open_active(info: &DeviceInfo) -> Result<Self, String> {
        let serial = info
            .serial_number()
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .unwrap_or("6022BE")
            .to_string();

        let dev = info
            .open()
            .wait()
            .map_err(|e| format!("Could not open 6022BE: {e}"))?;
        let interface = dev
            .claim_interface(0)
            .wait()
            .map_err(|e| format!("Could not claim 6022BE interface 0: {e}"))?;

        let mut calibration = match interface
            .control_in(
                ControlIn {
                    control_type: ControlType::Vendor,
                    recipient: Recipient::Device,
                    request: CMD_EEPROM,
                    value: 0x0008,
                    index: 0,
                    length: 80,
                },
                Duration::from_millis(500),
            )
            .wait()
        {
            Ok(bytes) => CalibrationData::from_eeprom_bytes(&bytes),
            Err(e) => {
                log::warn!("EEPROM calibration read failed ({e}); using defaults");
                CalibrationData::default()
            }
        };
        calibration.apply_toml_override(Some(&serial));

        let stream_ep = interface
            .endpoint::<Bulk, In>(EP_BULK_IN)
            .map_err(|e| format!("Bulk IN endpoint error: {e}"))?;

        Ok(Self {
            interface,
            serial,
            calibration,
            cached: CachedHwState::default(),
            stream_ep,
            streaming: false,
            active_num_channels: 2,
            settle_bytes_remaining: 0,
        })
    }

    fn control_write(&self, request: u8, data: &[u8]) -> Result<(), String> {
        self.interface
            .control_out(
                ControlOut {
                    control_type: ControlType::Vendor,
                    recipient: Recipient::Device,
                    request,
                    value: 0,
                    index: 0,
                    data,
                },
                Duration::from_millis(500),
            )
            .wait()
            .map_err(|e| format!("Control 0x{request:02X} failed: {e}"))
    }

    pub fn needs_stream_restart(
        &self,
        gain_indices: [usize; 2],
        hw_ac: [bool; 2],
        sample_id: u8,
        num_channels: usize,
        cal_freq_hz: f64,
    ) -> bool {
        if !self.streaming {
            return true;
        }
        let idx1 = gain_indices[0].min(GAIN_STEPS.len() - 1);
        let idx2 = gain_indices[1].min(GAIN_STEPS.len() - 1);
        let g1 = GAIN_STEPS[idx1].hw_gain;
        let g2 = GAIN_STEPS[idx2].hw_gain;
        let nch = num_channels.clamp(1, 2) as u8;
        let coupling = encode_hw_coupling(hw_ac[0], hw_ac[1]);
        let cal_b = encode_cal_freq(cal_freq_hz);

        self.cached.gain_ch1 != Some(g1)
            || self.cached.gain_ch2 != Some(g2)
            || self.cached.sample_id != Some(sample_id)
            || self.cached.num_channels != Some(nch)
            || self.cached.coupling != Some(coupling)
            || self.cached.cal_freq != Some(cal_b)
    }

    pub fn start_stream(
        &mut self,
        gain_indices: [usize; 2],
        hw_ac: [bool; 2],
        sample_id: u8,
        num_channels: usize,
        cal_freq_hz: f64,
    ) -> Result<(), String> {
        self.stop_stream();

        let idx1 = gain_indices[0].min(GAIN_STEPS.len() - 1);
        let idx2 = gain_indices[1].min(GAIN_STEPS.len() - 1);
        let g1 = GAIN_STEPS[idx1].hw_gain;
        let g2 = GAIN_STEPS[idx2].hw_gain;
        let nch = num_channels.clamp(1, 2) as u8;
        let coupling = encode_hw_coupling(hw_ac[0], hw_ac[1]);
        let cal_b = encode_cal_freq(cal_freq_hz);

        log::info!(
            "6022BE start_stream: g1={g1}x(idx {idx1}), g2={g2}x(idx {idx2}), coupling=0x{coupling:02X}, sample_id={sample_id}, ch={nch}, cal={cal_b}"
        );

        if self.cached.gain_ch1 != Some(g1) {
            self.control_write(CMD_SETGAIN_CH1, &[g1, idx1 as u8])?;
            self.cached.gain_ch1 = Some(g1);
        }
        if self.cached.gain_ch2 != Some(g2) {
            self.control_write(CMD_SETGAIN_CH2, &[g2, idx2 as u8])?;
            self.cached.gain_ch2 = Some(g2);
        }
        if self.cached.sample_id != Some(sample_id) {
            self.control_write(CMD_SETSAMPLERATE, &[sample_id, 0])?;
            self.cached.sample_id = Some(sample_id);
        }
        if self.cached.num_channels != Some(nch) {
            self.control_write(CMD_SETNUMCHANNELS, &[nch])?;
            self.cached.num_channels = Some(nch);
        }
        if self.cached.coupling != Some(coupling) {
            let _ = self.control_write(CMD_SETCOUPLING, &[coupling]);
            self.cached.coupling = Some(coupling);
        }
        if self.cached.cal_freq != Some(cal_b) {
            let _ = self.control_write(CMD_SETCALFREQ, &[cal_b]);
            self.cached.cal_freq = Some(cal_b);
        }

        // Start continuous hardware streaming on EP 0x86
        self.control_write(CMD_STARTSAMPLING, &[0x01])?;

        while self.stream_ep.pending() < STREAM_URB_COUNT {
            let buf = self.stream_ep.allocate(STREAM_URB_SIZE);
            self.stream_ep.submit(buf);
        }

        self.streaming = true;
        self.active_num_channels = usize::from(nch);
        // Discard initial unstable ADC settling samples once per stream start
        self.settle_bytes_remaining = 4096 * self.active_num_channels;
        Ok(())
    }

    pub fn poll_chunk(
        &mut self,
        timeout: Duration,
        mut on_bytes: impl FnMut(&[u8]),
    ) -> Result<usize, String> {
        if !self.streaming {
            return Ok(0);
        }

        let Some(comp) = self.stream_ep.wait_next_complete(timeout) else {
            return Ok(0);
        };

        let align = self.active_num_channels.max(1);
        let mut delivered = 0usize;
        match comp.status {
            Ok(()) => {
                let len = (comp.actual_len.min(comp.buffer.len()) / align) * align;
                let slice = &comp.buffer[..len];
                if self.settle_bytes_remaining > 0 {
                    let drop_n = (self.settle_bytes_remaining.min(slice.len()) / align) * align;
                    self.settle_bytes_remaining -= drop_n;
                    let rem = &slice[drop_n..];
                    if !rem.is_empty() {
                        delivered = rem.len();
                        on_bytes(rem);
                    }
                } else if !slice.is_empty() {
                    delivered = slice.len();
                    on_bytes(slice);
                }
                self.stream_ep.submit(comp.buffer);
                Ok(delivered)
            }
            Err(TransferError::Cancelled) => {
                self.stream_ep.submit(comp.buffer);
                Ok(0)
            }
            Err(TransferError::Stall) => {
                log::warn!("EP 0x86 stalled; resetting WinUSB pipe and resuming 6022BE stream");
                self.stream_ep.cancel_all();
                while self.stream_ep.pending() > 0 {
                    if self
                        .stream_ep
                        .wait_next_complete(Duration::from_millis(80))
                        .is_none()
                    {
                        break;
                    }
                }
                self.stream_ep
                    .clear_halt()
                    .wait()
                    .map_err(|e| format!("Failed to clear EP 0x86 halt: {e}"))?;
                self.control_write(CMD_STARTSAMPLING, &[0x01])?;
                self.stream_ep.submit(comp.buffer);
                while self.stream_ep.pending() < STREAM_URB_COUNT {
                    let buf = self.stream_ep.allocate(STREAM_URB_SIZE);
                    self.stream_ep.submit(buf);
                }
                self.settle_bytes_remaining = 4096 * align;
                Ok(0)
            }
            Err(e) => Err(format!("USB bulk stream error: {e}")),
        }
    }

    pub fn stop_stream(&mut self) {
        if !self.streaming && self.stream_ep.pending() == 0 {
            return;
        }
        let _ = self.control_write(CMD_STARTSAMPLING, &[0x00]);
        self.stream_ep.cancel_all();
        while self.stream_ep.pending() > 0 {
            if self
                .stream_ep
                .wait_next_complete(Duration::from_millis(200))
                .is_none()
            {
                break;
            }
        }
        let _ = self.stream_ep.clear_halt().wait();
        self.streaming = false;
    }

    /// Captures a clean single-channel 48 MS/s short burst (FIFO-safe before USB 2.0 overrun).
    pub fn capture_burst_48m(
        &mut self,
        ch1_gain_idx: usize,
        hw_ac_ch1: bool,
        cal_freq_hz: f64,
        out: &mut Vec<u8>,
    ) -> Result<usize, String> {
        self.stop_stream();

        let idx1 = ch1_gain_idx.min(GAIN_STEPS.len() - 1);
        let g1 = GAIN_STEPS[idx1].hw_gain;
        let coupling = encode_hw_coupling(hw_ac_ch1, false);
        let cal_b = encode_cal_freq(cal_freq_hz);

        if self.cached.gain_ch1 != Some(g1) {
            self.control_write(CMD_SETGAIN_CH1, &[g1, idx1 as u8])?;
            self.cached.gain_ch1 = Some(g1);
        }
        if self.cached.sample_id != Some(48) {
            self.control_write(CMD_SETSAMPLERATE, &[48, 0])?;
            self.cached.sample_id = Some(48);
        }
        if self.cached.num_channels != Some(1) {
            self.control_write(CMD_SETNUMCHANNELS, &[1])?;
            self.cached.num_channels = Some(1);
        }
        if self.cached.coupling != Some(coupling) {
            let _ = self.control_write(CMD_SETCOUPLING, &[coupling]);
            self.cached.coupling = Some(coupling);
        }
        if self.cached.cal_freq != Some(cal_b) {
            let _ = self.control_write(CMD_SETCALFREQ, &[cal_b]);
            self.cached.cal_freq = Some(cal_b);
        }

        let buf = self.stream_ep.allocate(BURST_48M_SIZE);
        self.stream_ep.submit(buf);
        self.control_write(CMD_STARTSAMPLING, &[0x01])?;

        let mut captured_len = 0usize;
        let mut comp_err = None;
        if let Some(comp) = self.stream_ep.wait_next_complete(Duration::from_millis(120)) {
            match comp.status {
                Ok(()) => {
                    let len = comp.actual_len.min(comp.buffer.len());
                    if len > 2048 {
                        out.clear();
                        out.extend_from_slice(&comp.buffer[2048..len]);
                        captured_len = out.len();
                    }
                }
                Err(e) => {
                    comp_err = Some(format!("48M burst USB error: {e}"));
                }
            }
        } else {
            self.stream_ep.cancel_all();
            let _ = self.stream_ep.wait_next_complete(Duration::from_millis(120));
            comp_err = Some("48M burst timed out".to_string());
        }

        let _ = self.control_write(CMD_STARTSAMPLING, &[0x00]);
        if let Some(err) = comp_err {
            return Err(err);
        }
        Ok(captured_len)
    }

    /// Sweeps all 4 physical gain stages at both 12 MS/s (`ls`) and 30 MS/s (`hs`) with grounded inputs.
    /// Uses 40 ms analog MUX settling discard followed by 5 × 100 ms blocks (exact LCM of 50 Hz and 60 Hz
    /// mains cycles = 6M frames/stage at 12 MS/s, 15M samples/stage at 30 MS/s) and Tukey's Biweight IRLS.
    pub fn run_zero_calibration(&mut self) -> Result<String, String> {
        const SETTLE_LS_FRAMES: usize = 480_000; // 40 ms @ 12 MS/s
        const LS_BLOCK_FRAMES: usize = 1_200_000; // 100 ms @ 12 MS/s (5 cycles @ 50Hz, 6 cycles @ 60Hz)
        const SETTLE_HS_SAMPLES: usize = 1_200_000; // 40 ms @ 30 MS/s
        const HS_BLOCK_SAMPLES: usize = 3_000_000; // 100 ms @ 30 MS/s
        const BLOCKS_PER_STAGE: usize = 5;
        const GROUNDED_RMS_LIMIT_LSB: f64 = 18.0;

        self.stop_stream();
        let mut next_cal = self.calibration.clone();
        next_cal.reset_user_overrides();

        let groups: &[(usize, &[usize])] = &[
            (0, &[0, 1, 2]),
            (3, &[3]),
            (4, &[4]),
            (5, &[5, 6, 7]),
        ];
        let mut ch1_corr_ls = [0.0f64; 4];
        let mut ch1_rms_x10 = 0.0f64;
        let mut ch2_skipped = false;

        // 1. Low-speed (12 MS/s, 2-channel) sweeps CH1 + CH2 across all 4 gain stages
        for (gi, &(rep_idx, indices)) in groups.iter().enumerate() {
            self.start_stream([rep_idx, rep_idx], [false, false], 12, 2, 1000.0)?;
            let mut settled = 0usize;
            let mut block_idx = 0usize;
            let mut cur_frames = 0usize;
            let mut sum = [0.0f64; 2];
            let mut sum_sq = [0.0f64; 2];
            let mut means0 = Vec::with_capacity(BLOCKS_PER_STAGE);
            let mut means1 = Vec::with_capacity(BLOCKS_PER_STAGE);
            let mut rms_list0 = Vec::with_capacity(BLOCKS_PER_STAGE);
            let mut rms_list1 = Vec::with_capacity(BLOCKS_PER_STAGE);
            let deadline = Instant::now() + Duration::from_millis(1800);

            while block_idx < BLOCKS_PER_STAGE && Instant::now() < deadline {
                let res = self.poll_chunk(Duration::from_millis(30), |bytes| {
                    for pair in bytes.chunks_exact(2) {
                        if settled < SETTLE_LS_FRAMES {
                            settled += 1;
                            continue;
                        }
                        if block_idx >= BLOCKS_PER_STAGE {
                            break;
                        }
                        let v0 = f64::from(pair[0]);
                        let v1 = f64::from(pair[1]);
                        sum[0] += v0;
                        sum[1] += v1;
                        sum_sq[0] += v0 * v0;
                        sum_sq[1] += v1 * v1;
                        cur_frames += 1;
                        if cur_frames >= LS_BLOCK_FRAMES {
                            let n = cur_frames as f64;
                            let m0 = sum[0] / n;
                            let m1 = sum[1] / n;
                            let r0 = (sum_sq[0] / n - m0 * m0).max(0.0).sqrt();
                            let r1 = (sum_sq[1] / n - m1 * m1).max(0.0).sqrt();
                            means0.push(m0);
                            means1.push(m1);
                            rms_list0.push(r0);
                            rms_list1.push(r1);
                            sum = [0.0; 2];
                            sum_sq = [0.0; 2];
                            cur_frames = 0;
                            block_idx += 1;
                        }
                    }
                });
                if let Err(err) = res {
                    self.stop_stream();
                    return Err(err);
                }
            }
            self.stop_stream();

            if means0.len() < BLOCKS_PER_STAGE {
                return Err(format!(
                    "Insufficient samples captured during Zero Calibration (ls ×{}): got {}/{BLOCKS_PER_STAGE} blocks",
                    GAIN_STEPS[rep_idx].hw_gain,
                    means0.len()
                ));
            }

            let ch1_rms = median_val(&rms_list0);
            let ch2_rms = median_val(&rms_list1);
            if gi == 0 {
                ch1_rms_x10 = ch1_rms;
            }
            if ch1_rms > GROUNDED_RMS_LIMIT_LSB {
                return Err(format!(
                    "CH1 appears noisy/ungrounded ({ch1_rms:.1} LSB RMS at ×{}) — short CH1 probe to GND before Zero Cal",
                    GAIN_STEPS[rep_idx].hw_gain
                ));
            }

            let (mean0, _spread0) = robust_tukey_biweight_mean(&means0)?;
            let ch2_ok = ch2_rms <= GROUNDED_RMS_LIMIT_LSB;
            let mean1 = if ch2_ok {
                robust_tukey_biweight_mean(&means1)?.0
            } else {
                ch2_skipped = true;
                0.0
            };

            for &idx in indices {
                let off0 = next_cal.channel_offset(idx, 0, false);
                next_cal.offset_corr[idx][0] = mean0 - off0;
                if ch2_ok {
                    let off1 = next_cal.channel_offset(idx, 1, false);
                    next_cal.offset_corr[idx][1] = mean1 - off1;
                } else {
                    next_cal.offset_corr[idx][1] = 0.0;
                }
            }
            ch1_corr_ls[gi] = next_cal.offset_corr[rep_idx][0];
        }

        // 2. High-speed (30 MS/s, 1-channel) sweeps CH1 across all 4 gain stages
        for &(rep_idx, indices) in groups.iter() {
            self.start_stream([rep_idx, rep_idx], [false, false], 30, 1, 1000.0)?;
            let mut settled = 0usize;
            let mut block_idx = 0usize;
            let mut cur_samples = 0usize;
            let mut sum0 = 0.0f64;
            let mut sum_sq0 = 0.0f64;
            let mut means0 = Vec::with_capacity(BLOCKS_PER_STAGE);
            let mut rms_list0 = Vec::with_capacity(BLOCKS_PER_STAGE);
            let deadline = Instant::now() + Duration::from_millis(1800);

            while block_idx < BLOCKS_PER_STAGE && Instant::now() < deadline {
                let res = self.poll_chunk(Duration::from_millis(30), |bytes| {
                    for &b in bytes {
                        if settled < SETTLE_HS_SAMPLES {
                            settled += 1;
                            continue;
                        }
                        if block_idx >= BLOCKS_PER_STAGE {
                            break;
                        }
                        let v0 = f64::from(b);
                        sum0 += v0;
                        sum_sq0 += v0 * v0;
                        cur_samples += 1;
                        if cur_samples >= HS_BLOCK_SAMPLES {
                            let n = cur_samples as f64;
                            let m0 = sum0 / n;
                            let r0 = (sum_sq0 / n - m0 * m0).max(0.0).sqrt();
                            means0.push(m0);
                            rms_list0.push(r0);
                            sum0 = 0.0;
                            sum_sq0 = 0.0;
                            cur_samples = 0;
                            block_idx += 1;
                        }
                    }
                });
                if let Err(err) = res {
                    self.stop_stream();
                    return Err(err);
                }
            }
            self.stop_stream();

            if means0.len() < BLOCKS_PER_STAGE {
                return Err(format!(
                    "Insufficient samples captured during Zero Calibration (hs ×{}): got {}/{BLOCKS_PER_STAGE} blocks",
                    GAIN_STEPS[rep_idx].hw_gain,
                    means0.len()
                ));
            }
            let ch1_rms = median_val(&rms_list0);
            if ch1_rms > GROUNDED_RMS_LIMIT_LSB {
                return Err(format!(
                    "CH1 appears noisy/ungrounded ({ch1_rms:.1} LSB RMS at 30M ×{}) — short CH1 probe to GND before Zero Cal",
                    GAIN_STEPS[rep_idx].hw_gain
                ));
            }

            let (mean0, _) = robust_tukey_biweight_mean(&means0)?;
            for &idx in indices {
                let off0_hs = next_cal.channel_offset(idx, 0, true);
                next_cal.offset_corr_hs[idx][0] = mean0 - off0_hs;
                next_cal.offset_corr_hs[idx][1] = next_cal.offset_corr[idx][1];
            }
        }

        self.calibration = next_cal;
        let path = self.calibration.save_toml_override(Some(&self.serial))?;
        let ch2_note = if ch2_skipped { " (CH2 skipped: ungrounded)" } else { "" };
        Ok(format!(
            "Zero Cal saved (6M pts/gain, 50/60Hz rejected{ch2_note}) | ×10={:+.2} (noise {:.2} LSB), ×5={:+.2}, ×2={:+.2}, ×1={:+.2} -> {}",
            ch1_corr_ls[0],
            ch1_rms_x10,
            ch1_corr_ls[1],
            ch1_corr_ls[2],
            ch1_corr_ls[3],
            path.display(),
        ))
    }

    /// Scans the 2.000 Vpp 1 kHz Cal Out lug, auto-detects whether the probe is 1× (~2.0 Vpp at BNC)
    /// or 10× (~0.20 Vpp at BNC), and calibrates the corresponding analog front-end & probe ratio
    /// using 40 ms settling discard and 10 × 20 ms Tukey Biweight IRLS blocks.
    pub fn run_gain_calibration(&mut self, ch: usize) -> Result<(f64, String), String> {
        const SETTLE_FRAMES: usize = 480_000; // 40 ms @ 12 MS/s
        const BLOCK_FRAMES: usize = 240_000; // 20 ms @ 12 MS/s (20 cycles of 1 kHz Cal Out)
        const BLOCKS_PER_STAGE: usize = 10; // 200 ms total -> 10 cycles @ 50Hz & 12 cycles @ 60Hz

        let ch = ch.min(1);
        self.stop_stream();
        let mut next_cal = self.calibration.clone();

        // Step A: Probe auto-detection at ×2 gain (index 4, +-2.56 V range so both 2V and 0.2V stay unclipped)
        let detect_idx = 4usize;
        self.start_stream([detect_idx, detect_idx], [false, false], 12, 2, 1000.0)?;
        let det_v_scale = GAIN_STEPS[detect_idx].voltage_scale;
        let det_off = next_cal.effective_offset(detect_idx, ch, false);
        let det_gain = next_cal.channel_gain(detect_idx, ch);
        let det_factor = det_gain / det_v_scale;
        let mut settled = 0usize;
        let mut detect_volts = Vec::with_capacity(600_000);
        let deadline = Instant::now() + Duration::from_millis(900);
        while detect_volts.len() < 600_000 && Instant::now() < deadline {
            let res = self.poll_chunk(Duration::from_millis(30), |bytes| {
                for pair in bytes.chunks_exact(2) {
                    if settled < SETTLE_FRAMES {
                        settled += 1;
                        continue;
                    }
                    if detect_volts.len() >= 600_000 {
                        break;
                    }
                    let v = (f64::from(pair[ch]) - det_off) * det_factor;
                    detect_volts.push(v as f32);
                }
            });
            if let Err(err) = res {
                self.stop_stream();
                return Err(err);
            }
        }
        self.stop_stream();

        let bnc_vpp = measure_square_bnc_vpp(&detect_volts)?;
        let detected_attn = detect_probe_from_cal_vpp(bnc_vpp)?;

        let (expected_bnc_vpp, stage_list): (f64, &[(usize, &[usize])]) = if detected_attn > 5.0 {
            // 10x probe gives 0.200 Vpp at BNC -> calibrate x10 & x5 stages!
            (0.200, &[(0usize, &[0usize, 1, 2][..]), (3usize, &[3usize][..])])
        } else {
            // 1x probe gives 2.000 Vpp at BNC -> calibrate x2 & x1 stages!
            (2.000, &[(4usize, &[4usize][..]), (5usize, &[5usize, 6, 7][..])])
        };

        let mut measured_factors = [1.0f64; 2];
        let mut volts = Vec::with_capacity(BLOCK_FRAMES);

        for (slot_i, &(rep_idx, indices)) in stage_list.iter().enumerate() {
            self.start_stream([rep_idx, rep_idx], [false, false], 12, 2, 1000.0)?;
            let v_scale = GAIN_STEPS[rep_idx].voltage_scale;
            let cal_off = next_cal.effective_offset(rep_idx, ch, false);
            let cal_gain = next_cal.channel_gain(rep_idx, ch);
            let factor = cal_gain / v_scale;

            let mut settled = 0usize;
            let mut block_factors = Vec::with_capacity(BLOCKS_PER_STAGE);
            let mut first_err: Option<String> = None;
            volts.clear();
            let deadline = Instant::now() + Duration::from_millis(1200);

            while block_factors.len() < BLOCKS_PER_STAGE && Instant::now() < deadline {
                let res = self.poll_chunk(Duration::from_millis(30), |bytes| {
                    for pair in bytes.chunks_exact(2) {
                        if settled < SETTLE_FRAMES {
                            settled += 1;
                            continue;
                        }
                        if block_factors.len() >= BLOCKS_PER_STAGE {
                            break;
                        }
                        let v = (f64::from(pair[ch]) - cal_off) * factor;
                        volts.push(v as f32);
                        if volts.len() >= BLOCK_FRAMES {
                            match compute_square_vpp_gain_corr(&volts, expected_bnc_vpp) {
                                Ok(corr) => block_factors.push(corr),
                                Err(e) => {
                                    if first_err.is_none() {
                                        first_err = Some(e);
                                    }
                                }
                            }
                            volts.clear();
                        }
                    }
                });
                if let Err(err) = res {
                    self.stop_stream();
                    return Err(err);
                }
            }
            self.stop_stream();

            if block_factors.len() < 4 {
                if let Some(msg) = first_err {
                    return Err(format!("CH{} ({}×): {msg}", ch + 1, GAIN_STEPS[rep_idx].hw_gain));
                }
                return Err(format!(
                    "Insufficient valid 1 kHz blocks during Gain Calibration (CH{} {}×: got {})",
                    ch + 1,
                    GAIN_STEPS[rep_idx].hw_gain,
                    block_factors.len()
                ));
            }

            let (corr, _) = robust_tukey_biweight_mean(&block_factors)?;
            if detected_attn < 5.0 {
                for &idx in indices {
                    next_cal.gain_corr[idx][ch] = corr;
                }
            }
            measured_factors[slot_i] = corr;
        }

        let summary = if detected_attn > 5.0 {
            next_cal.probe_10x_corr[ch] = measured_factors[0];
            let x5_rel = (measured_factors[1] / measured_factors[0]).clamp(0.85, 1.15);
            next_cal.gain_corr[3][ch] = x5_rel;
            self.calibration = next_cal;
            let path = self.calibration.save_toml_override(Some(&self.serial))?;
            format!(
                "Probe Auto-Scan CH{}: detected 10× ({bnc_vpp:.3} Vpp @ BNC) | 10× ratio={:.4}, ×5 trim={:.4} -> {}",
                ch + 1,
                measured_factors[0],
                x5_rel,
                path.display(),
            )
        } else {
            self.calibration = next_cal;
            let path = self.calibration.save_toml_override(Some(&self.serial))?;
            format!(
                "Probe Auto-Scan CH{}: detected 1× ({bnc_vpp:.3} Vpp @ BNC) | ×2={:.4}, ×1={:.4} -> {}",
                ch + 1,
                measured_factors[0],
                measured_factors[1],
                path.display(),
            )
        };

        Ok((detected_attn, summary))
    }
}

/// Auto-detects 1× vs 10× probe attenuation from measured BNC Vpp on the 2.000 Vpp Cal Out lug.
pub fn detect_probe_from_cal_vpp(bnc_vpp: f64) -> Result<f64, String> {
    if (1.25..=2.75).contains(&bnc_vpp) {
        Ok(1.0)
    } else if (0.11..=0.30).contains(&bnc_vpp) {
        Ok(10.0)
    } else {
        Err(format!(
            "Measured {bnc_vpp:.3} Vpp at BNC — touch CH probe (1× or 10×) to the 2V Cal Out lug"
        ))
    }
}

/// Measures robust plateau-median square-wave Vpp in Volts without range filtering.
pub fn measure_square_bnc_vpp(samples: &[f32]) -> Result<f64, String> {
    if samples.len() < 32 {
        return Err("Not enough samples captured from 2V Cal Out".to_string());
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
    let rough_span = vmax - vmin;
    if rough_span < 0.06 {
        return Err(format!(
            "No 2V Cal Out square wave detected ({rough_span:.3} Vpp) — touch probe to Cal Out lug"
        ));
    }
    let mid = 0.5 * (vmin + vmax);
    let band = rough_span * 0.15;
    let mut lows: Vec<f32> = Vec::with_capacity(samples.len() / 2);
    let mut highs: Vec<f32> = Vec::with_capacity(samples.len() / 2);
    for &s in samples {
        let v = f64::from(s);
        if v < mid - band {
            lows.push(s);
        } else if v > mid + band {
            highs.push(s);
        }
    }
    if lows.len() < 16 || highs.len() < 16 {
        return Err("Signal on Cal Out is not a clean square wave".to_string());
    }
    let lo_mid = lows.len() / 2;
    let hi_mid = highs.len() / 2;
    let (_, lo_med, _) = lows.select_nth_unstable_by(lo_mid, |a, b| a.total_cmp(b));
    let (_, hi_med, _) = highs.select_nth_unstable_by(hi_mid, |a, b| a.total_cmp(b));
    Ok((f64::from(*hi_med) - f64::from(*lo_med)).max(0.0))
}

fn median_val(values: &[f64]) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    let mut s = values.to_vec();
    s.sort_by(|a, b| a.total_cmp(b));
    let mid = s.len() / 2;
    if s.len() % 2 == 0 {
        0.5 * (s[mid - 1] + s[mid])
    } else {
        s[mid]
    }
}

/// Tukey's Biweight (Bisquare) IRLS robust estimator over multi-block measurements.
/// Downweights or zeroes glitched blocks cleanly while matching the efficient mean on clean blocks.
pub fn robust_tukey_biweight_mean(values: &[f64]) -> Result<(f64, f64), String> {
    if values.is_empty() {
        return Err("No calibration blocks available for robust estimator".to_string());
    }
    let mut sorted = values.to_vec();
    sorted.sort_by(|a, b| a.total_cmp(b));
    let n = sorted.len();
    let med = if n % 2 == 0 {
        0.5 * (sorted[n / 2 - 1] + sorted[n / 2])
    } else {
        sorted[n / 2]
    };

    let mut devs: Vec<f64> = sorted.iter().map(|&v| (v - med).abs()).collect();
    devs.sort_by(|a, b| a.total_cmp(b));
    let mad = if n % 2 == 0 {
        0.5 * (devs[n / 2 - 1] + devs[n / 2])
    } else {
        devs[n / 2]
    };
    let sigma = (1.4826 * mad).max(0.05);
    let c = 4.685f64;

    let mut est = med;
    for _ in 0..8 {
        let mut num = 0.0f64;
        let mut den = 0.0f64;
        for &v in values {
            let u = (v - est) / (c * sigma);
            if u.abs() < 1.0 {
                let w = (1.0 - u * u).powi(2);
                num += w * v;
                den += w;
            }
        }
        if den > 1e-12 {
            est = num / den;
        }
    }

    let spread = if n >= 5 {
        sorted[n - 2] - sorted[1]
    } else {
        sorted[n - 1] - sorted[0]
    };
    Ok((est, spread))
}

/// Computes `expected_vpp / measured_vpp` from plateau medians, immune to edge overshoot and ringing.
pub fn compute_square_vpp_gain_corr(samples: &[f32], expected_vpp: f64) -> Result<f64, String> {
    let measured_vpp = measure_square_bnc_vpp(samples)?;
    if measured_vpp <= expected_vpp * 0.65 || measured_vpp >= expected_vpp * 1.40 {
        return Err(format!(
            "Signal amplitude ({measured_vpp:.3} Vpp vs {expected_vpp:.2} Vpp expected) out of range — keep probe on 2V Cal Out"
        ));
    }
    Ok(expected_vpp / measured_vpp)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn square_vpp_gain_cal_rejects_overshoot_and_recovers_exact_factor() {
        let fs = 12_000_000.0;
        let f = 1_000.0;
        let n = 36_000; // 3 full cycles at 1 kHz
        let true_scale = 1.92 / 2.0; // -4% gain error
        let samples: Vec<f32> = (0..n)
            .map(|i| {
                let phase = ((i as f64) * f / fs).fract();
                let base = if phase < 0.5 { 1.92 * 0.5 } else { -1.92 * 0.5 };
                // Add +0.30 V edge ringing on transitions (2% of period)
                let ring = if phase < 0.015 {
                    0.30
                } else if (phase - 0.5).abs() < 0.015 && phase >= 0.5 {
                    -0.30
                } else {
                    0.0
                };
                (base + ring) as f32
            })
            .collect();

        let corr = compute_square_vpp_gain_corr(&samples, 2.0).unwrap();
        let expected = 1.0 / true_scale; // 1.04167
        assert!(
            (corr - expected).abs() / expected < 0.005,
            "expected {expected:.4}, got {corr:.4}"
        );
    }

    #[test]
    fn tukey_biweight_rejects_glitched_block_and_matches_true_zero() {
        let blocks = [127.40, 127.42, 127.39, 127.41, 142.00];
        let (est, spread) = robust_tukey_biweight_mean(&blocks).unwrap();
        assert!(
            (est - 127.405).abs() < 0.02,
            "Tukey Biweight must reject 142.00 outlier block and recover ~127.405, got {est:.4}"
        );
        assert!(spread < 0.1, "inner spread should ignore single outlier, got {spread:.4}");
    }

    #[test]
    fn exact_100ms_block_cancels_50hz_and_60hz_mains_hum() {
        let fs = 120_000.0; // exact integer divisor for 100ms (12,000 samples)
        let n = 12_000usize;
        let dc = 127.35f64;
        let sum: f64 = (0..n)
            .map(|i| {
                let t = (i as f64) / fs;
                dc + 8.0 * (2.0 * std::f64::consts::PI * 50.0 * t).sin()
                    + 6.0 * (2.0 * std::f64::consts::PI * 60.0 * t + 0.7).sin()
            })
            .sum();
        let mean = sum / (n as f64);
        assert!(
            (mean - dc).abs() < 0.002,
            "100 ms integration must cancel both 50 Hz and 60 Hz hum, got {mean:.6}"
        );
    }

    #[test]
    fn auto_probe_detect_identifies_1x_and_10x_from_2v_cal() {
        assert_eq!(detect_probe_from_cal_vpp(1.98).unwrap(), 1.0);
        assert_eq!(detect_probe_from_cal_vpp(0.195).unwrap(), 10.0);
        assert!(detect_probe_from_cal_vpp(0.02).is_err());

        // Check 10x probe divider calibration math: 0.192 Vpp at BNC => 10.4167x effective ratio
        let samples_10x: Vec<f32> = (0..2400)
            .map(|i| if (i / 24) % 2 == 0 { 0.096 } else { -0.096 })
            .collect();
        let bnc = measure_square_bnc_vpp(&samples_10x).unwrap();
        assert_eq!(detect_probe_from_cal_vpp(bnc).unwrap(), 10.0);
        let ratio_corr = compute_square_vpp_gain_corr(&samples_10x, 0.200).unwrap();
        let mut cal = CalibrationData::default();
        cal.probe_10x_corr[0] = ratio_corr;
        assert!((cal.effective_probe_attn(0, 10.0) - (10.0 * 0.200 / 0.192)).abs() < 1e-3);
    }
}

impl Drop for Hantek6022Be {
    fn drop(&mut self) {
        self.stop_stream();
    }
}
