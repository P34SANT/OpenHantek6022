# Scope6022

Pure-Rust, Windows-native digital storage oscilloscope & Power-Line Integrity Analyzer for the **Hantek DSO-6022BE** (plus built-in phase-continuous LUT **DEMO** generator), built atop the [OpenHantek6022](https://github.com/OpenHantek/OpenHantek6022) FX2LP firmware and USB protocol (GPL-3.0).

## Key Features

- **2-Thread Lock-Minimal WinUSB/DSP Pipeline + Clean Clock**: Dedicated WinUSB async reader (`20 × 64 KB` URBs via `nusb`) defaulting to **Clean (24 MS/s CH1 / 12 MS/s dual-ch)** (exact integer divisors of the 24 MHz crystal to eliminate the 6 MHz FFT clock spur), plus **Max (30M / 15M)**, **48M Burst (CH1)**, and **10M / 5M / 1M** rates.
- **One-Button Periodic Auto-Sync (`SYNC FIT`, Hotkey `L`)**: Multi-scale FFT-accelerated McLeod Pitch Method (`MPM/NSDF`) periodicity detector locks both vertical (`V/div` + offset) and horizontal (`Time/div` to frame 4 full cycles) scales plus trigger automatically when a periodic signal is present, while staying steady on broadband noise or flat DC.
- **Cutting-Edge Signal Processing**:
  - **Zero-Phase Kaiser-Bessel FIR "ERES" BW Limit (`Full | 2 MHz | 1 MHz | 200 kHz | 50 kHz`)**: Symmetrically filtered (Overlap-Add FFT for high-order kernels) to boost effective resolution (`+2–3 ENOB`) without phase distortion.
  - **Welch 50%-Overlap FFT + Grandke-Belega Hann IpDFT + Noise-Floor Tare**: Up to 131k-sample Welch power averaging, closed-form sub-Hz interpolated peak estimation, and 1-click **`Tare Noise`** baseline subtraction.
  - **10× Equivalent-Time Sampling (ETS)**: Gaussian kernel splatting with Lanczos-4 (`sin(x)/x`) sub-sample trigger refinement for up to `240 MS/s` virtual sampling on repetitive triggers (`≤ 5 µs/div`).
  - **Auto-Matched Differential Hum-Canceller (`Diff CH1−CH2`)**: Locks CH1 & CH2 hardware gains/coupling/probes and outputs `CH1 − CH2` (+ `MATH` FFT source).
  - **Dual Ripple Metrics (`P1–P99` vs `Peak Spikes`)**: Quantile-filtered ripple body immune to 1-sample outliers alongside true peak-to-peak transient capture.
- **Power-Line Integrity Analyzer (`Power Line` Mode)**:
  - **Stabilized DMM Rail Readout**: `500 ms` averaged DC readout with auto-classification (`1.0–48 V` standard rails) and `PASS / WARN / FAIL` badge.
  - **4-Band Noise Root-Cause Breakdown**: Parseval-exact `mVrms` integration for Mains (`40–400 Hz`), Control Loop (`400 Hz–20 kHz`), SMPS Switching (`20 kHz–1 MHz`), and HF Ringing (`1–12 MHz`).
  - **Strip-Chart Trend Recorder + Watchdog Event Trap**: Real-time `100 ms` trend chart (up to 6 min + CSV export) and brownout/overshoot trap with timestamped duration/delta.
  - **1-Click Power-On Ramp Capture**: Arms a `Single` DC rising trigger (`5 ms/div`) to measure `10%–90%` rise time, overshoot `%`, and boot monotonicity.
- **50/60 Hz-Canceling Calibration & 2V Auto-Probe Scan**:
  - **Zero Cal (GND)**: ~4.5 s 5-block × `100 ms` (`50 Hz` + `60 Hz` LCM) Tukey Biweight IRLS sweep across all `12 MS/s` & `30 MS/s` gain stages with grounded-probe guard.
  - **Scan 2V Probe (Auto `1×` / `10×`)**: Touch any probe to the 2.000 Vpp Cal Out lug to auto-detect `1×` vs `10×` and calibrate front-end gain & `10×` probe divider ratio.
- **100% GPU Graticule & Analytical AA Phosphor Persistence**: Custom `wgpu` shaders render the grid, ticks, Peak Detect min/max envelope, and multi-trigger traces.

## Building & Running

```powershell
cargo test
cargo run --release
```

The release binary is written to `target\release\scope6022.exe`.

## Installing the Windows WinUSB Driver (Physical 6022BE)

`nusb` talks directly to Windows WinUSB (no `libusb-1.0.dll` needed):
1. Right-click `..\utils\windows_drivers\openhantek\OpenHantek.inf` and select **Install**, or use **Zadig** to bind **WinUSB** to both `04B4:6022` (loader) and `04B5:6022` (active).

## Controls & Shortcuts

### Mouse
- **Top Bar (`SYNC FIT` / `AUTO`)**: Toggle periodic V/T auto-sync (`SYNC FIT`) or general Smart Auto (`AUTO`).
- **Bottom dock tiles (`CH1`, `CH2`, `TIMEBASE`, `TRIGGER`, `TOOLS & DISPLAY`)**: Click to open popover; **scroll wheel over a tile** to step `V/div`, `Time/div`, or trigger level directly.
- **Canvas**: Drag anywhere on the grid to pan trigger position; **scroll wheel** steps `Time/div`; **`Ctrl` + wheel** steps active channel `V/div`.
- **Outer gutter flags (`1`, `2`, `M`, `T`, `▼`)**: Drag to move offset/trigger; **double-click** to zero/center/50%; **scroll over channel flag** to step `V/div`.

### Keyboard
- `Space`: Run / Stop
- `S`: Arm Single-shot
- `A`: Re-enable Smart Auto & Auto-Setup
- `L`: Toggle Periodic Auto-Sync (`SYNC FIT`)
- `F`: Toggle FFT panel
- `C`: Toggle Time & Voltage cursors
- `1` / `2`: Select active channel
- `R`: Clear phosphor persistence
- `Arrow keys`: Step Timebase (`Left`/`Right`) or active `V/div` (`Up`/`Down`)
- `Esc`: Close open popover
