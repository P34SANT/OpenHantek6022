# Scope6022

Pure-Rust Windows oscilloscope client for the Hantek DSO-6022BE (with a built-in DEMO signal generator), using the FX2LP firmware and USB protocol from [OpenHantek/OpenHantek6022](https://github.com/OpenHantek/OpenHantek6022) (GPL-3.0). Project source lives in `Scope6022/`.

## Improvements over OpenHantek6022

- **WinUSB & Clocking**: Async WinUSB streaming via `nusb` (no `libusb-1.0.dll`) with separate USB reader and DSP threads; defaults to `24 MS/s` (1-ch) and `12 MS/s` (2-ch) crystal-divided rates to eliminate the 6 MHz FFT clock spur, plus `30M/15M` and `48M` burst modes.
- **GPU Rendering**: `wgpu` shaders render the graticule, trace persistence, and Peak Detect min/max envelopes.
- **DSP & Measurements**: Zero-phase Kaiser-Bessel FIR bandwidth limits (`2 MHz`, `1 MHz`, `200 kHz`, `50 kHz`), 50%-overlapping Welch FFT with Hann IpDFT peak interpolation and noise-floor tare, 10× Equivalent-Time Sampling (ETS) with Lanczos-4 trigger refinement, differential `CH1 − CH2` mode with `MATH` FFT, and `P1–P99` quantile ripple alongside peak-to-peak spikes.
- **Periodic Auto-Sync (`SYNC FIT`, key `L`)**: Multi-scale FFT NSDF (McLeod Pitch Method) periodicity detection adjusts vertical and horizontal zoom to frame 4 cycles without clipping.
- **Calibration**: ~4.5 s multi-block `50/60 Hz`-canceling Tukey Biweight Zero Cal (GND) across `12M` and `30M` gain stages, and `2V Cal Out` probe auto-detection (`1×`/`10×`) with saved `10×` divider ratio correction.
- **Power-Line Mode**: `500 ms` averaged DC rail readout with standard-rail tolerance status, 4-band Parseval RMS noise breakdown, `100 ms` trend recorder with CSV export, brownout/overshoot event log, and single-shot power-on rise-time/monotonicity check.

## Build & Run (Windows)

Requirements: Rust toolchain (MSVC). For physical hardware, bind the WinUSB driver to `04B4:6022` and `04B5:6022` using `utils\windows_drivers\openhantek\OpenHantek.inf` or Zadig.

```powershell
cd Scope6022
cargo test
cargo build --release
.\target\release\scope6022.exe
```
