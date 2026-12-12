# sdr1000_source

An SDR++ source module (`sdr1000_source`) for controlling a FlexRadio SDR-1000 transceiver via a Cypress FX2LP (`CY7C68013A`) USB-to-parallel adapter while capturing quadrature I/Q baseband audio through RtAudio.

## Features
* Automatic FX2LP 8051 RAM firmware upload (`./sdr1k_fx2.hex` via vendor request `0xA0` and `CPUCS` `0xE600`) when firmware version `2026SDR1` is not already active.
* Direct AD9854 DDS frequency tuning (200 MHz reference clock, `BYPASS_PLL`, 48-bit FTW1) via `VRQ_SDR1K_CTL` (`0x0D`) control transfers.
* Automatic RFE bandpass/lowpass filter switching (`160m` through `6m`, plus `AUX`) via `RFE_IC9` and `RFE_IC10` shift registers while preserving `PIO_IC1` `SCLR_NOT` (`0x04`) and `DCDR_NE` (`0x20`).
* Sidebar controls for `Preamp Med/High` (`PIO_IC3` bit `0x80`), `10 dB Attenuator` (`RFE_IC7` bit `0x10`), `Swap I/Q`, `DC Blocker`, `Input Pair` (`Ch 1/2` or `Ch 3/4`), and `IQ Gain (dB)`.
* Native 12-channel `RTAUDIO_SINT32` capture support for M-Audio Delta 44 (`ICE1712 multi`) soundcards alongside standard 2-channel `RTAUDIO_FLOAT32` USB audio interfaces.
* Live `Peak I` and `Peak Q` dBFS level readout in the Source panel for I/Q balance verification.

## Prerequisites
* Built SDR++ source tree (`https://github.com/alexandrerouma/sdrplusplus`)
* `libusb-1.0-dev` and `librtaudio-dev`
* Custom FX2LP firmware image `sdr1k_fx2.hex` (reporting version string `2026SDR1`)
* USB udev permissions allowing user access to `16c0:06e0` / `fffe:0007` (and `04b4:8613` / `04b4:1004` if cold-booting unprogrammed FX2LP)

## Building
1. Place this directory at `source_modules/sdr1000_source/` inside your SDR++ repository.
2. Add the build option to the root `CMakeLists.txt`:
   ```cmake
   option(OPT_BUILD_SDR1000_SOURCE "Build the FlexRadio SDR-1000 USB + Soundcard Source Module" ON)
   ```
   and under the `source_modules` subdirectory block:
   ```cmake
   if (OPT_BUILD_SDR1000_SOURCE)
       add_subdirectory("source_modules/sdr1000_source")
   endif (OPT_BUILD_SDR1000_SOURCE)
   ```
3. Compile SDR++:
   ```bash
   cd build
   cmake .. -DOPT_BUILD_SDR1000_SOURCE=ON
   make -j$(nproc)
   ```
4. If running from a local dev root (`root_dev`), copy the built module into `root_dev/modules/`:
   ```bash
   cp source_modules/sdr1000_source/sdr1000_source.so ../root_dev/modules/
   ```

## Configuration & Usage
1. Place `sdr1k_fx2.hex` in the working directory from which `sdrpp` is launched (or set `"firmwarePath"` in `sdr1000_config.json`).
2. If using an M-Audio Delta 44 (`ICE1712`), open `alsamixer` (`F6` -> `M Audio Delta 44`), set both left and right channels of `ADC` (inputs 1/2) or `ADC 1` (inputs 3/4) equally to just below the red (`0.0 dB` nominal), and run `sudo alsactl store`.
3. Launch SDR++, select **SDR-1000** in the **Source** dropdown, pick your audio input device and sample rate (`48000`, `96000`, or `192000`), and click **Play**.
4. Verify `Peak I` and `Peak Q` dBFS readouts match within 1-2 dB, toggle **Swap I/Q** if upper and lower sidebands are inverted, and enable SDR++'s **IQ Correction** checkbox to suppress residual image spurs.

## Acknowledgments and Licensing
* Register definitions, AD9854 DDS initialization sequences, PIO latch bitmasks, and RFE shift-register band mappings were developed with reference to FlexRadio Systems' PowerSDR `hardware_v2.cs` (Copyright 2003-2013 FlexRadio Systems, licensed under GNU General Public License v2 or later).