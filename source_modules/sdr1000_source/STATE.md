# Project State: sdr1000_source (SDR++ Source Module)

## Current Status
- **Module State:** Functional and verified on Ubuntu 26.04 (`HP-Z600-Workstation`) with SDR++ v1.3.2 (`~/SDRPlusPlus`).
- **USB Control & Firmware:** Automatic RAM firmware upload (`./sdr1k_fx2.hex` via `0xA0` / `CPUCS` `0xE600`) and `VRQ_SDR1K_CTL` (`0x0D`) control transfers verified against custom `2026SDR1` 8051 firmware on `CY7C68013A` (FX2LP).
- **Audio / I/Q Capture:** Verified with both a generic 2-channel USB audio interface (`RTAUDIO_FLOAT32`) and an M-Audio Delta 44 (`ICE1712 multi`, 12-channel `RTAUDIO_SINT32` capture).
- **Band Switching & Front-End:** Automatic RFE band filter selection (`RFE_IC9` / `RFE_IC10`), `PIO_IC3` preamp control (`0x80`), and `RFE_IC7` 10 dB attenuator (`0x10`) verified.

## Settled Decisions & Hardware Quirks
- **FX2LP `PORTD` / `PD6` Pin Conflict:** On the `CY7C68013A`, `PORTD` shares pins with Slave FIFO `FD[15:8]`. Custom firmware (`sdr1k_fx2.hex`) sets `IFCONFIG = 0x00` and configures `OED` properly; the `2.2 kOhm` pull-up on DE-25 pin 12 (`PD6`) remains omitted on the adapter board.
- **M-Audio Delta 44 (`ICE1712 multi`) Capture:** ALSA's `ICE1712 multi` PCM requires opening all 12 capture channels (`activeChannels = info.inputChannels`) in native `RTAUDIO_SINT32` format with a 1024-frame buffer, then extracting `Ch 1/2` (`offset 0`) or `Ch 3/4` (`offset 2`).
- **Delta 44 `alsamixer` Gain Staging:** In `alsamixer` (card `M Audio Delta 44`), the stereo `ADC` fader controls inputs 1 and 2 (`AK4524`). Both left and right channels must be raised equally to just below the red (`0.0 dB` nominal, ~80-85%) and saved with `sudo alsactl store`. Mismatched `ADC` channel levels cause severe image rejection loss.
- **Zero-IF Center Hump vs. DC Blocker:** The Delta 44 `AK4524` ADC already includes an on-chip ~1 Hz digital high-pass filter; the residual center hump is RF LO leakage and 1/f op-amp noise across +/-50 to 500 Hz rather than static 0 Hz DC.
- **Build & Runtime Environment:**
  - OS: Ubuntu 26.04
  - Editor: `vi` (do not use `nano`)
  - Dependencies: `libusb-1.0-dev`, `librtaudio-dev`
  - Dev runtime command: `./build/sdrpp -r root_dev` (requires copying `build/source_modules/sdr1000_source/sdr1000_source.so` to `root_dev/modules/` and placing `sdr1k_fx2.hex` in the working directory).

## Known Limitations & Next Steps
- **Hardware LO Offset (Pending Enhancement):** Add a configurable LO offset (e.g., `+9000 Hz` or `+11025 Hz`) that programs the AD9854 DDS to `freq + loOffset` and digitally shifts the baseband stream back by `-loOffset` inside `audioCallback()`, moving the zero-IF LO leakage hump outside the receiver passband.
- **Receive-Only Scope:** SDR++ is used strictly for receive; TX paths (`IC1_TR_BIT`, PA bias enable) remain inactive (`RFE_IC7` PA bias off `0x40`, `PIO_IC1` idle mask `0x24` + `MUTE_NOT` `0x80` = `0xA4`).
- **Code Preservation:** Maintain existing variable names (`ic1Shadow`, `ic3Shadow`, `rfeIc7Shadow`, `rfeIc9Shadow`, `rfeIc10Shadow`, `rfeIc11Shadow`) and single-file module structure in `source_modules/sdr1000_source/src/main.cpp`.
