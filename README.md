# Lionel standalone receiver

Rust firmware for the Lionel CMX918 add-on on a Waveshare RP2350-Touch-LCD-3.49. It implements LSB, USB, CW, AM, narrow FM and mono broadcast FM on core 0. Core 1 runs the CW Text, FT8, FT4, WSPR, DCF77, DCF39 and RDS receive decoders. The image links the full 520 KiB of shared SRAM, including a reserved core-1 stack and bounded queues. The PC interface is USB CDC CAT plus a 12 kHz, 16-bit mono recording stream; it does not export I/Q. The local speaker uses 12 kHz in narrowband modes and 48 kHz in WFM.

**Current status:** the image and offline tests build, but the assembled receiver has not been tested. Treat the UF2 as a bring-up image. The remaining checks, including the 19.2 MHz WFM capture path, real-time headroom, audio clocks and USB enumeration, are listed in [IMPLEMENTATION_AUDIT.md](IMPLEMENTATION_AUDIT.md) and [PLAN.md](PLAN.md).

## Artifacts and build

- `artifacts/lionel.uf2` is the RP2350 secure-ARM BOOTSEL image.
- `artifacts/lionel.elf` and `artifacts/lionel.map` are for debugging and memory inspection.
- `artifacts/build.json` records source and artifact SHA-256 hashes, USB identity, image bounds and hardware-test status.

The project pins Rust 1.90.0 and `thumbv8m.main-none-eabihf` in `rust-toolchain.toml`. Install Rust/Cargo, that target, a C compiler, GNU Arm Embedded `arm-none-eabi-gcc` with newlib, and `picotool`; desktop simulation also needs SDL2 development libraries. The FT8 backend includes C code from ft8_lib and KISS FFT. Then run:

```sh
cargo fmt --all -- --check
cargo test --locked --workspace
cargo test --locked -p astra918-firmware --features board-lionel
python3 scripts/test_build_firmware.py
python3 scripts/test_capture_timing.py
python3 scripts/build_firmware.py
```

`python3 scripts/test_hamlib.py` additionally tests a real Hamlib TS-480 client against the desktop CAT simulator when `rigctl` is installed. The build script accepts `CARGO_NET_OFFLINE=true` when the locked dependencies are cached. It supports `CARGO_TARGET_DIR` and validates the UF2, settings-sector exclusion and initial stack pointer. By default the image uses development USB VID/PID `c0de:091a`. To use an assigned identity, set both `LIONEL_USB_VID` and `LIONEL_USB_PID` to decimal or `0x`-prefixed values before building; the chosen pair is recorded in the manifest.

## Desktop panel

```sh
cargo run --locked -p astra918-host --bin lionel-panel
```

Click and release as for a touch. A native-size screen set can be rendered without opening a window:

```sh
cargo run --locked -p astra918-host --bin lionel-panel -- --screens artifacts/screen-review
```

The simulator uses the firmware's panel state and renderer; it is not a hardware or RF simulation. On the receiver, tap the frequency to enter MHz, use `-` and `+` with the chosen step (fixed at 50 kHz in WFM; SSB, CW, AM and NFM each retain their own selected step), and use the bottom keys for mode, step, RF/IF, audio and More. More opens Decoders or Settings. Filter is under More → Settings; RF input is under More → Settings → More → RF Input, with HF as the default. RF and IF each have automatic and manual settings. WFM on OIRT or the ordinary VHF band requires selecting VHF or Auto input. Settings include brightness, WFM de-emphasis, 0/90/180/270-degree and automatic screen rotation, five color schemes (Aurora, Amber Night, Ocean, Ruby and Daylight), and UTC time. The PCF85063A RTC keeps time; More → Settings → Time UTC adjusts hours and minutes, and SEC = 0 resets seconds and clears the oscillator-stop indication. An invalid or unreadable clock is shown as --:--:--. The startup screen displays the firmware version and UTC build date for about 1.5 seconds. Touch coordinates rotate with the display. Automatic orientation uses the QMI8658 accelerometer and holds the last orientation when flat; sensor-axis mapping and touch orientation require board verification. Battery voltage is read from GP40 and charge status from GP47; four approximate Li-ion voltage bars are used, and a lightning symbol indicates charging. Calibration and polarity require board testing. Both display orientations show fixed-width grouped MHz (for example 014.200 000). The signal bar is relative and uncalibrated. Speaker volume and mute are local; FM squelch acts on the demodulated audio shared by speaker and USB.

## BOOTSEL and first connection

When hardware testing is scheduled, connect the Waveshare board by USB. To enter its ROM download mode, hold **BOOT** and **RESET**, release RESET, then release BOOT; copy `artifacts/lionel.uf2` to the removable drive that appears. The board should restart after the copy. Waveshare also documents holding BOOT while connecting USB. See the [Waveshare board instructions](https://www.waveshare.com/wiki/RP2350-Touch-LCD-3.49). Physical BOOTSEL is the recovery path; opening CAT at 1200 baud does not request a reboot.

Default tuning steps are 100 Hz shared by LSB/USB, 10 Hz for CW, and 1 kHz each for AM and NFM; WFM is fixed at 50 kHz. Existing Lionel settings migrate on load and are saved automatically in the new format.

On a first boot without a valid saved record, the receiver starts at 14.200000 MHz USB, 100 Hz step, 2.4 kHz SSB filter, 55% speaker volume and 100% brightness. The UI accepts 70 kHz through 130 MHz, including the OIRT broadcast FM band; WFM mode can be selected anywhere in that range. The 50 kHz tuning step does not restrict direct frequency entry or CAT tuning. The UI range is a software limit; operation outside the CMX918's nominal range is experimental. Settings are saved automatically after five seconds without a change. Saving briefly pauses reception; loss of power before the delay expires can lose the latest changes. A failed write is retried after 30 seconds.

After USB enumeration, select the Lionel recording device and the CDC serial port in the PC software. The device advertises a native mono 12 kHz PCM stream; the OS may resample it for an application. Hamlib's TS-480 profile is the tested CAT dialect. For example, on Linux, substitute the actual serial device in:

```sh
rigctl -m 2028 -r /dev/ttyACM0 -s 115200 f m
```

The Hamlib test is against the desktop simulator, not an attached receiver. The `FW` normal/narrow commands select Lionel's own filter presets rather than reproducing the TS-480 slope filters. WFM widths that do not fit the four-digit query format return an error. DRM decoding, transmit and spectrum/waterfall display are outside this firmware.

## Receive decoders

More → Decoders opens FT8, DCF-77, DCF-138, RDS or CW Text. The second page adds FT4 and WSPR. The decoder runs only while its window is open; core 1 waits for an event when no decoder is selected. The normal speaker and USB recording paths remain independent. A bounded queue carries samples and stream metadata; on overflow, samples are dropped, the decoder is reset, and the receiver continues running.

CW Text reads the demodulated audio in CW mode and displays received Morse characters. Its adaptive timing starts at 20 WPM. Clean machine-sent signals have been tested offline.

FT8 accepts USB or LSB audio and requires a valid UTC RTC. It holds a one-second history to accommodate RTC polling latency, collects a 14.88-second spectrogram at 12 ksample/s and searches up to 30 candidates with 10 LDPC iterations. It retains up to 16 decoded messages per slot; More cycles through them. The compact 1× time/frequency search is less sensitive than a fully oversampled desktop receiver; only standard, nonstandard, free-text and telemetry message forms supported by the integrated library are decoded, and unresolved hashed calls are shown as `<...>`. The FT8 signal buffers and history borrow a shared decoder workspace for the lifetime of the FT8 session. The FT8 backend is adapted from ft8_lib and KISS FFT; license and provenance are in `firmware/vendor/ft8/`.

FT4 uses USB or LSB audio and a valid UTC clock. It searches each 7.5-second slot and displays up to 16 decoded messages, including ARRL RTTY Roundup exchanges.

WSPR uses USB and a valid UTC clock. Tune the dial so the WSPR signals fall near 1,500 Hz in the audio passband. It analyzes two-minute WSPR slots and displays audio frequency, callsign, locator and transmitted power where present. Unresolved hashed calls are displayed as the hexadecimal hash. FT4 and WSPR borrow the same workspace as FT8. Results stay available until the next slot finishes decoding.

DCF-77 temporarily selects the LF input, AM and 77.5 kHz. It checks the pulse sequence, parity, calendar, weekday and time-zone flags, and requires two consecutive valid minute messages before writing UTC to the RTC. DCF-138 denotes the **DCF39** transmitter at nominal 139 kHz: it temporarily selects LF and 137.830 kHz USB so its 138.830/139.170 kHz tones fall at 1000/1340 Hz. It checks FSK UART parity and FT1.2 checksums, validates time and date, and compares two successive time messages before updating the RTC. Both screens show packet/error status. On closing either screen, the previous frequency, mode and input are restored. Automatic settings writes are suspended while a decoder window is open.

RDS requires the receiver to be in WFM. It receives a 160 ksample/s FM multiplex taken before mono filtering and de-emphasis, so the 57 kHz RDS signal is retained. More cycles through programme identity/name/type, RadioText, alternative frequencies, traffic/music and clock fields, and raw group blocks. Groups 0, 2 and 4 are interpreted; other group types are shown as raw blocks rather than fully interpreted. RDS is not a complete implementation of every RDS application or RDS2 field.

These decoders and their timing have passed offline tests, including a real FT8 recording, a DCF39 recording and generated AM/RDS signals. They have **not** been tested on the assembled board. RF gain behavior, DCF39 timestamp alignment, RTC synchronization accuracy, CPU loading, decoder performance, queue losses and flash-save interaction must be checked on hardware. DCF39 time is less precisely aligned than the DCF77 minute marker; verify the UTC clock before relying on it for FT8.

## License and source references

Lionel's original code is available under the [MIT license](LICENSE). Imported code keeps its upstream terms. The firmware package declares both MIT and BSD-3-Clause because it bundles KISS FFT. The desktop application's own source is MIT.

| Upstream source | License | Use in this project |
| --- | --- | --- |
| [Astra918 SDR baseline](https://github.com/ur8us/astra918sdr/tree/e5a57c6567c7bafc61432833f06eb6ac8157a14e) | MIT | Imported firmware and host code. See [BASELINE.md](BASELINE.md) and the original notices in [LICENSE](LICENSE). |
| [CMX918 Audio/CAT](https://github.com/ur8us/cmx918audiocat/tree/5e4d7d90f644ec4878718b9e1bc59baa2c9b070e) | MIT | CMX918 tuning logic in [chip.rs](firmware/src/chip.rs). Its notice is in [LICENSE](LICENSE). |
| [Waveshare RP2350-Touch-LCD-3.49 C examples](https://www.waveshare.com/wiki/RP2350-Touch-LCD-3.49) | MIT terms in the LCD, QSPI and touch examples | Panel initialization and board interface behavior. See the [Waveshare notice](LICENSES/Waveshare-MIT.txt). The board schematic and the RTC and IMU examples were also consulted for wiring and register behavior. |
| [ES8311 register datasheet](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32s2/_static/esp32-s2-kaluga-1/datasheet/Audio_ES8311.pdf) and [ESP-ADF ES8311 source](https://github.com/espressif/esp-adf/blob/8d74459b090ed19df061c81a2f90b7755cea69d9/components/esp_codec_dev/device/es8311/es8311.c) | Manufacturer datasheet and Apache-2.0 reference driver | Referenced for codec settings in Lionel's Rust driver. The older Espressif demo in the Waveshare download has an Espressif-only use condition. Lionel's Rust codec setup uses the documented register fields, and its [I²S program](firmware/src/speaker.rs) uses the [I²S bus specification](https://www.nxp.com/docs/en/user-manual/UM11732.pdf). |
| [ft8_lib](https://github.com/kgoba/ft8_lib/tree/9fec6ca39886edbf96f4f5e71edc76da5074e871) | MIT | Vendored FT8 and FT4 decoder and upstream FT8 test recording. See its [license](firmware/vendor/ft8/LICENSE-ft8-lib) and [provenance](firmware/vendor/ft8/README.md). |
| [KISS FFT](https://github.com/mborgerding/kissfft) | BSD-3-Clause | Vendored FFT backend, obtained through ft8_lib. See the [full KISS FFT notice](LICENSES/KISS-FFT-BSD-3-Clause.txt). |
| [Barr Group CRC example](https://barrgroup.com/Embedded-Systems/How-To/CRC-Calculation-C-Code) | Public domain, per [Barr Group](https://barrgroup.com/free-downloads) | Credited by ft8_lib as the basis of its bitwise CRC routine. |
| [WSJT-X](https://github.com/WSJTX/wsjtx) and its [protocol specifications](https://wsjtx.github.io/wsjtx/guide-full.html) | GPL-3.0-or-later for WSJT-X | External reference encoder and decoder. Lionel uses the published WSPR sync vector, coding parameters and FT4/FT8 contest fields. Test vectors were generated externally. The WSJT-X application and decoder libraries are outside the build. |
| [Raspberry Pi Pico SDK](https://github.com/raspberrypi/pico-sdk/tree/2.2.0) | BSD-3-Clause | DMA reference and register behavior. The linked [rp-pac](https://github.com/embassy-rs/rp-pac) crate uses Raspberry Pi's BSD-3-Clause SVD definitions. See the [RP-PAC notice](LICENSES/RP-PAC-BSD-3-Clause.txt). |
| [Arm GNU Toolchain](https://developer.arm.com/Tools%20and%20Software/GNU%20Toolchain) and [Newlib](https://sourceware.org/newlib/) | Per-file licenses | The firmware build links C library and math routines from Newlib. See the [14.2.Rel1 Newlib and Libgloss notices](LICENSES/Arm-14.2-Newlib.txt) and use the notices of the toolchain version that builds a release. |
| [rust-libm](https://github.com/rust-lang/compiler-builtins) | MIT crate declaration, with additional per-file notices | Rust math routines. See [libm's published notices](LICENSES/Rust-libm.txt). |
| [rusb](https://github.com/a1ien/rusb) and [libusb](https://github.com/libusb/libusb/tree/v1.0.27) | MIT bindings, LGPL-2.1-or-later C library | Desktop USB access. The host build's `vendored` feature builds and statically links libusb 1.0.27. See the [LGPL text](LICENSES/libusb-LGPL-2.1.txt). |
| [Rust-SDL2](https://github.com/Rust-SDL2/rust-sdl2) and [SDL2](https://github.com/libsdl-org/SDL/tree/SDL2) | MIT wrapper, MIT and Zlib sys crate, Zlib SDL2 | Desktop simulator connects to the system SDL2 library. |
| [Hamlib](https://github.com/Hamlib/Hamlib/blob/master/LICENSE) | LGPL-2.1-or-later library, GPL utilities | External CAT interoperability testing with `rigctl`. |

The ft8_lib LDPC code also cites mathematical references for its hyperbolic approximations. The links are to the [Lambert continued fraction article](https://varietyofsound.wordpress.com/2011/02/14/efficient-tanh-computation-using-lamberts-continued-fraction/), [Wolfram ArcTanh formula](https://functions.wolfram.com/ElementaryFunctions/ArcTanh/10/0001/), [Mathr rational approximation](https://mathr.co.uk/blog/2017-09-06_approximating_hyperbolic_tangent.html) and [Math Stack Exchange derivation](https://math.stackexchange.com/a/446411). The vendored implementation retains the ft8_lib MIT notice.

The [Cargo dependency inventory](DEPENDENCIES.md) lists the source archive and declared license for every registry package in [Cargo.lock](Cargo.lock), including Embassy, HALs, graphics, embedded runtime, desktop and test dependencies.

When distributing firmware binaries, include the project license and the notices for bundled and statically linked components, including ft8_lib, KISS FFT, the Waveshare contributions, rp-pac, rust-libm, Newlib and the applicable crate notices. A desktop binary with statically linked libusb also needs the materials required by [LGPL 2.1 §6](https://www.gnu.org/licenses/old-licenses/lgpl-2.1.html#SEC6), including a way for recipients to relink with a modified libusb. These obligations are separate from the MIT license of Lionel's own code.

The local [DRM research](PLAN.md#cortex-m33-investigation-november-2026) used [DecDRM](https://github.com/CasualArclamp/DecDRM/tree/7ab4895f4c757bb70038442fce96e737a7963111) (GPL-2.0-or-later), [FAAD2](https://github.com/knik0/faad2/blob/a335040022e14ff9b6c54bbd459590d4c7edffe8/COPYING) (GPL-2.0-or-later for the tested code) and [FDK AAC](https://github.com/mstorsjo/fdk-aac/blob/716f4394641d53f0d79c9ddac3fa93b03a49f278/NOTICE) (Fraunhofer FDK AAC Software License). These are research references outside the firmware build. Research archives and build outputs sit under the ignored `artifacts/` directory.
