# Lionel standalone receiver

Rust firmware for the Lionel CMX918 add-on on a Waveshare RP2350-Touch-LCD-3.49. It implements LSB, USB, CW, AM, narrow FM and mono broadcast FM on core 0. The standard build uses core 1 for FT8, FT4, WSPR, FST4W-120, JS8 Normal, SITOR-B, DCF time signals, Pinneberg RTTY, RDS and DMR. Optional builds add FreeDV 700D and 1600. The firmware links the full 520 KiB of shared SRAM, including bounded queues and a core-1 stack when decoders are enabled. The normal PC interface is USB CDC CAT and 12 kHz, 16-bit mono recording. The local speaker uses 12 kHz in narrowband modes and 48 kHz in WFM.

The basic bring-up image was bench-tested without PSRAM. Tests confirmed an HF generator tone, broadcast-FM processing, and a 15-second 98.3 MHz WFM recording through the manually selected HF input. The display, audio-clock and scheduling corrections and remaining qualification limits are recorded in [the reception bench report](RECEPTION_BENCH_2026-11-23.md).

## Artifacts and build

The default build includes the decoder menus, FM tools and **More → USB Drive**. Optional DRM builds add signal decoding, Journaline and audio support as described below.

For hardware bring-up, set `LIONEL_BASIC_RECEIVER=1`. Its image is written to `artifacts/lionel-basic/`. In that variant, More contains only Settings and core 1 stays parked.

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

The simulator uses the firmware's panel state and renderer; it is not a hardware or RF simulation. On the receiver, tap the frequency to enter MHz, use the previous/next frequency buttons with the chosen step (50/100 kHz in WFM; the other mode groups retain their selected step), and use the bottom keys for mode, step, RF/IF, audio and More. More opens Decoders or Settings. Filter is under More → Settings; RF input is under More → Settings → More → RF Input, with HF as the default. The main screen shows the effective HF, VHF or LF input, including when Auto selects the antenna: a small Ant label above the decrease-frequency button in landscape, and a centered Antenna label below the signal meter in portrait. RF and IF use sliders and independent Auto buttons; HF, VHF and LF retain separate gain and Auto settings. More → Settings → More → LF Antenna contains the LF attenuator and 12-bit capacitor code. These controls update live without restarting capture. RF input is selected explicitly; the default remains HF. The deployed bench configuration is 98.3 MHz WFM on HF. Settings include brightness, WFM de-emphasis, 0/90/180/270-degree and automatic screen rotation, five color schemes (Aurora, Amber Night, Ocean, Ruby and Daylight), and UTC time. The PCF85063A RTC keeps time; More → Settings → Time adjusts hours and minutes, and SEC = 0 rounds the UTC clock to the nearest minute, rounding up from 30 seconds. On an unset clock it starts the time at 00:00:00. The clock appears to the left of the charging symbol and battery at the top right, without a UTC suffix. An invalid or unreadable clock is hidden until UTC is set. The landscape startup screen displays only the Lionel artwork, turned 180 degrees, for about 1.5 seconds. Its backlight stays disabled until that image has been transferred. Under Settings → More → Device Info, the receiver shows the firmware name and version, UTC build timestamp, RP2350 serial, and flash capacity. External PSRAM capacity is measured once at startup on GPIO19 (QMI CS1) and reported by Device Info. Touch coordinates rotate with the display. Automatic orientation uses the QMI8658 accelerometer and holds the last orientation when flat; sensor-axis mapping and touch orientation require board verification. Battery voltage is read from GP40 and charge status from GP47; four approximate Li-ion voltage bars are used, and a lightning symbol indicates charging. Calibration and polarity require board testing. Both display orientations show fixed-width grouped MHz (for example 014.200 000). The signal bar is relative and uncalibrated. Speaker volume and mute are local; FM squelch acts on the demodulated audio shared by speaker and USB.

## BOOTSEL and first connection

When hardware testing is scheduled, connect the Waveshare board by USB. To enter its ROM download mode, hold **BOOT** and **RESET**, release RESET, then release BOOT; copy `artifacts/lionel.uf2` to the removable drive that appears. The board should restart after the copy. Waveshare also documents holding BOOT while connecting USB. See the [Waveshare board instructions](https://www.waveshare.com/wiki/RP2350-Touch-LCD-3.49). With Lionel Audio CAT connected, opening its serial port at 1200 baud and closing it with DTR dropping reboots into BOOTSEL. On Linux, run `stty -F /dev/ttyACM0 1200 hupcl` with the CAT port otherwise closed. The physical BOOT button also works for recovery.

For SWD programming, use `python3 scripts/flash_lionel.py path/to/lionel.elf`. It holds the speaker amplifier in shutdown before resetting the RP2350, then programs and verifies the image. After boot, the receiver starts the codec playback with silence and fades in after the amplifier wakes.

Default tuning steps are 100 Hz shared by LSB/USB, 10 Hz for CW, and 1 kHz each for AM and NFM; WFM starts at 100 kHz and can cycle to 50 kHz. Existing Lionel settings migrate on load and are saved automatically in the new format.

Tuning buttons step on release. An off-grid dial advances to the next multiple of the selected step in the pressed direction. Holding a button for one second repeats every half-second in non-WFM modes. In WFM it starts a station search in the current OIRT or standard FM band. A fresh touch stops a search and is consumed. Search stops at the upper or lower band edge without wrapping (87.5–108 MHz for standard FM, 65.8–74 MHz for OIRT). Compatible frequency-only changes retain live capture, DSP and speaker playback. The volume control uses finer low-level steps, caps codec gain below unity, and reserves 6 dB of speaker headroom. [Controls bench report](CONTROLS_BENCH_2026-11-23.md)

Home **Step** cycles between 50 and 100 kHz in WFM. USB and LSB share 10, 100 and 1,000 Hz. AM and NFM each cycle through 1, 5 and 10 kHz, with independently saved settings. The CW step editor offers 10, 100 and 1,000 Hz, with 10 Hz as the default. WFM search snaps an off-grid starting frequency to the next 50 kHz boundary in the search direction, then advances by the selected 50 or 100 kHz step. Turning squelch off retains its saved threshold and disables the slider. The live input-level bar continues to run while squelch is off. It has the same length as the threshold slider and no numeric label.

In AM and NFM, the home dial shows a channel name next to MHz at an exact channel center. It uses the Ukrainian Radio League’s numbering for CB1–44, including the 5 kHz-lower grid, and recognizes all 69 LPD433, 16 analogue PMR446 and 32 digital dPMR446 channel centers. The Ukrainian amateur band chart supplies the repeater names R0–R8 and R0X–R7X on 2 m, plus RU368–RU398 and RU692–RU752 on 70 cm. Their `in` and `out` suffixes identify the repeater input and output. Shared frequencies display both the repeater and LPD labels. Use the MHz keypad to enter centers such as 446.081250 MHz (`PMR7`) when they fall between tuning steps. [Ukrainian Radio League channel tables](https://vrl.org.ua/index.php?option=com_content&view=article&id=302&Itemid=1200) · [IARU Region 1 VHF/UHF handbook](https://www.iaru-r1.org/wp-content/uploads/2024/11/VHF_Handbook_V10_02.pdf)

More and its Settings submenus use the same 15×30 font as the main screen’s lower row, including Back and status labels. Long menu labels wrap to fit portrait. Device Info uses the larger font and wraps the full CPU serial across two portrait lines.

The frequency keypad uses doubled-size digits, a decimal point and backspace. Portrait rows are `123 / 456 / 789 / .0<`, with MHz beneath the entered value. Landscape columns are `1/2`, `3/4`, `5/6`, `7/8`, `9/0`, `< / .`; Cancel is at the upper left and the separate Enter button below shows the entered value and MHz. Mode-selection text uses the same doubled font. When AM is active, tap its button in Mode to cycle AM → SAM → SAM-L → SAM-R. The Mode screen stays open so you can audition each detector. Back returns to the main screen. Enter stays disabled outside 0.070000–525.000000 MHz; a valid sixth fractional MHz digit accepts the complete Hz value automatically. Additional sub-Hz digits are not accepted. Home uses previous/next frequency icons and the MORE... label. A short Audio press opens both sliders: large volume at the top, then a squelch On/Off button at the left and the live level indicator at the upper right and the squelch slider beneath it. Each of LSB, USB, CW, AM, NFM and WFM has an independent saved threshold and on/off state; changing squelch preserves DSP and audio timing. CW pitch is under More → Settings → More → CW Pitch. Holding Home's Audio for one second temporarily mutes local playback; the next touch restores sound and is consumed, so it cannot accidentally retune the receiver. This temporary mute is not saved.

Home dims leading MHz zeros and digits below the selected tuning precision; the final three Hz digits are smaller. WFM uses its approved display emphasis: 100 kHz dims from the 10 kHz digit, and 50 kHz dims from the 1 kHz digit. Frequency, second-line button values and the active signal meter share each theme's accent. The literal SIGNAL label keeps the normal foreground color; S-point labels use the accent. Audio adds SQ when enabled, and the signal label and filled meter dim while the DSP gate is closed. Portrait centers Frequency and MHz around the dial, then places the signal meter immediately beneath the tuning buttons and the antenna label below it. Battery bars average readings, use hysteresis and briefly retain full after unplugging to avoid voltage-settling flicker; they remain an approximate voltage indication, not a calibrated charge percentage.

Touch ownership stays with one contact until release. A 35 ms press filter rejects brief brushes; release uses a 25 ms debounce and slider movement ignores two-pixel jitter. A fresh tap on another key after a reported lift finishes the previous gesture even inside that release interval. The first button touched stays highlighted and activates on release, even if the finger slides off it. Repeated DOWN reports and stale extra slots cannot activate another menu item during the same hold. Busy touch-controller replies retain the gesture without generating presses. Long presses and continuous slider drags remain supported.

USB, LSB and CW show nine S-meter fragments, using the CMX918 input-referred RSSI rather than post-AGC I/Q amplitude. The scale uses 6 dB per S point, S9 = −73 dBm below 30 MHz and −93 dBm above 30 MHz. The manufacturer reference offsets are retained. Absolute antenna-port accuracy still requires a known-level RF generator check; see [the UI/RSSI bench report](UI_RSSI_BENCH_2026-11-23.md). FM's relative level and station-search logic remain independent of this conversion.

Settings save automatically after five seconds without a settings change. UNSAVED means the delay has not expired; SAVING means a background transaction is in progress; SAVED appears only after readback verification. Saving uses a 16-record journal within the existing two reserved sectors. On the board's PY25Q128HA, program and erase work is divided into 200 µs active intervals with suspend/resume and four-millisecond scheduling gaps. Capture, DSP, speaker and USB remain running, and the menu does not wait for the transaction. Cached firmware is retained between suspended intervals. Controlled power-button shutdown also flushes pending changes. Direct power removal before completion can lose the latest edits; the previous committed record remains recoverable. The speaker FIFO retains 4096 samples with a 20 ms target reserve plus two 16 ms DMA banks. See [the autosave, gain and touch report](AUTOSAVE_GAIN_TOUCH_BENCH_2026-11-23.md).

A long power-button press stops reception and audio, saves pending settings and releases the battery power latch. On battery power the receiver shuts down when the key is released. With USB power present it instead displays the landscape Lionel logo; disconnecting USB then removes the remaining power. A new power-button press wakes the USB-powered receiver and re-engages the battery latch. USB audio is silent in standby, and CAT power queries report `PS0;`.

On a first boot without a valid saved record, the receiver starts at 98.300000 MHz WFM with the HF input selected, an initial 100 kHz step, 12 kHz mono low-pass filter, 55% speaker volume and 100% brightness. The UI accepts 70 kHz through 525 MHz, including the OIRT broadcast FM band. WFM mode can be selected anywhere in that range. The tuning step does not restrict direct frequency entry or CAT tuning. Reception outside the CMX918’s nominal range is experimental. The extended range has reception and PLL lock gaps. Lionel keeps the entered frequency and shows RX ERR if the PLL fails to lock. Pending settings are saved automatically after the inactivity delay and flushed during controlled power-button shutdown or USB standby, as described above.

After USB enumeration, select the Lionel recording device and the CDC serial port in the PC software. The device advertises a native mono 12 kHz PCM stream; the OS may resample it for an application. Hamlib's TS-480 profile is the tested CAT dialect. For example, on Linux, substitute the actual serial device in:

```sh
rigctl -m 2028 -r /dev/ttyACM0 -s 115200 f m
```

The Hamlib test is against the desktop simulator, not an attached receiver. The `FW` normal/narrow commands select Lionel's own filter presets rather than reproducing the TS-480 slope filters. WFM widths that do not fit the four-digit query format return an error. Lionel provides receive-only CAT and audio.

**More → USB Drive** shares the built-in microSD as a writable removable drive on builds with `usb-drive`, including the standard build. Reception, decoders, speaker audio, USB audio, CAT and local SD access pause while the drive is open. External PSRAM is optional for USB Drive. Eject the drive on the computer before tapping **Exit** on Lionel. Exit returns the card to the receiver and restores reception and the normal USB interfaces.

## Receive decoders

More → Decoders opens FT8, DCF, Pinneberg RTTY, RDS or DMR. The second page adds FT4, WSPR and FST4W-120. Its More button opens SITOR-B, JS8 Normal, FT2, MT63 and the optional FreeDV choices. The decoder runs only while its window is open. Core 1 waits for an event when no decoder is selected. The normal speaker and USB recording paths remain independent. A bounded queue carries samples and stream metadata. On overflow the decoder resets and reception continues.

CW Text reads the demodulated audio in CW mode and displays received Morse characters. Its adaptive timing starts at 20 WPM. Clean machine-sent signals have been tested offline.

Tune to the DMR repeater output or handheld transmit frequency and open **More → Decoders → DMR**. The screen shows the colour code, activity, source ID, talkgroup or destination ID, and burst count. Tap **Slot 1 / Slot 2** to switch the displayed slot and audio. Repeater downlinks and direct TDMA use both numbered slots. Mobile bursts whose sync has no slot number appear as **MOBILE** on Slot 1. The decoder plays clear AMBE+2 voice on the selected slot and supplies 12 kHz mono audio to the speaker and USB recording. Back restores the previous reception mode and retains the prior tuning. DMR uses internal SRAM and is included in full receiver builds. Krvavec **S55DKV** uses **438.475 MHz** as its output. [Slovenian DMR network](https://dmr.s5net.si/) · [ETSI TS 102 361-1](https://www.etsi.org/deliver/etsi_ts/102300_102399/10236101/02.06.01_60/ts_10236101v020601p.pdf)

For DMR callsigns and BrandMeister talkgroup names, use a `drm-sd` build with detected 8 MiB PSRAM. Download a personal RadioID `user.csv` export and BrandMeister talkgroup JSON, then run `python3 scripts/import_dmr_directory.py user.csv talkgroups.json /path/to/mounted/card`. The importer places `DMRID.BIN` and `DMRTG.BIN` in the card root. Lionel loads and validates these files in the background on startup. The sorted tables retain the numeric IDs and use binary search to append names to the decoder display. Private-call destinations use the callsign table. Missing entries, an absent card, or absent PSRAM leave numeric decoding available. Use the licensed data on your own card and follow the source policies. [RadioID personal export](https://radioid.net/database/dumps) · [RadioID access policy](https://radioid.net/api/) · [BrandMeister groups API](https://api.brandmeister.network/v2/talkgroup)

FT8, FT4 and FT2 take 12 ksample/s audio directly from the selected sideband before the listening filter. Their 0–3 kHz search is independent of the speaker and USB recording bandwidth. FT8 uses the receiver’s UTC clock. Core 1 retains two seconds of companded audio for FT8 slot handoff, or 4.5 seconds when the spectral grid is in PSRAM and sufficient internal SRAM is available. It includes a one-second pre-roll and searches a half-symbol, half-tone grid across the 3 kHz audio passband. It tests up to 64 distinct peaks and reports up to 32 CRC-checked messages per slot. If a well-synchronized FT8 signal fails to decode, an additional attempt compensates for persistent interference in individual tone bins. Another retry follows frequency drift when the three FT8 synchronization groups support a consistent slope. The decoder drains incoming audio between search and error-correction steps. FT8 Settings offers **Deep** (default) or **Normal** alongside the band presets. Deep refines candidate timing on a 16 ms grid and frequency in 0.195 Hz steps. It can correlate two or three successive FT8 symbols to recover weak messages. A second pass subtracts verified transmissions from the recorded waveform and searches the residual across the audio band, testing up to 40 candidates before the next slot needs the audio history. The two passes reuse the same 174,720-byte buffer. The SRAM-only decoder stores the packed waveform alongside its spectrum. If the complete FT8 state exceeds the available SRAM on a PSRAM-equipped receiver, its spectrum can use PSRAM while the FFT and packed waveform stay in SRAM. Unresolved hashed calls appear as `<...>`. [Decoder provenance](firmware/vendor/ft8/README.md)

In Deep mode, Lionel remembers independently decoded calls and their audio frequencies for six FT8 slots. It uses recent exchanges to try likely calls and replies on weak signals. A reply still has to pass LDPC, CRC and a check against the received tones. Assisted messages cannot seed further predictions. Changing the dial frequency or sideband, leaving the decoder, or a discontinuity in slot timing invalidates that context. FT4 and FT2 use their own four synchronization groups to refine timing and phase on weak candidates. Only the active mode allocates its waveform and spectrum buffers.

The FT8 history shows the message on the left and its estimated SNR in dB on the right, referenced to 2.5 kHz. CQ, RR73 and other replies have distinct colors. The right side of the heading stays blank until the first search finishes. It shows 0 for an empty search and +N for a search that decoded N messages once the list has entries. The desktop replay example accepts 16-second PCM files containing one second of pre-roll and a full UTC slot. [Replay example](host/examples/ft8_slot.rs)

Each distinct FT8 payload counts once per UTC slot in these identical-recording replays. The original port and upstream reference application ran on the PC. The two newer Lionel versions ran on the RP2350B.

| Decoder | 50 archived slots | 21 new 80 m slots |
|---|---:|---:|
| Original Lionel ft8_lib port (`e1de1e3`) | 163 | 166 |
| Upstream ft8_lib reference application (`9fec6ca`) | 310 | 388 |
| Previous Lionel (`8b88c33`) | 449 | 502 |
| Lionel Deep with callsign assistance and phase tracking (`3bb0bd9`) | 505 | 528 |
| WSJT-X 3.0.2 Deep | 697 | 692 |

In an earlier simultaneous live run, Lionel displayed 246 messages over eleven complete slots and WSJT-X recovered 341 from Lionel’s USB audio. The standalone RF decoder receives the sideband before the listening filter. Its dropped-block counter covers only the onboard decoder input. A separate USB continuity check found that the audio queue could empty during FT8 searches. The wide sideband filter routine and its coefficients now run from internal SRAM. On the updated receiver, PC recordings with Deep enabled for 94 seconds through ALSA and 194 seconds through PipeWire had zero queue underruns, overruns or digital silence runs of 1 ms or longer. Controlled noise and carrier trials produced zero messages in 856 FT8 trials and 1,520 trials each for FT4 and FT2.

On 50 archived 40 m and 80 m slots, the previous Deep decoder recovered 389 messages, the coherent decoder recovered 449, and WSJT-X 3.0.2 Deep recovered 697 within the same audio range. On eight fresh 3.573 MHz slots the counts were 161, 175 and 309. The two Lionel builds were replayed on core 1 of the RP2350B at 288 MHz. Median search time on the archive rose from 0.402 s to 1.867 s, and the longest search across all 58 recordings took 2.524 s. These times begin after audio collection. Lionel can still miss individual messages that the previous Deep decoder recovered.

On 2026-12-01 Lionel recorded five minutes at 7.074 MHz USB. Across 19 complete slots the original firmware backend recovered 14 messages, the improved backend recovered 35 and WSJT-X 2.7.0 Deep recovered 73. The weakest shared decode was reported at −24 dB by WSJT-X and −21 dB by Lionel. A separate five-slot recording gave 9, 16 and 23 messages respectively. The counts include each decoded payload once per UTC slot.

FT4 uses USB or LSB audio and a valid UTC clock. It searches each 7.5-second slot and supports ARRL RTTY Roundup exchanges. FT8, FT4 and WSPR append that slot's messages to a rolling history. The arrows browse older and newer messages. Returning to the newest row resumes automatic scrolling. History stays visible through empty slots and while browsing frequency presets. Retuning or exiting the decoder starts a fresh history.

FT8, FT4, WSPR, FST4W-120 and JS8 Normal display a progress bar for the current UTC slot in both orientations. The bar returns to the start at the next slot boundary.

WSPR uses USB and a valid UTC clock. Tune the dial so the WSPR signals fall near 1,500 Hz in the audio passband. It analyzes two-minute WSPR slots and displays callsign, locator and transmitted power where present. Unresolved hashed calls are displayed as the hexadecimal hash. FT4 and WSPR borrow the same workspace as FT8.

Tap the station name or frequency in DCF to choose DCF77 (77.5 kHz), DCF49 (129.1 kHz), HGA22 (135.6 kHz), DCF39 (139 kHz), ALS162 (162 kHz) or e-Czas (225 kHz). The DCF screen preserves the selected RF input, including Auto. DCF77 and ALS162 require two consecutive valid minute messages before setting the RTC to UTC. The three EFR stations use 340 Hz FSK and require consistent time telegrams. e-Czas opens an AM monitor without RTC sync. [PTB EFR bulletin](https://www.ptb.de/cms/fileadmin/internet/fachabteilungen/abteilung_4/4.4_zeit_und_frequenz/4.42/time_bulletins/efr/PTB_EFR_Bulletins.pdf) · [ALS162](https://syrte.obspm.fr/spip/en/services/ref-temps/article/mise-a-disposition-du-temps-legal-par-le-signal-als162.html) · [e-Czas Radio](https://e-czas.gum.gov.pl/e-czas-radio/)

Pinneberg displays live ITA2 weather text. Its 50-baud station presets are 147.3 kHz with an 85 Hz shift, and 4583, 7646, 10100.8, 11039 and 14467.3 kHz with a 450 Hz shift. Both receiver screens provide speaker volume buttons and restore the previous frequency and mode on exit. The current RF input selection is retained. They use internal SRAM. [DWD transmission schedule](https://www.dwd.de/DE/derdwd/it/_functions/Teasergroup/sendeplan_rtty.pdf?__blob=publicationFile&v=2)

FST4W-120 uses USB, a valid UTC clock, and 120-second slots. Its 2190 m and 630 m USB dial presets are 136.000 kHz and 474.200 kHz. Its audio search covers roughly 1,400–1,600 Hz. Core 1 retains about 194 KiB of reusable spectrum workspace plus the 24,000-byte pre-roll. A decoded message shows audio frequency, callsign or hexadecimal hash, locator and power when transmitted. Offline, Lionel decoded a WSJT-X simulator fixture at −20 dB SNR. A separate −28 dB fixture decoded in desktop WSJT-X and was missed by Lionel's first-pass decoder. [WSJT-X FST4/FST4W quick start](https://wsjt.sourceforge.io/FST4_Quick_Start.pdf)

RDS decodes the 57 kHz subcarrier before audio filtering and de-emphasis. The six pages show programme identity, name and European and US programme type, RadioText, Alternative Frequencies, traffic and clock fields, the latest raw group, and group statistics. The operating frequency and page number remain visible. PS and RadioText use the basic RDS character set from [IEC 62106-4](https://webstore.iec.ch/en/publication/60312). The AF page shows the advertised list size, received VHF frequencies and latest two AF codes. Tap a frequency to tune to it.

Offline decoder tests include FT8 and DCF39 recordings and generated AM, RDS, ALS162 and Pinneberg signals. Live time synchronization and Pinneberg text reception still need on-air validation. DCF39 time is less precisely aligned than the DCF77 minute marker; verify the UTC clock before relying on it for FT8.

## SITOR-B, JS8, synchronous AM and FreeDV

- **SITOR-B** uses 100-baud, 170 Hz-shift audio with CCIR 476 letters and figures. It acquires after the SITOR-B phasing sequence and uses the delayed character copy to recover damaged codewords. The decoder shows recent text and counters. In the SITOR-B **Settings** picker, the 490, 518 and 4209.5 kHz NAVTEX labels are nominal RF centers. The actual USB dial settings are 488.500, 516.500 and 4208.000 kHz so the tones fall around 1.5 kHz in audio. The dial and antenna stay selected on exit. [NAVTEX and SITOR-B](https://www.w1hkj.org/FldigiHelp/navtex_and_sitorb_page.html)
- **JS8 Normal** uses USB and a valid UTC clock. It handles 15-second slots, reads structured frames and Huffman text, and assembles compatible fragments in adjacent slots near the same audio frequency. The settings picker offers HF and 6 m USB presets. A build with the optional JSC dictionary also reads compressed words. Other JS8 speeds require different timing and sync patterns. [JS8Call guide](https://js8call.com/JS8Call-improved/d6/d14/md_docs_2user__guide_2JS8Call__User__Guide.html)
- **Synchronous AM** is selected by repeatedly tapping the active AM button in the Mode screen. The cycle is AM, SAM, SAM-L and SAM-R. The selection persists, and the AM tuning step, filters and CAT mode remain shared. The receiver blends back to envelope audio when the carrier loop loses lock.
- **dPMR** is on the third Decoders page. It switches to NFM on the current frequency and antenna. The screen shows lock, the count of CRC-valid signalling blocks, header type or frame number, source and destination IDs, traffic type, and the received channel code when available. It supports late entry into a call. This is a signalling monitor without dPMR speech playback. [ETSI TS 102 490](https://www.etsi.org/deliver/etsi_ts/102400_102499/102490/01.09.01_60/ts_102490v010901p.pdf) · [ETSI TS 102 658](https://www.etsi.org/deliver/etsi_ts/102600_102699/102658/02.06.01_60/ts_102658v020601p.pdf)
- **FreeDV** is beside dPMR in Codec 2 builds. It opens in 700D. Tap **Mode** to switch between 700D and 1600. It keeps the selected sideband, or temporarily selects USB when entered from another mode. Both decoders keep the dial and antenna and restore the original receiver mode on exit. FreeDV shows lock, SNR and decoded speech frames. The decoder resamples to the modem's 8 ksps and returns 12 ksps speech to both the speaker and USB. Core 1 borrows the decoder workspace and frees it on exit. The voice modes work without external PSRAM. [Codec 2 FreeDV API](https://github.com/drowe67/codec2/blob/310777b1c6f1af0bc7c72f5b32f80f6fd9136962/README_freedv.md)

FT8, FT4, WSPR, MT63 and the digital voice decoders use the same decoder workspace in turn. FreeDV takes its Codec 2 heap and audio buffers from that workspace on entry. DMR borrows its speech queue there too. DRM allocates its PSRAM capture ring per session and lends unused fast SRAM back to the next mode after outstanding allocations are released. On boards with the SD archive enabled, the card worker retains its own DMA buffer across modes.

Build Codec 2 at revision `310777b1c6f1af0bc7c72f5b32f80f6fd9136962` with the supplied Cortex-M33 toolchain file. Then set `LIONEL_CODEC2_LIB_DIR` to the build's `src` directory, and set `LIONEL_JS8_SOURCE` to a checkout of JS8Call revision `a7ff1be0b389d287fdc56e2ea0d06962aa68127d` if compressed text is wanted.

```sh
cmake -S /path/to/codec2 -B /path/to/codec2-build -DCMAKE_TOOLCHAIN_FILE="$PWD/scripts/codec2-cortex-m33.cmake" -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=OFF
cmake --build /path/to/codec2-build --target codec2
LIONEL_CODEC2_LIB_DIR=/path/to/codec2-build/src LIONEL_JS8_SOURCE=/path/to/js8call python3 scripts/build_firmware.py
```

The script puts this variant under `artifacts/lionel-freedv-js8/`. The same options can be combined with the DRM build switches. See the upstream notices before distributing the optional combined images.

## License and source references

Lionel's original code is available under the [MIT license](LICENSE). Imported code keeps its upstream terms. The firmware package declares both MIT and BSD-3-Clause because it bundles KISS FFT. The desktop application's own source is MIT.

| Upstream source | License | Use in this project |
| --- | --- | --- |
| [Astra918 SDR baseline](https://github.com/ur8us/astra918sdr/tree/e5a57c6567c7bafc61432833f06eb6ac8157a14e) | MIT | Imported firmware and host code. See [BASELINE.md](BASELINE.md) and the original notices in [LICENSE](LICENSE). |
| [CMX918 Audio/CAT](https://github.com/ur8us/cmx918audiocat/tree/5e4d7d90f644ec4878718b9e1bc59baa2c9b070e) | MIT | CMX918 tuning logic in [chip.rs](firmware/src/chip.rs). Its notice is in [LICENSE](LICENSE). |
| [Waveshare RP2350-Touch-LCD-3.49 C examples](https://www.waveshare.com/wiki/RP2350-Touch-LCD-3.49) | MIT terms in the LCD, QSPI and touch examples | Panel initialization and board interface behavior. See the [Waveshare notice](LICENSES/Waveshare-MIT.txt). The board schematic and the RTC and IMU examples were also consulted for wiring and register behavior. |
| [ES8311 register datasheet](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32s2/_static/esp32-s2-kaluga-1/datasheet/Audio_ES8311.pdf) and [ESP-ADF ES8311 source](https://github.com/espressif/esp-adf/blob/8d74459b090ed19df061c81a2f90b7755cea69d9/components/esp_codec_dev/device/es8311/es8311.c) | Manufacturer datasheet and Apache-2.0 reference driver | Referenced for codec settings in Lionel's Rust driver. The older Espressif demo in the Waveshare download has an Espressif-only use condition. Lionel's Rust codec setup uses the documented register fields, and its [I²S program](firmware/src/speaker.rs) uses the [I²S bus specification](https://www.nxp.com/docs/en/user-manual/UM11732.pdf). |
| [mbelib](https://github.com/szechyjs/mbelib/tree/9a04ed5c78176a9965f3d43f7aa1b1f5330e771f) and [DSD](https://github.com/szechyjs/dsd/blob/59423fa46be8b41ef0bd2f3d2b45590600be29f0/include/dmr_const.h) | ISC | AMBE+2 synthesis and DMR voice bit interleave. See [vendor provenance](firmware/vendor/mbelib/README.md). The DMR receive framing and FEC are implemented in Rust from ETSI TS 102 361-1. |
| [ft8_lib](https://github.com/kgoba/ft8_lib/tree/9fec6ca39886edbf96f4f5e71edc76da5074e871) | MIT | Vendored FT8 and FT4 decoder and upstream FT8 test recording. See its [license](firmware/vendor/ft8/LICENSE-ft8-lib) and [provenance](firmware/vendor/ft8/README.md). |
| [KISS FFT](https://github.com/mborgerding/kissfft) | BSD-3-Clause | Vendored FFT backend, obtained through ft8_lib. See the [full KISS FFT notice](LICENSES/KISS-FFT-BSD-3-Clause.txt). |
| [Embassy USB mass storage](https://github.com/embassy-rs/embassy/tree/a880786fa336e1dd0b02daff3f13f67956573698/embassy-usb/src/class/msc) | MIT selected from MIT or Apache-2.0 | Device-side USB mass storage backport for Embassy USB 0.6, including adaptation to its packet API. See the [upstream MIT notice](firmware/src/lionel_msc/LICENSE-MIT). |
| [Barr Group CRC example](https://barrgroup.com/Embedded-Systems/How-To/CRC-Calculation-C-Code) | Public domain, per [Barr Group](https://barrgroup.com/free-downloads) | Credited by ft8_lib as the basis of its bitwise CRC routine. |
| [WSJT-X](https://github.com/WSJTX/wsjtx) and its [protocol specifications](https://wsjtx.github.io/wsjtx/guide-full.html) | GPL-3.0-or-later for WSJT-X | External reference encoder and decoder. Lionel uses the published WSPR sync vector, coding parameters and FT4/FT8 contest fields. Test vectors were generated externally. FST4W uses the protocol sync words, CRC and [LDPC parity-check data](https://github.com/WSJTX/wsjtx/blob/967c85a6119110788b0df3782cf796485b2cee14/lib/fst4/ldpc_240_74_parity.f90) with an independent Rust receiver. The WSJT-X application and decoder libraries are outside the build. |
| [Raspberry Pi Pico SDK](https://github.com/raspberrypi/pico-sdk/tree/2.2.0) and [PSRAM identification reference](https://github.com/raspberrypi/pico-sdk/blob/master/src/rp2_common/hardware_psram/psram.c) | BSD-3-Clause | DMA, register behavior and PSRAM ID format. The linked [rp-pac](https://github.com/embassy-rs/rp-pac) crate uses Raspberry Pi's BSD-3-Clause SVD definitions. See the [RP-PAC notice](LICENSES/RP-PAC-BSD-3-Clause.txt). |
| [Arm GNU Toolchain](https://developer.arm.com/Tools%20and%20Software/GNU%20Toolchain) and [Newlib](https://sourceware.org/newlib/) | Per-file licenses | The firmware build links C library and math routines from Newlib. See the [14.2.Rel1 Newlib and Libgloss notices](LICENSES/Arm-14.2-Newlib.txt) and use the notices of the toolchain version that builds a release. |
| [rust-libm](https://github.com/rust-lang/compiler-builtins) | MIT crate declaration, with additional per-file notices | Rust math routines. See [libm's published notices](LICENSES/Rust-libm.txt). |
| [rusb](https://github.com/a1ien/rusb) and [libusb](https://github.com/libusb/libusb/tree/v1.0.27) | MIT bindings, LGPL-2.1-or-later C library | Desktop USB access. The host build's `vendored` feature builds and statically links libusb 1.0.27. See the [LGPL text](LICENSES/libusb-LGPL-2.1.txt). |
| [Rust-SDL2](https://github.com/Rust-SDL2/rust-sdl2) and [SDL2](https://github.com/libsdl-org/SDL/tree/SDL2) | MIT wrapper, MIT and Zlib sys crate, Zlib SDL2 | Desktop simulator connects to the system SDL2 library. |
| [JS8Call](https://github.com/js8call/js8call/tree/a7ff1be0b389d287fdc56e2ea0d06962aa68127d) | GPL-3.0-or-later | Protocol tables and an external reference encoder for JS8 Normal. The optional build packs the upstream JSC dictionary into flash. See the upstream notices and source for the dictionary. |
| [Codec 2](https://github.com/drowe67/codec2/tree/310777b1c6f1af0bc7c72f5b32f80f6fd9136962) | LGPL-2.1 | Optional statically linked FreeDV modem and speech codec. See its [license](https://github.com/drowe67/codec2/blob/310777b1c6f1af0bc7c72f5b32f80f6fd9136962/COPYING) and provide applicable relinking materials for redistribution. |
| [Fldigi MT63](https://github.com/w1hkj/fldigi/tree/master/src/mt63) | GPL-3.0-or-later | External reference for the protocol and independent test transmitter. Lionel implements its streaming decoder in Rust. The short and long I/Q test fixtures are signed 8-bit, 2 ksps complex envelopes of fldigi transmissions. |
| [Fldigi NAVTEX](https://github.com/w1hkj/fldigi/blob/61b97f4133c488063f3de1795c894d22d5032e8a/src/navtex/navtex.cxx) | GPL-3.0-or-later | Reference for CCIR 476 symbol assignments and SITOR-B phasing, with a separately implemented Rust receiver. |
| [SDRangel DRM modem](https://github.com/f4exb/sdrangel/tree/7b4fb8f04857bf4ec1c319ca90d8af5f0d2a98a7/modemdrm) | GPL-3.0-or-later | External desktop comparator for DRM+ FAC on recorded I/Q. |
| [Hamlib](https://github.com/Hamlib/Hamlib/blob/master/LICENSE) | LGPL-2.1-or-later library, GPL utilities | External CAT interoperability testing with `rigctl`. |

The ft8_lib LDPC code also cites mathematical references for its hyperbolic approximations. The links are to the [Lambert continued fraction article](https://varietyofsound.wordpress.com/2011/02/14/efficient-tanh-computation-using-lamberts-continued-fraction/), [Wolfram ArcTanh formula](https://functions.wolfram.com/ElementaryFunctions/ArcTanh/10/0001/), [Mathr rational approximation](https://mathr.co.uk/blog/2017-09-06_approximating_hyperbolic_tangent.html) and [Math Stack Exchange derivation](https://math.stackexchange.com/a/446411). The vendored implementation retains the ft8_lib MIT notice.

The [Cargo dependency inventory](DEPENDENCIES.md) lists the source archive and declared license for every registry package in [Cargo.lock](Cargo.lock), including Embassy, HALs, graphics, embedded runtime, desktop and test dependencies.

When distributing firmware binaries, include the project license and the notices for bundled and statically linked components, including ft8_lib, KISS FFT, the Waveshare contributions, rp-pac, rust-libm, Newlib and the applicable crate notices. A desktop binary with statically linked libusb also needs the materials required by [LGPL 2.1 §6](https://www.gnu.org/licenses/old-licenses/lgpl-2.1.html#SEC6), including a way for recipients to relink with a modified libusb. These obligations are separate from the MIT license of Lionel's own code.

The local [DRM research](PLAN.md#cortex-m33-investigation-november-2026) used [DecDRM](https://github.com/CasualArclamp/DecDRM/tree/7ab4895f4c757bb70038442fce96e737a7963111) (GPL-2.0-or-later), [FAAD2](https://github.com/knik0/faad2/blob/a335040022e14ff9b6c54bbd459590d4c7edffe8/COPYING) (GPL-2.0-or-later for the tested code) and [FDK AAC](https://github.com/mstorsjo/fdk-aac/blob/716f4394641d53f0d79c9ddac3fa93b03a49f278/NOTICE) (Fraunhofer FDK AAC Software License). The optional HF DRM build includes an adapted DecDRM radio/multiplex and Journaline component, retaining its upstream GPL-2.0-or-later terms. The optional local audio build links a separately supplied FDK AAC library under the FDK terms. FAAD2 was used in research. Research archives and build outputs sit under the ignored `artifacts/` directory.

## Digital-mode frequency presets

On the FT8, FT4, WSPR or FST4W-120 decoder screen, open **Settings** and select a USB dial preset. The picker starts near the current band. A selection returns to the decoder with the selected RF input preserved. A manual LF, HF or VHF choice stays fixed across bands. Auto routes by frequency when explicitly selected. The dial frequency and USB mode stay selected when you leave the decoder and follow normal autosave.

The presets use [WSJT-X working frequencies](https://github.com/WSJTX/wsjtx/blob/master/models/FrequencyList.cpp) and the [WSPR Live band list](https://wspr.live/#bands-table). The WSPR 2190 m USB dial is 0.136000 MHz, with signals near 0.1375 MHz. The 11 m community presets are FT8 at 27.265 and 27.045 MHz and experimental FT4 at 27.045 MHz. The FT8 list also includes an experimental 8 m entry at 40.680 MHz. [WSJT-CB frequency defaults](https://github.com/vash909/WSJT-CB#2-11mcb-band-ui-modes-and-default-frequencies) · [G3XBM 8 m reports](https://g3xbm-qrp.blogspot.com/2022/05/)

## Optional DRM build

The boot probe checks an AP Memory APS6404L-compatible 8 MiB chip on the QMI data and clock lines with GPIO19 as CS1. Both the basic and DRM images detect and report capacity at startup. The DRM image enables **DRM B** and **DRM E** under **More → Decoders → More** after a verified write and read at both ends of the chip. GPIO0 controls the Waveshare speaker amplifier.

For the 10 kHz DRM B profile, core 0 captures 24 ksps I/Q and core 1 filters it to 12 ksps before acquiring DRM, recovering the multiplex and processing Journaline. The audio build runs the FDK AAC decoder on core 0 and sends 12 ksps mono PCM to the speaker. It disconnects USB Audio and CAT during playback reception and reconnects them when you leave the decoder. Compressed audio frames cross cores through PSRAM while the radio decoder uses internal SRAM for its hot work buffers. **Audio service** appears when the station carries multiple audio programmes. A stereo programme also offers Mix, Left and Right for the mono output. Selecting an audio service or reading a Journaline page keeps the RF session open. Back restores the previous receiver configuration.

The speaker remains quiet on the DRM screens until decoded programme audio is ready. If a capture request fails, the screen reports the receiver error and keeps analog audio muted until you leave the decoder.

Set `LIONEL_DRM=receive` to add DRM radio and Journaline support and package that variant under `artifacts/drm-receive/`. For local bench playback, build the pinned FDK AAC library (revision `716f4394641d53f0d79c9ddac3fa93b03a49f278`) with `scripts/drm-fdk-cortex-m33.cmake`, `-DCMAKE_BUILD_TYPE=Release` and `-DBUILD_SHARED_LIBS=OFF`. Then run `scripts/build_firmware.py` with `LIONEL_DRM=audio`, `LIONEL_FDK_SOURCE` pointing to its source directory and `LIONEL_FDK_LIB_DIR` pointing to the directory holding its Cortex-M33 `libfdk-aac.a`. The files appear under `artifacts/drm-audio/`. See the [DecDRM licence](third_party/decdrm-core/COPYING) and [FDK terms](https://github.com/mstorsjo/fdk-aac/blob/716f4394641d53f0d79c9ddac3fa93b03a49f278/NOTICE) before distributing an image that combines these libraries.

The standard build runs at the RP2350's specified 150 MHz. To build the optional overclock profiles, set `LIONEL_DRM=receive` and `LIONEL_CLOCK_MHZ=180` for the profile verified in Mode B or `LIONEL_CLOCK_MHZ=240` for the profile verified in both Mode B and Mode E before running `python3 scripts/build_firmware.py`. Each UF2 and build manifest appears under `artifacts/drm-receive-180mhz/` or `artifacts/drm-receive-240mhz/`. [Pluto measurements](PLAN.md#packaged-live-drm-receive) · [RP2350 datasheet](https://pip-assets.raspberrypi.com/categories/1214-rp2350/documents/RP-008373-DS-4-rp2350-datasheet.pdf)

The experimental local playback profiles use `LIONEL_DRM=audio` with `LIONEL_CLOCK_MHZ=252` or `288`. They write to `artifacts/drm-audio-252mhz/` or `artifacts/drm-audio-288mhz/`. The speaker clock divider tracks the system clock so the DAC stays at 12 ksps for DRM, with the same 6.144 MHz master clock as the standard build. Both profiles keep the default core voltage. The PSRAM interface runs at 84 MHz with the 252 MHz profile and at 72 MHz with the 288 MHz profile. [AP Memory APS6404L-3SQR datasheet](https://www.apmemory.com/cn/downloadFiles/032411212009597427)

DRM playback status redraws at most once every eight seconds when station details are available. Touch-driven updates still draw immediately. The LCD uses the Waveshare demo's QSPI rate and starts playback-screen transfers at panel blanking. [Waveshare display demo](https://www.waveshare.com/wiki/RP2350-Touch-LCD-3.49)

Core 0 writes the filtered Mode E I/Q samples directly into the shared queue. Core 1 reads SRAM slots in place and stages individual 256-byte I/Q payloads only when the queue spills into PSRAM. Error correction stages the completed interleaver bank in SRAM for fast repeated access. Core 0 decodes AAC and starts the speaker when it has 800 ms of PCM queued to absorb bursts in decoder and display work.

During Mode B playback, the radio decoder uses its own SRAM workspace first. That leaves room in the shared SRAM heap for the AAC codec's working state.

Pluto replays verified 12 ksps PCM in the speaker DMA for Mode B AAC and xHE-AAC and Mode E AAC, with the speaker amplifier enabled. At 288 MHz, a 48-second Mode E replay after switching back from Mode B recorded zero lost I/Q blocks or PCM underruns. The previous 288 MHz build lost 727 I/Q blocks and recorded 11 PCM underruns in a 46-second replay. The 24-second Mode B xHE-AAC replay still had two PCM underruns. Switching to the AAC service played without further PCM underruns over the 14-second check.

Both DRM screens report the robustness mode, bandwidth, multiplex modulation, stream count, bitrate and service metadata. `F`, `S` and `M` count CRC-valid FAC blocks, CRC-valid SDC blocks and decoded multiplex blocks for the current acquisition. Service information can appear before the first multiplex payload. In the receive image, Mode E also counts recovered compressed AAC access units for diagnostics. Programme playback requires the separate audio image.

The host replay tests use the same decoder and codec bridge with a native FDK library. Set `LIONEL_DRM_IQ_DIR` to the external recording directory, `LIONEL_DRM_JOURNALINE_WAV` to a 48 kHz, 16-bit I/Q fixture containing Journaline and `LIONEL_DRM_MODE_E_RAW` to a 240 ksps, interleaved signed 16-bit little-endian Mode E recording. Run `cargo test --release -p astra918-firmware --features drm-hf-audio --test lionel_drm_replay -- --ignored --nocapture`. The KTWG fixture exercises the xHE-AAC and AAC programmes. The Journaline fixture exercises page navigation during programme decoding.

### DRM data on microSD

With a FAT16 or FAT32 card in the Waveshare slot, the DRM B and DRM E receiver screens automatically archive Journaline pages as UTF-8 text and complete MOT objects as files. The DRM screen shows **SD SAVED** after the first successful file write for the current reception. The archive accepts MOT headers or carousels and GZIP-compressed payloads up to 256 KiB after decompression. This covers HTML, slideshow images, and multimedia delivered as MOT files. HTML and accompanying files are saved individually.

The path is `DRM/<service-label>_<service-id>/<YYYY-MM-DD>/<HHMM[SS]Z>_<content-id>_<filename>`. The user-facing station name is the DRM service label. A valid MOT trigger timestamp takes precedence over the broadcast UTC clock in the SDC. Without either, the object goes in `undated` with its content ID. Repeated objects are deduplicated.

The SD task uses dedicated SPI1 DMA on core 0 and yields between sectors. It defers card I/O while the capture or audio queues are behind. Core 1 offers files through a bounded nonblocking queue. An absent, slow, or full card can skip files while reception continues. The archive is enabled by `drm-hf-audio`. A digital-only build can enable `drm-sd` alongside `drm-hf`. DRM still requires the detected 8 MiB PSRAM. [Waveshare schematic](https://files.waveshare.com/wiki/RP2350-Touch-LCD-3.49/RP2350-Touch-LCD-3.49.pdf) · [ETSI MOT specification](https://www.etsi.org/deliver/etsi_en/301200_301299/301234/02.01.01_40/en_301234v020101o.pdf) · [Hadris FAT and I/O, MIT](https://github.com/hxyulin/hadris)

### DRM stations and reception log

Open **More → More… → DRM Schedule** to browse by UTC start time. Lionel reads `DRMSchedule.ini` from the root of the microSD card on the first visit to the schedule or scanner and caches the parsed entries in PSRAM for that boot. The file uses Dream’s human-readable INI format. Lionel uses the built-in schedule if the file is absent or unreadable. Use **SW / MW / All** and **Prev / Next** to browse the frequency, broadcaster, site and UTC window. Tap a row to tune and open DRM. [DRM Reception Project downloads](https://www.drmrx.org/drmschedules/)

Run `python3 scripts/update_drm_schedule.py --ini /path/to/SD/DRMSchedule.ini` to refresh the card. Restart Lionel after editing or replacing the file. The loader accepts UTF-8 files up to 96 KiB and 256 valid rows. Run the updater without options to refresh the built-in snapshot before rebuilding.

**More → More… → HF Scan / MF Scan** checks favorite frequencies first, then scheduled transmissions active at the receiver’s UTC time. **HF Scan** covers 3 MHz up to 30 MHz and **MF Scan** covers 300 kHz up to 3 MHz, excluding each upper boundary. Each scan checks a frequency once and uses received DRM signaling to confirm a hit. It displays the count, frequency and service name. Tap a result as soon as it appears to end the scan, tune the station and open DRM. **Back** cancels the scan and restores the previous tuning. A scan that finishes also restores the previous tuning. With an unset RTC, the scan checks favorites.

**ON NOW** marks broadcasts scheduled at the receiver’s UTC time. With only the time of day set, daily entries are eligible. Day-specific entries use the RTC calendar. Set it from a time-signal decoder or run `./scripts/set_lionel_utc.sh` with USB CAT available. The script uses the computer’s UTC date and time and verifies the receiver’s clock. It accepts `--port` for a specific CAT port and `--read` to query the clock.

Run `./scripts/screenshot.sh` to capture the current Lionel screen over USB CAT. Each run prints the path to a new UTC-stamped PNG in the gitignored `screenshots/` directory, in the orientation shown on the receiver. The script requires Python 3, pyserial and Pillow. Use `--port /dev/ttyACM0` to select a receiver explicitly. On Linux, WSJT-X can stay connected to the same CAT port. The script waits for a pause in CAT polling and retries interrupted captures. If CAT traffic leaves no gap long enough for a full frame, it reports an error.

The same card worker appends reception events to `DRM/Reception/YYYY-MM-DD.csv`. It records initial lock with decoded service signalling, a sample every 60 seconds while locked, and loss of lock after a short grace period. Columns include broadcast UTC, receiver uptime, frequency, mode, service ID and name, SNR and MER where measured, FAC/SDC/MSC counts, and playback state. If the broadcaster omits UTC, the row goes to `undated.csv` with the receiver uptime and an empty broadcast-time field. The schedule describes advertised transmissions. The log contains measurements from this receiver.

Run `./scripts/scan_hf_drm.sh` from the PC with Lionel at **Home**, connected over USB, and a microSD card inserted. It requires the DRM microSD firmware, 8 MiB PSRAM, and Python with pyserial. The script checks the active shortwave entries from the DRM Reception Project and prints detections and save counts with UTC timestamps. It waits up to 10 seconds for lock and stays on each detected station for 180 seconds by default so its Journaline and MOT files can arrive. Lionel writes the files directly to its microSD under `DRM/`. Press **Ctrl-C** to stop and restore reception at the original dial. Touching the receiver or losing the CAT connection also ends unattended capture.

Use `--schedule /path/to/DRMSchedule.ini` for an offline schedule, or repeat `--frequency KHZ` to scan a specific list of frequencies. Use `--dwell-seconds` to give slower file carousels more time.

### Signal analysis

**More → Audio SPC** shows the demodulated signal before the selected audio bandpass, squelch and volume controls. Narrowing the listening filter can leave tones visible that the speaker attenuates. The CMX918 channel bandwidth still limits what reaches the plot. The speaker and USB audio continue playing. The span is 0–3 kHz in LSB, USB and CW, 0–8 kHz in AM (including synchronous detectors) and narrow FM, and 0–15 kHz in WFM. Touch or drag across the plot to read the audio frequency in Hz. The − and + buttons adjust listening volume. Audio SPC and RF SPC independently remember the selected spectrum or waterfall view through autosave. Both use automatic contrast.

**More → Decoders → More → More → FT2** receives synchronized 3.75-second FT2 slots using the existing ft8_lib backend, scrollback, SNR, progress bar and USB dial presets. Set the UTC clock for slot timing. The 12 kHz receive profile uses 288 samples per symbol, four tones, and FT4-compatible frame coding. Lionel uses Decodium as a protocol reference. The reference waveform in the tests was generated with Decodium’s transmitter. [Decodium transmitter source, GPLv3](https://github.com/iu8lmc/Decodium-3.0-Shannon/tree/master/lib/ft2) · [Decodium operating manual, section 5.1.1](https://www.ft2.it/manual/pdf/user_manual_complete_en.pdf)

**More → Decoders → More → More → MT63** displays decoded 7-bit text as it arrives. Tune USB for HF, or use narrow FM for an FM net. In **Settings**, choose 500, 1000 or 2000 Hz and tap **INT SHORT / INT LONG** to match the sender. Width and interleave are saved automatically. The default is 1000 Hz, long interleave. Align the lowest audio carrier at 500 Hz. For 2000 Hz MT63 in SSB, a 3 kHz listening filter passes the full signal. Initial lock takes several seconds while the receiver fills the interleaver. **Settings → Bands** offers 13 USB dial presets from 160 m through 10 m. These are published activity spots, so net schedules and fine tuning still matter. Selecting a preset keeps the antenna input and leaves the new frequency tuned on exit. [Fldigi MT63 setup](https://www.w1hkj.org/FldigiHelp/mt63_configuration_page.html) · [North Fulton Amateur Radio League frequencies](https://nfarl.org/pdf/Digitial_Mode_Frequencies_v2.pdf) · [CISAR Abruzzo digital frequencies](https://www.cisarabruzzo.org/band_plan_digitale_.html)

Core 1 borrows 107,136 bytes of internal SRAM during MT63 reception and releases the workspace on exit. A RAM-only benchmark on Lionel's RP2350B at 150 MHz decoded the complete fldigi message in all six bandwidth/interleave combinations. Average core-1 processing time was about 2.2% at 500 Hz, 4.0% at 1000 Hz and 7.6% at 2000 Hz. These are isolated decoder measurements using recorded audio.

The count on the timed decoder screens refers to the last completed slot that yielded messages. It resets when leaving the decoder.

**More → More → FM Analysis** selects WFM at the current frequency and restores the previous mode on exit. It shows RF RSSI, peak and RMS deviation, carrier offset, stereo lock, and left and right audio RMS in dBFS. The 19 kHz pilot, 38 kHz leak and 57 kHz RDS level are percentages of 75 kHz. The DSP corrects discriminator and multiplex filter losses, and the RDS meter estimates an equivalent peak injection using the IEC reference. [ITU-R BS.450-4](https://www.itu.int/rec/R-REC-BS.450-4-201910-I/en) · [IEC 62106-1](https://webstore.ansi.org/preview-pages/DS/preview_M316754CURES.pdf)

**FM Spectrum** switches among RF offsets from −100 to +100 kHz, 0–80 kHz MPX, and separate 0–25 kHz left and right audio plots. A 2,048-point FFT supplies distinct bins to each plot column. The audio plots share a scale and the source is the de-emphasized stereo decoder. **Envelope** shows a 60-second landscape sweep with a filled ±100% L+R waveform on a fixed full-scale axis before volume control. Each column is the peak of 125 ms of audio. Old columns stay visible until the sweep reaches them again.

**More → RDS** uses the current WFM tuning. The **Group Stats** page shows valid groups per second, time since the last good group, and counts by group type. The display retains the last complete nonempty RadioText message when the following transmission is partial or blank. It distinguishes received blank text from waiting for any text groups. FM Analysis and its Spectrum, Envelope and RDS Details screens each have volume controls. A frequency selected from RDS Alternative Frequencies remains tuned after exiting FM Analysis.

**More… → RF SPC** opens a landscape analyzer in full receiver builds, including builds without PSRAM. **In** zooms to 1 Hz per pixel, and **Out** widens the span up to 100 MHz. It uses continuous I/Q capture up to 200 kHz. Wider spans retune in slices, discard unsettled samples and stitch the measured portions into one row. The display holds the previous trace until the next sweep completes. Unlocked slices leave gaps. The top button shows the active view, **Spectrum** or **Waterfall**. Tap it to switch views. Touch the plot to place a cursor. Its readout rounds to the nearest kHz, and zoom uses the exact cursor frequency. Both views automatically adjust contrast to the measured noise floor and signal levels. The spectrum grid shows the resulting scale in dBFS, and existing waterfall rows retain their colors. **Back** restores reception at the original dial. The sweep follows the hop, settle, capture and stitch approach in [Pluto Scanner](https://github.com/ur8us/pluto-scanner).

The DRM build reserves one display frame in PSRAM and stages the LCD transfer through SRAM. It uses a 16-row tile when the shared SRAM drawing buffer is busy. The DRM-disabled diagnostic build paints through one 160-row SRAM tile. In the earlier PSRAM bench, median return from More to Home fell from 1,593 ms to 384 ms including probe overhead. [Before](artifacts/drm-bench/menu-redraw-before.log) · [After](artifacts/drm-bench/menu-redraw-after.log)

Use `LIONEL_DRM=off LIONEL_BASIC_RECEIVER=0 python3 scripts/build_firmware.py` to build the full receiver with FM Analysis, RDS and the other decoders while isolating DRM. It writes `artifacts/lionel-full/lionel.uf2`. The decoder core constructs one mode state at a time. Timed modes, DRM and FreeDV borrow the same SRAM workspace when their decoders run.

On SRAM-only receivers, timed decoders can use the full shared workspace. With PSRAM installed, a timed decoder whose state exceeds the available SRAM borrows additional storage from PSRAM until its window closes. The audio history stays in SRAM.

### Physical touch walkthrough

Over USB CAT, `ZZTP;` returns seven fixed-width hexadecimal counters (eight digits each), in order: report interrupts, successful reads, accepted presses, presses first detected by polling, confirmed releases, read failures, and gesture-queue overflows. Counters start at zero on boot.

Connect the debug probe and run `python3 scripts/touch_walkthrough.py` from the project folder. The script attaches to the running receiver. Follow its prompts with your finger and type any observations in the terminal. It saves `firmware.log`, `steps.jsonl` and `session.json` together under `artifacts/touch/`. The trace includes the touch-controller bytes, dropped or rejected events, settings acknowledgements and screen presentation times.

The default ELF is `artifacts/lionel.elf`. Pass `--elf path/to/lionel.elf` for another installed build. Keep the ELF from that build so the probe can decode its trace.

### Pluto cable replay

Use [scripts/pluto_drm.py](scripts/pluto_drm.py) with Pluto's TX output cabled to Lionel. The default TX gain is −60 dB for a direct connection. Use `--gain` to set a different transmitter level. The script uses a C compiler, libiio 0.x development headers, NumPy and SciPy. The default URI is `ip:192.168.2.1`. Put `--uri` before the command to use another URI. Tune Lionel separately and select the antenna input where the cable is connected.

The executable DRM launchers use **99.100 MHz** by default. Select the connected antenna input and open the matching **DRM B** or **DRM E** decoder under **More… → Decoders → More**. Each launcher prepares the waveform once and repeats it until you press **Ctrl+C**.

- [Mode B Magnifico](scripts/play-drm-b-magnifico.sh)
- [Mode B xHE-AAC and slides](scripts/play-drm-b-xhe-aac.sh)
- [Mode B Journaline bench fixture](scripts/play-drm-b-journaline.sh)
- [Mode E Magnifico](scripts/play-drm-e-magnifico.sh)

The Magnifico and xHE-AAC launchers read recordings from `/media/dn/HDD500/Music` by default. Set `DRM_IQ_DIR` to use another folder. The Journaline launcher reads the generated fixture under `artifacts/drm-bench/`. Use `--seconds 60` for a single pass over the first minute, or `--output-iq PATH` to save the prepared samples. Full replay stages about 12.3 MB per second of RF on the computer at the launchers’ 3.072 Msps. Set `PLUTO_URI` for another Pluto address. To change frequency, set `DRM_RF_HZ` and `DRM_LO_HZ` together.

```sh
# Check a carrier on the VHF input with a Pluto configured for extended tuning.
python3 scripts/pluto_drm.py carrier 99100000 --lo-hz 99000000 --am-tone 1125 --seconds 8

# Stereo FM diagnostics with a 1 kHz left-only tone, pilot, and known RDS name.
python3 scripts/pluto_drm.py fm 99100000 --lo-hz 99000000 --channel left --rds --seconds 15

# Check the RDS meter with the IEC reference at 5% of 75 kHz deviation.
python3 scripts/pluto_drm.py fm 99100000 --lo-hz 99000000 --pilot-percent 10 --rds-reference 5 --seconds 15

# Send known RadioText and program service data at 5% RDS injection.
python3 scripts/pluto_drm.py fm 99100000 --lo-hz 99000000 --rds --rds-percent 5 --rds-text 'LIONEL RDS BENCH' --seconds 15

# Play a stereo I/Q recording through Lionel's VHF input.
python3 scripts/pluto_drm.py replay '/media/dn/HDD500/Music/Magnifico-Pegica-ModeE-IQ.wav' 99100000 --lo-hz 99000000 --rate 3072000

# Experimental HF translation. This LO is below Pluto's documented extended range.
python3 scripts/pluto_drm.py replay '/media/dn/HDD500/Music/Magnifico-Pegica-ModeB-IQ.wav' 29500000 --lo-hz 46900000 --segment 0.25 --seconds 15
```

`--start` selects the position in the WAV. Pass `--segment` to upload and repeat a short segment in Pluto’s cyclic buffer. In cyclic mode, `--seconds` controls the length of the repetition and defaults to 10 seconds. A wider frequency offset requires a larger sample rate and leaves room for a shorter recording in the cyclic buffer. The sender powers TX down and restores its settings on exit.

The connected Pluto reports a TX LO range of 46,875,001 Hz to 6 GHz and accepted the 46.9 MHz setting. Analog Devices documents an extended range starting at 70 MHz. Use the 99.100 MHz example on Lionel's VHF input for a carrier check within that range. [Analog Devices Pluto frequency ranges](https://developer.analog.com/docs/system-level/solutions/platforms/pluto/setup/hacking.html)

Where the libiio connection exposes AD936x register reads, the sender checks the transmit PLL before and during playback. An unlocked PLL ends the run and restores the transmitter settings. The extended tuning range can report the requested frequency even when the transmit PLL has failed to lock. [Analog Devices AD936x register definitions](https://github.com/analogdevicesinc/linux/blob/main/drivers/iio/adc/ad9361_regs.h)

Use `--channel right` for the opposite FM isolation measurement. The stereo reference has a 7.5 kHz pilot deviation and uses the same nominal 75 kHz full-scale deviation on both channels. With `--rds` the service name is `LIONEL` and the PI is `1234`.

Run `python3 scripts/measure_cpu_load.py` with the debug probe free to sample both cores' awake time without halting them. Add `--elf` with the matching Lionel ELF to also measure the share of time inside the core 0 receive DSP. Leave the receiver on the desired screen for the whole measurement.

Use `--output-iq` with the FM generator to save fixtures without transmitting. Generate `fm-left.iq` and `fm-right.iq` with the matching `--channel`, `--rds` and `--rate 480000`. Point `LIONEL_FM_IQ_DIR` at that directory and run `cargo test -p astra918-firmware --test lionel_fm_replay -- --ignored --nocapture` on the host.

### DRM diagnostic screens

DRM B and DRM E display the decoded station information in their playback screens. The Spectrum menu is available independently of the DRM decoders.

The screen displays names such as Journaline, SlideShow, SPI (Service and Programme Information), and TPEG when the multiplex announces one of their registered IDs. [DRM data applications directory](https://www.etsi.org/deliver/etsi_ts/101900_101999/101968/01.04.01_60/ts_101968v010401p.pdf) · [DAB registered tables](https://www.etsi.org/deliver/etsi_ts/101700_101799/101756/02.05.01_60/ts_101756v020501p.pdf)

The cable test through the 40 dB attenuator showed a repeatable rise in received power around 29.5 MHz when Pluto transmitted. The test did not resolve the narrow carrier. Pluto's internal digital loopback verified the frequency shift before the analog stages.

On a direct cable the received audio level rose substantially during 29.5 MHz tests at −60 and −48 dB TX gain. Across three receiver tuning offsets, the test found no narrow tone that tracked tuning. Two AM trials also failed to recover their commanded tones. The Mode B throughput tests used the VHF input at 99.100 MHz to stay within Pluto's transmit range. [Bench measurements](PLAN.md)

Direct-cable carrier checks at 47.500 MHz (−60 dB TX gain) and 72.125 MHz (−48 dB) also found no line that tracked receiver tuning. The cable and the selected input were both HF, whose specified range is 2–40 MHz. These checks characterize the existing connection. A conducted VHF test uses the VHF connector and the VHF input selection. [47.500 MHz log](artifacts/drm-bench/digital-perf-direct-carrier-47500000.log) · [72.125 MHz log](artifacts/drm-bench/digital-perf-direct-carrier-72125000.log)

### VHF DRM

In the optional receive or audio image, tune the receiver to a frequency from 40 MHz upward with reception and open **More → Decoders → More → DRM E**. The button requires the same 8 MiB startup PSRAM check as DRM B. The decoder uses the selected antenna and the CMX918 100 kHz / 240 ksps capture profile. Auto selects the VHF antenna in this range. Back restores the previous receiver configuration.

The CMX918 applies its FIR2 filter to the 240 ksps complex stream, and core 0 forwards alternate samples from the DMA ring. Core 1 acquires the frame at 120 ksps, equalizes the carriers, checks FAC and SDC CRCs, then deinterleaves and decodes the MSC. Hot error-correction data uses internal SRAM, the long cell interleaver uses PSRAM, and the input queue spills to PSRAM during a burst. The DRM screen shows lock, bandwidth, station labels and audio service details. The debug log reports control and multiplex block counts, compressed AAC units, peak processing time and dropped I/Q blocks. [Mode E replay and CPU measurements](PLAN.md#mode-e-vhf-replay)
