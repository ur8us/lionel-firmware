# Lionel reception bench — 23 November 2026

The deployed basic receiver image is `artifacts/lionel.uf2`; SWD programming and verification passed. No external PSRAM is installed. Core 1 remains parked. The receiver is left at **98.300 MHz, WFM, manually selected HF input**. These frequency/mode defaults are also in the firmware; the existing HF antenna default is retained. The newest saved settings record selects the same configuration. Other saved preferences were retained.

## Corrections

- The ES8311 serial clock dividers were incorrectly fixed at 256/4 despite a 6.144 MHz external MCLK. Hardware LRCLK was approximately 24 kHz when narrowband PCM was supplied at 12 kHz, repeatedly emptying the speaker buffers and restarting reception. Serial divisors now follow the actual external MCLK: LRCLK 512 and BCLK 8 for 12 kHz, and LRCLK 128 and BCLK 2 for 48 kHz. ADC/DAC internal clock scaling remains separate. Codec readback and offline clock tests cover both rates. Reference: [ES8311 datasheet, registers 06–08](https://files.waveshare.com/wiki/common/ES8311.DS.pdf).
- Core-0 reception/speaker work now uses a software interrupt executor above display drawing. USB audio, control requests and CAT have a higher-priority executor, with USB handlers constructed on their owning executor. This prevents a long draw or DSP block from delaying USB frames or endpoint-zero requests. Core 1 is not used by the basic image.
- Broadcast FM previously exceeded the available processing budget. WFM now processes blocks, keeps hot DSP code in SRAM, uses contiguous mirrored FIR histories and a compact convolution loop, and avoids sleeping while captured input remains pending. The phase discriminator runs at 240 ksps after adjacent I/Q averaging; a two-tick hold retains the downstream 480 kHz filter input timeline, 48 kHz mono audio, and optional 160 kHz composite cadence. The CMX918 still supplies 480 ksps I/Q with its 200 kHz RF channel. Offline checks cover ±75/90 kHz deviation, mono response, stereo-pilot rejection, USB alias rejection and the existing end-to-end RDS fixture.
- WFM mono/USB FIR lengths are 161/97 taps. Swept independent response checks require at least 70 dB rejection in the relevant alias bands. The analytic amplitude reference was updated to the specified 161-tap filter without loosening its 0.15 dB comparison tolerance.
- SPI samples are now taken immediately after the synchronized rising SCLK edge, before the second CS guard. This retains malformed-frame rejection while providing more sampling margin at 19.2 MHz SCLK. The CMX918 datasheet specifies falling-edge data transitions and rising-edge reception (D/918/2.0, Figure 13).
- The home header is ordered **clock → charging lightning symbol → battery**, with the battery at the far right in both orientations. The clock has no UTC suffix and a noncharging state draws no minus sign. The lightning symbol is conditional on active charging; battery fill still indicates voltage-derived charge level. The clock remains UTC internally. The RTC currently reports an invalid/unset time, so the display correctly uses dashes until time is set in Settings.

## Measurements and reception

Before the final FM test, the miniOCXO was read and configured using its [documented serial protocol](https://github.com/pcs-electronics/miniocxo). Output 1 was 14.201 MHz, with outputs 2/3 left at 25/24 MHz. At a 14.200 MHz USB dial setting the captured audio tone was approximately 999.06 Hz. USB and LSB passed the expected sideband and suppressed the opposite sideband. A CW check produced the expected approximately 700 Hz beat. The generator was later disconnected and is not the source of the 98.3 MHz recording.

The revised broadcast-FM path completed checks at 69.5 and 100 MHz plus a 25-second USB run with no I/Q capture, LCD, speaker-DMA or PIO stall faults. Its 48 kHz LRCLK measured approximately 48,007 edges in 1,000 ms. During deliberate mode changes, source-queue underrun counters can increment as the old stream is stopped; these are separate from steady-state playback.

The final deployment was tuned to 98.300 MHz WFM with HF explicitly selected. An I/Q snapshot showed a stereo-pilot candidate at approximately 18,986.7 Hz (FFT resolution about 58.6 Hz), about 14 dB above the local median. A debugger capture collected 700 stable speaker banks (11.2 seconds) without tearing. The final native USB recording then captured **180,000 mono signed-16-bit samples at 12,000 samples/s (15 seconds)**. It contains recognizable broadcast speech; an offline speech recognizer recovered coherent programme speech. The station identity was not established and RDS is disabled in this basic image.

Final recording: `artifacts/bench-2026-11-23/reception/station-98.3-hf-usb.wav`.

After that recording: READY=1, CAPTURE_RUNNING=1, SPEAKER_PRIMED=1, RX_FAULT=0; I/Q capture faults, LCD faults, speaker DMA stalls and PIO stalls all remained zero. USB and speaker source queues each reported zero overruns and underruns. CAT readback reported 98.300 MHz and FM. The receiver remained on HF throughout this final station test.

The single full RGB565 frame buffer remains 220,160 bytes in internal SRAM. The current image leaves **161,120 bytes (157.34 KiB)** between statics and the reserved 32 KiB core-0 stack. No decoder workspace or core-1 stack is claimed by this build.

## Validation limits

Offline workspace, basic-image library and packaging tests passed. This is a measured basic-receiver bring-up, not qualification of every hardware function or optional decoder. The manifest retains `hardware_tested: false` for complete qualification and records the limited bench checks separately. Intermittent host USB protocol errors (-71) occurred between earlier resets; their cause was not established. The final deployment enumerated and completed the USB recording successfully. Tuning and current flash autosave still stop/restart reception; the uninterrupted-audio measurements here are steady-state tests. Battery calibration, RTC accuracy, every physical touch/rotation combination, absolute RF sensitivity and optional decoder timing remain unqualified.

## Touch and automatic rotation follow-up

The QMI8658 responds at 0x6b. On this PCB its X axis follows the long LCD axis. Automatic orientation now maps X+/X−/Y+/Y− to views 1/3/0/2, including the panel mounting offset. The user confirmed all four views are upright. Flat and ambiguous attitudes retain the previous view; five stable readings at 100 ms intervals select a new view. The existing preference record was migrated to Auto without changing the HF antenna or other settings.

Control I2C, RTC and accelerometer polling now have a core-0 interrupt executor, separate from foreground rasterization. Before separation, a full WFM redraw could make I2C recovery/sample deadlines expire. After separation, sensor sampling progresses without errors during drawing. RESETN ownership stays with the persistent control task. Core 1 remains unused by this basic image.

Touch reports are read on GP11 rising edges, as in Waveshare's `C/01-LCD/main.c` (`GPIO_IRQ_EDGE_RISE`). Low-level polling was incorrect. AXS event 1 is lift-off even when its point count remains 1; repeated 0x16 busy packets are rejected. Complete gestures are queued through long rasterizations; overflow cancels a gesture. Rotation while idle no longer blocks the next tap. The user subsequently confirmed that tuning and menus respond, but reported excessive delay. A follow-up build deduplicates stationary reports and drains queued gestures before another redraw; repeated-menu responsiveness still needs user confirmation.

The basic-image library suite passes 249 tests, with one ignored, and the workspace and four packaging checks pass. Full-screen redraw speed remains a separate limitation under WFM load; the touch/rotation changes do not qualify smooth animation or every optional decoder.

### Response-time follow-up

The basic image now respects partial repaint requests within its full internal-SRAM framebuffer. Native-row clipping preserves the complete logical canvas, so text/layout coordinates do not change. An independent comparison checks all four rotations: repainted rows match a full fresh render and all other rows remain unchanged. Periodic meter/clock/press updates no longer repaint every background rectangle.

The basic receiver processes 256 I/Q frames per batch instead of 64; the optional-decoder image retains 64. This amortizes capture, queue and executor overhead. Capture reads/polling also run from SRAM. The scalar-versus-batched audio comparison now includes 256-frame batches in every analogue mode. USB remains above DSP priority. No overclocking or core-1 reception work was introduced.

With WFM active, the largest redraw observed in the latest runtime sample was 482,164 us (498,111 us including the transfer), compared with multi-second redraws during the earlier bring-up. These are maximum observations rather than an isolated renderer benchmark. The subsequent run showed zero I/Q faults, LCD faults, speaker DMA/PIO stalls, IMU read errors, touch errors or touch queue drops while the user exercised tuning. Queue underruns around deliberate retunes are still counted separately from hardware stalls.

### Final deployed drawing build

The main drawing routine, framebuffer pixel loop and solid fills execute from internal SRAM. Theme palettes are selected once per drawing target rather than reconstructed for each pixel. Routine landscape signal-meter updates draw the overlay directly; they clear old START/RX ERR/REC labels without repainting the rest of Home. A regression compares these updates against a fresh full render in both landscape rotations and all five themes.

`touch/palette-rtt.log` records physical navigation through More → Settings → More → Home, Audio, Mode and the frequency keypad. Under WFM load, measured complete updates were 69–74 ms for More, 123 ms for Settings, 85–129 ms for Audio and 131–146 ms for Home, including LCD transfer. The keypad update was 98 ms. A narrowband-mode screen in the same session took 26–34 ms. These observations include ongoing reception and are not a claim of constant frame rate. The static splash is separately slower to draw and retains its approximately 1.5-second display hold.

In that final 40-second trace, the sensor completed 382 reads without errors; 34 touch releases were observed without invalid reports or queue drops. I/Q faults, LCD faults, speaker DMA/PIO stalls and USB queue overruns/underruns were zero. Speaker source underruns increased around the user's deliberate mode/frequency changes. Native USB enumerated and CAT readback succeeded (`FA00098300000;MD4;` at the moment queried). A new ALSA recording attempt was not made because another process owned the capture device. All offline workspace, basic-image (249 passed, one ignored) and four packaging tests pass. The user's final assessment of perceived response speed is pending.
