# Lionel controls, startup and live tuning — 23 November 2026

The basic receiver is built as `artifacts/lionel.uf2` and `artifacts/lionel.elf`. No external PSRAM is installed; core 1 remains unused. This report records limited bring-up, not complete receiver qualification.

## Implemented behavior

1. GP37 (AP3032 CTRL) is driven low immediately after MCU peripheral initialization. The LCD initializes and receives the entire splash image with its backlight disabled. Only a successful complete transfer enables the backlight, after which the splash remains visible for approximately 1.5 seconds. Display recovery also keeps invalid GRAM hidden.
2. The landscape-only Lionel splash uses rotation 2, a fixed 180° turn relative to the previous splash. Receiver screens retain their independent manual/automatic rotation setting.
3. Brightness uses the actual feedback circuit: GPIO36 → R52 10k → R49 39k → FB, with R48 5.1k to the LED sense node. The AP3032 regulates FB to 200 mV. The zero-current PWM duty is approximately `0.2 * (49k + 5.1k) / (3.3 * 5.1k) = 64.3%`. The previous 35% option requested approximately 64.4% duty and extinguished the LEDs. Nonzero UI brightness now maps into the useful operating range; 35% uses compare 42 with TOP 100. GPIO37 supplies the real off state. Existing saved brightness preferences remain readable.
4. Tuning buttons step on press. At one second, non-WFM modes begin repeating every 500 ms; release adds no extra step. Moving off a key, cancellation or rotation stops its hold timer. WFM starts automatic search after the one-second hold. Search uses 50 kHz channels over 65.8–74 MHz when starting in OIRT, otherwise 87.5–108 MHz, wraps once, and stops after a bounded complete pass. A tap cancels it. PLL lock, input activity, FM noise and carrier centering must pass two settled checks before a station is accepted. `SEARCH` appears while active. Antenna selection is preserved.
5. Compatible frequency-only edits program the live receive PLL and frequency metadata, verify changed divider bytes, and run only VCO sub-band selection if required. They do not command standby, mute either chip, stop capture, reload FIRs, clear audio queues, reconfigure DSP or restart speaker DMA. Changes to mode, IF configuration or RF path retain the full configuration/recovery path. A failed live retune still uses recovery rather than publishing a false applied state.
6. ES8311 register 32 was previously mapped as if 255 were unity gain. In fact 0xBF is 0 dB and 0xFF is +32 dB, explaining the gain boost above approximately 75% on the old scale. The new amplitude-percent mapping is `round(179 + 40*log10(volume/100))`, capped at 179 (−6 dB). This also leaves 6 dB of headroom for the NS4150B/speaker path, based on the old approximately 70% setting preceding the reported distortion threshold. The extra headroom is a conservative board-level choice rather than a codec datasheet requirement. Zero uses the minimum attenuation code. No volume selects positive digital gain. Physical speaker/amplifier headroom at maximum output still requires listening/analogue qualification.
7. The shared volume step table below is used for both audio adjustment directions. Persisted values between entries move to the nearest entry in the chosen direction.

| Range | Selectable volume levels |
| --- | --- |
| Fine low levels | 0, 1, 2, 3, 5, 7, 10, 13, 15, 18, 20 |
| Upper levels | 25, 30, 35, 40, 45, 50, 55, 60, 65, 70, 75, 80, 85, 90, 95, 100 |

An unset/invalid UTC clock draws no time text in either layout. FM search measurements are disabled during normal reception. A separate edge-listener task keeps GP11 rising-edge detection armed during touch I2C reads, so a lift-off pulse cannot be lost merely because the previous report is still being transferred. Stationary duplicate reports are coalesced; complete gesture transitions remain queued through drawing.

## Validation and current limits

- Basic library: 257 passed, one ignored; default workspace library: 267 passed, one ignored, plus workspace integration/host checks. Four packaging tests passed.
- Regression coverage includes volume monotonicity/no positive gain, low-level steps, the brightness operating range, live-retune compatibility boundaries, forbidden mute/standby/FIR writes during PLL retune, hold/repeat timing, bounded OIRT/CCIR search grids, synthetic centered FM versus noise/off-frequency signals, and rotated splash/full-versus-strip pixels.
- First hardware live retunes (98.90 → 98.95 → 99.00 → 98.90 MHz) took 16.8–17.4 ms inside the firmware. The final deployed method, including changed-divider verification, completed three CAT setter/readbacks in 21.8, 26.2 and 24.5 ms. Speaker/USB queue underrun and overrun counters were unchanged across those retunes; see `controls/final-retune-cat.json` and `retune-audio-before/after.txt`.
- Final revised WFM startup showed Home rendering in 66.7 ms, 81.6 ms including transfer. Search measurement work was disabled. The first 40 seconds of this run reported zero I/Q faults, LCD faults, touch errors/drops, speaker DMA/PIO stalls and USB queue errors. Physical taps on this final build are awaiting user feedback. These figures do not certify an invariant frame rate or uninterrupted audio through every operation.
- OpenOCD verified the earlier image, but subsequent ROM flash operations failed during transfer. The final image was uploaded with `probe-rs download --chip RP235x --speed 2000 --verify`, which completed successfully, then reset and observed running.
- Frequency-only tuning now preserves the live stream. Existing flash autosave and changes that require a different hardware/DSP profile can still interrupt audio; this work does not claim those operations are gapless. Broadcast-FM search thresholds and maximum speaker output need further real-signal/listening validation.

## Primary hardware references

- [Waveshare schematic](https://files.waveshare.com/wiki/RP2350-Touch-LCD-3.49/RP2350-Touch-LCD-3.49.pdf), LCD/backlight circuit and GP36/37.
- [AP3032 datasheet](https://www.diodes.com/datasheet/download/AP3032.pdf), FB reference and CTRL enable.
- [ES8311 datasheet](https://files.waveshare.com/wiki/common/ES8311.DS.pdf), register 32 gain range.
- CMX918 UM918/2.0, receive manual PLL registers 2A–34 and AUTO_EXE register 29; local vendor reference `artifacts/bench-2026-11-23/reception/cmx918-um.txt`.
