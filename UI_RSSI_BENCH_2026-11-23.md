# Lionel keypad, audio controls and input RSSI — 23 November 2026

## Display and controls

The selected second logo variant now has a visibly empty band between Lionel and the tagline, with the combined group centered vertically. Built-in image generation performed the spacing edits; RGB565 conversion only resizes/encodes the resulting artwork. The final source is `artifacts/logo-variants/lionel-tagline-spaced.png`, the native preview is `lionel-tagline-spaced-native.png`, and firmware embeds `firmware/src/splash/lionel-tagline.rgb565` (512 × 171, big-endian RGB565). The exact final edit prompt is saved in `artifacts/logo-variants/spacing-prompt.txt`. The existing fixed landscape splash orientation, backlight startup gating and approximately 1.5-second dwell are retained.

The frequency keys use FONT_10X20 at 2× scale (20 × 40 cells). Portrait uses 123/456/789/.0<, with entered MHz below Enter. Invalid values remain editable, disable Enter, and cannot auto-accept. The sixth valid fractional MHz digit accepts whole Hz; subsequent fraction digits cannot be entered. Large integers are retained as invalid rather than silently truncated into an in-range frequency. Boundaries are 70 kHz and 130 MHz.

Main-screen frequency previous/next icons use two filled triangles and a stop bar. The landscape dial starts at the upper left, with MHz, antenna and mode alongside. Home Audio has a one-second long-press mute and short-release menu action. All other discrete menus still activate on contact down; sliders remain draggable, and held frequency controls retain their established repeat/search behavior. Fresh contact reports recover a lost prior release. A touch while temporarily muted restores playback and is consumed; the previous volume is preserved and temporary mute is excluded from autosave.

The Audio page puts a large pseudo-logarithmic volume slider at the top. A smaller squelch/CW-pitch button sits below it and the live relative input level is below the button. The squelch page has a 0–100% slider and live input level. The latter is measured before audio squelch, so it remains visible with the speaker gated. Squelch changes update the existing demodulator without resetting filters, capture, speaker or USB cadence. The live bar is relative post-gain I/Q level, the same domain as the FM amplitude squelch threshold; it is not displayed as dBm.

## Direct step cycling and squelch enable

Step remains on Home and cycles WFM 50/100 kHz, shared USB/LSB 10/100/1000 Hz, and AM/NFM 100/1000 Hz. AM and NFM retain independent stored choices. CW retains its existing editor and 10 Hz default. The held WFM search uses a 50 kHz scan grid independently of the manual increment. This supersedes the earlier fixed-WFM-step requirement.

Squelch On/Off changes the effective DSP threshold between the saved threshold and zero. The off slider is rendered grey and ignores slider edits; the live relative input bar keeps updating. Toggle changes use the same live-DSP path as threshold edits. The backward-compatible LNV6 record extension stores enable at byte 57 and the WFM 100 kHz selection at byte 58; erased 0xff bytes from older records select enabled squelch (preserving existing threshold semantics) and 50 kHz WFM. CRC/commit checks still cover the entire record. Regression tests verify round trips, old-record defaults, retained threshold and disabled input.

## S-meter correction and scale

Primary device references: local CML [CMX918 data sheet v2.0](/home/dn/WORK/CMX918/CMX918_DS_V2.0.pdf), section 7, page 24, and [CMX918 user manual v2.0](/home/dn/WORK/CMX918/CMX918_UM_V2.0.pdf), pages 76–82. RSSI is measured within the CMX decimation-filter bandwidth and its output applies the selected LF or HF/VHF reference offset. Default HF/VHF offset is −10.0625 dB and LF/MF +8.25 dB; firmware retains them.

The previous register reader incorrectly masked the lower 12 bits of the two-byte word. D0 actually holds bits 11:4, and D1's upper nibble holds bits 3:0. The corrected signed conversion is `i16::from_be_bytes(raw) >> 4`; the result is in sixteenths of a dBm. Regression tests cover negative fractional values, S9, signed limits and positive input powers without register writes.

USB, LSB and CW use this hardware RSSI for nine increasing fragments S1…S9. The [IARU Region 1 HF handbook](https://www.iaru-r1.org/wp-content/uploads/2019/12/IARURegion1HFManagerHandbook8.2.1.pdf), section 10.1.2, specifies 6 dB per S unit, S9 at −73 dBm below 30 MHz and −93 dBm above. Thus HF S1…S9 thresholds are −121, −115, −109, −103, −97, −91, −85, −79, −73 dBm. Above S9 the bar saturates and the label shows the additional dB. Unavailable RSSI shows S-- instead of a fabricated S value. The CMX's finite signed RSSI range and noise floor limit weak VHF indications.

This implements the specified scale with the manufacturer's nominal reference offsets, **not a measured antenna-port calibration**. Cable loss, matching loss and board/path variation still require a traceable known-level generator measurement at the antenna input. No such measurement has been invented. The miniOCXO previously connected is useful as a tone source but has no established calibrated RF amplitude here. RSSI polls run every 50 ms; the home meter paints at about 4 Hz. This does not claim the complete IARU 10 ms quasi-peak detector timing specification.

FM search continues using the relative I/Q meter and independent FM lock/noise/centering checks, so this S-meter conversion cannot silently change its thresholds. No new decoders or PSRAM dependence are introduced.

## Validation

Final basic library: **273 passed, one ignored**. Default workspace library: **283 passed, one ignored**, with all workspace integration/host suites passing. Four packaging checks passed. Native rendered views were inspected for the larger keys, valid/invalid Enter state, spacing, arrows, S7 fragments and enabled/disabled squelch in both layouts. Partial S-meter repaint tests compare bytes against a complete repaint across both landscape rotations, including S9+20 → S1 → unavailable → S7 transitions.

The final basic image was uploaded with probe-rs verification and reset. Source SHA-256 matched the build manifest after upload. After the 40-second RTT observation, non-halting reads confirmed READY=1, CAPTURE_RUNNING=1, SPEAKER_PRIMED=1, speaker rate 48,000, RX_FAULT=0, I/Q faults=0, LCD faults=0, speaker PIO stalls=0, touch queue drops=0, IMU errors=0 and CFSR/HFSR=0. RSSI was −48.6875 dBm at one WFM snapshot, demonstrating a live plausible chip reading rather than a hardcoded S level.

One speaker DMA recovery and 19 queue overflows occurred during the startup/debugger-attachment interval; counters remained unchanged in the subsequent 10/20/30-second RTT reports. No speaker underruns or further recoveries appeared in that observation. This is a limited running check, not proof that every listening condition is gapless. The startup splash rasterized in approximately 584 ms (600 ms including transfer), before its 1.5-second visible dwell; initial WFM Home was about 130 ms drawing / 145 ms total under reception load. These are individual traced frames, not guaranteed worst-case input response.

There were no physical touches during the final observation, so physical touch feel, long-press mute/unmute audibility and the user's final display assessment remain unverified. These interactions have host regressions but are not presented as operator-tested. Absolute RF calibration and intermittent native USB enumeration also remain qualification items. The manifest retains hardware_tested=false for complete device qualification.

Final logs and native renders are under `artifacts/bench-2026-11-23/search-fix/step-squelch-*` and `artifacts/bench-2026-11-23/step-squelch-ui/`. Earlier arrow/logo traces remain under `arrows-*`.

