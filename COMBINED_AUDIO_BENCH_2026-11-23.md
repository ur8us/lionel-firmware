# Combined Audio controls and uninterrupted-listening follow-up

23 November 2026. This supersedes the Audio layout and live-autosave behavior described in earlier reports.

## Requested layout

Audio now displays both controls together. Volume uses the large upper slider. The lower zone has Squelch On/Off at the left, the live relative I/Q indicator at the upper right, and its 0–100% threshold slider below that indicator. The live bar spans the same endpoints as the threshold slider and has no percentage label. Off retains the threshold, greys its slider and ignores drag edits. The live meter remains active. The portrait screen retains the same left-switch/right-slider grouping. Both controls share the existing transactional settings path. Each of the six analog modes has its own threshold and enable state. Non-FM demodulators now use a smoothed I/Q power gate with hysteresis and a short gain ramp. Decoder auxiliary data remains upstream of this speaker/USB gating. CW pitch remains available under More → Settings → More → CW Pitch. The duplicate mode name after the antenna label is removed; the Mode button still shows it.

## Touch investigation

The before-change live RTT trace recorded many transitions to Multiple while a contact was captured, particularly around Audio and Squelch. The old Tracker cancelled these and blocked further movement until a complete lift or new down event. Extra retained/active report slots can therefore reproduce the reported visible press followed by no action.

The hardware input path now has a stateful single-finger reader. It tracks the contact ID, follows it if report slots reorder, ignores other active slots while tracking movement, and recognizes the primary lift even if another stale contact remains active. A newly reported down can recover a missed previous lift. Repeated polling of a down record produces movement, not repeated menu activations. Report errors retain ownership until recovery; repeated invalid replies reset acquisition rather than leaving a permanent captured button.

IRQ edges remain the prompt wake source. A bounded polling fallback runs at 20 ms while a primary contact exists and 80 ms otherwise, so lost edges do not prevent release detection. Identical fresh down events are not discarded by event coalescing. Unit tests exercise reordered slots, extra contacts, primary lift with stale other contacts, repeated polling and a new down after a missed lift.

## Audio investigation and persistence tradeoff

The before trace showed spontaneous FIR/receiver reconfiguration after edits, without a requested mode change. The storage handler explicitly stopped the DSP engine and speaker, erased/programmed flash, then reapplied the entire RF path. The five-second autosave made these gaps a scheduled consequence of ordinary control use. Speaker underrun counters also rose during that trace.

Ordinary live reception no longer starts flash commits. Both the panel scheduler and the storage owner reject background commits while capture/audio is active. The controlled power-button shutdown path already deliberately silences audio and automatically saves the latest settings before releasing the battery latch. It continues to do so, including USB-powered logo standby. No manual Save control is introduced. Direct removal of all power can lose pending changes; this policy does not promise immediate nonvolatile durability during gapless reception. Normal commanded mode changes still require a receive-path transition.

The local speaker FIFO increases from 2048 to 4096 samples, and its target reserve increases from 8 to 20 ms. Its two existing DMA banks remain 16 ms each. This adds 4096 SRAM bytes and 12 ms of target queue latency, providing headroom against occasional control/interrupt jitter without changing USB audio rate or using core 1. It cannot compensate for deliberate RF shutdown, which is why autosave scheduling had to change.

## Validation

Offline workspace library: 288 passed, one ignored, plus all integration and host suites. Basic receiver library: 278 passed, one ignored. Four packaging checks passed. Native views were inspected in both orientations, and full/strip repaint comparisons passed for all screens. Device build passed, using only internal SRAM with the full framebuffer and core 1 parked.

The first 2 MHz upload failed during erase; a complete retry at 1 MHz succeeded and was verified. All subsequent final uploads at 1 MHz succeeded. Final logs: `artifacts/bench-2026-11-23/search-fix/combined-*`; views: `artifacts/bench-2026-11-23/combined-ui/`.

## Final keypad and per-mode persistence updates

Landscape frequency-entry columns are 1/2, 3/4, 5/6, 7/8, 9/0, backspace/dot. The left column contains Cancel at the top and a separate Enter button beneath it, whose text, entered value and MHz are vertically stacked. Portrait keeps the standard numeric rows, with action-coordinate translation updated to the common key IDs. Key rendering, hit-testing, press feedback and host input share the same visual/canonical mapping. Mode-selection text uses the same 20×40 doubled font.

The six thresholds and enable bits are saved in a CRC-protected LNV6 extension: byte 59 is marker 0xA7, bytes 60–65 are thresholds in mode order, and byte 66 holds six enable bits. The legacy active threshold/enable fields are still emitted. Older records without the marker migrate the former global threshold to NFM and WFM; non-FM modes start open with zero threshold. New-mode controls preserve all other mode values. Tests save distinct values and enable states for all six modes, reload the record, and revisit every mode.

Live polling showed uniform 0x36 replies during touch: these, like previously observed 0x16 replies, mean no fresh valid report. They are now ignored without cancelling finger ownership. They are counted separately as busy replies rather than valid presses or touch errors. Primary-ID and polling ownership remain intact across these replies. This corrects a defect found in the first polling trial before the final image.

The final main-screen button reads MORE... . The final indicator/threshold order is live indicator above and squelch slider below, both using identical horizontal endpoints and no numeric label on the live indicator. User-selectable threshold percentages remain displayed above the interactive slider. Native final renders are under `artifacts/bench-2026-11-23/final-ui/` and final verification logs use `search-fix/final-*`.

## Final running check

Final upload verification and reset passed. The packaged source hash matches the workspace. A 45-second lower-speed RTT observation captured repeated real keypad presses/releases and menu transitions. The touch report sometimes consisted entirely of 0x36; it was ignored as intended, with TOUCH_ERRORS=0 and TOUCH_DROPPED=0. Keypad frame traces during narrowband reception were typically about 21–23 ms rasterizing and 33–35 ms including transfer. This is a limited interaction trace, not a guarantee for every touch scenario.

After monitoring, a non-halting snapshot showed READY=1, CAPTURE_RUNNING=1, SPEAKER_PRIMED=1, speaker rate=12000, RX_FAULT=0, I/Q faults=0, LCD faults=0, IMU errors=0 and CFSR/HFSR=0. Separate queue reads showed speaker underruns=0 and USB queue underruns/overruns=0. One speaker DMA recovery and four pre-prime queue overflows appeared around a debugger connection/recovery interval and remained unchanged through subsequent keypad interaction. The initial high-speed RTT attachment lost SWD access; the lower-speed run completed. These observations do not establish uninterrupted playback under every WFM/UI load; extended WFM listening remains an operator qualification item.

Only intentional startup/recovery receive configurations appeared in the final trace; live periodic autosave is now guarded off. The image remains a basic internal-SRAM receiver with core 1 parked and no PSRAM dependency. `hardware_tested` remains false for full device qualification.

## Main-screen typography follow-up

The landscape bottom-row labels and values now use deterministic 15×30 cells, 1.5× the previous 10×20 font. Two-line controls and the single-line MORE... control share the same visible vertical text center (142.5 in the native preview); all labels and values fit their existing 128×60 buttons. MHz and the antenna label also use the 15×30 font in both layouts, with spacing adjusted to avoid overlap, including VHF. Portrait's vertically stacked menu rows retain their existing compact type, since they are not the landscape bottom row.

Landscape Cancel's touch height increases from 44 to 66 pixels, with its visible face growing from 42 to 64 pixels. Enter moves below it and retains separate title, frequency and MHz lines; hit-testing and press feedback follow the new boundaries. Frequency digits, mode-selection text and portrait keypad order remain as previously implemented.

Native previews: `artifacts/bench-2026-11-23/font-ui/`. Basic library: 278 passed, one ignored; default workspace library: 288 passed, one ignored, plus integration/host suites. Packaging checks and full/strip repaint comparisons passed. Logs use `search-fix/font-*`.

The typography image upload was verified, and its source hash matches the workspace. After reset, non-halting reads confirmed READY=1, capture and primed speaker active, RX/IQ/LCD faults=0 and core-0 CFSR/HFSR=0. This was a boot/reception check, not another full audio qualification.

## Approved main-screen implementation and touch sensitivity follow-up

The approved design is implemented in both native orientations and all five palettes. Landscape Ant HF starts at x=416, aligned with the decrease-frequency button; the clock moves right to leave room for Ant VHF. Portrait has centered Frequency and MHz labels, the signal meter directly below the tuning arrows, and Antenna: HF below that. Menu geometry, hit-testing and press feedback move together. Leading MHz zeros and digits below tuning precision dim; final Hz digits use two-thirds size. WFM's special 50/100 kHz emphasis follows the approved design. Second-line button values and active S-point/meter fills use the theme accent, while literal SIGNAL retains the foreground color. SQ appears beside volume when enabled. Actual DSP squelch-gate telemetry dims the signal label and meter while audio is gated.

Battery readings now average eight ADC conversions and use a smoothed, hysteretic four-bar estimate. A short full-charge settling hold reduces a misleading immediate drop after unplugging; sustained low voltage still reduces the bars and critical voltage bypasses the hold. No unmeasured charge/load discharge curves or calibrated state-of-charge percentage are claimed.

After the report of excessive touch sensitivity, contact-ID ownership was tightened: repeated DOWN reports after a busy gap cannot start another gesture while the primary finger remains active. A 35 ms stable press filter, 25 ms release debounce and two-pixel movement deadband reject brief brushes, release bounce and slider jitter. A movement exceeding 12 pixels during initial acquisition restarts press confirmation. Busy replies advance debounce timers without synthesizing a new gesture. Tests cover brush rejection, held DOWN replay, release bounce, dragging, and one physical hold not opening two menu screens. This supersedes the earlier description of fresh DOWN recovery while a primary is still present; an actual release is needed for a new activation.

Validation: basic library 284 passed, one ignored; workspace library 294 passed, one ignored, with all integration/host suites passing. Four packaging checks and diff whitespace checks passed. The offline device build passed. Native renders are under `artifacts/bench-2026-11-23/approved-ui/`; final build, test and upload logs use `search-fix/approved-touch-*`. Full physical touch-feel assessment remains an operator check.

The final touch-filter image was uploaded at 1 MHz, verified and reset. A 35-second RTT observation reported TOUCH_ERRORS=0 and TOUCH_DROPPED=0, no speaker/USB queue under- or overruns, and no DMA, I/Q or LCD faults. No physical touch gestures occurred during that observation, so it verifies idle stability rather than perceived touch sensitivity. A subsequent non-halting snapshot confirmed READY=1, capture running, speaker primed at 12 kHz, RX/IQ/LCD faults=0 and core-0 CFSR/HFSR=0. The packaged source hash matches the workspace.
