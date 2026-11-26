# Lionel search, touch, display and power follow-up — 23 November 2026

The basic receiver image uses internal SRAM only, without PSRAM or core-1 reception work. This report describes the changes and limited bench verification; it is not full hardware qualification.

## Touch failure found in the physical trace

The AXS report `2b820200 4a493c00 4010f941 369d4b4a ...` contains two report slots: one active contact and one retained lift-off event. The old parser classified every two-slot report as two active fingers, cancelling the captured button and blocking it until a later complete release. This matches the observed outline followed by no activation.

The parser now examines every six-byte contact record and skips lifted entries. One active contact remains a single finger regardless of retained lift entries; all lifted entries mean release. Two genuinely active contacts still cancel the gesture. Regressions use the actual captured packet, both slot orders, and successive More/Settings navigation. Coordinate rotation and hitboxes remain unchanged.

The post-fix physical trace recorded repeated press/release screen transitions, including Home and the frequency keypad, without the false multi-touch cancellations. WFM Home updates in that trace were about 82–83 ms including transfer, with no I/Q/LCD faults, touch errors/queue drops or speaker DMA/PIO stalls in that 50-second observation. The user's assessment of all menus after a complete search remains pending.

## More sensitive, non-wrapping WFM search

- Input-meter threshold reduced from 5 to 2.
- FM noise variance limit relaxed from 150 to 450 milli-units.
- Carrier-centering limit relaxed from ±320 to ±750 milli-units.
- Two settled, locked measurements remain required; zero input and excessive noise are still rejected. Diagnostic logs now include frequency, level, noise, centering and lock state for each decision.
- Standard FM searches stop at 108.000 MHz upward or 87.500 MHz downward. OIRT retains its 65.800–74.000 MHz search band and stops at its corresponding edge. Neither wraps.
- Starting just beyond an edge, for example after the initial manual tuning step, clamps to that edge rather than jumping to the opposite end. Starting at an edge leaves SEARCH inactive when no next channel exists.
- The fixed search/tuning grid remains 50 kHz. Synthetic FM/noise and complete-band boundary checks pass; real-station acquisition at these revised thresholds still needs user confirmation.

## Main-screen drawing

The landscape MHz label now follows the last frequency digit with an approximately eight-pixel gap. Tuning symbols use geometric rectangles rather than small text glyphs: plus is 56×44 pixels in the 112×88 landscape button and 37×32 in the 75×64 portrait button; minus uses the same horizontal span. Colors follow the selected theme. Existing full-frame/strip and partial-paint comparisons cover all rotations. The rendered preview is `artifacts/bench-2026-11-23/search-fix/home.png`.

## Battery shutdown and USB standby

A long power-key press requests a controlled stop. Control stops search and decoders, capture and speaker DMA; mutes the codec/CMX918; saves pending receiver settings; and acknowledges standby. Only then does the power task drive GP39 low to release the battery latch. The initial held power-on key is ignored until its first release, and a held key causes only one transition.

On battery power, releasing the key removes the remaining battery feed. With USB power connected, the board's existing USB supply path keeps VSYS alive, and the display holds the landscape Lionel logo. Audio stays off, including USB audio, which returns silence while READY is false. Removing USB then removes the remaining supply without requiring unreliable USB host/configuration detection. A fresh power-key press re-latches the battery and resumes reception; CAT power queries return PS0 while in standby. Touch does not wake the logo screen.

The board test simulated the GP38 input through its documented GPIO input override. A temporary GP39 output override kept physical power available for this test, allowing the actual firmware's SIO latch state to be checked safely even on battery. It was removed after wake:

| Observation | Running | Standby | Awake again |
| --- | --- | --- | --- |
| Capture running | 1 | 0 | 1 |
| Speaker rate | 48,000 | 0 | 48,000 |
| Speaker idle | 0 | 1 | 0 |
| Display page | Home | Lionel splash | Home |
| Battery-latch output | High | Low | High |
| Receiver fault | 0 | 0 | 0 |

The guarded test verified the key timer, complete stop, logo, latch-release command and resume. Actual unplugging of USB to remove physical power remains a user hardware check. All temporary GPIO overrides were restored, with the receiver awake and its battery latch high. See `search-fix/power-bench.log`.

## Validation

Basic library: 261 passed, one ignored. Default workspace library: 271 passed, one ignored, plus workspace integration/host checks. Four packaging tests passed, and firmware upload verification passed. Existing flash autosave can still interrupt ordinary reception; this change performs the shutdown save after audio has intentionally stopped and does not claim gapless live autosave. Intermittent native USB enumeration remains a separate qualification item; the standby power behavior does not depend on enumeration.
