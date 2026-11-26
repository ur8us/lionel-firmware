# Autosave, touch and antenna controls — 23 November 2026

This supersedes the shutdown-only save policy in earlier reports. The target remains the basic receiver, internal SRAM, no PSRAM and core 1 parked.

## Behavior

All settings, including Auto rotation, save after five seconds without a settings change. The panel shows UNSAVED during that delay, SAVING during the background transaction and SAVED only after validated readback. A dedicated background flash owner permits radio and menu requests during a save. Power-button shutdown queues the latest settings and waits for the background save before releasing the latch.

Sixteen CRC/commit-protected record pairs share the existing two reserved 4 KiB sectors. Blank pairs are appended without erase. Reclamation erases only the sector that does not contain the newest validated record. Torn pairs are consumed rather than reused; old Lionel and Astra records are still recognized. Sequence wrap is retained. The applied settings and durable settings are published separately, so completion of an old save cannot replace a newer receiver edit.

The schematic specifies Puya PY25Q128HA; the assembled board reports JEDEC 85 20 18. Its program/erase suspend and resume commands permit XIP reads outside the affected page/sector. An SRAM-only routine gives each operation 200 µs active time before suspension, waits for BUSY to clear and the suspend-to-read latency, restores both QMI windows, and returns to normal work for at least 4 ms. The documented Puya progress requirement is at least 100 µs between suspends. IRQs are masked and core 1 parked only inside each short transaction; audio/capture/LCD DMA use SRAM. Firmware cache is flushed only when an operation finishes. The generated SRAM routine was audited: its only three calls are indirect calls to the resolved ROM connect/exit/cache functions. The live path is restricted to identified supported chips and the reserved settings addresses.

Sources: [Waveshare schematic](https://files.waveshare.com/wiki/RP2350-Touch-LCD-3.49/RP2350-Touch-LCD-3.49.pdf), [Puya PY25Q128HA V2.3, sections 5.4 and 10.41–10.43](https://www.puyasemi.com/download_path/%E6%95%B0%E6%8D%AE%E6%89%8B%E5%86%8C/Flash/PY25Q128HA_Datasheet_V2.3.pdf), and the pinned embassy-rp 0.10.0 flash/ROM implementation. Winbond W25Q128JV suspend/resume was also consulted for explicitly recognized replacement parts. No normal save stops/reconfigures the receiver.

## Touch and menus

The prior release debounce merged a new DOWN on another key with the previous contact if the new tap arrived within 25 ms of a reported release. It now finishes the old gesture and confirms the new one independently. Keypad digits commit at release with the latest valid position; a stale initial point cannot immediately insert a wrong digit. The 35 ms brush filter, same-position bounce rejection and two-pixel movement deadband remain. Physical feel and real controller report patterns still need operator verification; synthetic gestures do not prove the absence of every hardware touch failure.

More, Settings, choice pages, Back/status labels and Device Info use 15×30 text. Long menu labels wrap, and the full CPU serial uses two portrait lines. Portrait frequency entry includes MHz. Time is still UTC internally, while its menu label is TIME and its readout has no UTC suffix. De-emphasis now returns to Settings More, its actual parent, on Back or selection.

RF/IF uses two sliders with RF and IF Auto/Manual toggle buttons. Dragging a slider selects manual control. HF, VHF and LF each retain independent RF/IF codes and Auto flags, including automatic input routing. The shown dB values derive from the stored manual codes and CMX918 tables, not live AGC readback. LF RF gain drives its LNA and mixer together as before. LF Antenna, under Settings More, adds attenuation and the 0–4095 capacitor code; changing attenuation selects LF manual RF control. LF matching edits made while another input is selected are retained for LF. Register updates preserve I/Q capture, PLL and speaker state; restoring Manual writes the saved code even if AGC changed the register.

The CRC-covered LNV6 extension has marker 0xB3 at byte 67, three gain profiles at 68–76 (RF, IF, flags), LF attenuator at 77 and the little-endian capacitor code at 78–79. Older records migrate their shared HF/VHF gain and Auto flags to separate banks and use the previous LF gain. Defaults remain no LF attenuation (code 15) and capacitor code 0.

## Offline validation

Workspace firmware library: 301 passed, one ignored (external FST4W WAV fixture); basic receiver library: 291 passed, one ignored. All workspace integration and host suites passed. The new menu audit exercises 73 navigation/choice actions and return paths, slider endpoints, antenna isolation, LF settings persistence and quick 2/4 entry in all four physical orientations. It passes for both the default and basic-receiver builds. Raster equivalence checks include the new LF screen; native renders were inspected in landscape and portrait. Four packaging checks, device build, source-hash comparison and whitespace checks passed.

Tests and images: `artifacts/bench-2026-11-23/autosave/`. The first cooperative-save trial verified repeated saves and reclamation during narrowband reception. A subsequent WFM trial exposed one queue underrun when flushing the whole firmware cache after every slice, and its harness also tried to read a flash page while it was being programmed. The final implementation flushes cache only on completion, yields longer between slices, saves in a separate background task and uses completion telemetry before reading journal pages. Final running measurements follow below.

## Final hardware results

The final cooperative background implementation was uploaded and verified. Ten automatic commits during 98.3 MHz WFM reception advanced sequences 124–134, including journal sector reclamation. Normal saves completed about 5.4 seconds after the tested edit; reclamation completed about 8.4 seconds after the edit in that run. Each 200 µs active interval plus command/payload/suspend/restore overhead took at most 564 µs. Menu transitions into Color and back succeeded while STORAGE_BUSY was set, including during reclamation; the two-tap probe-driven check took about 0.49 seconds including its deliberate waits and SWD reads. Measured non-splash WFM menu frames in this run peaked at 203 ms, so this does not claim instantaneous drawing.

All ten saves retained READY=1, capture running, speaker primed at 48 kHz, RX/IQ/LCD faults=0, speaker DMA/PIO stalls=0 and CFSR/HFSR=0. The post-run queue counters showed zero speaker underruns/overruns and zero USB queue underruns/overruns. USB queue counters alone do not qualify a live PC recording session. The largest observed capture backlog was 946 samples against the 8192-sample ring.

A reset reloaded sequence 134 with Auto rotation. Probe-injected native taps then exercised the running keypad and RF/IF controls; a dump of the live SRAM framebuffer showed 24, and captures showed the new RF/IF and LF screens. These taps enter the panel gesture queue after the I2C report filter; the actual physical rapid-tap filter is covered by software report/gesture tests and still needs hands-on confirmation.

LF capacitor code 1024 was saved in sequence 136 and reloaded after reset. It was then restored to 0 and saved in sequence 137. The original manual gain presets and Auto flags were restored: HF and VHF RF=34/IF=31 with both Auto flags set, LF RF=15/IF=31 with both Auto flags set, LF attenuator=15. The final receiver is on Home, 98.3 MHz WFM, HF input, Auto rotation. Final post-reset reception and queue reads again had no faults or underruns.

Four capture-timing tests and the real Hamlib/desktop CAT exchange passed in addition to the library/menu/package checks. The Hamlib harness previously rejected any ?; reply, including the documented startup WFM width query that cannot encode 12000 in four digits. The harness now allows that startup width-query case only and continues to reject errors on other commands or after normal-filter selection; independent FA/MD/FW readback still requires 7.074 MHz LSB/2400 Hz.

Logs use `artifacts/bench-2026-11-23/autosave/final-*`, `lf-persistence-device.log` and `after-reset-state.json`. The final build manifest source hash matches the workspace. These checks validate this change and the tested WFM/NV/menu paths, not every physical RF or touch scenario; `hardware_tested` remains false for full receiver qualification.

The package was rebuilt after correcting the CAT test harness, then the final image was uploaded again. An independent probe comparison reported Verification successful. The final non-halting read confirmed sequence 137, Auto rotation, Home, READY=1, 48 kHz primed speaker, capture running, and RX/IQ/LCD/core-0 fault registers zero. Both speaker and USB queue under/overrun counters were zero after that reset.
