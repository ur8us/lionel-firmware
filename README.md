# Lionel standalone receiver

<p align="center">
  <img src="images/lionel-transparent.png" alt="Lionel SDR receiver with its antenna and touchscreen display" width="520">
</p>

Rust firmware for the Lionel CMX918 add-on on a Waveshare RP2350-Touch-LCD-3.49. Core 0 handles analog reception, USB and the display. Core 1 runs the digital decoders. In FT8 Extra, core 0 also searches for weak signals in the time left between receiver tasks. The firmware links the full 520 KiB of shared SRAM, including bounded queues and a core-1 stack when decoders are enabled. The PC interface provides USB CDC CAT and 12 kHz, 16-bit mono recording. The private DRM audio build temporarily disconnects both USB functions during programme playback and restores them on exit. The local speaker uses 12 kHz in narrowband modes and 48 kHz in WFM.

[Lionel hardware repository — receiver schematic, PCB layout and Waveshare module modifications](https://github.com/ur8us/cmx918-lionel)

Once the Lionel add-on is installed and wired as shown in the hardware repository, the memory requirements are as follows.

- **Internal SRAM only.** The standard build supports LSB, USB, CW, AM including synchronous AM, narrow FM, and broadcast FM. FT8, FT4, FT2, WSPR, FST4W-120, JS8 Normal, MT63, SITOR-B/NAVTEX, Pinneberg RTTY, DCF/EFR and ALS162 time signals, RDS, DMR, dPMR, and FreeDV 700D and 1600 also run without an added memory chip.
- **Added 8 MiB PSRAM.** The standard firmware includes DRM Mode B (medium wave and shortwave) and Mode E (VHF). The DRM menus appear when the receiver detects 8 MiB PSRAM at startup. The optional DMR callsign and talkgroup directory also needs PSRAM and the directory files on a microSD card. DMR voice and numeric IDs work in internal SRAM. [DRM reception details](#drm-b-shortwave)

**PSRAM is optional for FT8.** Both Normal and Deep decoding work in internal SRAM. Deep uses a packed waveform and a shorter search deadline in SRAM. With 8 MiB PSRAM, Deep can keep a 16-bit waveform for subtracting decoded signals and buffer the next slot’s incoming audio while it spends more time searching for weak signals in the previous slot. Extra is the default for new settings. With PSRAM it adds a second search on core 0. A receiver with internal SRAM uses the core 1 Deep search when Extra is selected. All three settings use 15-second FT8 slots. [FT8 decoder details](#ft8-ft4-and-ft2)

**Public UF2.** The downloadable firmware omits DRM audio decoding and Journaline. To use either feature, follow the [local build instructions](#building-locally-with-drm-audio-and-journaline) and flash the UF2 you build.

## USB Drive

Connect Lionel to a computer and select **More → USB Drive** to mount the receiver’s microSD card as a writable removable drive. The standard build supports USB Drive with internal SRAM. Reception, decoding, speaker audio and the USB audio and CAT interfaces pause while the computer has the card. Eject the drive on the computer, then tap **Exit** on Lionel to resume reception.

### Files to copy onto the card

| File in the card root | What Lionel reads |
| --- | --- |
| `DMRID.BIN` | RadioID directory mapping numeric **DMR radio IDs** to callsigns. Lionel uses it for the source ID and for the destination ID of a private call. |
| `DMRTG.BIN` | BrandMeister directory mapping numeric **DMR talkgroup IDs** to group names. |
| `DRMSchedule.ini` | Optional DRM broadcast schedule in Dream’s INI format. Lionel reads it when you first open the schedule or scanner after startup. [DRM schedule instructions](#drm-stations-and-reception-log) |

To prepare the DMR directories, download a RadioID `user.csv` export and BrandMeister talkgroup JSON, then run `python3 scripts/import_dmr_directory.py user.csv talkgroups.json /path/to/mounted/card` on the computer. Eject the drive, exit USB Drive, and restart Lionel to load the tables. Directory lookup requires 8 MiB of detected PSRAM. DMR voice decoding and numeric IDs work with internal SRAM. [RadioID personal export](https://radioid.net/database/dumps) · [BrandMeister groups API](https://api.brandmeister.network/v2/talkgroup)

### Files Lionel writes

With a FAT16 or FAT32 card and 8 MiB PSRAM, Lionel automatically writes the following during DRM reception.

- **Received content.** Lionel saves complete MOT objects such as slideshow images, HTML and accompanying files. Local builds with Journaline support also save pages as UTF-8 text. The archive uses `DRM/<service-label>_<service-id>/<YYYY-MM-DD>/<HHMM[SS]Z>_<content-id>_<filename>`. A MOT trigger timestamp takes precedence over broadcast UTC. Without either timestamp, files go into `undated`. Lionel deduplicates received objects and shows **SD SAVED** after the first successful write for the current reception.
- **Reception logs.** Lionel logs initial lock once it has decoded service information, writes a sample every 60 seconds while locked, and records loss of lock. It appends these entries to `DRM/Reception/YYYY-MM-DD.csv`, or to `DRM/Reception/undated.csv` when the station supplies no UTC date. Entries include the tuned frequency, DRM mode, service ID and name, and reception measurements.

Receiver settings and DRM favorites are stored in the receiver’s internal flash.

## Decoders

Open **More → Decoders** to select a digital mode. The DCF and Pinneberg entries each offer a station picker. RDS is also accessible directly from More. The standard build enables the DRM menus when it detects 8 MiB PSRAM. FreeDV is included in the standard receiver build.

Core 1 waits for an event when no decoder is active. FT8, FT4, WSPR, MT63 and the digital voice decoders use the same decoder workspace in turn. FreeDV takes its Codec 2 heap and audio buffers from that workspace on entry. DMR borrows its speech queue there too. DRM allocates its PSRAM capture ring per session and lends unused fast SRAM back to the next mode after outstanding allocations are released. On boards with the SD archive enabled, the card worker retains its own DMA buffer across modes.

The [source inventory](#license-and-source-references) links the upstream projects and notices. Generated waveforms check whether Lionel can read a known message. Comparisons against other receivers identify the recording and give the result for each decoder.

FT8, FT4, FT2, WSPR, FST4W-120 and JS8 Normal display a progress bar for the current UTC slot in both orientations. The bar returns to the start at the next slot boundary. The signed time (for example, **+0.3s**) is the mean arrival offset of decoded transmissions relative to the expected waveform start on Lionel’s UTC clock. Positive means late. With three or more transmissions Lionel drops at least the earliest and latest, trimming 10% at each end for larger groups. On FT8, FT4 and FT2 the large count resets to **+0** when the search starts, increases with each unique decoded message and holds the final count until the next search. The other timed decoders show the last completed slot. The smaller label, for example (max.18), shows the best single-slot count since opening this decoder. An empty slot shows zero and leaves the time blank.

### FT8, FT4 and FT2

FT8, FT4 and FT2 share kgoba’s C decoder **ft8_lib** at `9fec6ca` (MIT) and its KISS FFT backend (BSD-3-Clause). Rust handles UTC timing, audio delivery, workspace allocation and display. All three search 0–3 kHz in 12 ksample/s USB or LSB audio before the listening filter. **FT8** uses 15-second slots and adds layered LDPC, retries ordered by bit reliability, interference compensation and drift tracking. Its optional Deep processing refines timing and frequency, uses recent callsigns, and subtracts verified transmissions for up to three further searches. On PSRAM-equipped receivers, Deep retains a 16-bit residual. A separate buffer holds up to 16 seconds of incoming audio, including the next slot’s one second of pre-roll. Deep hands off to the next slot by 11.4 seconds into it. With the larger buffer, Extra adjusts its search time to the UTC slot boundary so it can process the next slot’s buffered audio. The SRAM-only path uses a packed waveform and a shorter search deadline. **FT4** uses 7.5-second slots, refines timing and phase across all four synchronization groups, and supports ARRL RTTY Roundup exchanges. **FT2** adapts the FT4 coding and search to 3.75-second slots and 288 samples per symbol at 12 kHz. Decodium’s GPLv3 transmitter supplied the FT2 test waveform. [FT8/FT4/FT2 source and provenance](firmware/vendor/ft8/README.md) · [Rust interface](firmware/src/lionel_ft8.rs) · [FT4 test waveform](firmware/tests/data/ft4-k1abc.wav) · [FT2 test waveform](firmware/tests/data/ft2-roundup.wav) · [Decodium transmitter](https://github.com/iu8lmc/Decodium-3.0-Shannon/tree/master/lib/ft2)

On the FT8 screen, open **Settings** and tap the depth button to cycle through **Normal**, **Deep** and **Extra**. The receiver saves the selection. In Extra, core 0 starts subtracting confirmed signals as core 1 finds them. Both cores then search the cleaned audio. Core 0 uses a grid shifted by 40 ms and 1.5625 Hz, full-resolution audio for coherent retries, and up to three bit flips in its ordered-statistics search.

**FT8 tests.** The comparison uses 75 off-air slots recorded on 3.573 MHz USB. Each distinct message text counts once per slot, with base tones from 200 to 2,953 Hz. All configurations used the same source recordings for each slot.

The three Lionel rows use the decoder with carrier refinement, replayed on the 288 MHz RP2350 with 8 MiB PSRAM, the receiver, display and USB running.  On the RP2350, Lionel Deep and Extra stop searching in time to process the next FT8 slot while reception and USB audio continue. The PC replay has no slot deadline, so it can finish more retries on weak signals. PC search times were measured on an 11th-generation Intel Core i5-1135G7 running Ubuntu Linux 24.04.3 LTS.

The table is sorted by the PC total column.

| Decoder | 1 Dec (21 slots) | 2 Dec (12 slots) | 5 Dec (42 slots) | RP2350 total (75 slots) | PC total (75 slots) | Mean search time on RP2350 | Mean search time on PC |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| JTDX 2.2.159 SWL | 721 | 368 | 951 | — | **2,040** | — | 7.118 s |
| JTDX 2.2.159 · 3 cycles, low thresholds, 3 threads  | 708 | 371 | 958 | — | **2,037** | — | 3.106 s |
| WSJT-X 3.0.2 Deep | 692 | 360 | 947 | — | **1,999** | — | 3.003 s |
| Lionel Extra | 698 | 341 | 877 | **1,916** | **1,966** | 13.72 s | 0.138 s |
| WSJT-X 3.0.2 Normal | 647 | 362 | 900 | — | **1,909** | — | 1.357 s |
| JTDX 2.2.159 real-time | 652 | 346 | 866 | — | **1,864** | — | 0.594 s |
| Lionel Deep | 662 | 305 | 776 | **1,743** (prior build) | **1,804** | 10.37 s | 0.125 s |
| WSJT-X 3.0.2 Fast | 575 | 296 | 761 | — | **1,632** | — | 0.720 s |
| Lionel Normal | 409 | 196 | 504 | **1,109** | **1,109** | 0.71 s | 0.011 s |
| Upstream `ft8_lib` (PC reference) | 388 | 180 | 476 | — | **1,044** | — | 0.014 s |

![FT8 decodes vs. processing time](images/ft8-decodes-vs-processing-time.svg)

#### FT4 comparison — 155 slots

| Decoder | Local (31 slots) | Twente (79 slots) | Contest (1 slot) | Synthetic (32 slots) | 20 weak stations (4 slots) | 30 weak stations (4 slots) | 40 weak stations (4 slots) | Total | Mean time | Maximum |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| ft8_lib | 3 | 127 | 7 | 95 | 37 | 33 | 41 | 343 | 11 ms | 19 ms |
| OnAir-SDR | 2 | 141 | 13 | 107 | 36 | 28 | 35 | 362 | 62 ms | 161 ms |
| WSJT-X Deep | 8 | 183 | 16 | 173 | 65 | 86 | 108 | 639 | 161 ms | 1,007 ms |
| JTDX Deep SWL | 7 | 194 | 16 | 164 | 66 | 87 | 105 | 639 | 761 ms | 1,847 ms |
| **Lionel PC** | **12** | **205** | **16** | **174** | **64** | **99** | **125** | **695** | 24 ms | 55 ms |
| **Lionel RP2350 (standalone replay)** | **12** | **205** | **16** | **174** | **64** | **99** | **124** | **694** | **1,435 ms** | **3,783 ms** |
| **Lionel RP2350 (full receiver)** | **12** | **205** | **16** | **174** | **64** | **99** | **124** | **694** | **2,416 ms** | **6,037 ms** |

### WSPR

Original Lionel Rust receiver (MIT). It implements the WSPR sync vector, deinterleaving, convolutional-code recovery and message unpacking. WSJT-X (GPL-3.0-or-later) provided protocol parameters and the external `wsprsim` test vector. [Receiver and reference-slot test](firmware/src/lionel_wspr.rs)

WSPR uses USB and a valid UTC clock. Tune the dial so the WSPR signals fall near 1,500 Hz in the audio passband. It analyzes two-minute WSPR slots and displays callsign, locator and transmitted power where present. Unresolved hashed calls are displayed as the hexadecimal hash. FT4 and WSPR borrow the same workspace as FT8.

#### WSPR messages decoded from 10-minute Twente recordings on 20 December 2026

| Decoder | 630 m · 17:30 UTC | 630 m · 18:28 UTC | 160 m · 18:28 UTC | Total (15 slots) |
| --- | ---: | ---: | ---: | ---: |
| **Lionel on RP2350** | **7** | **14** | **5** | **26** |
| Lionel on PC | 7 | 14 | 5 | 26 |
| JTDX 2.2.159 Deep | 7 | 14 | 5 | 26 |
| WSJT-X 3.0.2 Deep | 6 | 14 | 5 | 25 |
| SDRoxide | 6 | 13 | 5 | 24 |
| OnAir-SDR | 5 | 11 | 5 | 21 |

### FST4W-120

Original Lionel Rust receiver (MIT). It uses the FST4W sync words, CRC and LDPC parity-check data from the WSJT-X protocol implementation (GPL-3.0-or-later, parity data at `967c85a`). The streaming spectral search and error-correction implementation run on core 1. [Receiver and WSJT-X test vector](firmware/src/lionel_fst4w.rs) · [Parity-check source](https://github.com/WSJTX/wsjtx/blob/967c85a6119110788b0df3782cf796485b2cee14/lib/fst4/ldpc_240_74_parity.f90)

FST4W-120 uses USB, a valid UTC clock, and 120-second slots. Its 2190 m and 630 m USB dial presets are 136.000 kHz and 474.200 kHz. Core 1 searches the 400–600 Hz and 1,400–1,600 Hz audio windows during the same slot. At the 474.200 kHz USB dial setting their centers are 474.700 and 475.700 kHz. The two searches share about 206 KiB of reusable decoder memory plus a 24,000-byte audio history. Both windows work in internal SRAM.

#### FST4W-120 messages decoded from synthetic signals

| Decoder | Single station (48) | Synthetic signals over Twente recordings (15) | Four simultaneous stations (40) | Total (103) |
| --- | ---: | ---: | ---: | ---: |
| **Lionel on RP2350** | **44** | **14** | **40** | **98 (95.1%)** |
| Lionel on PC | 44 | 14 | 40 | 98 (95.1%) |
| WSJT-X 2.7 Deep | 45 | 14 | 40 | 99 (96.1%) |
| WSJT-X 3.0.2 Deep | 45 | 14 | 40 | 99 (96.1%) |

### JS8 Normal

Lionel’s Rust frame decoder uses the shared ft8_lib C acquisition path (MIT, KISS FFT BSD-3-Clause), JS8Call 2.3.2-devel protocol tables from `a7ff1be` (GPL-3.0-or-later), and optionally that revision’s compressed-text dictionary. Lionel implements frame formatting and multi-slot text assembly. [Receiver and reference vectors](firmware/src/lionel_js8.rs) · [Imported tables](firmware/src/third_party/js8call/tables.rs)

**JS8 Normal** uses USB and a valid UTC clock. It handles 15-second slots, reads structured frames and Huffman text, and assembles compatible fragments in adjacent slots near the same audio frequency. The settings picker offers HF and 6 m USB presets. A build with the optional JSC dictionary also reads compressed words. Other JS8 speeds require different timing and sync patterns. [JS8Call guide](https://js8call.com/JS8Call-improved/d6/d14/md_docs_2user__guide_2JS8Call__User__Guide.html)

The JS8Call reference encoder supplied the Huffman frame for `HELLO VIA JS8` and the optional dictionary frame for `E T`.

### MT63

Original Lionel Rust receiver (MIT). Fldigi MT63 (GPL-3.0-or-later) supplied the protocol reference and test transmissions. The fixture generator revision is unrecorded. Lionel measures differential phase on 64 carriers and scores deinterleaved Walsh codewords across timing and frequency hypotheses. [Receiver and waveform tests](firmware/src/lionel_mt63.rs)

**More → Decoders → More → More → MT63** displays decoded 7-bit text as it arrives. Tune USB for HF, or use narrow FM for an FM net. In **Settings**, choose 500, 1000 or 2000 Hz and tap **INT SHORT / INT LONG** to match the sender. Width and interleave are saved automatically. The default is 1000 Hz, long interleave. Align the lowest audio carrier at 500 Hz. For 2000 Hz MT63 in SSB, a 3 kHz listening filter passes the full signal. Initial lock takes several seconds while the receiver fills the interleaver. **Settings → Bands** offers 13 USB dial presets from 160 m through 10 m. These are published activity spots, so net schedules and fine tuning still matter. Selecting a preset keeps the antenna input and leaves the new frequency tuned on exit. [Fldigi MT63 setup](https://www.w1hkj.org/FldigiHelp/mt63_configuration_page.html) · [North Fulton Amateur Radio League frequencies](https://nfarl.org/pdf/Digitial_Mode_Frequencies_v2.pdf) · [CISAR Abruzzo digital frequencies](https://www.cisarabruzzo.org/band_plan_digitale_.html)

Core 1 borrows 107,136 bytes of internal SRAM during MT63 reception and releases the workspace on exit. A RAM-only benchmark on Lionel's RP2350B at 150 MHz decoded the complete fldigi message in all six bandwidth/interleave combinations. Average core-1 processing time was about 2.2% at 500 Hz, 4.0% at 1000 Hz and 7.6% at 2000 Hz. These are isolated decoder measurements using recorded audio.

### SITOR-B / NAVTEX

Original Lionel Rust receiver (MIT). Fldigi’s NAVTEX implementation at `61b97f4` (GPL-3.0-or-later) was a reference for the CCIR 476 alphabet and phasing. Lionel implements its own streaming tone detection, synchronization and character recovery. A generated test damages the primary copy of a character and checks recovery from the delayed copy and recognition of the end marker. A comparative off-air character-error rate is unavailable. [Receiver and test](firmware/src/lionel_sitor.rs)

**SITOR-B** uses 100-baud, 170 Hz-shift audio with CCIR 476 letters and figures. It acquires after the SITOR-B phasing sequence and uses the delayed character copy to recover damaged codewords. The decoder shows recent text and counters. In the SITOR-B **Settings** picker, the 490, 518 and 4209.5 kHz NAVTEX labels are nominal RF centers. The actual USB dial settings are 488.500, 516.500 and 4208.000 kHz so the tones fall around 1.5 kHz in audio. The dial and antenna stay selected on exit. [NAVTEX and SITOR-B](https://www.w1hkj.org/FldigiHelp/navtex_and_sitorb_page.html)

### Pinneberg weather RTTY

Original Lionel Rust ITA2 decoder (MIT). DDH47, DDK2, DDH7, DDK9, DDH9 and DDH8 are six station presets for the same decoder. Generated weather text decoded at both supported shifts and with reversed tones. Off-air text accuracy against a reference decoder remains unmeasured. [Receiver and test](firmware/src/lionel_rtty.rs)

Pinneberg displays live ITA2 weather text. Its 50-baud station presets are 147.3 kHz with an 85 Hz shift, and 4583, 7646, 10100.8, 11039 and 14467.3 kHz with a 450 Hz shift. The Pinneberg and DCF screens provide speaker volume buttons and restore the previous frequency and mode on exit. The current RF input selection is retained. They use internal SRAM. [DWD transmission schedule](https://www.dwd.de/DE/derdwd/it/_functions/Teasergroup/sendeplan_rtty.pdf?__blob=publicationFile&v=2)

### CW Visual

Open **More… → Decoders → CW Visual**. The receiver enters CW at the current dial frequency and keeps the selected antenna. Core 0 analyzes the CMX918 I/Q stream, and core 1 tracks and decodes up to 12 keyed carriers across 0–3 kHz. The speaker and USB recording both carry that full audio band while CW Visual is open. Ordinary CW listening uses the selected CW filter. Each station has its own Morse timing estimate and 96-character history. The decoder borrows internal SRAM while open and works without external PSRAM. Back restores the previous reception mode.

Landscape places word-wrapped text above each carrier and scrolls older lines upward. Portrait puts new characters at the right of each carrier’s row. A leader line points to the measured frequency when adjacent stations need extra room. The small spectrum strip shows received energy even before a station has sent enough Morse to identify. The decoder is original Lionel Rust code under MIT and uses the receiver’s existing FFT.

### DCF77

Original Lionel Rust decoder (MIT). It measures AM pulse widths at 77.5 kHz before audio DC removal, validates the time bits and parity, and converts civil time to UTC. The tests recover a synthetic two-minute envelope and cover parity and UTC day rollover. Live RTC synchronization accuracy against a reference clock remains unmeasured. [Receiver and tests](firmware/src/lionel_dcf77.rs)

Tap the station name or frequency in DCF to choose DCF77 (77.5 kHz), DCF49 (129.1 kHz), HGA22 (135.6 kHz), DCF39 (139 kHz), ALS162 (162 kHz) or e-Czas (225 kHz). The DCF screen preserves the selected RF input, including Auto. DCF77 and ALS162 require two consecutive valid minute messages before setting the RTC to UTC. The three EFR stations use 340 Hz FSK and require consistent time telegrams. e-Czas opens an AM monitor without RTC sync. [PTB EFR bulletin](https://www.ptb.de/cms/fileadmin/internet/fachabteilungen/abteilung_4/4.4_zeit_und_frequenz/4.42/time_bulletins/efr/PTB_EFR_Bulletins.pdf) · [ALS162](https://syrte.obspm.fr/spip/en/services/ref-temps/article/mise-a-disposition-du-temps-legal-par-le-signal-als162.html) · [e-Czas Radio](https://e-czas.gum.gov.pl/e-czas-radio/)

### DCF39, DCF49 and HGA22 (EFR)

These three stations use the same original Lionel Rust EFR decoder (MIT). It recovers 200-baud FSK, validates FT1.2 telegram framing and checksums, and recognizes civil-time telegrams. For weak signals, it tests several bit timings in parallel. The RTC update requires consistent time telegrams. [Receiver, recorded telegram and generated FSK tests](firmware/src/lionel_dcf39.rs)

### ALS162

Original Lionel Rust phase-code receiver (MIT). It extracts timing pulses from the DC-coupled FM discriminator at 162 kHz and feeds the minute/calendar validator used by DCF77. The synthetic test recovers time in discriminator offset and noise. On-air RTC accuracy remains unverified. [Phase recovery](firmware/src/lionel_als162.rs) · [ALS162 minute test](firmware/src/lionel_dcf77.rs)

### e-Czas 225 kHz

This DCF-menu preset selects the AM monitor. Lionel has no e-Czas time-code decoder, imported library or RTC synchronization result for this entry. [Station selection](firmware/src/lionel_decoder.rs)

### RDS / RBDS

Original Lionel Rust decoder (MIT). It recovers biphase symbols from the WFM multiplex with parallel timing hypotheses, checks block syndromes and assembles programme fields. [Receiver and group tests](firmware/src/lionel_rds.rs)

The WFM home screen runs RDS on core 1 in internal SRAM. **STEREO** lights when the 19 kHz pilot is present, and **RDS** lights when valid groups are arriving. Once all four name segments arrive, the station name appears above a smaller frequency readout. **TP** identifies a traffic programme, **TA** marks a current traffic announcement, and **CT** appears after the first valid clock group of this reception, even with Autoset off. Changing frequency or mode, or opening **More...**, starts a fresh reception. Home shows the large frequency and **RDS...** while it searches again.

RDS applies a matched biphase filter to the 57 kHz subcarrier before audio filtering and de-emphasis. The six pages show programme identity, name and European and US programme type, RadioText, Alternative Frequencies, traffic and clock fields, the latest raw group, and group statistics. The operating frequency and page number remain visible. PS and RadioText use the basic RDS character set from [IEC 62106-4](https://webstore.iec.ch/en/publication/60312). The AF page shows the advertised list size, received VHF frequencies and latest two AF codes. Tap a frequency to tune to it.

**Settings → Time → Autoset** defaults to On and automatically saves your choice. While listening to WFM on the home screen or viewing RDS, two consecutive UTC minutes from the same programme, each with four clean checkwords, qualify an update. Lionel timestamps the end of the received clock group using the I/Q capture position. It compensates for filtering and queue delay and aligns the RTC’s first tick to broadcast UTC. The supported DCF and ALS162 decoders sync while open. DRM B and E can sync from consistent service-description time messages while decoding a station. The RDS clock page displays the received time and offset. Manual Time settings and USB CAT can set the clock in either Autoset state.


### DMR

Lionel’s Rust burst framing, slot selection and error correction follow ETSI TS 102 361-1. Lionel code is MIT. Clear speech uses **mbelib 1.3.0** `9a04ed5` and the DMR voice-bit interleave from **DSD** `59423fa` (both ISC). The vocoder remains C. Lionel supplies per-call state, bounded cosine interpolation and 8-to-12 kHz speech conversion. [Voice source notices](firmware/src/third_party/mbelib/README.md) · [Framing and slot tests](firmware/tests/lionel_dmr.rs)

Tune to the DMR repeater output or handheld transmit frequency and open **More → Decoders → DMR**. The screen shows the colour code, activity, source ID, talkgroup or destination ID, and burst count. Tap **Slot 1 / Slot 2** to switch the displayed slot and audio. Repeater downlinks and direct TDMA use both numbered slots. Mobile bursts whose sync has no slot number appear as **MOBILE** on Slot 1. The decoder plays clear AMBE+2 voice on the selected slot and supplies 12 kHz mono audio to the speaker and USB recording. Back restores the previous reception mode and retains the prior tuning. DMR uses internal SRAM and is included in full receiver builds. Krvavec **S55DKV** uses **438.475 MHz** as its output. [Slovenian DMR network](https://dmr.s5net.si/) · [ETSI TS 102 361-1](https://www.etsi.org/deliver/etsi_ts/102300_102399/10236101/02.06.01_60/ts_10236101v020601p.pdf)

Load the optional ID and talkgroup directories to display callsigns and group names alongside numeric DMR IDs. [Files to copy onto the card](#files-to-copy-onto-the-card)

A shielded Pluto two-slot test received both programmed source IDs and talkgroups. Only the selected slot supplied audio, with 37 slot-1 frames before switching and 118 slot-2 frames afterward. A separate ten-minute Krvavec monitor at 438.475 MHz logged zero valid bursts. A paired on-air comparison with DSD or a commercial radio is unavailable.

### dPMR

Original Lionel Rust receiver (MIT), built from ETSI TS 102 490 and TS 102 658. It decodes traffic-channel signalling. Tests cover late entry, both polarities, recovery from the repeated header and rejection of invalid CRCs or mismatched ID halves. A comparison with independently recorded dPMR calls is unavailable. [Receiver](firmware/src/lionel_dpmr.rs) · [Signalling tests](firmware/tests/lionel_dpmr.rs)

**dPMR** is on the third Decoders page. It switches to NFM on the current frequency and antenna. The screen shows lock, the count of CRC-valid signalling blocks, header type or frame number, source and destination IDs, traffic type, and the received channel code when available. It supports late entry into a call. This is a signalling monitor without dPMR speech playback. [ETSI TS 102 490](https://www.etsi.org/deliver/etsi_ts/102400_102499/102490/01.09.01_60/ts_102490v010901p.pdf) · [ETSI TS 102 658](https://www.etsi.org/deliver/etsi_ts/102600_102699/102658/02.06.01_60/ts_102658v020601p.pdf)

### FreeDV 700D

The modem and speech codec are the upstream **Codec 2 1.2.0** C implementation, revision `310777b` (LGPL-2.1). Lionel’s Rust integration adapts sample rates, borrows a session heap and routes decoded speech to the receiver outputs. A Cortex-M33 QEMU replay of reference-modulated speech reported 60 locked processing intervals and 102,566 output samples counted by the bench. This isolated codec test does not measure on-air sensitivity. [Rust integration and speech replay](firmware/src/lionel_freedv.rs)

**FreeDV** is beside dPMR on the third Decoders page. It opens in 700D. Tap **Mode** to switch between 700D and 1600. It keeps the selected sideband, or temporarily selects USB when entered from another mode. Both decoders keep the dial and antenna and restore the original receiver mode on exit. FreeDV shows lock, SNR and decoded speech frames. The decoder resamples to the modem's 8 ksps and returns 12 ksps speech to both the speaker and USB. Core 1 borrows the decoder workspace and frees it on exit. The voice modes work without external PSRAM. [Codec 2 FreeDV API](https://github.com/drowe67/codec2/blob/310777b1c6f1af0bc7c72f5b32f80f6fd9136962/README_freedv.md)

### FreeDV 1600

Uses the 1600 modem and speech path in the same upstream **Codec 2 1.2.0** C revision `310777b` (LGPL-2.1), with Lionel’s Rust audio and session management. Select **Mode** in the FreeDV window. The corresponding Cortex-M33 QEMU speech replay reported 485 locked processing intervals and 104,318 output samples counted by the bench. The two modem modes process different frame sizes. No paired weak-signal or speech-quality comparison with desktop FreeDV is recorded. [Codec 2 source](https://github.com/drowe67/codec2/tree/310777b1c6f1af0bc7c72f5b32f80f6fd9136962) · [Session integration](firmware/src/lionel_freedv_runtime.rs)

### DRM A (medium wave)

Clean audio frames per service from the same 46.34 s wideband I/Q recording. Each decoder received the two multiplexes separately at 48 ksps. Lionel ran in real time on the RP2350 at 288 MHz.

| Frequency (kHz) | Audio service | Codec | Lionel on RP2350 | OnAir-SDR 5.6 | DecDRM 0.7.1 |
| ---: | --- | --- | ---: | ---: | ---: |
| 1368 | NEWS ON AIR | AAC | 535 | 535 | 535 |
| 1368 | RAGHAM | AAC | 535 | 535 | 535 |
| 1368 | VIVIDH BHARATI | AAC | 535 | 535 | 535 |
| 810 | AIR FM Rainbow | xHE-AAC | 405 | 405 | 371 |
| 810 | AIR News 24x7 | xHE-AAC | 404 | 404 | 369 |
| **Total** |  |  | **2,414** | **2,414** | **2,345** |

### DRM B (shortwave)

The RF, multiplex and Journaline code derives from **DecDRM** `7ab4895` (GPL-2.0-or-later). Upstream was already Rust. Lionel adapted it for `no_std` with allocation, single precision, a mixed-radix FFT and bounded MCU workspaces. Core 1 handles RF and multiplex decoding.

#### DRM decoder comparison

Each cell gives the number of clean audio frames and the percentage of recorded time they cover. Concealed frames are excluded. Lionel on the PC used the firmware frontend and FDK audio path. Dream used the sdroxide port with FAAD2. A dash indicates an unmeasured result.

| Recording (UTC) | Lionel on RP2350 | Lionel on PC | Dream 2.2 | Desktop DecDRM 0.7.1 | OnAir-SDR 5.6 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 2 Dec 19:21, 6.110 MHz, Tiganesti | 1,435 (63.8%) | 1,435 (63.8%) | 1,441 (64.0%) | 1,391 (61.8%) | 1,382 (61.4%) |
| 2 Dec 19:24, 6.040 MHz, TDF DRM | 1,060 (47.1%) | 1,060 (47.1%) | 909 (40.4%) | 1,024 (45.5%) | 811 (36.0%) |
| 4 Dec 19:05, 5.955 MHz, Saftica | 6,194 (82.6%) | 6,194 (82.6%) | 5,982 (79.8%) | 6,139 (81.9%) | 6,021 (80.3%) |
| 4 Dec 19:10, 6.110 MHz, Tiganesti | 3,687 (98.3%) | 3,687 (98.3%) | 3,704 (98.8%) | 3,649 (97.3%) | 3,597 (95.9%) |
| 4 Dec 21:38, 5.960 MHz, TDF DRM | 2,161 (96.0%) | 2,161 (96.0%) | 2,174 (96.6%) | 2,164 (96.2%) | 2,147 (95.4%) |
| 5 Dec 08:06, 17.770 MHz, CNR-1 (Tokyo KiwiSDR) | 3,655 (97.5%) | 3,655 (97.5%) | 3,701 (98.7%) | 3,715 (99.1%) | 3,715 (99.1%) |
| 5 Dec 08:07, 17.700 MHz, CHINA DRM TEST (Škofja Loka KiwiSDR, Mode A) | 2,140 (91.3%) | 2,140 (91.3%) | Crash | 2,265 (96.6%) | 2,131 (90.9%) |
| 2 Dec 19:24, 6.040 MHz, TDF DRM · 44 s excerpt | 248 (45.1%) | 248 (45.1%) | — | 246 (44.7%) | 199 (36.2%) |

During the Saftica replay on Lionel’s RP2350 at 288 MHz (Mix audio output), core 1 spent **62.6%** of its time on radio and multiplex decoding. Core 0 spent **37.3%** of its time on AAC audio decoding.

### DRM E (VHF / DRM+)

Lionel’s Rust Mode E receiver implements timing, carrier acquisition and equalization at 120 ksps and uses the GPL-2.0-or-later DecDRM core `7ab4895` for shared DSP, forward error correction and multiplex handling. Audio uses the same optional FDK AAC `716f439` under the Fraunhofer license. SDRangel’s GPL-3.0-or-later DRM modem at `7b4fb8f` served as a desktop FAC comparator. [Mode E receiver](firmware/src/lionel_drm_mode_e.rs)

#### DRM+ decoder comparison

Each receiver acquired the signal from the start of the recording. Counts show CRC-valid Fast Access Channel (FAC) and Service Description Channel (SDC) blocks, followed by Main Service Channel (MSC) frames or nonempty qt-drmplus MSC callbacks. The van Katwijk test measured FAC and SDC only. Lionel and OnAir-SDR used 120 ksps I/Q. The other desktop receivers used 192 ksps. The full-length RP2350, van Katwijk and British test results come from earlier runs. [Comedy Radio recording](https://www.radioscanner.ru/forum/topic38832.html) · [British test signal](https://sstv.org.uk/docs/drm/modes/e/)

| Recording | Lionel on RP2350 (earlier replay) | Lionel on PC | OpenDigitalRadio qt-drmplus | J. van Katwijk drmplus | OnAir-SDR 5.6 | Lionel PC local repairs |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Comedy Radio · 185.568 s · xHE-AAC | 1,851 / 388 / 1,838 | 1,850 / 462 / 1,838 | 1,854 / 463 / 0 | 1,853 / 463 | 1,852 / 455 / 1,843 | 44,658 |
| Magnifico, Pegica · 60 s · AAC | 599 / 149 / 586 | 599 / 149 / 587 | 595 / 148 / 0 | 597 / 149 | 592 / 148 / 583 | 0 |
| British MOT image test card · 24 s · data only | 239 / 59 / 226 | 239 / 59 / 226 | 238 / 59 / 235 | 237 / 59 | 236 / 59 / 227 | 0 |
| [EuropaPlus multiplex · 95.700 MHz · 24.054 s](https://github.com/Opendigitalradio/qt-drmplus/files/3922609/Recording_IQ_SPb_95700KHz.zip) | 239 / 60 / 226 | 239 / 60 / 226 | 235 / 58 / 0 | 238 / 59 | 239 / 60 / 229 | 394 |
| [EuropaPlus multiplex · 95.475 MHz · 31.193 s](https://github.com/Opendigitalradio/qt-drmplus/files/3916828/Recording_IQ_SPb_95475KHz.zip) | 309 / 77 / 299 | 309 / 77 / 299 | 281 / 70 / 0 | 0 / 0 | 8 / 0 / 0<br>310 / 77 / 301 (+630 ppm) | 2,086 |


#### DRM+ clean audio frames

The dB values give the ratio of recorded signal power to added noise power.

| Recording | Lionel on RP2350 | Lionel on PC | [OnAir-SDR 5.6](https://github.com/adswill/OnAir-SDR/releases/tag/v5.6) |
| --- | ---: | ---: | ---: |
| Comedy Radio · 185.568 s | 4,325 | 4,325 | 4,320 |
| Magnifico · 60 s | 1,475 | 1,475 | 1,422 |
| EuropaPlus 95.700 MHz · 24.054 s | 431 | 431 | 427 |
| EuropaPlus 95.475 MHz · 31.193 s | 558 | 558 | 0<br>558 (+630 ppm) |
| Comedy Radio · 18 s | 397 | 397 | 392 |
| Comedy Radio · 18 s · 12 dB | 393 | 397 | 392 |
| Comedy Radio · 15 s · 12 dB | 323 | 326 | 322 |
| Magnifico · 15 s · 8 dB | 350 | 350 | 344 |

#### Real-time playback and RP2350 resources

The RP2350B ran at **288 MHz** with **8 MiB external PSRAM**, the DRM screen active and the local FDK audio build. The CMX918 paced the recorded I/Q in real time. CPU percentages cover the full recording, including work queued at the end. Core 0 capture includes the replay-buffer read and FFT. Core 0 audio excludes capture interrupts. The full-length results and PSRAM peaks come from earlier benchmarks.

| Recording | Audio units played | Audio sent to speaker | Core 0 capture + FFT | Core 0 audio | Core 1 radio + multiplex | Peak observed PSRAM | Local repairs completed |
|---|---:|---:|---:|---:|---:|---:|---:|
| Comedy Radio · 18 s | 379 | 16.17 s | 16.21% | 39.05% | 67.39% | — | — |
| Comedy Radio · 18 s · 12 dB | 362 | 15.45 s | 16.34% | 36.02% | 83.39% | — | — |
| Comedy Radio · 185.568 s | 4,307 | 183.77 s | 15.35% | 38.76% | 76.44% | 4.52 MiB | 44,733 |
| Magnifico · 60 s | 1,465 | 58.60 s | 13.40% | 36.60% | 38.02% | 4.21 MiB | 0 |
| British test card · 24 s | 0 | Data only | 12.4% | 0.0% | 20.5% | 3.77 MiB | 0 |

In the full-length Comedy Radio replay, 39,576 short windows and 5,157 longer windows repaired 3,572 codewords. Another 28 codewords needed the full decoder. The RP2350 spent 15.119 s in the local routine. On Magnifico the routine checked 14 codewords in 22.6 ms and accepted all 14 without correcting a window.

Mode E spreads each payload frame over six 100 ms transmissions. Lionel keeps six partially assembled frames in one PSRAM chip. For example, cells 0, 6 and 12 in one incoming block belong to the same buffer. Lionel writes them into adjacent locations. The old layout scattered these writes. Keeping nearby cells together improves memory locality, and computing the bit destinations when the multiplex changes removes a 7,460-entry, 16-bit index table (14,920 bytes). [ETSI fixed interleaving, §5.3.3](https://www.etsi.org/deliver/etsi_TS/102300_102399/102349/04.02.01_60/ts_102349v040201p.pdf#page=19)

The demapper looks up the distances for each quantized I/Q value. If all received signs form a valid codeword, Lionel accepts it immediately. Otherwise it uses the reliability of the individual bits for error correction.

For a localized error, Lionel tries a 24-step Viterbi search first. It accepts a repair when it joins the verified prefix and the rest of the original window has zero additional cost. Otherwise it retries the original 72-step window and retains the full-codeword fallback.

Both audio recordings played in real time with zero I/Q gaps, audio queue drops or speaker underruns during reception. Compared with the preceding firmware, the compressed-audio checksums and all 2,205,184 Comedy Radio and 703,200 Magnifico speaker samples matched on the RP2350. The host replay also matched every frame and audio sample across the three full recordings and six excerpts with added noise. [Recording replay tests](firmware/tests/lionel_drm_replay.rs)

### DRM Journaline

With Journaline enabled at build time, both DRM modes use the Journaline NML code adapted from DecDRM `7ab4895`. Lionel adds page navigation during audio playback and saves received text to microSD. [Data modules](firmware/src/third_party/decdrm-core/src/drm_data) · [Files Lionel writes](#files-lionel-writes)

A Mode B fixture from the DecDRM transmitter delivered 260 HE-AAC access units and decoded PCM while Lionel opened a compressed Journaline article. The replay checks the linked headline and article text while the audio decoder continues to produce output. [Journaline replay test](firmware/tests/lionel_drm_replay.rs)

### DRM Multimedia Object Transfer (MOT)

Lionel’s Rust object assembler (MIT) consumes data groups from the DecDRM `7ab4895` core (GPL-2.0-or-later). It assembles slides, HTML and associated files from MOT segments and directories, deduplicates completed objects, and sends them to the microSD writer. [MOT receiver and tests](firmware/src/lionel_drm_archive.rs)

Tests cover reordered segments, compressed website directories, GZIP validation and recovery of a complete JPEG from a recorded carousel. A separate FAT-image test checks saved files. A comparative object-recovery rate against Dream is unavailable. [Recording test](firmware/tests/lionel_drm_replay.rs) · [Card test](firmware/tests/lionel_drm_sd.rs)

## Codec 2 and the JS8 dictionary

The standard firmware build links Codec 2 revision `310777b1c6f1af0bc7c72f5b32f80f6fd9136962` for FreeDV. The build script downloads and verifies the pinned source archive on first use and builds it with [the Cortex-M33 toolchain file](scripts/codec2-cortex-m33.cmake). It caches the archive and the static library under `artifacts/bench-deps/`. For a fully offline build, reuse the cache or provide the pinned archive at `artifacts/bench-deps/codec2.tar.gz`. To link a prebuilt Cortex-M33 static library, set `LIONEL_CODEC2_LIB_DIR` to the directory containing `libcodec2.a`. A direct Cargo build can select `freedv` and supply the same library path.

Set `LIONEL_JS8_SOURCE` to a checkout of JS8Call revision `a7ff1be0b389d287fdc56e2ea0d06962aa68127d` to include the optional compressed-text dictionary. This adds a `-js8` suffix to the artifact directory. See [Licenses](#license-and-source-references) for distribution terms.

## Synchronous AM

**Synchronous AM** is selected by repeatedly tapping the active AM button in the Mode screen. The cycle is AM, SAM, SAM-L and SAM-R. The selection persists, and the AM tuning step, filters and CAT mode remain shared. The receiver blends back to envelope audio when the carrier loop loses lock.

## Digital-mode frequency presets

On the FT8, FT4, WSPR or FST4W-120 decoder screen, open **Settings** and select a USB dial preset. The picker starts near the current band. A selection returns to the decoder with the selected RF input preserved. A manual LF, HF or VHF choice stays fixed across bands. Auto routes by frequency when explicitly selected. The dial frequency and USB mode stay selected when you leave the decoder and follow normal autosave.

The presets use [WSJT-X working frequencies](https://github.com/WSJTX/wsjtx/blob/master/models/FrequencyList.cpp) and the [WSPR Live band list](https://wspr.live/#bands-table). The WSPR 2190 m USB dial is 0.136000 MHz, with signals near 0.1375 MHz. The 11 m community presets are FT8 at 27.265 and 27.045 MHz and experimental FT4 at 27.045 MHz. The FT8 list also includes an experimental 8 m entry at 40.680 MHz. [WSJT-CB frequency defaults](https://github.com/vash909/WSJT-CB#2-11mcb-band-ui-modes-and-default-frequencies) · [G3XBM 8 m reports](https://g3xbm-qrp.blogspot.com/2022/05/)

## DRM stations and reception log

Open **More → More… → DRM Schedule** to browse by UTC start time. Lionel reads `DRMSchedule.ini` from the root of the microSD card on the first visit to the schedule or scanner and caches the parsed entries in PSRAM for that boot. The file uses Dream’s human-readable INI format. Lionel uses the built-in schedule if the file is absent or unreadable. Use **SW / MW / All** and **Prev / Next** to browse the frequency, broadcaster, site and UTC window. Tap a row to tune and open DRM. [DRM Reception Project downloads](https://www.drmrx.org/drmschedules/)

Run `python3 scripts/update_drm_schedule.py --ini /path/to/SD/DRMSchedule.ini` to refresh the card. Restart Lionel after editing or replacing the file. The loader accepts UTF-8 files up to 96 KiB and 256 valid rows. Run the updater without options to refresh the built-in snapshot before rebuilding.

**More → More… → HF Scan / MF Scan** checks favorite frequencies first, then scheduled transmissions active at the receiver’s UTC time. **HF Scan** covers 3 MHz up to 30 MHz and **MF Scan** covers 300 kHz up to 3 MHz, excluding each upper boundary. Each scan checks a frequency once and uses received DRM signaling to confirm a hit. It displays the count, frequency and service name. Tap a result as soon as it appears to end the scan, tune the station and open DRM. **Back** cancels the scan and restores the previous tuning. A scan that finishes also restores the previous tuning. With an unset RTC, the scan checks favorites.

**ON NOW** marks broadcasts scheduled at the receiver’s UTC time. With only the time of day set, daily entries are eligible. Day-specific entries use the RTC calendar. Set it from a time-signal decoder or run `./scripts/set_lionel_utc.sh` with USB CAT available. The script uses the computer’s UTC date and time and verifies the receiver’s clock. It accepts `--port` for a specific CAT port and `--read` to query the clock.

Run `./scripts/screenshot.sh` to capture the current Lionel screen over USB CAT. Each run prints the path to a new UTC-stamped PNG in the gitignored `screenshots/` directory, in the orientation shown on the receiver. The script requires Python 3, pyserial and Pillow. Use `--port /dev/ttyACM0` to select a receiver explicitly. On Linux, WSJT-X can stay connected to the same CAT port. The script waits for a pause in CAT polling and retries interrupted captures. If CAT traffic leaves no gap long enough for a full frame, it reports an error.

Run `./scripts/scan_hf_drm.sh` from the PC with Lionel at **Home**, connected over USB, and a microSD card inserted. It requires 8 MiB PSRAM and Python with pyserial. The script checks the active shortwave entries from the DRM Reception Project and prints detections and save counts with UTC timestamps. It waits up to 10 seconds for lock and stays on each detected station for 180 seconds by default so its Journaline and MOT files can arrive. Lionel writes the files directly to its microSD under `DRM/`. Press **Ctrl-C** to stop and restore reception at the original dial. Touching the receiver or losing the CAT connection also ends unattended capture.

Use `--schedule /path/to/DRMSchedule.ini` for an offline schedule, or repeat `--frequency KHZ` to scan a specific list of frequencies. Use `--dwell-seconds` to give slower file carousels more time.

## License and source references

Lionel uses MIT and GPL licensing at the component level. The original Lionel work and bundled MIT libraries remain available under their respective MIT grants. GPL libraries, imported GPL material and modifications to those components retain their applicable GPL terms. BSD-3-Clause, ISC, LGPL and other licenses may also apply. [Lionel MIT license](LICENSES/MIT.txt)

**The combined Lionel program is distributed under GNU GPL version 3 or later.** GPLv3 is covered by the DecDRM grant of GPLv2 or later and is the minimum version for the imported JS8Call and WSJT-X material. Keep the applicable copyright and license notices and provide the corresponding source for distributed binaries as required by the GPL. [GPLv3 text](firmware/src/third_party/COPYING) · [GNU compatibility guidance](https://www.gnu.org/licenses/license-compatibility.html)

The bundled non-MIT sources are under `firmware/src/third_party/`. DecDRM retains its upstream GPLv2 text and or-later grant. KISS FFT, mbelib and the DSD interleave table retain their separate notices. Externally supplied libraries and generated data also follow their upstream terms. [Directory and license map](firmware/src/third_party/README.md)

### Building locally with DRM audio and Journaline

Run the commands from the Lionel repository root with Rust, Python 3, CMake, the Arm GNU toolchain and `picotool` available. The default `python3 scripts/build_firmware.py` writes the public image to `artifacts/lionel.uf2` with DRM audio and Journaline disabled. It retains DRM service information and MOT reception.

For **Journaline alone**, run `LIONEL_DRM_JOURNALINE=1 python3 scripts/build_firmware.py` and flash `artifacts/drm-receive-journaline/lionel.uf2`.

For **DRM audio and Journaline**, build the pinned FDK AAC library with CMake and the Arm GNU toolchain, then build Lionel with both options enabled.

```sh
fdk_source="$PWD/artifacts/local-fdk-aac"
fdk_build="$PWD/artifacts/local-fdk-aac-arm"
mkdir -p artifacts
git clone https://github.com/mstorsjo/fdk-aac.git "$fdk_source"
git -C "$fdk_source" checkout 716f4394641d53f0d79c9ddac3fa93b03a49f278
git -C "$fdk_source" apply "$PWD/scripts/patches/fdk-mode-e-speaker.patch"
cmake -S "$fdk_source" -B "$fdk_build" \
  -DCMAKE_TOOLCHAIN_FILE="$PWD/scripts/drm-fdk-cortex-m33.cmake" \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=OFF
cmake --build "$fdk_build" --target fdk-aac
LIONEL_DRM=audio LIONEL_DRM_JOURNALINE=1 \
  LIONEL_FDK_SOURCE="$fdk_source" LIONEL_FDK_LIB_DIR="$fdk_build" \
  python3 scripts/build_firmware.py
```

Flash `artifacts/drm-audio-journaline/lionel.uf2`. For **DRM audio alone**, omit `LIONEL_DRM_JOURNALINE=1` to build `artifacts/drm-audio/lionel.uf2`. Keep the FDK-linked image for private use under the applicable license terms. [FDK AAC notice](https://github.com/mstorsjo/fdk-aac/blob/716f4394641d53f0d79c9ddac3fa93b03a49f278/NOTICE) · [FFmpeg’s FDK compatibility notes](https://www.ffmpeg.org/ffmpeg-all.html#libfdk_005faac)

### Upstream components

| Upstream source | License | Use in this project |
| --- | --- | --- |
| [Astra918 SDR baseline](https://github.com/ur8us/astra918sdr/tree/e5a57c6567c7bafc61432833f06eb6ac8157a14e) | MIT | Imported firmware and host code. See the original notices in the [MIT notice](LICENSES/MIT.txt). |
| [CMX918 Audio/CAT](https://github.com/ur8us/cmx918audiocat/tree/5e4d7d90f644ec4878718b9e1bc59baa2c9b070e) | MIT | CMX918 tuning logic in [chip.rs](firmware/src/chip.rs). Its notice is in the [MIT notice](LICENSES/MIT.txt). |
| [Waveshare RP2350-Touch-LCD-3.49 C examples](https://www.waveshare.com/wiki/RP2350-Touch-LCD-3.49) | MIT terms in the LCD, QSPI and touch examples | Panel initialization and board interface behavior. See the [Waveshare notice](LICENSES/Waveshare-MIT.txt). The board schematic and the RTC and IMU examples were also consulted for wiring and register behavior. |
| [ES8311 register datasheet](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32s2/_static/esp32-s2-kaluga-1/datasheet/Audio_ES8311.pdf) and [ESP-ADF ES8311 source](https://github.com/espressif/esp-adf/blob/8d74459b090ed19df061c81a2f90b7755cea69d9/components/esp_codec_dev/device/es8311/es8311.c) | Manufacturer datasheet and Apache-2.0 reference driver | Referenced for codec settings in Lionel's Rust driver. The older Espressif demo in the Waveshare download has an Espressif-only use condition. Lionel's Rust codec setup uses the documented register fields, and its [I²S program](firmware/src/speaker.rs) uses the [I²S bus specification](https://www.nxp.com/docs/en/user-manual/UM11732.pdf). |
| [mbelib](https://github.com/szechyjs/mbelib/tree/9a04ed5c78176a9965f3d43f7aa1b1f5330e771f) and [DSD](https://github.com/szechyjs/dsd/blob/59423fa46be8b41ef0bd2f3d2b45590600be29f0/include/dmr_const.h) | ISC | AMBE+2 synthesis and DMR voice bit interleave. See [vendor provenance](firmware/src/third_party/mbelib/README.md). The DMR receive framing and FEC are implemented in Rust from ETSI TS 102 361-1. |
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
| [Codec 2](https://github.com/drowe67/codec2/tree/310777b1c6f1af0bc7c72f5b32f80f6fd9136962) | LGPL-2.1 | Statically linked FreeDV modem and speech codec. See its [license](https://github.com/drowe67/codec2/blob/310777b1c6f1af0bc7c72f5b32f80f6fd9136962/COPYING) and provide applicable relinking materials for redistribution. |
| [Fldigi MT63](https://github.com/w1hkj/fldigi/tree/master/src/mt63) | GPL-3.0-or-later | External reference for the protocol and independent test transmitter. Lionel implements its streaming decoder in Rust. The short and long I/Q test fixtures are signed 8-bit, 2 ksps complex envelopes of fldigi transmissions. |
| [Fldigi NAVTEX](https://github.com/w1hkj/fldigi/blob/61b97f4133c488063f3de1795c894d22d5032e8a/src/navtex/navtex.cxx) | GPL-3.0-or-later | Reference for CCIR 476 symbol assignments and SITOR-B phasing, with a separately implemented Rust receiver. |
| [SDRangel DRM modem](https://github.com/f4exb/sdrangel/tree/7b4fb8f04857bf4ec1c319ca90d8af5f0d2a98a7/modemdrm) | GPL-3.0-or-later | External desktop comparator for DRM+ FAC on recorded I/Q. |
| [Hamlib](https://github.com/Hamlib/Hamlib/blob/master/LICENSE) | LGPL-2.1-or-later library, GPL utilities | External CAT interoperability testing with `rigctl`. |

The ft8_lib LDPC code also cites mathematical references for its hyperbolic approximations. The links are to the [Lambert continued fraction article](https://varietyofsound.wordpress.com/2011/02/14/efficient-tanh-computation-using-lamberts-continued-fraction/), [Wolfram ArcTanh formula](https://functions.wolfram.com/ElementaryFunctions/ArcTanh/10/0001/), [Mathr rational approximation](https://mathr.co.uk/blog/2017-09-06_approximating_hyperbolic_tangent.html) and [Math Stack Exchange derivation](https://math.stackexchange.com/a/446411). The vendored implementation retains the ft8_lib MIT notice.

The [Cargo dependency inventory](DEPENDENCIES.md) lists the source archive and declared license for every registry package in [Cargo.lock](Cargo.lock), including Embassy, HALs, graphics, embedded runtime, desktop and test dependencies.

A desktop binary with statically linked libusb also needs the materials required by LGPL 2.1 §6, including a way for recipients to relink with a modified libusb. [LGPL 2.1 §6](https://www.gnu.org/licenses/old-licenses/lgpl-2.1.html#SEC6)

The local DRM research used [DecDRM](https://github.com/CasualArclamp/DecDRM/tree/7ab4895f4c757bb70038442fce96e737a7963111) (GPL-2.0-or-later), [FAAD2](https://github.com/knik0/faad2/blob/a335040022e14ff9b6c54bbd459590d4c7edffe8/COPYING) (GPL-2.0-or-later for the tested code) and [FDK AAC](https://github.com/mstorsjo/fdk-aac/blob/716f4394641d53f0d79c9ddac3fa93b03a49f278/NOTICE) (Fraunhofer FDK AAC Software License). The standard build includes the adapted DecDRM radio and multiplex code. Journaline and the separately supplied FDK AAC library are enabled in local builds as described above. FAAD2 was used in research. Research archives and build outputs sit under the ignored `artifacts/` directory.
