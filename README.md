# Lionel standalone receiver

Rust firmware for the Lionel CMX918 add-on on a Waveshare RP2350-Touch-LCD-3.49. Core 0 handles analog reception, and the standard build runs digital decoders on core 1. The firmware links the full 520 KiB of shared SRAM, including bounded queues and a core-1 stack when decoders are enabled. The PC interface provides USB CDC CAT and 12 kHz, 16-bit mono recording. CPU-intensive decoding modes such as DRM audio playback temporarily disconnect both USB functions and restore them when you leave the decoder. The local speaker uses 12 kHz in narrowband modes and 48 kHz in WFM.

[Lionel hardware repository — receiver schematic, PCB layout and Waveshare module modifications](https://github.com/ur8us/cmx918-lionel)

Once the Lionel add-on is installed and wired as shown in the hardware repository, the memory requirements are as follows.

- **Internal SRAM only.** The standard build supports LSB, USB, CW, AM including synchronous AM, narrow FM, and broadcast FM. FT8, FT4, FT2, WSPR, FST4W-120, JS8 Normal, MT63, SITOR-B/NAVTEX, Pinneberg RTTY, DCF/EFR and ALS162 time signals, RDS, DMR, dPMR, and FreeDV 700D and 1600 also run without an added memory chip.
- **Added 8 MiB PSRAM.** DRM Mode B (medium wave and shortwave) and Mode E (VHF) require a fitted chip that passes the startup check and a DRM-enabled build. The optional DMR callsign and talkgroup directory also needs PSRAM, the DRM/microSD build, and the directory files on a microSD card. DMR voice and numeric IDs work in internal SRAM. FT8 can use PSRAM for a longer audio history and more time for Deep searches. [PSRAM and DRM build details](#optional-drm-build)

## USB Drive

Connect Lionel to a computer and select **More → USB Drive** to mount the receiver’s microSD card as a writable removable drive. The standard build supports USB Drive with internal SRAM. Reception, decoding, speaker audio and the USB audio and CAT interfaces pause while the computer has the card. Eject the drive on the computer, then tap **Exit** on Lionel to resume reception.

### Files to copy onto the card

| File in the card root | What Lionel reads |
| --- | --- |
| `DMRID.BIN` | RadioID directory mapping numeric **DMR radio IDs** to callsigns. Lionel uses it for the source ID and for the destination ID of a private call. |
| `DMRTG.BIN` | BrandMeister directory mapping numeric **DMR talkgroup IDs** to group names. |
| `DRMSchedule.ini` | Optional DRM broadcast schedule in Dream’s INI format. Lionel reads it when you first open the schedule or scanner after startup. [DRM schedule instructions](#drm-stations-and-reception-log) |

To prepare the DMR directories, download a RadioID `user.csv` export and BrandMeister talkgroup JSON, then run `python3 scripts/import_dmr_directory.py user.csv talkgroups.json /path/to/mounted/card` on the computer. Eject the drive, exit USB Drive, and restart Lionel to load the tables. Directory lookup requires the DRM/microSD build and 8 MiB of detected PSRAM. DMR voice decoding and numeric IDs work with internal SRAM. [RadioID personal export](https://radioid.net/database/dumps) · [BrandMeister groups API](https://api.brandmeister.network/v2/talkgroup)

### Files Lionel writes

With a FAT16 or FAT32 card, a DRM/microSD build, and 8 MiB PSRAM, Lionel automatically writes the following during DRM reception.

- **Received content.** The `DRM/<service-label>_<service-id>/` folder contains Journaline text and complete MOT objects such as slideshow images, HTML pages and accompanying files. These go into a dated subfolder when a broadcast timestamp is available, or into `undated`. The decoder shows **SD SAVED** after the first successful archive write for the current reception. [DRM archive details](#drm-data-on-microsd)
- **Reception logs.** Lionel appends lock, periodic reception and loss-of-lock entries to `DRM/Reception/YYYY-MM-DD.csv`, or to `DRM/Reception/undated.csv` when the station supplies no UTC date. Entries include the tuned frequency, DRM mode, service ID and name, and reception measurements. [Reception log details](#drm-stations-and-reception-log)

Receiver settings and DRM favorites are stored in the receiver’s internal flash.

## Decoders

Open **More → Decoders** to select a digital mode. The DCF and Pinneberg entries each offer a station picker. RDS is also accessible directly from More. DRM reception requires a DRM build and detected 8 MiB PSRAM. FreeDV is included in the standard receiver build.

Core 1 waits for an event when no decoder is active. FT8, FT4, WSPR, MT63 and the digital voice decoders use the same decoder workspace in turn. FreeDV takes its Codec 2 heap and audio buffers from that workspace on entry. DMR borrows its speech queue there too. DRM allocates its PSRAM capture ring per session and lends unused fast SRAM back to the next mode after outstanding allocations are released. On boards with the SD archive enabled, the card worker retains its own DMA buffer across modes.

For code written in this project, the revision given below is the first Lionel commit containing the decoder file. For imported code it is the upstream revision. The [source inventory](#license-and-source-references) links the upstream projects and notices. Generated waveforms check whether Lionel can read a known message. Comparisons against other receivers identify the recording and give the result for each decoder.

FT8, FT4, FT2, WSPR, FST4W-120 and JS8 Normal display a progress bar for the current UTC slot in both orientations. The bar returns to the start at the next slot boundary.

### FT8, FT4 and FT2

FT8, FT4 and FT2 share kgoba’s C decoder **ft8_lib** at `9fec6ca` (MIT) and its KISS FFT backend (BSD-3-Clause). Rust handles UTC timing, audio delivery, workspace allocation and display. All three search 0–3 kHz in 12 ksample/s USB or LSB audio before the listening filter. **FT8** uses 15-second slots and adds layered LDPC, retries ordered by bit reliability, interference compensation and drift tracking. Its optional Deep processing refines timing and frequency, uses recent callsigns, and subtracts verified transmissions for up to three further searches. On PSRAM-equipped receivers, Deep retains a 16-bit residual, and a separate 13-second audio buffer covers the next slot’s one second of pre-roll and the 11.4-second handoff limit, with about 0.6 seconds to spare. The SRAM-only path uses a packed waveform and a shorter search deadline. **FT4** uses 7.5-second slots, refines timing and phase across all four synchronization groups, and supports ARRL RTTY Roundup exchanges. **FT2** adapts the FT4 coding and search to 3.75-second slots and 288 samples per symbol at 12 kHz. Decodium’s GPLv3 transmitter supplied the FT2 test waveform. [FT8/FT4/FT2 source and provenance](firmware/vendor/ft8/README.md) · [Rust interface](firmware/src/lionel_ft8.rs) · [FT4 test waveform](firmware/tests/data/ft4-k1abc.wav) · [FT2 test waveform](firmware/tests/data/ft2-roundup.wav) · [Decodium transmitter](https://github.com/iu8lmc/Decodium-3.0-Shannon/tree/master/lib/ft2)

**FT8 tests.** On identical 80 m recordings from 1–2 December 2026, Lionel Deep ran on RP2350B core 1 at 288 MHz with PSRAM. WSJT-X and JTDX ran on the PC. Counts are distinct decoded message texts per UTC slot, summed over the recording. Both PC results count base tones from 200 to 2,953 Hz. JTDX used SWL mode with three cycles (up to nine passes), four decoder threads, maximum wideband sensitivity and no operator or target callsign supplied. [JTDX decoder source](https://github.com/jtdx-project/jtdx/blob/2a0e2bea8c66c9ca94d2ea8034cf83a68cfa40eb/lib/ft8_decode.f90)

| Decoder | 1 Dec (21 slots) | 2 Dec (12 slots) | Total (33 slots) |
| --- | ---: | ---: | ---: |
| Lionel Deep | 648 | 303 | **951** |
| WSJT-X 3.0.2 Deep | 692 | 360 | **1,052** |
| JTDX 2.2.159 SWL | 721 | 368 | **1,089** |

### WSPR

Original Lionel Rust receiver (MIT), first in `0aed059`. It implements the WSPR sync vector, deinterleaving, convolutional-code recovery and message unpacking. WSJT-X (GPL-3.0-or-later) provided protocol parameters and the external `wsprsim` test vector. [Receiver and reference-slot test](firmware/src/lionel_wspr.rs)

WSPR uses USB and a valid UTC clock. Tune the dial so the WSPR signals fall near 1,500 Hz in the audio passband. It analyzes two-minute WSPR slots and displays callsign, locator and transmitted power where present. Unresolved hashed calls are displayed as the hexadecimal hash. FT4 and WSPR borrow the same workspace as FT8.

### FST4W-120

Original Lionel Rust receiver (MIT), first in `2593e55`. It uses the FST4W sync words, CRC and LDPC parity-check data from the WSJT-X protocol implementation (GPL-3.0-or-later, parity data at `967c85a`). The streaming spectral search and error-correction implementation run on core 1. [Receiver and WSJT-X test vector](firmware/src/lionel_fst4w.rs) · [Parity-check source](https://github.com/WSJTX/wsjtx/blob/967c85a6119110788b0df3782cf796485b2cee14/lib/fst4/ldpc_240_74_parity.f90)

FST4W-120 uses USB, a valid UTC clock, and 120-second slots. Its 2190 m and 630 m USB dial presets are 136.000 kHz and 474.200 kHz. Core 1 searches the 400–600 Hz and 1,400–1,600 Hz audio windows during the same slot. At the 474.200 kHz USB dial setting their centers are 474.700 and 475.700 kHz. The two searches share about 206 KiB of reusable decoder memory plus a 24,000-byte audio history. Both windows work in internal SRAM.

### JS8 Normal

Lionel’s Rust frame decoder first appeared in `2593e55`. It uses the shared ft8_lib C acquisition path (MIT, KISS FFT BSD-3-Clause), JS8Call 2.3.2-devel protocol tables from `a7ff1be` (GPL-3.0-or-later), and optionally that revision’s compressed-text dictionary. Lionel implements frame formatting and multi-slot text assembly. [Receiver and reference vectors](firmware/src/lionel_js8.rs) · [Imported tables](firmware/src/third_party/js8call/tables.rs)

**JS8 Normal** uses USB and a valid UTC clock. It handles 15-second slots, reads structured frames and Huffman text, and assembles compatible fragments in adjacent slots near the same audio frequency. The settings picker offers HF and 6 m USB presets. A build with the optional JSC dictionary also reads compressed words. Other JS8 speeds require different timing and sync patterns. [JS8Call guide](https://js8call.com/JS8Call-improved/d6/d14/md_docs_2user__guide_2JS8Call__User__Guide.html)

The JS8Call reference encoder supplied the Huffman frame for `HELLO VIA JS8` and the optional dictionary frame for `E T`.

### MT63

Original Lionel Rust receiver (MIT), first in `e1de1e3`. Fldigi MT63 (GPL-3.0-or-later) supplied the protocol reference and test transmissions. The fixture generator revision is unrecorded. Lionel measures differential phase on 64 carriers and scores deinterleaved Walsh codewords across timing and frequency hypotheses. [Receiver and waveform tests](firmware/src/lionel_mt63.rs)

**More → Decoders → More → More → MT63** displays decoded 7-bit text as it arrives. Tune USB for HF, or use narrow FM for an FM net. In **Settings**, choose 500, 1000 or 2000 Hz and tap **INT SHORT / INT LONG** to match the sender. Width and interleave are saved automatically. The default is 1000 Hz, long interleave. Align the lowest audio carrier at 500 Hz. For 2000 Hz MT63 in SSB, a 3 kHz listening filter passes the full signal. Initial lock takes several seconds while the receiver fills the interleaver. **Settings → Bands** offers 13 USB dial presets from 160 m through 10 m. These are published activity spots, so net schedules and fine tuning still matter. Selecting a preset keeps the antenna input and leaves the new frequency tuned on exit. [Fldigi MT63 setup](https://www.w1hkj.org/FldigiHelp/mt63_configuration_page.html) · [North Fulton Amateur Radio League frequencies](https://nfarl.org/pdf/Digitial_Mode_Frequencies_v2.pdf) · [CISAR Abruzzo digital frequencies](https://www.cisarabruzzo.org/band_plan_digitale_.html)

Core 1 borrows 107,136 bytes of internal SRAM during MT63 reception and releases the workspace on exit. A RAM-only benchmark on Lionel's RP2350B at 150 MHz decoded the complete fldigi message in all six bandwidth/interleave combinations. Average core-1 processing time was about 2.2% at 500 Hz, 4.0% at 1000 Hz and 7.6% at 2000 Hz. These are isolated decoder measurements using recorded audio.

### SITOR-B / NAVTEX

Original Lionel Rust receiver (MIT), first in `2593e55`. Fldigi’s NAVTEX implementation at `61b97f4` (GPL-3.0-or-later) was a reference for the CCIR 476 alphabet and phasing. Lionel implements its own streaming tone detection, synchronization and character recovery. A generated test damages the primary copy of a character and checks recovery from the delayed copy and recognition of the end marker. A comparative off-air character-error rate is unavailable. [Receiver and test](firmware/src/lionel_sitor.rs)

**SITOR-B** uses 100-baud, 170 Hz-shift audio with CCIR 476 letters and figures. It acquires after the SITOR-B phasing sequence and uses the delayed character copy to recover damaged codewords. The decoder shows recent text and counters. In the SITOR-B **Settings** picker, the 490, 518 and 4209.5 kHz NAVTEX labels are nominal RF centers. The actual USB dial settings are 488.500, 516.500 and 4208.000 kHz so the tones fall around 1.5 kHz in audio. The dial and antenna stay selected on exit. [NAVTEX and SITOR-B](https://www.w1hkj.org/FldigiHelp/navtex_and_sitorb_page.html)

### Pinneberg weather RTTY

Original Lionel Rust ITA2 decoder (MIT), first in `365e45a`. DDH47, DDK2, DDH7, DDK9, DDH9 and DDH8 are six station presets for the same decoder. Generated weather text decoded at both supported shifts and with reversed tones. Off-air text accuracy against a reference decoder remains unmeasured. [Receiver and test](firmware/src/lionel_rtty.rs)

Pinneberg displays live ITA2 weather text. Its 50-baud station presets are 147.3 kHz with an 85 Hz shift, and 4583, 7646, 10100.8, 11039 and 14467.3 kHz with a 450 Hz shift. The Pinneberg and DCF screens provide speaker volume buttons and restore the previous frequency and mode on exit. The current RF input selection is retained. They use internal SRAM. [DWD transmission schedule](https://www.dwd.de/DE/derdwd/it/_functions/Teasergroup/sendeplan_rtty.pdf?__blob=publicationFile&v=2)

### CW Visual

Open **More… → Decoders → CW Visual**. The receiver enters CW at the current dial frequency and keeps the selected antenna. Core 1 tracks up to six keyed carriers across 0–3 kHz of audio using the CMX918 I/Q stream before the listening filter. Each station has its own Morse timing estimate and 96-character history. The decoder borrows internal SRAM while open and works without external PSRAM. Back restores the previous reception mode.

Landscape places word-wrapped text above each carrier and scrolls older lines upward. Portrait puts new characters at the right of each carrier’s row. A leader line points to the measured frequency when adjacent stations need extra room. The small spectrum strip shows received energy even before a station has sent enough Morse to identify.

The decoder is original Lionel Rust code under MIT and uses the receiver’s existing FFT. On the first 100 seconds of the 3 March 2026 W1AW practice files, the desktop replay of the firmware decoder recovered the first 188 characters at 20 WPM and 284 at 30 WPM, matching the published text after normalizing spaces. The 7.036 MHz Italian off-air QSO also produced readable callsigns and Italian text, with spacing and character errors. To replay a file, convert it to 12 kHz mono signed little-endian PCM with FFmpeg, then run `cargo run --release -p astra918-firmware --example cw_replay -- recording.pcm`. For interleaved I/Q at 12 ksps, append the CW pitch in Hz. [Decoder source](firmware/src/lionel_cw.rs) · [W1AW recordings and transcripts](https://www.arrl.org/code-practice-files/) · [IZ4KBW off-air recordings](https://swling.com/blog/2021/11/large-archive-of-cw-off-air-recordings-from-italy/)

On the RP2350B, a 60-second digital replay mixed both W1AW recordings with the Italian QSO at audio offsets of 410, 1810 and 2520 Hz. The screen showed all three text streams, including both WPM headers and the callsigns I8QFK and IZ8VKW. Lionel processed 720,000 I/Q frames with zero decoder queue drops. The CW decoder state takes 11,368 bytes in the ARM build. A separate synthetic test checks six simultaneous stations. Decoder implementations reviewed during development include the multichannel [cw-dit](https://github.com/swilcox/cw-dit) and the adaptive single-channel [ggmorse](https://github.com/ggerganov/ggmorse).

CW Visual uses a strict threshold to find a carrier and a separate noise and peak estimate to follow its keying through fades. It confirms each key transition across two analysis hops and estimates sending speed from marks and their following spaces. A stronger caller can take over an idle lane when all six lanes are occupied.

On the 10.92-second, 96 kHz-wide CQ WW 2005 recording, desktop replays of the previous and updated firmware decoder across the same 35 overlapping tuning windows yielded **6 and 14 distinct entrant calls**, respectively, copied twice on the same track. The comparison ignores spaces and counts each callsign once across all windows. A match with the historical results is a cross-check; the recording has no complete station transcript. On two additional 100-second W1AW tests with simulated fading, noise and a caller 105 Hz away, correctly aligned words improved from **2 to 36 of 40 at 20 WPM** and **2 to 46 of 51 at 30 WPM**. Both versions matched the clean reference excerpts exactly. The RP2350B replay copied `W2RE W2RE` and `G6PZ G6PZ` in separate contest windows and processed a 60-second fading-signal test with zero dropped decoder blocks. [Contest I/Q recording](https://github.com/ha7ilm/openwebrx/pull/87/files) · [2005 CQ WW CW results](https://cqww.com/results/2005_cq_ww_dx_cw_results.pdf)

### DCF77

Original Lionel Rust decoder (MIT), first in `0aed059`. It measures AM pulse widths at 77.5 kHz before audio DC removal, validates the time bits and parity, and converts civil time to UTC. The tests recover a synthetic two-minute envelope and cover parity and UTC day rollover. Live RTC synchronization accuracy against a reference clock remains unmeasured. [Receiver and tests](firmware/src/lionel_dcf77.rs)

Tap the station name or frequency in DCF to choose DCF77 (77.5 kHz), DCF49 (129.1 kHz), HGA22 (135.6 kHz), DCF39 (139 kHz), ALS162 (162 kHz) or e-Czas (225 kHz). The DCF screen preserves the selected RF input, including Auto. DCF77 and ALS162 require two consecutive valid minute messages before setting the RTC to UTC. The three EFR stations use 340 Hz FSK and require consistent time telegrams. e-Czas opens an AM monitor without RTC sync. [PTB EFR bulletin](https://www.ptb.de/cms/fileadmin/internet/fachabteilungen/abteilung_4/4.4_zeit_und_frequenz/4.42/time_bulletins/efr/PTB_EFR_Bulletins.pdf) · [ALS162](https://syrte.obspm.fr/spip/en/services/ref-temps/article/mise-a-disposition-du-temps-legal-par-le-signal-als162.html) · [e-Czas Radio](https://e-czas.gum.gov.pl/e-czas-radio/)

### DCF39, DCF49 and HGA22 (EFR)

These three stations use the same original Lionel Rust EFR decoder (MIT), first in `0aed059`. It recovers 200-baud FSK, validates FT1.2 telegram framing and checksums, and recognizes civil-time telegrams. Revision `b7d354c` improved weak-signal recovery. The RTC update requires consistent time telegrams. [Receiver, recorded telegram and generated FSK tests](firmware/src/lionel_dcf39.rs)

DCF39 on 139 kHz has the strongest independent check. The original board showed zero packets while recording a 91-second interval. Reprocessing the local recording recovered 13 telegrams, all byte-for-byte identical to simultaneous reception at the University of Twente. DCF49 (129.1 kHz) and HGA22 (135.6 kHz) were also received on the local LF loop. There is no separate per-station sensitivity or UTC accuracy comparison.

### ALS162

Original Lionel Rust phase-code receiver (MIT), first in `365e45a`. It extracts timing pulses from the DC-coupled FM discriminator at 162 kHz and feeds the minute/calendar validator used by DCF77. The synthetic test recovers time in discriminator offset and noise. On-air RTC accuracy remains unverified. [Phase recovery](firmware/src/lionel_als162.rs) · [ALS162 minute test](firmware/src/lionel_dcf77.rs)

### e-Czas 225 kHz

This DCF-menu preset selects the AM monitor. Lionel has no e-Czas time-code decoder, imported library or RTC synchronization result for this entry. [Station selection](firmware/src/lionel_decoder.rs)

### RDS / RBDS

Original Lionel Rust decoder (MIT), first in `0aed059`. It recovers biphase symbols from the WFM multiplex with parallel timing hypotheses, checks block syndromes and assembles programme fields. [Receiver and group tests](firmware/src/lionel_rds.rs)

RDS decodes the 57 kHz subcarrier before audio filtering and de-emphasis. The six pages show programme identity, name and European and US programme type, RadioText, Alternative Frequencies, traffic and clock fields, the latest raw group, and group statistics. The operating frequency and page number remain visible. PS and RadioText use the basic RDS character set from [IEC 62106-4](https://webstore.iec.ch/en/publication/60312). The AF page shows the advertised list size, received VHF frequencies and latest two AF codes. Tap a frequency to tune to it.

Synthetic multiplex tests cover station name, RadioText, CRC rejection and alternative frequencies. In a live 88.4 MHz run the receiver displayed `RADIO 1` and counted 26 valid groups, 12 alternative frequencies and 14 RadioText characters. There is no same-recording group-error-rate comparison with another decoder.

### DMR

Lionel’s Rust burst framing, slot selection and error correction first appeared in `c28539c` and follow ETSI TS 102 361-1. Lionel code is MIT. Clear speech uses **mbelib 1.3.0** `9a04ed5` and the DMR voice-bit interleave from **DSD** `59423fa` (both ISC). The vocoder remains C. Lionel supplies per-call state, bounded cosine interpolation and 8-to-12 kHz speech conversion. [Voice source notices](firmware/src/third_party/mbelib/README.md) · [Framing and slot tests](firmware/tests/lionel_dmr.rs)

Tune to the DMR repeater output or handheld transmit frequency and open **More → Decoders → DMR**. The screen shows the colour code, activity, source ID, talkgroup or destination ID, and burst count. Tap **Slot 1 / Slot 2** to switch the displayed slot and audio. Repeater downlinks and direct TDMA use both numbered slots. Mobile bursts whose sync has no slot number appear as **MOBILE** on Slot 1. The decoder plays clear AMBE+2 voice on the selected slot and supplies 12 kHz mono audio to the speaker and USB recording. Back restores the previous reception mode and retains the prior tuning. DMR uses internal SRAM and is included in full receiver builds. Krvavec **S55DKV** uses **438.475 MHz** as its output. [Slovenian DMR network](https://dmr.s5net.si/) · [ETSI TS 102 361-1](https://www.etsi.org/deliver/etsi_ts/102300_102399/10236101/02.06.01_60/ts_10236101v020601p.pdf)

Load the optional ID and talkgroup directories to display callsigns and group names alongside numeric DMR IDs. [Files to copy onto the card](#files-to-copy-onto-the-card)

A shielded Pluto two-slot test received both programmed source IDs and talkgroups. Only the selected slot supplied audio, with 37 slot-1 frames before switching and 118 slot-2 frames afterward. A separate ten-minute Krvavec monitor at 438.475 MHz logged zero valid bursts. A paired on-air comparison with DSD or a commercial radio is unavailable.

### dPMR

Original Lionel Rust receiver (MIT), first in `683e064`, built from ETSI TS 102 490 and TS 102 658. It decodes traffic-channel signalling. Tests cover late entry, both polarities, recovery from the repeated header and rejection of invalid CRCs or mismatched ID halves. A comparison with independently recorded dPMR calls is unavailable. [Receiver](firmware/src/lionel_dpmr.rs) · [Signalling tests](firmware/tests/lionel_dpmr.rs)

**dPMR** is on the third Decoders page. It switches to NFM on the current frequency and antenna. The screen shows lock, the count of CRC-valid signalling blocks, header type or frame number, source and destination IDs, traffic type, and the received channel code when available. It supports late entry into a call. This is a signalling monitor without dPMR speech playback. [ETSI TS 102 490](https://www.etsi.org/deliver/etsi_ts/102400_102499/102490/01.09.01_60/ts_102490v010901p.pdf) · [ETSI TS 102 658](https://www.etsi.org/deliver/etsi_ts/102600_102699/102658/02.06.01_60/ts_102658v020601p.pdf)

### FreeDV 700D

The modem and speech codec are the upstream **Codec 2 1.2.0** C implementation, revision `310777b` (LGPL-2.1). Lionel’s Rust integration adapts sample rates, borrows a session heap and routes decoded speech to the receiver outputs. A Cortex-M33 QEMU replay of reference-modulated speech reported 60 locked processing intervals and 102,566 output samples counted by the bench. This isolated codec test does not measure on-air sensitivity. [Rust integration and speech replay](firmware/src/lionel_freedv.rs)

**FreeDV** is beside dPMR on the third Decoders page. It opens in 700D. Tap **Mode** to switch between 700D and 1600. It keeps the selected sideband, or temporarily selects USB when entered from another mode. Both decoders keep the dial and antenna and restore the original receiver mode on exit. FreeDV shows lock, SNR and decoded speech frames. The decoder resamples to the modem's 8 ksps and returns 12 ksps speech to both the speaker and USB. Core 1 borrows the decoder workspace and frees it on exit. The voice modes work without external PSRAM. [Codec 2 FreeDV API](https://github.com/drowe67/codec2/blob/310777b1c6f1af0bc7c72f5b32f80f6fd9136962/README_freedv.md)

### FreeDV 1600

Uses the 1600 modem and speech path in the same upstream **Codec 2 1.2.0** C revision `310777b` (LGPL-2.1), with Lionel’s Rust audio and session management. Select **Mode** in the FreeDV window. The corresponding Cortex-M33 QEMU speech replay reported 485 locked processing intervals and 104,318 output samples counted by the bench. The two modem modes process different frame sizes. No paired weak-signal or speech-quality comparison with desktop FreeDV is recorded. [Codec 2 source](https://github.com/drowe67/codec2/tree/310777b1c6f1af0bc7c72f5b32f80f6fd9136962) · [Session integration](firmware/src/lionel_freedv_runtime.rs)

### DRM B (shortwave)

The RF, multiplex and Journaline code derives from **DecDRM** `7ab4895` (GPL-2.0-or-later). Upstream was already Rust. Lionel adapted it for `no_std` with allocation, single precision, a mixed-radix FFT and bounded MCU workspaces. Core 1 handles RF and multiplex decoding. The optional audio build uses the FDK AAC C/C++ library `716f439` under the Fraunhofer FDK AAC Software License on core 0. [Embedded DecDRM provenance](firmware/src/third_party/decdrm-core/README.md) · [Build and codec details](#optional-drm-build)

#### DRM decoder comparison

Each decoder started with the same off-air I/Q recordings from 2–5 December 2026 and an empty receiver. Each cell gives the number of clean audio frames and, in parentheses, the percentage of the recording’s duration those frames cover. Concealed frames are excluded. Lionel ran on the PC with the firmware frontend and FDK audio path. Dream used the sdroxide port with FAAD2.

| Recording (UTC) | Current Lionel | Dream 2.2 | Desktop DecDRM 0.7.1 |
|---|---:|---:|---:|
| 2 Dec 19:21, 6.110 MHz, Tiganesti | 1,433 (63.7%) | 1,441 (64.0%) | 1,391 (61.8%) |
| 2 Dec 19:24, 6.040 MHz, TDF DRM | 998 (44.4%) | 909 (40.4%) | 1,024 (45.5%) |
| 4 Dec 19:05, 5.955 MHz, Saftica | 6,086 (81.1%) | 5,982 (79.8%) | 6,139 (81.9%) |
| 4 Dec 19:10, 6.110 MHz, Tiganesti | 3,687 (98.3%) | 3,704 (98.8%) | 3,649 (97.3%) |
| 4 Dec 21:38, 5.960 MHz, TDF DRM | 2,161 (96.0%) | 2,174 (96.6%) | 2,164 (96.2%) |
| 5 Dec 08:06, 17.770 MHz, CNR-1 (Tokyo KiwiSDR) | 3,655 (97.5%) | 3,701 (98.7%) | 3,715 (99.1%) |
| 5 Dec 08:07, 17.700 MHz, CHINA DRM TEST (Škofja Loka KiwiSDR) | 2,140 (91.3%) | Crash | 2,265 (96.6%) |

During the Saftica replay on Lionel’s RP2350 at 288 MHz (Mix audio output), core 1 spent **62.6%** of its time on radio and multiplex decoding. Core 0 spent **37.3%** of its time on AAC audio decoding.

### DRM E (VHF / DRM+)

Lionel’s Rust Mode E receiver first appears in `2593e55`. It implements timing, carrier acquisition and equalization at 120 ksps and uses the GPL-2.0-or-later DecDRM core `7ab4895` for shared DSP, forward error correction and multiplex handling. Audio uses the same optional FDK AAC `716f439` under the Fraunhofer license. SDRangel’s GPL-3.0-or-later DRM modem at `7b4fb8f` served as a desktop FAC comparator. [Mode E receiver](firmware/src/lionel_drm_mode_e.rs) · [SDRangel replay setup](PLAN.md#mode-e-vhf-replay)

Host replay recovered broadcast text and 90 AAC units from each of four Magnifico recordings. On a 60-second recording the compact MSC decoder matched all 1,465 reference AAC fingerprints. A separate 48-second Pluto playback through the receiver at 288 MHz recorded zero lost I/Q blocks and zero PCM underruns. These tests cover the supplied recordings. There is no same-input Mode E good-audio-frame comparison with Dream. [Playback details](#optional-drm-build)

### DRM Journaline

Both DRM modes share the packet/data-group and Journaline NML code adapted from DecDRM `7ab4895` (GPL-2.0-or-later). Lionel adds page navigation during audio playback and saves received text to microSD. [Data modules](firmware/src/third_party/decdrm-core/src/drm_data) · [Archive details](#drm-data-on-microsd)

A Mode B fixture from the DecDRM transmitter delivered 260 HE-AAC access units and decoded PCM while Lionel opened a compressed Journaline article. The replay checks the linked headline and article text while the audio decoder continues to produce output. [Journaline replay test](firmware/tests/lionel_drm_replay.rs)

### DRM Multimedia Object Transfer (MOT)

Lionel’s Rust object assembler (MIT, first in `c28539c`) consumes data groups from the DecDRM `7ab4895` core (GPL-2.0-or-later). It assembles slides, HTML and associated files from MOT segments and directories, deduplicates completed objects, and sends them to the microSD writer. [MOT receiver and tests](firmware/src/lionel_drm_archive.rs)

Tests cover reordered segments, compressed website directories, GZIP validation and recovery of a complete JPEG from a recorded carousel. A separate FAT-image test checks saved files. A comparative object-recovery rate against Dream is unavailable. [Recording test](firmware/tests/lionel_drm_replay.rs) · [Card test](firmware/tests/lionel_drm_sd.rs)

## Codec 2 and the JS8 dictionary

The standard firmware build links Codec 2 revision `310777b1c6f1af0bc7c72f5b32f80f6fd9136962` for FreeDV. The build script downloads and verifies the pinned source archive on first use and builds it with [the Cortex-M33 toolchain file](scripts/codec2-cortex-m33.cmake). It caches the archive and the static library under `artifacts/bench-deps/`. For a fully offline build, reuse the cache or provide the pinned archive at `artifacts/bench-deps/codec2.tar.gz`. To link a prebuilt Cortex-M33 static library, set `LIONEL_CODEC2_LIB_DIR` to the directory containing `libcodec2.a`. A direct Cargo build can select `freedv` and supply the same library path.

Set `LIONEL_JS8_SOURCE` to a checkout of JS8Call revision `a7ff1be0b389d287fdc56e2ea0d06962aa68127d` to include the optional compressed-text dictionary. This adds a `-js8` suffix to the artifact directory. See [Licenses](#licenses) for distribution terms.

## Synchronous AM

**Synchronous AM** is selected by repeatedly tapping the active AM button in the Mode screen. The cycle is AM, SAM, SAM-L and SAM-R. The selection persists, and the AM tuning step, filters and CAT mode remain shared. The receiver blends back to envelope audio when the carrier loop loses lock.

## License and source references

See [Licenses](#licenses) for the combined release terms and the terms of the individual components.

| Upstream source | License | Use in this project |
| --- | --- | --- |
| [Astra918 SDR baseline](https://github.com/ur8us/astra918sdr/tree/e5a57c6567c7bafc61432833f06eb6ac8157a14e) | MIT | Imported firmware and host code. See [BASELINE.md](BASELINE.md) and the original notices in the [MIT notice](LICENSES/MIT.txt). |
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

The local [DRM research](PLAN.md#cortex-m33-investigation-november-2026) used [DecDRM](https://github.com/CasualArclamp/DecDRM/tree/7ab4895f4c757bb70038442fce96e737a7963111) (GPL-2.0-or-later), [FAAD2](https://github.com/knik0/faad2/blob/a335040022e14ff9b6c54bbd459590d4c7edffe8/COPYING) (GPL-2.0-or-later for the tested code) and [FDK AAC](https://github.com/mstorsjo/fdk-aac/blob/716f4394641d53f0d79c9ddac3fa93b03a49f278/NOTICE) (Fraunhofer FDK AAC Software License). The optional HF DRM build includes an adapted DecDRM radio/multiplex and Journaline component, retaining its upstream GPL-2.0-or-later terms. The optional local audio build links a separately supplied FDK AAC library under the FDK terms. FAAD2 was used in research. Research archives and build outputs sit under the ignored `artifacts/` directory.

## Digital-mode frequency presets

On the FT8, FT4, WSPR or FST4W-120 decoder screen, open **Settings** and select a USB dial preset. The picker starts near the current band. A selection returns to the decoder with the selected RF input preserved. A manual LF, HF or VHF choice stays fixed across bands. Auto routes by frequency when explicitly selected. The dial frequency and USB mode stay selected when you leave the decoder and follow normal autosave.

The presets use [WSJT-X working frequencies](https://github.com/WSJTX/wsjtx/blob/master/models/FrequencyList.cpp) and the [WSPR Live band list](https://wspr.live/#bands-table). The WSPR 2190 m USB dial is 0.136000 MHz, with signals near 0.1375 MHz. The 11 m community presets are FT8 at 27.265 and 27.045 MHz and experimental FT4 at 27.045 MHz. The FT8 list also includes an experimental 8 m entry at 40.680 MHz. [WSJT-CB frequency defaults](https://github.com/vash909/WSJT-CB#2-11mcb-band-ui-modes-and-default-frequencies) · [G3XBM 8 m reports](https://g3xbm-qrp.blogspot.com/2022/05/)

## Optional DRM build

The boot probe checks an AP Memory APS6404L-compatible 8 MiB chip on the QMI data and clock lines with GPIO19 as CS1. Both the basic and DRM images detect and report capacity at startup. The DRM image enables **DRM B** and **DRM E** under **More → Decoders → More** after a verified write and read at both ends of the chip. GPIO0 controls the Waveshare speaker amplifier.

For the 10 kHz DRM B profile, core 0 captures 24 ksps I/Q and core 1 filters it to 12 ksps before acquiring DRM, recovering the multiplex and processing Journaline. The audio build runs the FDK AAC decoder on core 0 and sends 12 ksps mono PCM to the speaker. It disconnects USB Audio and CAT during playback reception and reconnects them when you leave the decoder. Compressed audio frames cross cores through PSRAM while the radio decoder uses internal SRAM for its hot work buffers. **Audio service** appears when the station carries multiple audio programmes. A stereo programme also offers Mix, Left and Right for the mono output. Selecting an audio service or reading a Journaline page keeps the RF session open. Back restores the previous receiver configuration.

The speaker remains quiet on the DRM screens until decoded programme audio is ready. If a capture request fails, the screen reports the receiver error and keeps analog audio muted until you leave the decoder.

Set `LIONEL_DRM=receive` to add DRM radio and Journaline support and package that variant under `artifacts/drm-receive/`. For local bench playback, build the pinned FDK AAC library (revision `716f4394641d53f0d79c9ddac3fa93b03a49f278`) with `scripts/drm-fdk-cortex-m33.cmake`, `-DCMAKE_BUILD_TYPE=Release` and `-DBUILD_SHARED_LIBS=OFF`. Then run `scripts/build_firmware.py` with `LIONEL_DRM=audio`, `LIONEL_FDK_SOURCE` pointing to its source directory and `LIONEL_FDK_LIB_DIR` pointing to the directory holding its Cortex-M33 `libfdk-aac.a`. The files appear under `artifacts/drm-audio/`. This FDK AAC image is for private testing. See [Licenses](#licenses) for the distribution terms.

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

**More → RDS** uses the current WFM tuning. The **Group Stats** page shows valid groups per second, time since the last good group, and counts by group type. The display retains the last complete nonempty RadioText message when the following transmission is partial or blank. It distinguishes received blank text from waiting for any text groups. A frequency selected from RDS Alternative Frequencies remains tuned after exiting RDS.

**More… → RF SPC** opens a landscape analyzer in full receiver builds, including builds without PSRAM. **In** zooms to 1 Hz per pixel, and **Out** widens the span up to 100 MHz. It uses continuous I/Q capture up to 200 kHz. Wider spans retune in slices, discard unsettled samples and stitch the measured portions into one row. The display holds the previous trace until the next sweep completes. Unlocked slices leave gaps. The top button shows the active view, **Spectrum** or **Waterfall**. Tap it to switch views. Touch the plot to place a cursor. Its readout rounds to the nearest kHz, and zoom uses the exact cursor frequency. Both views automatically adjust contrast to the measured noise floor and signal levels. The spectrum grid shows the resulting scale in dBFS, and existing waterfall rows retain their colors. **Back** restores reception at the original dial. The sweep follows the hop, settle, capture and stitch approach in [Pluto Scanner](https://github.com/ur8us/pluto-scanner).

The DRM build reserves one display frame in PSRAM and stages the LCD transfer through SRAM. It uses a 16-row tile when the shared SRAM drawing buffer is busy. The DRM-disabled diagnostic build paints through one 160-row SRAM tile. In the earlier PSRAM bench, median return from More to Home fell from 1,593 ms to 384 ms including probe overhead. [Before](artifacts/drm-bench/menu-redraw-before.log) · [After](artifacts/drm-bench/menu-redraw-after.log)

Use `LIONEL_DRM=off LIONEL_BASIC_RECEIVER=0 python3 scripts/build_firmware.py` to build the full receiver with RDS and the other decoders while isolating DRM. It writes `artifacts/lionel-full/lionel.uf2`. The decoder core constructs one mode state at a time. Timed modes, DRM and FreeDV borrow the same SRAM workspace when their decoders run.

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

## Licenses

Lionel uses MIT and GPL licensing at the component level. The original Lionel work and bundled MIT libraries remain available under their respective MIT grants. GPL libraries, imported GPL material and modifications to those components retain their applicable GPL terms. BSD-3-Clause, ISC, LGPL and other licenses may also apply. [Lionel MIT license](LICENSES/MIT.txt) · [Component notices and source inventory](#license-and-source-references)

**The combined Lionel program is distributed under GNU GPL version 3 or later.** GPLv3 is covered by the DecDRM grant of GPLv2 or later and is the minimum version for the imported JS8Call and WSJT-X material. Keep the applicable copyright and license notices and provide the corresponding source for distributed binaries as required by the GPL. [GPLv3 text](firmware/src/third_party/COPYING) · [GNU compatibility guidance](https://www.gnu.org/licenses/license-compatibility.html)

The bundled non-MIT sources are under `firmware/src/third_party/`. DecDRM retains its upstream GPLv2 text and or-later grant. KISS FFT, mbelib and the DSD interleave table retain their separate notices. Externally supplied libraries and generated data also follow their upstream terms. [Directory and license map](firmware/src/third_party/README.md)

The optional FDK AAC image built with `LIONEL_DRM=audio` is for private testing. The Fraunhofer FDK AAC terms are incompatible with GPL distribution of the linked image. The `LIONEL_DRM=receive` build supports DRM reception and data services under the combined program’s distribution terms. [FDK AAC notice](https://github.com/mstorsjo/fdk-aac/blob/716f4394641d53f0d79c9ddac3fa93b03a49f278/NOTICE) · [FFmpeg’s FDK compatibility notes](https://www.ffmpeg.org/ffmpeg-all.html#libfdk_005faac)
