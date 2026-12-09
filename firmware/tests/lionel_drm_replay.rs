#![cfg(feature = "drm-hf")]

use astra918_firmware::lionel_drm::{Lock, receiver::Decoder};
#[cfg(feature = "drm-hf-audio")]
use astra918_firmware::{lionel_drm::{Channel, Status}, lionel_drm_audio::Audio};
use std::{
    fs::File,
    io::{BufReader, Read, Seek, SeekFrom},
    path::{Path, PathBuf},
};

fn samples(file: &Path) -> BufReader<File> {
    let mut input = BufReader::new(File::open(file).unwrap());
    let mut riff = [0; 12];
    input.read_exact(&mut riff).unwrap();
    assert_eq!(&riff[..4], b"RIFF");
    assert_eq!(&riff[8..], b"WAVE");
    let mut format = false;
    loop {
        let mut header = [0; 8];
        input.read_exact(&mut header).unwrap();
        let size = u32::from_le_bytes(header[4..].try_into().unwrap());
        if &header[..4] == b"data" {
            assert!(format);
            return input;
        }
        if &header[..4] == b"fmt " {
            assert!(size >= 16);
            let mut body = [0; 16];
            input.read_exact(&mut body).unwrap();
            assert_eq!(&body[..4], &[1, 0, 2, 0]);
            assert_eq!(u32::from_le_bytes(body[4..8].try_into().unwrap()), 48_000);
            assert_eq!(&body[14..], &[16, 0]);
            format = true;
            input
                .seek(SeekFrom::Current(i64::from((size + 1) & !1) - 16))
                .unwrap();
        } else {
            input
                .seek(SeekFrom::Current(i64::from((size + 1) & !1)))
                .unwrap();
        }
    }
}

#[test]
#[ignore = "requires local DRM Mode B WAV and Mode E PCM I/Q fixtures"]
fn station_info_decodes_four_second_snapshots() {
    use astra918_firmware::lionel_drm::receiver::{scan_hf, scan_mode_e};
    fn take(mut file: impl Read, count: usize) -> Vec<(i16, i16)> {
        let mut bytes = vec![0; count * 4];
        file.read_exact(&mut bytes).unwrap();
        bytes.chunks_exact(4).map(|p| (
            i16::from_le_bytes([p[0], p[1]]), i16::from_le_bytes([p[2], p[3]]),
        )).collect()
    }
    let mode_b = PathBuf::from(std::env::var_os("LIONEL_DRM_JOURNALINE_WAV").unwrap());
    let mode_e = PathBuf::from(std::env::var_os("LIONEL_DRM_MODE_E_RAW").unwrap());
    let status_b = scan_hf(&take(samples(&mode_b), 4 * 48_000), || true);
    let status_e = scan_mode_e(&take(File::open(mode_e).unwrap(), 4 * 240_000), || true);
    println!("Mode B station scan: {status_b:?}");
    println!("Mode E station scan: {status_e:?}");
    for (status, mode) in [(&status_b, 'B'), (&status_e, 'E')] {
        assert_eq!(status.mode, mode);
        assert!(status.digital.fac > 0 && status.digital.sdc > 0);
        assert_eq!(status.digital.msc, 0);
        assert!(!status.services.is_empty());
        assert!(status.services.iter().any(|s| s.rate_hz > 0));
    }
    assert_eq!(status_b.services[0].label, "DecDRM Radio");
    assert_eq!(status_b.carriers, Some(206));
    assert_eq!(status_e.carriers, Some(213));
    assert!(status_b.services.iter().any(|s| s.applications.iter().any(|a| a.id == Some(0x44a))));
    assert_eq!(status_b.journaline, cfg!(feature = "drm-journaline"));
}

#[test]
fn packet_mode_accepts_full_mot_groups_and_recovers_after_an_oversize_unit() {
    use decdrm_embedded_core::drm_data::packet::{
        MAX_DATA_UNIT_LEN, PacketDemux, PacketHeader, build_packet,
    };

    let mut demux = PacketDemux::new(75).unwrap();
    let mut continuity = 0;
    for (bytes, accepted) in [(8200, true), (MAX_DATA_UNIT_LEN, true), (MAX_DATA_UNIT_LEN + 1, false), (39, true)] {
        let body: Vec<_> = (0..bytes).map(|n| n as u8).collect();
        let mut delivered = None;
        for (index, chunk) in body.chunks(72).enumerate() {
            let last = index + 1 == bytes.div_ceil(72);
            let header = PacketHeader { first: index == 0, last, packet_id: 2, continuity, padded: false };
            continuity = (continuity + 1) % 8;
            let unit = demux.push_packet(&build_packet(header, chunk, 75).unwrap());
            if unit.is_some() {
                assert!(last);
                delivered = unit;
            }
        }
        assert_eq!(delivered.as_ref().map(|u| u.data.as_slice()), accepted.then_some(body.as_slice()));
    }
}

#[cfg(feature = "drm-hf-audio")]
#[test]
#[ignore = "requires the three full 120 ksps signed 8-bit interleaved I/Q recordings"]
fn full_mode_e_speaker_replay() {
    use astra918_firmware::lionel_drm::receiver::Services;
    use astra918_firmware::lionel_drm_mode_e::{
        FrameDecoder, Frontend, MscMetrics, pack_symbol_bin, unpack_symbol_bin,
    };

    let directory = PathBuf::from(std::env::var_os("LIONEL_DRM_E_REPLAYS").unwrap());
    for (name, iq_pairs, min_fac, min_sdc, min_msc, min_audio_units, min_samples) in [
        ("comedy-radio.iq8", 22_268_160, 1851, 388, 1838, 4307, 2_205_184),
        ("magnifico.iq8", 7_200_000, 599, 149, 586, 1465, 703_200),
        ("uk-image.iq8", 2_880_000, 239, 59, 226, 0, 0),
    ] {
        let iq = std::fs::read(directory.join(name)).unwrap();
        assert_eq!(iq.len(), iq_pairs * 2, "{name} fixture length");
        let mut frontend = Frontend::default();
        let mut radio = FrameDecoder::default();
        let mut services = Services::for_firmware();
        #[cfg(feature = "drm-sd")]
        if min_samples == 0 {
            services.archive_ready(true, true, |bytes| Some(Vec::with_capacity(bytes)));
        }
        let mut metrics = Box::<MscMetrics>::new_uninit();
        // The firmware work area contains integer weights and permutation tables.
        let mut metrics = unsafe {
            metrics.as_mut_ptr().write_bytes(0, 1);
            metrics.assume_init()
        };
        let mut config = Vec::new();
        let mut audio = None;
        let mut saved_test_cards = 0;
        let (mut fac, mut sdc, mut msc, mut units, mut samples) = (0, 0, 0, 0, 0);
        for pair in iq.chunks_exact(2) {
            let i = i16::from(pair[0] as i8) * 128;
            let q = i16::from(pair[1] as i8) * 128;
            if !frontend.push_filtered(i, q) { continue; }
            // Exercise the same quantization as the RP2350 inter-core FIFO.
            let carriers = frontend.carriers().map(|z| unpack_symbol_bin(pack_symbol_bin(z)));
            if let Some(frame) = radio.push_symbol_with_metrics(&carriers, Some(&mut metrics)) {
                fac += 1;
                services.update_mode_e_fac(frame);
            }
            if let Some(frame) = radio.take_sdc() {
                sdc += 1;
                services.update_sdc(&frame.data);
            }
            if let Some(frame) = radio.take_msc() {
                msc += 1;
                services.push_mode_e(&frame, |_, params, data, crc| {
                    if params.type9_bytes != config {
                        config.clone_from(&params.type9_bytes);
                        audio = Audio::for_mode_e_speaker(&config, Channel::Mix);
                    }
                    let mut packet = Vec::with_capacity(data.len() + 1);
                    packet.extend(crc);
                    packet.extend_from_slice(data);
                    let pcm = audio.as_mut().expect("open Mode E speaker codec")
                        .decode_mono(&mut packet, Channel::Mix).expect("return speaker PCM");
                    units += 1;
                    samples += pcm.len();
                });
                #[cfg(feature = "drm-sd")]
                while let Some(asset) = services.take_archive() {
                    println!("{name}: {} ({} bytes)", asset.filename, asset.data.len());
                    if name == "uk-image.iq8" {
                        assert!(asset.filename.ends_with("test-card.jpg"));
                        assert_eq!(asset.data.len(), 17_286);
                        assert_eq!(astra918_firmware::persistence::crc32(&asset.data), 0x0b15_a3d9);
                        saved_test_cards += 1;
                    }
                }
            }
        }
        println!("{name}: FAC {fac}, SDC {sdc}, MSC {msc}, audio units {units}, samples {samples}");
        assert!(fac >= min_fac && sdc >= min_sdc && msc >= min_msc, "{name} channel recovery");
        assert!(units >= min_audio_units && samples >= min_samples, "{name} audio recovery");
        if min_samples == 0 {
            assert_eq!((units, samples), (0, 0), "{name} is data-only");
            assert_eq!(saved_test_cards, 1, "save the complete JPEG once across carousel repeats");
        }
    }
}

#[test]
#[ignore = "requires the owner's external Mode B I/Q recordings"]
fn mode_b_integer_trellis_matches_float_payloads() {
    use astra918_firmware::lionel_drm::receiver::HfSampleRate;
    use decdrm_embedded_core::{
        Cplx,
        dsp::fir::FirDecimator,
        fec::{BitMetric, qam::MetricKind},
        mux::Ensemble,
        rx::{InputFormat, Receiver, ReceiverConfig, ReceiverEvent},
    };

    let directory = PathBuf::from(std::env::var_os("LIONEL_DRM_IQ_DIR").unwrap());
    for file in ["Magnifico-Pegica-ModeB-IQ.wav", "ModeB_10khz_Xhe_AAC_OBS23_Slides_64_16Qam.wav"] {
        let mut input = samples(&directory.join(file));
        let mut filter = FirDecimator::lowpass(129, 5500.0 / 48_000.0, 80.0, 4);
        let mut receivers = [false, true].map(|quantized_msc| Receiver::new(ReceiverConfig {
            input: InputFormat::Iq { swap: false },
            channels: 2,
            sample_rate: HfSampleRate::Hz12000,
            complete_msc_only: true,
            msc_iterations: 0,
            metric: MetricKind::Euclidean,
            quantized_msc,
            ..ReceiverConfig::default()
        }));
        let mut soft = vec![BitMetric::ERASURE; 2 * 2337];
        let mut ensembles = [Ensemble::default(), Ensemble::default()];
        let mut decimated = Vec::with_capacity(128);
        let mut block = [0; 512 * 4];
        let mut complex = [Cplx::default(); 512];
        let mut interleaved = Vec::with_capacity(256);
        let mut frames = 0;
        for _ in 0..(12 * 48_000 / complex.len()) {
            input.read_exact(&mut block).unwrap();
            for (output, bytes) in complex.iter_mut().zip(block.chunks_exact(4)) {
                let i = i16::from_le_bytes([bytes[0], bytes[1]]);
                let q = i16::from_le_bytes([bytes[2], bytes[3]]);
                *output = Cplx::new(f32::from(i) / 32768.0, f32::from(q) / 32768.0);
            }
            decimated.clear();
            filter.process(&complex, &mut decimated);
            interleaved.clear();
            interleaved.extend(decimated.iter().flat_map(|cell| [cell.re, cell.im]));
            let [reference, integer] = [0, 1].map(|index| {
                let receiver = &mut receivers[index];
                let ensemble = &mut ensembles[index];
                let mut frames = Vec::new();
                for event in receiver.push_with_metrics(&interleaved, Some(&mut soft)) {
                    match event {
                        ReceiverEvent::Fac(fac) => { ensemble.update_fac(&fac); }
                        ReceiverEvent::Sdc(sdc) if sdc.crc_ok => { ensemble.update_sdc(&sdc.data); }
                        ReceiverEvent::Restarted => *ensemble = Ensemble::default(),
                        ReceiverEvent::Msc(frame) => frames.push(frame.bits),
                        _ => {}
                    }
                    receiver.set_msc_config(ensemble.msc_config());
                }
                frames
            });
            assert_eq!(integer, reference, "{file}, frame {frames}");
            frames += reference.len();
        }
        assert!(frames >= 20, "{file} recovered only {frames} frames");
        println!("{file} matched all {frames} payload frames");
    }
}

#[cfg(feature = "drm-hf-audio")]
fn replay(file: &Path, seconds: usize, journaline: bool) -> Status {
    let mut input = samples(file);
    let mut decoder = Decoder::default();
    let mut captured = [0; 256];
    let mut normalized = [0.0; 128];
    let mut key = None;
    let mut codec = None;
    let mut reference = None;
    let mut expected = Vec::new();
    let mut stats = [(0u32, 0u32, 0u32); 4];
    let mut initial_journaline = None;
    for block in 0..(seconds * 750) {
        input.read_exact(&mut captured).unwrap();
        for (bytes, sample) in captured.chunks_exact(2).zip(&mut normalized) {
            *sample = f32::from(i16::from_le_bytes(bytes.try_into().unwrap())) / 32768.0;
        }
        if journaline && block == 12 * 750 {
            let status = decoder.status(true);
            assert_eq!(status.journaline_links[0].0, 1);
            assert_eq!(&status.journaline_links[0].1, "Headlines");
            initial_journaline = Some(stats[0].0);
            decoder.services.page = 1;
        } else if !journaline && block == (seconds / 2) * 750 {
            decoder.services.select(Some(1));
        }
        decoder.push(&normalized, |id, params, bytes, crc| {
            if key != Some(id) {
                codec = Audio::new(&params.type9_bytes);
                reference = Audio::new(&params.type9_bytes);
                key = Some(id);
            }
            let mut frame = Vec::with_capacity(bytes.len() + 1);
            frame.extend(crc);
            frame.extend_from_slice(bytes);
            expected.clear();
            let reference_ok = reference.as_mut().unwrap().decode(&mut frame, Channel::Mix, |sample| {
                expected.push(sample);
            });
            let actual = codec.as_mut().unwrap().decode_mono(&mut frame, Channel::Mix);
            assert_eq!(actual, reference_ok.then_some(expected.as_slice()));
            if let Some(samples) = actual {
                let counter = &mut stats[usize::from(id)];
                counter.0 += samples.len() as u32;
                counter.1 += samples.iter().filter(|&&sample| sample != 0).count() as u32;
                counter.2 += 1;
            }
        });
    }
    let status = decoder.status(stats.iter().any(|&(_, nonzero, _)| nonzero > 0));
    println!(
        "{:?}: {:?}, {} frames / {} access units, PCM tuples {stats:?}",
        file.file_name(),
        status,
        decoder.services.frames,
        decoder.services.access_units
    );
    assert_eq!(status.lock, Lock::Locked);
    assert_eq!(status.mode, 'B');
    assert_eq!(status.bandwidth_hz, 10_000);
    assert!(decoder.services.frames >= (seconds as u32 - 5) * 2);
    assert!(stats[0].1 > 12_000);
    if !journaline && status.audio_services().count() > 1 {
        assert!(stats[1].1 > 12_000);
        assert_eq!(status.selected, Some(1));
    }
    if let Some(initial) = initial_journaline {
        assert!(stats[0].0 > initial + 12_000);
        assert!(status.journaline_text.contains("DecDRM transmits DRM30"));
    }
    status
}

#[test]
#[cfg(feature = "drm-hf-audio")]
#[ignore = "requires the owner's external I/Q recordings"]
fn supplied_hf_iq_decodes_both_programmes() {
    let root = PathBuf::from(std::env::var_os("LIONEL_DRM_IQ_DIR").unwrap());
    let a = replay(&root.join("Magnifico-Pegica-ModeB-IQ.wav"), 24, false);
    assert_eq!(a.services[0].codec, "AAC");
    assert_eq!(a.services[0].rate_hz, 24_000);
    let b = replay(
        &root.join("ModeB_10khz_Xhe_AAC_OBS23_Slides_64_16Qam.wav"),
        24,
        false,
    );
    assert_eq!(b.services[0].codec, "xHE-AAC");
    assert_eq!(b.services[0].rate_hz, 32_000);
    assert_eq!(b.services[1].codec, "AAC");
    assert_eq!(b.services[1].rate_hz, 12_000);
    assert!(!b.journaline);
}

#[test]
#[cfg(all(feature = "drm-hf-audio", feature = "drm-journaline"))]
#[ignore = "requires a generated Mode B recording with Journaline"]
fn journaline_navigation_keeps_audio_decoding() {
    let fixture = PathBuf::from(std::env::var_os("LIONEL_DRM_JOURNALINE_WAV").unwrap());
    let status = replay(&fixture, 24, true);
    assert!(status.journaline);
    assert_eq!(status.journaline_view, (1, 0));
}

#[test]
#[cfg(feature = "drm-sd")]
#[ignore = "requires local Mode B I/Q recordings with Journaline and MOT SlideShow"]
fn recorded_mode_b_carousels_produce_archive_files() {
    fn archive(path: &Path, seconds: usize, expected: impl Fn(&str, &[u8]) -> bool) {
        let mut input = samples(path);
        let mut decoder = Decoder::for_firmware();
        decoder
            .services
            .archive_ready(true, true, |size| Some(Vec::with_capacity(size)));
        let mut captured = [0; 256];
        let mut normalized = [0.0; 128];
        for _ in 0..seconds * 750 {
            input.read_exact(&mut captured).unwrap();
            for (bytes, sample) in captured.chunks_exact(2).zip(&mut normalized) {
                *sample = f32::from(i16::from_le_bytes(bytes.try_into().unwrap())) / 32768.0;
            }
            decoder.push(&normalized, |_, _, _, _| {});
            while let Some(asset) = decoder.services.take_archive() {
                println!(
                    "{}/{}/{} ({} bytes)",
                    asset.station, asset.date, asset.filename, asset.data.len()
                );
                if expected(&asset.filename, &asset.data) {
                    return;
                }
            }
        }
        panic!(
            "Expected archived content in {}. Decoder: {:?}",
            path.display(),
            decoder.status(false)
        );
    }

    #[cfg(feature = "drm-journaline")]
    {
        let journaline = PathBuf::from(std::env::var_os("LIONEL_DRM_JOURNALINE_WAV").unwrap());
        archive(&journaline, 30, |name, data| {
            name.ends_with(".txt")
                && std::str::from_utf8(data).is_ok_and(|text| text.contains("DecDRM transmits DRM30"))
        });
    }
    let dir = PathBuf::from(std::env::var_os("LIONEL_DRM_IQ_DIR").unwrap());
    archive(
        &dir.join("ModeB_10khz_Xhe_AAC_OBS23_Slides_64_16Qam.wav"),
        204,
        |_, data| data.starts_with(b"\xff\xd8\xff") && data.ends_with(b"\xff\xd9"),
    );
}

#[test]
#[cfg(not(feature = "drm-hf-audio"))]
#[ignore = "requires the owner's external I/Q recordings"]
fn receive_only_reports_hf_signalling_and_payload_without_extracting_audio() {
    use astra918_firmware::lionel_drm::receiver::HfSampleRate;
    use decdrm_embedded_core::{Cplx, dsp::fir::FirDecimator, fec::BitMetric};
    let root = PathBuf::from(std::env::var_os("LIONEL_DRM_IQ_DIR").unwrap());
    for (name, label, codec, audio_rate) in [
        ("Magnifico-Pegica-ModeB-IQ.wav", "Magnifico -", "AAC", 24_000),
        ("ModeB_10khz_Xhe_AAC_OBS23_Slides_64_16Qam.wav", "KTWG xhe", "xHE-AAC", 32_000),
    ] {
        for rate in [HfSampleRate::Hz48000, HfSampleRate::Hz24000] {
            let mut input = samples(&root.join(name));
            let mut decoder = Decoder::for_firmware_at_rate(rate);
            let mut captured = [0; 256];
            let mut normalized = [0.0; 128];
            let mut filter = FirDecimator::lowpass(97, 9000.0 / 48_000.0, 80.0, 2);
            let mut decimated = Vec::with_capacity(32);
            let mut complex = [Cplx::default(); 64];
            let mut metrics = (rate == HfSampleRate::Hz24000)
                .then(|| vec![BitMetric::ERASURE; 2 * 2959]);
            let mut metadata_before_payload = false;
            for _ in 0..(8 * 750) {
                input.read_exact(&mut captured).unwrap();
                for (bytes, sample) in captured.chunks_exact(2).zip(&mut normalized) {
                    *sample = f32::from(i16::from_le_bytes(bytes.try_into().unwrap())) / 32768.0;
                }
                let normalized = if rate == HfSampleRate::Hz24000 {
                    for (x, pair) in complex.iter_mut().zip(normalized.chunks_exact(2)) {
                        *x = Cplx::new(pair[0], pair[1]);
                    }
                    decimated.clear();
                    filter.process(&complex, &mut decimated);
                    for (pair, x) in normalized.chunks_exact_mut(2).zip(&decimated) {
                        pair.copy_from_slice(&[x.re, x.im]);
                    }
                    &normalized[..2 * decimated.len()]
                } else {
                    &normalized[..]
                };
                decoder.push_with_metrics(normalized, metrics.as_deref_mut(),
                    |_, _, _, _| panic!("receive-only audio callback"));
                let (fac, sdc, msc) = decoder.services.stage();
                metadata_before_payload |= fac && sdc && !msc;
            }
            let status = decoder.status(false);
            assert!(metadata_before_payload);
            assert_eq!(status.lock, Lock::Locked);
            assert_eq!(status.mode, 'B');
            assert_eq!(status.digital.modulation, "64-QAM");
            assert!(status.digital.fac > 0 && status.digital.sdc > 0 && status.digital.msc > 0);
            assert!(status.digital.bitrate > 0);
            assert_eq!(decoder.services.access_units, 0);
            assert_eq!(status.services[0].label, label);
            assert_eq!(status.services[0].codec, codec);
            assert_eq!(status.services[0].rate_hz, audio_rate);
            println!("{name} at {rate:?}: {:?} {} {} Hz", status.digital, codec, audio_rate);
        }
    }
}
