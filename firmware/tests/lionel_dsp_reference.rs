//! Analytic frequency-domain reference independent of the runtime FIR implementation.
use astra918_firmware::lionel_dsp::Wfm;
use std::f64::consts::PI;

fn reference_wfm_gain(audio_hz: f64, tau_us: f64, cutoff_hz: f64) -> f64 {
    // Direct frequency response of the specified windowed-sinc low-pass,
    // followed by the 19 kHz notch and the one-pole de-emphasis filter.
    let mut taps = [0.0; 201];
    for (n, tap) in taps.iter_mut().enumerate() {
        let x = n as f64 - 100.0;
        let sinc = if x == 0.0 {
            2.0 * cutoff_hz / 480_000.0
        } else {
            (2.0 * PI * cutoff_hz * x / 480_000.0).sin() / (PI * x)
        };
        let w = 2.0 * PI * n as f64 / 200.0;
        *tap = sinc * (0.42 - 0.5 * w.cos() + 0.08 * (2.0 * w).cos());
    }
    let sum: f64 = taps.iter().sum();
    let (mut re, mut im) = (0.0, 0.0);
    for (n, tap) in taps.iter().enumerate() {
        let phase = -2.0 * PI * audio_hz * n as f64 / 480_000.0;
        re += tap / sum * phase.cos();
        im += tap / sum * phase.sin();
    }
    let fir = re.hypot(im);
    let omega = 2.0 * PI * audio_hz / 48_000.0;
    let c = (2.0 * PI * 19_000.0 / 48_000.0).cos();
    let radius = 0.97;
    let gain = (1.0 - 2.0 * radius * c + radius * radius) / (2.0 - 2.0 * c);
    let response = |r: f64| {
        (1.0 - 2.0 * r * c * omega.cos() + r * r * (2.0 * omega).cos())
            .hypot(2.0 * r * c * omega.sin() - r * r * (2.0 * omega).sin())
    };
    let notch = gain * response(1.0) / response(radius);
    let alpha = 1.0 - (-1.0 / (48_000.0 * tau_us * 1e-6)).exp();
    let deemphasis = alpha / (1.0 - (1.0 - alpha) * omega.cos()).hypot((1.0 - alpha) * omega.sin());
    fir * notch * deemphasis
}

#[test]
fn wide_fm_amplitude_matches_frequency_domain_reference() {
    for tau in [50_u8, 75] {
        for hz in [1_000.0, 4_000.0, 9_000.0] {
            let mut decoder = Wfm::new(15_000, tau).unwrap();
            let mut carrier_phase = 0.0_f64;
            let mut re = 0.0_f64;
            let mut im = 0.0_f64;
            let mut samples = 0_u32;
            for n in 0..144_000 {
                let modulation = (2.0 * PI * hz * n as f64 / 480_000.0).sin();
                carrier_phase += 2.0 * PI * 30_000.0 * modulation / 480_000.0;
                let (speaker, _) = decoder.process(
                    (16_000.0 * carrier_phase.cos()) as i16,
                    (16_000.0 * carrier_phase.sin()) as i16,
                );
                if n >= 48_000
                    && let Some(value) = speaker
                {
                    let angle = 2.0 * PI * hz * n as f64 / 480_000.0;
                    re += f64::from(value) * angle.cos();
                    im += f64::from(value) * angle.sin();
                    samples += 1;
                }
            }
            let measured = 2.0 * re.hypot(im) / f64::from(samples);
            let expected = 30_000.0 / 75_000.0 * reference_wfm_gain(hz, f64::from(tau), 15_000.0);
            let error_db = 20.0 * (measured / expected).log10();
            println!(
                "WFM tau_us={tau} hz={hz:.0} samples={samples} measured={measured:.8} reference={expected:.8} error_db={error_db:.5}"
            );
            assert!(
                error_db.abs() < 0.15,
                "{hz} Hz, {tau} us: measured {measured}, expected {expected}, error {error_db} dB"
            );
        }
    }
}

#[test]
fn wfm_preset_response_near_upper_passband_matches_reference() {
    for cutoff in [8_000_u16, 12_000, 15_000] {
        for hz in [1_000.0, f64::from(cutoff) - 3_000.0] {
            let mut decoder = Wfm::new(cutoff, 50).unwrap();
            let (mut phase, mut re, mut im) = (0.0_f64, 0.0_f64, 0.0_f64);
            let mut count = 0;
            for n in 0..48_000 {
                let angle = 2.0 * PI * hz * n as f64 / 480_000.0;
                phase += 2.0 * PI * 30_000.0 * angle.sin() / 480_000.0;
                let (sample, _) = decoder.process(
                    (16_000.0 * phase.cos()) as i16,
                    (16_000.0 * phase.sin()) as i16,
                );
                if n >= 4_800
                    && let Some(sample) = sample
                {
                    re += f64::from(sample) * angle.cos();
                    im += f64::from(sample) * angle.sin();
                    count += 1;
                }
            }
            let measured = 2.0 * re.hypot(im) / f64::from(count);
            let expected = 30_000.0 / 75_000.0 * reference_wfm_gain(hz, 50.0, f64::from(cutoff));
            let error_db = 20.0 * (measured / expected).log10();
            println!(
                "WFM_PRESET cutoff={cutoff} hz={hz:.0} samples={count} measured={measured:.8} reference={expected:.8} error_db={error_db:.5}"
            );
            assert!(
                error_db.abs() < 0.15,
                "cutoff={cutoff} hz={hz} error={error_db}"
            );
        }
    }
}

#[test]
fn am_amplitude_and_dc_match_an_analytic_reference() {
    use astra918_firmware::lionel_dsp::Am;
    for frequency in [1_000.0_f64, 2_000.0] {
        let mut taps = [0.0_f64; 81];
        for (n, tap) in taps.iter_mut().enumerate() {
            let x = n as f64 - 40.0;
            let sinc = if x == 0.0 {
                2.0 * 3_500.0 / 24_000.0
            } else {
                (2.0 * PI * 3_500.0 * x / 24_000.0).sin() / (PI * x)
            };
            let angle = 2.0 * PI * n as f64 / 80.0;
            *tap = sinc * (0.42 - 0.5 * angle.cos() + 0.08 * (2.0 * angle).cos());
        }
        let total: f64 = taps.iter().sum();
        let (mut fir_re, mut fir_im) = (0.0_f64, 0.0_f64);
        for (n, tap) in taps.iter().enumerate() {
            let angle = 2.0 * PI * frequency * n as f64 / 24_000.0;
            fir_re += tap * angle.cos() / total;
            fir_im += tap * angle.sin() / total;
        }
        let fir_gain = fir_re.hypot(fir_im);
        let omega = 2.0 * PI * frequency / 24_000.0;
        let pole = 0.999_f64;
        let highpass = pole * (1.0 - omega.cos()).hypot(omega.sin())
            / (1.0 - pole * omega.cos()).hypot(pole * omega.sin());
        for depth in [0.25_f64, 0.5] {
            let mut decoder = Am::new(3500).unwrap();
            let (mut re, mut im, mut dc) = (0.0_f64, 0.0_f64, 0.0_f64);
            let mut count = 0;
            for n in 0..48_000 {
                let phase = 2.0 * PI * frequency * n as f64 / 24_000.0;
                let input = (12_000.0 * (1.0 + depth * phase.sin())) as i16;
                if let Some(sample) = decoder.process(input, 0)
                    && n >= 24_000
                {
                    re += f64::from(sample) * phase.cos();
                    im += f64::from(sample) * phase.sin();
                    dc += f64::from(sample);
                    count += 1;
                }
            }
            let measured = 2.0 * re.hypot(im) / count as f64;
            let expected = 12_000.0 / 32_768.0 * depth * fir_gain.powi(2) * highpass;
            let error_db = 20.0 * (measured / expected).log10();
            println!(
                "AM hz={frequency:.0} depth={depth:.2} samples={count} measured={measured:.8} reference={expected:.8} error_db={error_db:.5} dc={:.8}",
                dc / count as f64
            );
            assert!(
                error_db.abs() < 0.05,
                "{frequency} Hz depth {depth}: {error_db} dB"
            );
            assert!((dc / count as f64).abs() < 0.0001);
        }
    }
}

fn blackman_lowpass_gain(taps: usize, cutoff: f64, sample_rate: f64, frequency: f64) -> f64 {
    let mut sum = 0.0;
    let (mut re, mut im) = (0.0, 0.0);
    for n in 0..taps {
        let t = n as f64 - (taps - 1) as f64 / 2.0;
        let sinc = if t == 0.0 {
            2.0 * cutoff / sample_rate
        } else {
            (2.0 * PI * cutoff * t / sample_rate).sin() / (PI * t)
        };
        let window_angle = 2.0 * PI * n as f64 / (taps - 1) as f64;
        let c = sinc * (0.42 - 0.5 * window_angle.cos() + 0.08 * (2.0 * window_angle).cos());
        let angle = 2.0 * PI * frequency * n as f64 / sample_rate;
        sum += c;
        re += c * angle.cos();
        im += c * angle.sin();
    }
    re.hypot(im) / sum
}

#[test]
fn narrow_fm_gain_follows_independent_filter_reference() {
    use astra918_firmware::lionel_dsp::Nfm;
    for hz in [500.0_f64, 1_000.0, 2_000.0] {
        let mut decoder = Nfm::new(3000, 0.0).unwrap();
        let mut inverted = Nfm::new(3000, 0.0).unwrap();
        let mut carrier_phase = 0.0_f64;
        let (mut re, mut im) = (0.0_f64, 0.0_f64);
        let mut count = 0;
        for n in 0..96_000 {
            let angle = 2.0 * PI * hz * n as f64 / 48_000.0;
            carrier_phase += 2.0 * PI * 200.0 * angle.sin() / 48_000.0;
            let i = (16_000.0 * carrier_phase.cos()) as i16;
            let q = (16_000.0 * carrier_phase.sin()) as i16;
            let sample = decoder.process(i, q);
            let reverse = inverted.process(i, -q);
            if let (Some(sample), Some(reverse)) = (sample, reverse)
                && n >= 48_000
            {
                assert!((sample + reverse).abs() < 0.000_01);
                re += f64::from(sample) * angle.cos();
                im += f64::from(sample) * angle.sin();
                count += 1;
            }
        }
        let measured = 2.0 * re.hypot(im) / count as f64;
        let w = 2.0 * PI * hz / 12_000.0;
        let dc_pole = 0.99_f64;
        let highpass = dc_pole * (1.0 - w.cos()).hypot(w.sin())
            / (1.0 - dc_pole * w.cos()).hypot(dc_pole * w.sin());
        let alpha = 1.0 - (-1.0_f64 / (12_000.0 * 750e-6)).exp();
        let deemphasis = alpha / (1.0 - (1.0 - alpha) * w.cos()).hypot((1.0 - alpha) * w.sin());
        let expected = 200.0 / 2_500.0
            * blackman_lowpass_gain(81, 7500.0, 48_000.0, hz)
            * blackman_lowpass_gain(81, 3000.0, 48_000.0, hz)
            * highpass
            * deemphasis;
        let error_db = 20.0 * (measured / expected).log10();
        println!(
            "NFM hz={hz:.0} samples={count} measured={measured:.8} reference={expected:.8} error_db={error_db:.5}"
        );
        assert!(
            error_db.abs() < 0.12,
            "{hz} Hz: measured {measured}, expected {expected}, error {error_db} dB"
        );
    }
}

#[test]
fn sideband_presets_match_independent_complex_frequency_response() {
    use astra918_firmware::lionel::{Mode, Settings};
    use astra918_firmware::lionel_dsp::ReceiveDsp;

    fn reference(width: u16, frequency: f64) -> f64 {
        let center = 300.0 + f64::from(width) / 2.0;
        let mut re = 0.0;
        let mut im = 0.0;
        for n in 0..513 {
            let t = n as f64 - 256.0;
            let x = f64::from(width) * t / 24_000.0;
            let sinc = if x == 0.0 {
                1.0
            } else {
                (PI * x).sin() / (PI * x)
            };
            let w = 2.0 * PI * n as f64 / 512.0;
            let amplitude = f64::from(width) / 24_000.0
                * sinc
                * (0.42 - 0.5 * w.cos() + 0.08 * (2.0 * w).cos());
            let angle = 2.0 * PI * (center * t - frequency * n as f64) / 24_000.0;
            re += amplitude * angle.cos();
            im += amplitude * angle.sin();
        }
        re.hypot(im)
    }
    fn measure(mode: Mode, width: u16, frequency: f64) -> f64 {
        let mut settings = Settings {
            mode,
            ..Settings::default()
        };
        assert!(settings.set_filter(width));
        let mut decoder = ReceiveDsp::new(&settings).unwrap();
        let (mut re, mut im, mut count) = (0.0, 0.0, 0);
        for n in 0..4800 {
            let angle = 2.0 * PI * frequency * n as f64 / 24_000.0;
            let out = decoder.process(
                (12000.0 * angle.cos()) as i16,
                (12000.0 * angle.sin()) as i16,
            );
            if n >= 1200
                && let Some(sample) = out.speaker
            {
                re += f64::from(sample) * angle.cos();
                im += f64::from(sample) * angle.sin();
                count += 1;
            }
        }
        2.0 * re.hypot(im) / f64::from(count)
    }
    for mode in [Mode::Usb, Mode::Lsb] {
        let sign = if mode == Mode::Usb { 1.0 } else { -1.0 };
        for width in mode.filters() {
            for hz in [500.0, 1200.0, 2000.0, 300.0 + f64::from(width) - 200.0] {
                let actual = measure(mode, width, sign * hz);
                let expected = 12000.0 * reference(width, hz);
                let error_db = 20.0 * (actual / expected).log10();
                println!(
                    "SSB mode={mode:?} width={width} hz={hz:.0} measured={actual:.6} reference={expected:.6} error_db={error_db:.5}"
                );
                assert!(
                    error_db.abs() < 0.05,
                    "{mode:?} {width} Hz {hz} Hz: {error_db} dB"
                );
            }
            // The displayed width is bounded by the half-amplitude points.
            // Check both edges against the actual runtime decoder, and also
            // check points 200 Hz inside the passband against its centre.
            let centre = measure(mode, width, sign * (300.0 + f64::from(width) / 2.0));
            for edge in [300.0, 300.0 + f64::from(width)] {
                let edge_db = 20.0 * (measure(mode, width, sign * edge) / centre).log10();
                let inside = if edge == 300.0 {
                    edge + 200.0
                } else {
                    edge - 200.0
                };
                let inside_db = 20.0 * (measure(mode, width, sign * inside) / centre).log10();
                println!(
                    "SSB_EDGE mode={mode:?} width={width} hz={edge:.0} edge_db={edge_db:.3} inside_db={inside_db:.3}"
                );
                assert!(
                    (-6.6..-5.5).contains(&edge_db),
                    "{mode:?} {width} edge {edge}: {edge_db} dB"
                );
                assert!(
                    inside_db.abs() < 1.0,
                    "{mode:?} {width} inside {inside}: {inside_db} dB"
                );
            }
            let wanted = measure(mode, width, sign * 1200.0);
            let mirror = measure(mode, width, -sign * 1200.0);
            let folding = measure(mode, width, sign * 10_800.0);
            println!(
                "SSB_REJECTION mode={mode:?} width={width} mirror_db_floor1lsb={:.2} folding_db_floor1lsb={:.2}",
                20.0 * (wanted / mirror.max(1.0)).log10(),
                20.0 * (wanted / folding.max(1.0)).log10()
            );
            assert!(
                mirror < wanted / 1000.0,
                "{mode:?} {width}: mirror {mirror} wanted {wanted}"
            );
            assert!(
                folding < wanted / 1000.0,
                "{mode:?} {width}: folding {folding} wanted {wanted}"
            );
        }
    }
}

#[test]
fn cw_pitch_and_all_bandwidths_match_analytic_reference() {
    use astra918_firmware::lionel_dsp::Cw;

    fn measure(width: u16, pitch: u16, offset: f64) -> f64 {
        let mut decoder = Cw::new(width, pitch).unwrap();
        let target_hz = f64::from(pitch) + offset;
        let (mut re, mut im, mut count) = (0.0, 0.0, 0_u32);
        for n in 0..12_000 {
            let phase = 2.0 * PI * offset * n as f64 / 12_000.0;
            let sample = decoder.process(
                (16_000.0 * phase.cos()) as i16,
                (16_000.0 * phase.sin()) as i16,
            );
            if n >= 2400 {
                let output_phase = 2.0 * PI * target_hz * n as f64 / 12_000.0;
                re += f64::from(sample) * output_phase.cos();
                im += f64::from(sample) * output_phase.sin();
                count += 1;
            }
        }
        2.0 * re.hypot(im) / f64::from(count)
    }

    for width in [250, 500, 800] {
        for pitch in [500, 700, 900] {
            for offset in [0.0, 100.0] {
                let measured = measure(width, pitch, offset);
                let expected = 16_000.0 / 32_768.0
                    * blackman_lowpass_gain(513, f64::from(width) / 2.0, 12_000.0, offset);
                let error = 20.0 * (measured / expected).log10();
                println!(
                    "CW width={width} pitch={pitch} offset={offset:.0} measured={measured:.8} reference={expected:.8} error_db={error:.5}"
                );
                assert!(
                    error.abs() < 0.05,
                    "width={width} pitch={pitch} offset={offset}: {error} dB"
                );
            }
            let wanted = measure(width, pitch, 0.0);
            let adjacent = measure(width, pitch, 1000.0);
            println!(
                "CW_REJECTION width={width} pitch={pitch} adjacent_db={:.2}",
                20.0 * (wanted / adjacent.max(1e-12)).log10()
            );
            assert!(
                adjacent < wanted / 1000.0,
                "width={width} pitch={pitch}: {adjacent}/{wanted}"
            );
        }
    }
}

#[test]
fn all_modes_return_to_silence_after_full_scale_input() {
    use astra918_firmware::{
        lionel::{Mode, Settings},
        lionel_dsp::ReceiveDsp,
    };
    for mode in [
        Mode::Lsb,
        Mode::Usb,
        Mode::Cw,
        Mode::Am,
        Mode::Nfm,
        Mode::Wfm,
    ] {
        let settings = Settings {
            mode,
            ..Settings::default()
        };
        let rate = mode.profile().iq_rate;
        let mut decoder = ReceiveDsp::new(&settings).unwrap();
        let mut active_samples = 0;
        for n in 0..rate / 10 {
            let i = if n % 2 == 0 { i16::MAX } else { i16::MIN };
            let q = if n % 3 == 0 { i16::MIN } else { i16::MAX };
            if let Some(sample) = decoder.process(i, q).speaker
                && sample != 0
            {
                active_samples += 1;
            }
        }
        assert!(
            active_samples > 0,
            "{mode:?} did not process overload input"
        );
        let silence_inputs = if mode == Mode::Wfm { rate / 5 } else { rate };
        let mut tail_max = 0_i32;
        for n in 0..silence_inputs {
            if let Some(sample) = decoder.process(0, 0).speaker
                && n >= silence_inputs * 9 / 10
            {
                tail_max = tail_max.max(i32::from(sample).abs());
            }
        }
        assert!(tail_max <= 2, "{mode:?} residual after silence: {tail_max}");
    }
}
