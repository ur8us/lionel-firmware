use astra918_firmware::lionel_dmr::{Activity, Air, Decoder, Link, SlotInfo};

const FIXTURE: &[u8] = include_bytes!("data/dmr-two-slot.bin");

#[test]
fn last_heard_call_is_visible_when_ids_are_missing_in_voice_or_after_a_gap() {
    let old = Link { source: 2931234, destination: 2931, private_call: false, privacy: false };
    let new = Link { source: 2935678, destination: 91, ..old };
    for activity in [Activity::Voice, Activity::None] {
        let info = SlotInfo { activity, ..SlotInfo::default() };
        assert_eq!(info.displayed_link(Some(old)), Some((old, true)));
        assert_eq!(info.displayed_link(None), None);
    }
    let end = SlotInfo { activity: Activity::End, link: Some(old), ..SlotInfo::default() };
    assert_eq!(end.displayed_link(Some(old)), Some((old, true)));
    let reacquired = SlotInfo { activity: Activity::Voice, link: Some(new), ..end };
    assert_eq!(reacquired.displayed_link(Some(old)), Some((new, false)));
}

#[test]
fn repeater_slots_find_expected_calls_even_with_carrier_offset_and_inversion() {
    for sense in [1, -1] {
        let mut decoder = Decoder::default();
        let mut calls = [None; 2];
        let mut voices = [0; 2];
        let mut colours = [None; 2];
        for &byte in FIXTURE.iter().cycle().take(FIXTURE.len() * 3) {
            for shift in [6, 4, 2, 0] {
                let symbol = [648, 1944, -648, -1944][usize::from(byte >> shift & 3)];
                for position in 0..10 {
                    let offset = 2800 + (position % 3 - 1) * 25;
                    if let Some(burst) = decoder.push(sense * symbol + offset) {
                        let slot = usize::from(burst.slot);
                        if let Some(link) = burst.info.link {
                            calls[slot] = Some(link);
                        }
                        if burst.info.colour.is_some() {
                            colours[slot] = burst.info.colour;
                        }
                        if burst.info.activity == Activity::Voice && burst.voice.is_some() {
                            voices[slot] += 1;
                        }
                    }
                }
            }
        }
        assert_eq!(
            calls,
            [
                Some(Link {
                    source: 2931234,
                    destination: 2931,
                    private_call: false,
                    privacy: false
                }),
                Some(Link {
                    source: 2935678,
                    destination: 91,
                    private_call: false,
                    privacy: false
                }),
            ],
            "spectral sense {sense}"
        );
        assert_eq!(colours, [Some(1), Some(1)]);
        assert!(voices.iter().all(|&count| count >= 8), "{voices:?}");
    }
}

#[test]
#[cfg(not(feature = "basic-receiver"))]
fn known_voice_fixture_yields_nonzero_twelve_khz_pcm() {
    use astra918_firmware::lionel_dmr_voice::{FRAME_SAMPLES, Voice};

    let mut decoder = Decoder::default();
    let mut voice = Voice::default();
    let mut total = 0;
    let mut peak = 0;
    for &byte in FIXTURE {
        for shift in [6, 4, 2, 0] {
            let symbol = [648, 1944, -648, -1944][usize::from(byte >> shift & 3)];
            for _ in 0..10 {
                if let Some(burst) = decoder.push(symbol)
                    && burst.slot == 0
                    && let Some(frames) = burst.voice
                {
                    for frame in frames {
                        let mut pcm = [0; FRAME_SAMPLES];
                        let errors = voice.decode(&frame, &mut pcm);
                        assert_eq!(errors, 0);
                        peak =
                            peak.max(pcm.iter().map(|value| value.unsigned_abs()).max().unwrap());
                        total += pcm.len();
                    }
                }
            }
        }
    }
    assert!(total > 1920);
    assert!(peak >= 10, "voice peak {peak}");
}

#[test]
fn pulse_shaped_iq_acquires_with_clock_phase_and_frequency_offset() {
    use astra918_firmware::lionel_dsp::dmr_discriminator;

    let deviations: Vec<_> = FIXTURE
        .iter()
        .flat_map(|byte| {
            [6, 4, 2, 0]
                .map(|shift| [648.0, 1944.0, -648.0, -1944.0][usize::from(byte >> shift & 3)])
        })
        .collect();
    let kernel: Vec<_> = (-50..=50)
        .map(|sample| {
            let time = f64::from(sample) / 10.0;
            let pi = std::f64::consts::PI;
            let beta = 0.2;
            if sample == 0 {
                1.0 + beta * (4.0 / pi - 1.0)
            } else {
                ((pi * time * (1.0 - beta)).sin()
                    + 4.0 * beta * time * (pi * time * (1.0 + beta)).cos())
                    / (pi * time * (1.0 - (4.0 * beta * time).powi(2)))
            }
        })
        .collect();
    let mut decoder = Decoder::default();
    let mut phase = 0.0_f64;
    let mut previous = (12_000, 0);
    let mut received = [None; 2];
    let mut voice = [0; 2];

    for sample in 0..(2 * deviations.len() * 10) {
        let mut deviation = 8134.0;
        for (index, &weight) in kernel.iter().enumerate() {
            let at = sample + 50 - index.min(sample + 50) + 7;
            if index <= sample + 50 && at.is_multiple_of(10) {
                deviation += weight * deviations[(at / 10) % deviations.len()];
            }
        }
        phase += deviation * std::f64::consts::TAU / 48000.0;
        let current = (
            (12000.0 * phase.cos()) as i16,
            (12000.0 * phase.sin()) as i16,
        );
        if let Some(burst) = decoder.push(dmr_discriminator(previous, current)) {
            let slot = usize::from(burst.slot);
            received[slot] = burst.info.link.or(received[slot]);
            voice[slot] += usize::from(burst.voice.is_some());
        }
        previous = current;
    }
    assert_eq!(
        received.map(|link| link.map(|link| link.source)),
        [Some(2931234), Some(2935678)]
    );
    assert!(voice.iter().all(|&count| count >= 8), "{voice:?}");
}

#[test]
fn joining_ongoing_voice_recovers_embedded_link_control() {
    const BYTES_PER_SLOT: usize = 36;
    // Remove the call start and terminator. Only the voice bursts and their
    // embedded link control can establish the two talkgroups.
    let voice_only = &FIXTURE[4 * BYTES_PER_SLOT..FIXTURE.len() - 2 * BYTES_PER_SLOT];
    let mut decoder = Decoder::default();
    let mut groups = [None; 2];
    for &byte in voice_only {
        for shift in [6, 4, 2, 0] {
            let deviation = [648, 1944, -648, -1944][usize::from(byte >> shift & 3)];
            for _ in 0..10 {
                if let Some(burst) = decoder.push(deviation)
                    && let Some(link) = burst.info.link
                {
                    groups[usize::from(burst.slot)] = Some(link.destination);
                }
            }
        }
    }
    assert_eq!(groups, [Some(2931), Some(91)]);
}

#[test]
fn guarded_mobile_and_direct_bursts_decode_without_cach() {
    let repeaters = (0x755f_d7df_75f7, 0xdff5_7d75_df5d);
    let mobile: (u64, u64) = (0x7f7d_5dd5_7dfd, 0xd5d7_f77f_d757);
    let direct: [(u64, u64); 2] = [
        (0x5d57_7f77_57ff, 0xf7fd_d5dd_fd55),
        (0x7dff_d5f5_5d5f, 0xd755_7f5f_f7f5),
    ];
    for (air, syncs) in [
        (Air::Mobile, [Some(mobile), None]),
        (Air::Direct, [None, Some(direct[1])]),
        (Air::Direct, direct.map(Some)),
    ] {
        let mut decoder = Decoder::default();
        let mut calls = [None; 2];
        let mut voices = [0; 2];
        for (index, bytes) in FIXTURE.chunks_exact(36).enumerate() {
            let slot = index % 2;
            let supported = syncs[slot];
            let dibit = |symbol: usize| bytes[symbol / 4] >> (6 - 2 * (symbol % 4)) & 3;
            let sync = (66..90).fold(0, |word, symbol| (word << 2) | u64::from(dibit(symbol)));
            let replacement = supported.and_then(|(voice, data)| {
                if sync == repeaters.0 {
                    Some(voice)
                } else if sync == repeaters.1 {
                    Some(data)
                } else {
                    None
                }
            });
            for symbol in 0..144 {
                let deviation = if symbol < 12 || supported.is_none() {
                    0
                } else {
                    let value = match replacement {
                        Some(word) if (66..90).contains(&symbol) => {
                            (word >> (2 * (89 - symbol)) & 3) as u8
                        }
                        _ => dibit(symbol),
                    };
                    // Direct-slot transmitters have independent carrier offsets and polarity.
                    let level = [648, 1944, -648, -1944][usize::from(value)];
                    if slot == 0 {
                        1200 + level
                    } else {
                        -700 - level
                    }
                };
                for _ in 0..10 {
                    if let Some(burst) = decoder.push(deviation) {
                        let decoded = usize::from(burst.slot);
                        assert_eq!(decoded, slot);
                        assert_eq!(burst.info.air, Some(air));
                        assert!(supported.is_some());
                        calls[decoded] = burst.info.link.or(calls[decoded]);
                        voices[decoded] += usize::from(burst.voice.is_some());
                    }
                }
            }
        }
        for (slot, source) in [2931234, 2935678].into_iter().enumerate() {
            assert_eq!(
                calls[slot].map(|link| link.source),
                syncs[slot].map(|_| source)
            );
            assert_eq!(decoder.info(slot as u8).colour, syncs[slot].map(|_| 1));
            if syncs[slot].is_some() {
                assert!(voices[slot] >= 6, "{air:?} slot {}: {voices:?}", slot + 1);
            }
        }
    }
}
