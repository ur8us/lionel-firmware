//! Exercise the production FIFO and clock controller with bursty sample arrival.
use astra918_firmware::lionel_clock::{ClockSteering, NOMINAL_DIVIDER, SpeakerQueue};

#[test]
fn stalled_usb_consumer_does_not_interrupt_speaker_or_replay_old_audio() {
    use astra918_firmware::audio::{AudioQueue, MAX_PACKET_BYTES};
    for rate in [12_000_u32, 48_000] {
        let mut speaker = SpeakerQueue::new();
        let mut usb = AudioQueue::new();
        let mut source = [0_i16; 48];
        let mut bank = [0_u32; 192];
        let mut packet = [0_u8; MAX_PACKET_BYTES];
        let mut produced = 0_u32;
        let mut consumed = 0_u32;
        let mut first_resumed = None;
        for ms in 1..=600 {
            let samples_per_ms = (rate / 1000) as usize;
            for sample in &mut source[..samples_per_ms] {
                *sample = (produced % 30_000) as i16;
                produced += 1;
            }
            speaker.push(&source[..samples_per_ms]);
            usb.push(&[ms as i16; 12]);
            if ms % 4 == 0 {
                let frames = (rate / 250) as usize;
                assert!(speaker.take(&mut bank[..frames]));
                for word in &bank[..frames] {
                    let expected = consumed % 30_000;
                    assert_eq!(*word, (expected << 16) | expected);
                    consumed += 1;
                }
            }
            // A connected host stops reading for 150 ms, then resumes.
            if !(250..400).contains(&ms) {
                let size = usb.packet(&mut packet);
                for sample in packet[..size].chunks_exact(2) {
                    let value = i16::from_le_bytes([sample[0], sample[1]]);
                    if ms >= 400 && value != 0 && first_resumed.is_none() {
                        first_resumed = Some(value);
                    }
                }
            }
        }
        assert_eq!(produced, consumed);
        assert_eq!((speaker.underruns, speaker.overruns), (0, 0));
        assert!(usb.overruns > 0);
        // The 384-sample USB FIFO holds at most 32 ms of source audio.
        assert!(first_resumed.unwrap() >= 368);
    }
}

#[test]
fn speaker_sequence_survives_bursts_and_clock_drift_reversal() {
    for rate in [12_000_u32, 48_000] {
        let count = (rate / 250) as usize;
        let target = count * 4;
        let mut queue = SpeakerQueue::new();
        let mut controller = ClockSteering::new(rate, target).unwrap();
        let mut produced = 0_u64;
        let mut consumed = 0_u64;
        let mut pending_input = 0.0_f64;
        let mut pending_output = 0.0_f64;
        let mut divider = NOMINAL_DIVIDER;
        let mut low = usize::MAX;
        let mut high = 0;
        let mut batch = [0_i16; 47];
        let mut words = [0_u32; 192];
        // Prime like the firmware, then refill with varying block sizes while
        // alternately speeding up and slowing down the receiver oscillator.
        let mut add_samples = |queue: &mut SpeakerQueue, mut n: usize| {
            while n > 0 {
                let chunk = n.min(batch.len());
                for (index, sample) in batch[..chunk].iter_mut().enumerate() {
                    *sample = ((produced + index as u64) % 30_000) as i16;
                }
                queue.push(&batch[..chunk]);
                produced += chunk as u64;
                n -= chunk;
            }
        };
        add_samples(&mut queue, target);
        for ms in 0..90_000 {
            let drift_ppm = if ms < 30_000 {
                200.0
            } else if ms < 60_000 {
                -200.0
            } else {
                200.0
            };
            pending_input += f64::from(rate) * (1.0 + drift_ppm * 1e-6) / 1000.0;
            pending_output += f64::from(rate) * NOMINAL_DIVIDER / divider / 1000.0;
            // Simulate arrival in irregular blocks; the producer's samples
            // remain ordered across intermittently serviced calls.
            if ms % 3 != 0 {
                let n = pending_input as usize;
                pending_input -= n as f64;
                add_samples(&mut queue, n);
            }
            // Delay a completion service for 10 ms, then drain its backlog.
            // This models a delayed callback, not the PIO/DMA hardware itself.
            if (20_000..20_010).contains(&ms) {
                continue;
            }
            while pending_output >= count as f64 {
                pending_output -= count as f64;
                assert!(
                    queue.take(&mut words[..count]),
                    "underrun at {rate} Hz, {ms} ms"
                );
                for &word in &words[..count] {
                    let value = ((consumed % 30_000) as u32) & 0xffff;
                    assert_eq!(
                        word,
                        (value << 16) | value,
                        "sequence at {rate} Hz, {ms} ms"
                    );
                    consumed += 1;
                }
                let fill = queue.len();
                low = low.min(fill);
                high = high.max(fill);
                divider = f64::from(controller.update(fill).0);
            }
        }
        assert_eq!(queue.overruns, 0, "{rate} Hz");
        assert_eq!(queue.underruns, 0, "{rate} Hz");
        assert!(low > 0 && high < 2048, "{rate} Hz: {low}..{high}");
    }
}

#[test]
fn two_bank_model_preserves_pcm_order_and_rejects_late_completion() {
    use astra918_firmware::lionel_clock::DmaBankCycle;
    for rate in [12_000_u32, 48_000] {
        let frames = (rate / 250) as usize;
        let mut queue = SpeakerQueue::new();
        let mut cycle = DmaBankCycle::default();
        let mut banks = [[0_u32; 192]; 2];
        let mut next_in = 0_u32;
        let mut next_out = 0_u32;
        let mut input = [0_i16; 192];
        let mut supply = |queue: &mut SpeakerQueue| {
            for value in &mut input[..frames] {
                *value = (next_in % 30_000) as i16;
                next_in += 1;
            }
            queue.push(&input[..frames]);
        };
        for bank in &mut banks {
            supply(&mut queue);
            assert!(queue.take(&mut bank[..frames]));
        }
        for n in 0..15_000 {
            let index = n % 2;
            for &word in &banks[index][..frames] {
                let value = next_out % 30_000;
                assert_eq!(word, (value << 16) | value);
                next_out += 1;
            }
            assert_eq!(cycle.completed(1 << (index + 2)), Some(index));
            supply(&mut queue);
            assert!(queue.take(&mut banks[index][..frames]));
            assert!(cycle.rearmed(index));
        }
        // If both channels complete before the task can refill, their flags
        // coalesce and must cause a discontinuity rather than bank reuse.
        assert_eq!(cycle.completed(0b1100), None);
        assert_eq!(queue.underruns, 0);
        assert_eq!(queue.overruns, 0);
    }
}

#[test]
fn address_ring_stops_on_a_late_bank_instead_of_replaying_it() {
    // DMA2 plays the active bank. DMA3 reads the next pointer before the
    // completion IRQ invalidates the bank DMA2 just finished. A zero pointer
    // is a null trigger, so a missed refill deadline stops the chain.
    let mut pointers = [Some(0_usize), Some(1_usize)];
    let mut active = 0;
    let mut control_index = 1;
    let mut cycle = astra918_firmware::lionel_clock::DmaBankCycle::default();
    for _ in 0..1000 {
        let completed = active;
        active = pointers[control_index].expect("next bank was refilled");
        control_index = 1 - control_index;
        pointers[completed] = None; // completion IRQ
        assert_eq!(cycle.completed(1 << (completed + 2)), Some(completed));
        pointers[completed] = Some(completed); // refill completed
        assert!(cycle.rearmed(completed));
    }
    let completed = active;
    active = pointers[control_index].unwrap();
    control_index = 1 - control_index;
    pointers[completed] = None; // IRQ ran; refill is delayed
    assert_ne!(active, completed);
    // The next chain trigger sees zero and does not restart the stale bank.
    assert_eq!(pointers[control_index], None);
}
