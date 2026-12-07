//! Bounded asynchronous USB microphone packetizer. Variable 11/12/13-sample
//! packets absorb CMX918-vs-USB crystal drift without dropping normal samples.
#[cfg(feature = "drm-hf")]
extern crate alloc;

pub const MAX_PACKET_BYTES: usize = 26;
const CAPACITY: usize = 384;
const TARGET: usize = 96;
const FT8_CAPACITY: usize = 2048;
const FT8_TARGET: usize = 960; // 80 ms at 12 kHz

pub struct AudioQueue {
    samples: [i16; CAPACITY],
    #[cfg(feature = "drm-hf")]
    extended: alloc::vec::Vec<i16>,
    head: usize,
    len: usize,
    primed: bool,
    pub underruns: u32,
    pub overruns: u32,
}
impl Default for AudioQueue {
    fn default() -> Self {
        Self::new()
    }
}
impl AudioQueue {
    pub const fn new() -> Self {
        Self {
            samples: [0; CAPACITY],
            #[cfg(feature = "drm-hf")]
            extended: alloc::vec::Vec::new(),
            head: 0,
            len: 0,
            primed: false,
            underruns: 0,
            overruns: 0,
        }
    }
    /// Optional PSRAM storage for the live USB stream. Install at startup,
    /// before the endpoint or sample producer starts.
    #[cfg(feature = "drm-hf")]
    pub fn with_audio_reserve() -> Option<Self> {
        let mut q = Self::new();
        q.extended.try_reserve_exact(FT8_CAPACITY).ok()?;
        q.extended.resize(FT8_CAPACITY, 0);
        Some(q)
    }

    fn ring(&mut self) -> &mut [i16] {
        #[cfg(feature = "drm-hf")]
        if !self.extended.is_empty() {
            return &mut self.extended;
        }
        &mut self.samples
    }

    /// Configuration/lifecycle boundaries retain counters but invalidate audio.
    pub fn clear(&mut self) {
        self.head = 0;
        self.len = 0;
        self.primed = false;
    }
    pub fn push(&mut self, samples: &[i16]) {
        let capacity = self.ring().len();
        if self.len + samples.len() > capacity {
            self.overruns = self.overruns.saturating_add(1);
            self.clear();
        }
        if samples.len() > capacity {
            return;
        }
        let tail = (self.head + self.len) % capacity;
        let first = samples.len().min(capacity - tail);
        let ring = self.ring();
        ring[tail..tail + first].copy_from_slice(&samples[..first]);
        ring[..samples.len() - first].copy_from_slice(&samples[first..]);
        self.len += samples.len();
    }
    pub fn packet(&mut self, bytes: &mut [u8; MAX_PACKET_BYTES]) -> usize {
        self.packet_for_capture(bytes, false)
    }

    pub fn packet_for_capture(
        &mut self,
        bytes: &mut [u8; MAX_PACKET_BYTES],
        extended_reserve: bool,
    ) -> usize {
        let capacity = self.ring().len();
        let target = if extended_reserve && capacity >= FT8_CAPACITY {
            FT8_TARGET
        } else {
            TARGET
        };
        bytes.fill(0);
        if !self.primed {
            if self.len < target {
                return 24;
            }
            self.primed = true;
        }
        let count = if self.len > target + 24 {
            13
        } else if self.len < target - 24 {
            11
        } else {
            12
        };
        if self.len < count {
            self.underruns = self.underruns.saturating_add(1);
            self.clear();
            return 24;
        }
        let mut head = self.head;
        let ring = self.ring();
        for chunk in bytes[..count * 2].chunks_exact_mut(2) {
            chunk.copy_from_slice(&ring[head].to_le_bytes());
            head += 1;
            if head == capacity {
                head = 0;
            }
        }
        self.head = head;
        self.len -= count;
        count * 2
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn drift_does_not_lose_or_duplicate_samples() {
        for rate in [11994u64, 12000, 12006] {
            let mut q = AudioQueue::new();
            let mut data = [0; MAX_PACKET_BYTES];
            let mut produced = 0u64;
            let mut consumed = 0u64;
            // 30 simulated seconds with 2 ms DMA blocks and +/-500 ppm clocks.
            for ms in 1..=30000 {
                let due = ms * rate / 1000;
                while produced + 24 <= due {
                    let mut block = [0i16; 24];
                    for (i, v) in block.iter_mut().enumerate() {
                        *v = ((produced + i as u64) % 30000 + 1) as i16;
                    }
                    q.push(&block);
                    produced += 24;
                }
                let len = q.packet(&mut data);
                for b in data[..len].chunks_exact(2) {
                    let v = i16::from_le_bytes([b[0], b[1]]);
                    if v != 0 {
                        assert_eq!(v, (consumed % 30000 + 1) as i16);
                        consumed += 1;
                    }
                }
            }
            assert_eq!(q.underruns, 0);
            assert_eq!(q.overruns, 0);
            assert!((48..144).contains(&(produced - consumed)));
        }
    }
    #[cfg(feature = "drm-hf")]
    #[test]
    fn ft8_usb_preserves_sample_order_across_repeated_producer_delays() {
        let mut q = AudioQueue::with_audio_reserve().unwrap();
        let mut packet = [0; MAX_PACKET_BYTES];
        let mut produced = 0u32;
        let mut consumed = 0u32;
        // A 60 ms delay every second followed by the demodulator catching up.
        // Include both transitions while the host keeps the endpoint open.
        for ms in 1..10_000 {
            let ft8 = (1000..9000).contains(&ms);
            if !ft8 || ms < 2000 || ms % 1000 >= 60 {
                while produced < ms * 12 {
                    let block = core::array::from_fn::<_, 12, _>(|i| {
                        ((produced + i as u32) % 30_000 + 1) as i16
                    });
                    q.push(&block);
                    produced += 12;
                }
            }
            let len = q.packet_for_capture(&mut packet, ft8);
            for b in packet[..len].chunks_exact(2) {
                let sample = i16::from_le_bytes([b[0], b[1]]);
                if consumed == 0 && sample == 0 {
                    continue;
                }
                assert_eq!(sample, (consumed % 30_000 + 1) as i16);
                consumed += 1;
            }
        }
        assert_eq!((q.underruns, q.overruns), (0, 0));
    }

    #[test]
    fn stalls_and_configuration_changes_discard_stale_audio() {
        let mut q = AudioQueue::new();
        let mut bytes = [0; MAX_PACKET_BYTES];
        q.push(&[100; 384]);
        q.push(&[200; 96]);
        assert_eq!(q.overruns, 1);
        q.packet(&mut bytes);
        assert_eq!(&bytes[..2], &200i16.to_le_bytes());
        for _ in 0..20 {
            q.packet(&mut bytes);
        }
        assert_eq!(q.underruns, 1);
        assert_eq!(bytes, [0; MAX_PACKET_BYTES]);
        q.push(&[100; 96]);
        q.clear();
        q.packet(&mut bytes);
        assert_eq!(bytes, [0; MAX_PACKET_BYTES]);
    }
}
