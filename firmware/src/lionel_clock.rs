//! Speaker master-clock steering from the demodulated PCM FIFO level.
//!
//! At a 150 MHz system clock, a two-instruction PIO clock generator uses
//! divider 3125/256 for a nominal 6.144 MHz MCLK.

const MASTER_CLOCK_HZ: u32 = 6_144_000;
pub const NOMINAL_DIVIDER: f64 = nominal_divider(150_000_000);
const LIMIT_PPM: f64 = 275.0;

const fn nominal_divider(system_hz: u32) -> f64 {
    system_hz as f64 * 128.0 / MASTER_CLOCK_HZ as f64
}

pub fn initial_divider(system_hz: u32) -> u32 {
    (nominal_divider(system_hz) + 0.5) as u32
}

pub const SPEAKER_CAPACITY: usize = 4096;
/// Extra PCM reserve absorbs UI/control jitter without resetting the DAC.
pub const SPEAKER_RESERVE_MS:u32=20;

/// FIFO between receiver samples and the codec-clocked DMA task.
pub struct SpeakerQueue {
    samples: [i16; SPEAKER_CAPACITY],
    head: usize,
    len: usize,
    pub overruns: u32,
    pub underruns: u32,
}

impl SpeakerQueue {
    pub const fn new() -> Self {
        Self {
            samples: [0; SPEAKER_CAPACITY],
            head: 0,
            len: 0,
            overruns: 0,
            underruns: 0,
        }
    }

    pub fn len(&self) -> usize {
        self.len
    }
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub fn clear(&mut self) {
        self.head = 0;
        self.len = 0;
    }

    pub fn push(&mut self, samples: &[i16]) {
        if self.len + samples.len() > SPEAKER_CAPACITY {
            self.overruns = self.overruns.saturating_add(1);
            self.clear();
            return;
        }
        for &sample in samples {
            self.samples[(self.head + self.len) % SPEAKER_CAPACITY] = sample;
            self.len += 1;
        }
    }

    /// Pack each mono sample into both 16-bit I²S slots.
    pub fn take(&mut self, output: &mut [u32]) -> bool {
        if self.len < output.len() {
            self.underruns = self.underruns.saturating_add(1);
            return false;
        }
        for word in output {
            let sample = u32::from(self.samples[self.head] as u16);
            *word = (sample << 16) | sample;
            self.head = (self.head + 1) % SPEAKER_CAPACITY;
            self.len -= 1;
        }
        true
    }
}

impl Default for SpeakerQueue {
    fn default() -> Self {
        Self::new()
    }
}

/// Smooth the start of a newly primed speaker stream.
/// The queue and USB samples remain untouched; only packed DAC words change.
pub struct SpeakerFadeIn {
    total: u32,
    position: u32,
}

impl SpeakerFadeIn {
    pub fn new(sample_rate: u32) -> Self {
        Self::over_millis(sample_rate, 5)
    }

    pub fn over_millis(sample_rate: u32, duration_ms: u16) -> Self {
        Self {
            total: (sample_rate * u32::from(duration_ms) / 1000).max(1),
            position: 0,
        }
    }

    pub fn apply(&mut self, packed: &mut [u32]) {
        for word in packed {
            if self.position >= self.total {
                break;
            }
            let sample = (*word as u16) as i16;
            let scaled = (i32::from(sample) * self.position as i32 / self.total as i32) as i16;
            let bits = u32::from(scaled as u16);
            *word = (bits << 16) | bits;
            self.position += 1;
        }
    }
}

/// RP2350 DMA2: one PIO-paced audio data channel, chained to DMA3.
pub const fn speaker_dma_control() -> u32 {
    1 | (2 << 2) | (1 << 4) | (3 << 13) | (17 << 17)
}

/// RP2350 DMA3: unpaced pointer transfer, wrapping over two entries and
/// writing the next address to DMA2's trigger alias. No PIO DREQ is shared.
pub const fn speaker_control_dma_control() -> u32 {
    1 | (2 << 2) | (1 << 4) | (3 << 8) | (3 << 13) | (63 << 17) | (1 << 23)
}

/// Validate ordered completion of the two hardware DMA banks.
#[derive(Default)]
pub struct DmaBankCycle {
    next: usize,
}
impl DmaBankCycle {
    pub fn reset(&mut self) {
        self.next = 0;
    }
    /// Completion events encode bank 0 as bit 2 and bank 1 as bit 3.
    /// Missing, simultaneous or out-of-order events are discontinuities.
    pub fn completed(&self, flags: u32) -> Option<usize> {
        (flags == 1 << (2 + self.next)).then_some(self.next)
    }
    pub fn rearmed(&mut self, index: usize) -> bool {
        if index != self.next {
            return false;
        }
        self.next = 1 - self.next;
        true
    }
}

/// Filters out the expected PIO TX stall before the first DMA buffer is queued.
/// Once streaming, every observed stall represents an output discontinuity.
#[derive(Default)]
pub struct TxStallMonitor {
    armed: bool,
}

impl TxStallMonitor {
    pub fn observe(&mut self, stalled: bool) -> bool {
        let unexpected = self.armed && stalled;
        self.armed = true;
        unexpected
    }

    pub fn reset(&mut self) {
        self.armed = false;
    }
}

pub struct ClockSteering {
    sample_rate: u32,
    target: usize,
    nominal_divider: f64,
    filtered_error: f64,
    integral: f64,
    dither: f64,
}

impl ClockSteering {
    pub fn new(sample_rate: u32, target: usize) -> Option<Self> {
        Self::with_system_clock(sample_rate, target, 150_000_000)
    }

    pub fn with_system_clock(sample_rate: u32, target: usize, system_hz: u32) -> Option<Self> {
        if ![12_000, 48_000].contains(&sample_rate) || target == 0 {
            return None;
        }
        Some(Self {
            sample_rate,
            target,
            nominal_divider: nominal_divider(system_hz),
            filtered_error: 0.0,
            integral: 0.0,
            dither: 0.0,
        })
    }

    /// Returns a raw 16.8 PIO divider code and requested correction in ppm.
    /// Call once every 4 ms, at a consistent point in the DMA refill cycle.
    pub fn update(&mut self, occupancy: usize) -> (u32, f64) {
        let error = (occupancy as f64 - self.target as f64) * 12_000.0 / self.sample_rate as f64;
        self.filtered_error += 0.004 * (error - self.filtered_error);
        self.integral = (self.integral + 0.00032 * self.filtered_error).clamp(-250.0, 250.0);
        let ppm = (self.integral + 4.0 * self.filtered_error).clamp(-LIMIT_PPM, LIMIT_PPM);
        let requested = self.nominal_divider / (1.0 + ppm * 1e-6);
        let base = requested as u32;
        self.dither += requested - f64::from(base);
        let code = if self.dither >= 1.0 {
            self.dither -= 1.0;
            base + 1
        } else {
            base
        };
        (code, ppm)
    }

    /// Reset after a rate change or source discontinuity.
    pub fn reset(&mut self) {
        self.filtered_error = 0.0;
        self.integral = 0.0;
        self.dither = 0.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn output_clock_matches_the_dac_at_every_system_speed() {
        for (system_hz, expected) in [
            (150_000_000, 3125), (180_000_000, 3750),
            (240_000_000, 5000), (252_000_000, 5250),
            (288_000_000, 6000),
        ] {
            assert_eq!(initial_divider(system_hz), expected);
            for rate in [12_000, 48_000] {
                let mut controller = ClockSteering::with_system_clock(rate, 240, system_hz).unwrap();
                assert_eq!(controller.update(240), (expected, 0.0));
                assert_eq!(u64::from(system_hz) * 128 / u64::from(expected), 6_144_000);
            }
        }
    }

    #[test]
    fn speaker_fade_preserves_slots_and_runs_once_across_bank_boundaries() {
        for (rate, duration_ms) in [(12_000, 5), (48_000, 5), (12_000, 40), (48_000, 40)] {
            let mut fade = SpeakerFadeIn::over_millis(rate, duration_ms);
            let total = (rate * u32::from(duration_ms) / 1000) as usize;
            let mut storage = [0x8000_8000; 1927];
            let samples = &mut storage[..total + 7];
            for bank in samples.chunks_mut((rate * 16 / 1000) as usize) {
                fade.apply(bank);
            }
            assert_eq!(samples[0], 0);
            for (index, &word) in samples.iter().enumerate() {
                assert_eq!(word as u16, (word >> 16) as u16);
                let expected = if index < total {
                    (-32768_i32 * index as i32 / total as i32) as i16
                } else {
                    i16::MIN
                };
                assert_eq!(word as u16 as i16, expected);
            }
        }
    }

    #[test]
    fn independent_clocks_keep_fifo_bounded() {
        for rate in [12_000u32, 48_000] {
            for drift in [-200.0, -50.0, 0.0, 50.0, 200.0] {
                let target = (rate as usize * 16) / 1000;
                let mut controller = ClockSteering::new(rate, target).unwrap();
                let mut produced = 0.0;
                let mut consumed = 0.0;
                let mut low = target;
                let mut high = target;
                for _ in 0..450_000 {
                    let fill = (target as i64 + produced as i64 - consumed as i64) as usize;
                    let (divider, _) = controller.update(fill);
                    produced += f64::from(rate) * (1.0 + drift * 1e-6) * 0.004;
                    consumed += f64::from(rate) * NOMINAL_DIVIDER / f64::from(divider) * 0.004;
                    low = low.min(fill);
                    high = high.max(fill);
                }
                assert!(
                    low > 0 && high < 2 * target,
                    "{rate}, {drift}: {low}..{high}"
                );
            }
        }
    }

    #[test]
    fn dma_control_words_match_rp2350_pac_fields() {
        use rp_pac::dma::{regs::CtrlTrig, vals::DataSize};
        let data = CtrlTrig(speaker_dma_control());
        assert!(data.en());
        assert_eq!(data.data_size(), DataSize::SIZE_WORD);
        assert!(data.incr_read());
        assert!(!data.incr_write());
        assert_eq!(data.chain_to(), 3);
        assert_eq!(data.treq_sel().to_bits(), 17); // PIO2 TX SM1
        assert!(!data.irq_quiet());
        assert!(!data.bswap());
        let control = CtrlTrig(speaker_control_dma_control());
        assert!(control.en());
        assert_eq!(control.data_size(), DataSize::SIZE_WORD);
        assert!(control.incr_read());
        assert!(!control.incr_write());
        assert_eq!(control.ring_size(), 3); // two 32-bit pointers
        assert!(!control.ring_sel()); // read-address ring
        assert_eq!(control.chain_to(), 3); // no further channel
        assert_eq!(control.treq_sel().to_bits(), 63); // permanent request
        assert!(control.irq_quiet());
    }

    #[test]
    fn dma_bank_cycle_rejects_late_or_reordered_completions() {
        let mut cycle = DmaBankCycle::default();
        assert_eq!(cycle.completed(4), Some(0));
        assert!(!cycle.rearmed(1));
        assert!(cycle.rearmed(0));
        assert_eq!(cycle.completed(8), Some(1));
        assert_eq!(cycle.completed(12), None);
        assert_eq!(cycle.completed(4), None);
        assert!(cycle.rearmed(1));
        assert_eq!(cycle.completed(4), Some(0));
        cycle.reset();
        assert_eq!(cycle.completed(4), Some(0));
    }

    #[test]
    fn tx_stall_monitor_ignores_only_expected_stream_start() {
        let mut monitor = TxStallMonitor::default();
        assert!(!monitor.observe(true));
        assert!(!monitor.observe(false));
        assert!(monitor.observe(true));
        monitor.reset();
        assert!(!monitor.observe(true));
        assert!(monitor.observe(true));
    }

    #[test]
    fn correction_consumes_faster_when_fifo_rises() {
        let mut controller = ClockSteering::new(12_000, 192).unwrap();
        let (_, correction) = controller.update(220);
        assert!(correction > 0.0);
        controller.reset();
        let (_, correction) = controller.update(160);
        assert!(correction < 0.0);
        assert!(ClockSteering::new(24_000, 1).is_none());
    }

    #[test]
    fn speaker_fifo_preserves_order_and_stereo_slot_bits() {
        let mut queue = SpeakerQueue::new();
        queue.push(&[-32768, -1, 0, 32767]);
        let mut words = [0; 4];
        assert!(queue.take(&mut words));
        assert_eq!(words, [0x80008000, 0xffffffff, 0, 0x7fff7fff]);
        assert!(!queue.take(&mut words));
        assert_eq!(queue.underruns, 1);
    }
}
