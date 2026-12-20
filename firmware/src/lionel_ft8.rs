//! FT8, FT4 and FT2 extraction using the MIT-licensed ft8_lib and BSD KISS FFT.
use core::{ffi::c_void, marker::PhantomData, mem::MaybeUninit, ptr::NonNull};
use heapless::String;

unsafe extern "C" {
    fn lionel_ft8_workspace_bytes() -> usize;
    fn lionel_ft4_workspace_bytes() -> usize;
    fn lionel_ft2_workspace_bytes() -> usize;
    fn lionel_ftx_other_workspace_bytes() -> usize;
    fn lionel_ft8_init(memory: *mut c_void, bytes: usize, mode: i32) -> *mut c_void;
    fn lionel_ft_hot_bytes(mode: i32) -> usize;
    fn lionel_ft_grid_bytes(mode: i32) -> usize;
    fn lionel_ft8_late_grid_bytes() -> usize;
    fn lionel_ft8_tail_samples() -> usize;
    fn lionel_ft8_init_split(memory: *mut c_void, bytes: usize, grid: *mut c_void, grid_bytes: usize, mode: i32) -> *mut c_void;
    fn lionel_ft8_reset(decoder: *mut c_void);
    fn lionel_ft8_snapshot(decoder: *const c_void, pcm: *mut i16, count: usize) -> bool;
    fn lionel_ft8_residual_pass(decoder: *const c_void) -> u32;
    fn lionel_ft8_exchange(decoder: *mut c_void, grid: *mut u8, bytes: usize, prefix: u32) -> bool;
    fn lionel_ft8_snapshot_calls(decoder: *const c_void, grid: *mut u8, bytes: usize);
    fn lionel_ft8_restore_calls(decoder: *mut c_void);
    fn lionel_ft8_last_signal(decoder: *const c_void, signal: *mut VerifiedSignal) -> bool;
    fn lionel_ft8_cancel_signal(pcm: *mut i16, count: usize, signal: *const VerifiedSignal);
    fn lionel_ft8_search_bounded_residual(decoder: *mut c_void) -> bool;
    fn lionel_ft8_set_capture_depth(decoder: *mut c_void, deep: bool);
    fn lionel_ft8_push(decoder: *mut c_void, sample: i16) -> i32;
    fn lionel_ft8_tail_prefix(decoder: *const c_void, tail: *mut i16, count: usize) -> usize;
    fn lionel_ft8_tail_sample(decoder: *mut c_void, sample: i16, output: *mut i16) -> bool;
    fn lionel_ft8_install_tail(grid: *mut u8, grid_bytes: usize, tail: *const u8, tail_bytes: usize);
    fn lionel_ft8_start_after_silence(decoder: *mut c_void, samples: u32) -> i32;
    fn lionel_ft8_prepare(decoder: *mut c_void) -> i32;
    fn lionel_js8_prepare_slice(decoder: *mut c_void) -> bool;
    fn lionel_js8_candidate(decoder: *mut c_void, metrics: *mut i16, hz: *mut i32, start_ms: *mut i32) -> i32;
    fn lionel_ft8_slot(decoder: *mut c_void, slot: u32, tuning: u32);
    fn lionel_ft8_assisted_messages(decoder: *const c_void) -> u32;
    fn lionel_ft8_deep_messages(decoder: *const c_void) -> u32;
    fn lionel_ft8_step(decoder: *mut c_void, allow_deep: bool, text: *mut u8, hz: *mut i32, snr_db: *mut i32, start_ms: *mut i32) -> i32;
}

/// Layout of `lionel_ft8_signal_t`. Only the bridge constructs or interprets it.
#[repr(C, align(2))]
#[derive(Copy, Clone)]
pub struct VerifiedSignal([u8; 30]);

impl VerifiedSignal {
    pub fn subtract(&self, pcm: &mut [i16]) {
        unsafe { lionel_ft8_cancel_signal(pcm.as_mut_ptr(), pcm.len(), self) }
    }
}

#[derive(Debug)]
pub struct Message {
    pub audio_hz: u16,
    /// Waveform onset from capture start. Continuation display lines carry no second observation.
    pub start_ms: Option<i16>,
    pub snr_db: Option<i8>,
    pub text: String<43>,
}

#[derive(Clone, Copy)]
#[repr(i32)]
pub enum FtMode {
    Ft8 = 0,
    Ft4 = 1,
    Ft2 = 3,
}

pub struct Decoder<'a> {
    state: NonNull<c_void>,
    _memory: PhantomData<&'a mut [MaybeUninit<u64>]>,
}

impl<'a> Decoder<'a> {
    pub fn workspace_words() -> usize {
        // The C layout can differ between the host and the receiver.
        unsafe { lionel_ft8_workspace_bytes() }.div_ceil(size_of::<u64>())
    }

    pub fn hot_words(mode: FtMode) -> usize {
        unsafe { lionel_ft_hot_bytes(mode as i32) }.div_ceil(size_of::<u64>())
    }

    pub fn auxiliary_hot_words() -> usize {
        unsafe { lionel_ft_hot_bytes(4) }.div_ceil(size_of::<u64>())
    }

    pub fn grid_words(mode: FtMode) -> usize {
        unsafe { lionel_ft_grid_bytes(mode as i32) }.div_ceil(size_of::<u64>())
    }

    pub fn late_grid_words() -> usize {
        unsafe { lionel_ft8_late_grid_bytes() }.div_ceil(size_of::<u64>())
    }

    pub fn late_tail_words() -> usize {
        unsafe { lionel_ft8_tail_samples() }.div_ceil(size_of::<u64>() / size_of::<i16>())
    }

    pub fn split(mode: FtMode, hot: &'a mut [MaybeUninit<u64>], grid: &'a mut [MaybeUninit<u64>]) -> Option<Self> {
        Self::split_backend(mode as i32, hot, grid)
    }

    pub fn auxiliary(hot: &'a mut [MaybeUninit<u64>], grid: &'a mut [MaybeUninit<u64>]) -> Option<Self> {
        Self::split_backend(4, hot, grid)
    }

    fn split_backend(mode: i32, hot: &'a mut [MaybeUninit<u64>], grid: &'a mut [MaybeUninit<u64>]) -> Option<Self> {
        // Both disjoint buffers are exclusively borrowed for the decoder lifetime.
        let state = unsafe {
            lionel_ft8_init_split(hot.as_mut_ptr().cast(), size_of_val(hot),
                                  grid.as_mut_ptr().cast(), size_of_val(grid), mode)
        };
        Some(Self { state: NonNull::new(state)?, _memory: PhantomData })
    }

    pub fn ft4_workspace_words() -> usize {
        unsafe { lionel_ft4_workspace_bytes() }.div_ceil(size_of::<u64>())
    }

    pub fn ft2_workspace_words() -> usize {
        unsafe { lionel_ft2_workspace_bytes() }.div_ceil(size_of::<u64>())
    }

    pub fn other_workspace_words() -> usize {
        unsafe { lionel_ftx_other_workspace_bytes() }.div_ceil(size_of::<u64>())
    }

    pub fn new(memory: &'a mut [MaybeUninit<u64>], ft4: bool) -> Option<Self> {
        Self::with_mode(memory, i32::from(ft4))
    }

    pub fn ft2(memory: &'a mut [MaybeUninit<u64>]) -> Option<Self> {
        Self::with_mode(memory, 3)
    }

    pub(crate) fn js8(memory: &'a mut [MaybeUninit<u64>], kind: crate::lionel_decoder::DecoderKind) -> Option<Self> {
        use crate::lionel_decoder::DecoderKind;
        Self::with_mode(memory, match kind {
            DecoderKind::Js8 => 2,
            DecoderKind::Js8Fast => 5,
            DecoderKind::Js8Turbo => 6,
            DecoderKind::Js8Slow => 7,
            _ => return None,
        })
    }

    fn with_mode(memory: &'a mut [MaybeUninit<u64>], mode: i32) -> Option<Self> {
        // The bridge validates size and alignment before writing to this workspace.
        let state = unsafe {
            lionel_ft8_init(
                memory.as_mut_ptr().cast(),
                core::mem::size_of_val(memory),
                mode,
            )
        };
        Some(Self {
            state: NonNull::new(state)?,
            _memory: PhantomData,
        })
    }

    pub fn reset(&mut self) {
        // The exclusive borrow keeps the initialized C state at a stable address.
        unsafe { lionel_ft8_reset(self.state.as_ptr()) }
    }

    pub fn snapshot(&self, storage: &mut [MaybeUninit<u64>]) -> bool {
        unsafe { lionel_ft8_snapshot(self.state.as_ptr(), storage.as_mut_ptr().cast(), storage.len() * 4) }
    }

    pub fn tail_prefix(&self, storage: &mut [MaybeUninit<u64>]) -> usize {
        unsafe { lionel_ft8_tail_prefix(self.state.as_ptr(), storage.as_mut_ptr().cast(), storage.len() * 4) }
    }

    pub fn tail_sample(&mut self, sample: i16) -> Option<i16> {
        let mut output = 0;
        unsafe { lionel_ft8_tail_sample(self.state.as_ptr(), sample, &mut output) }.then_some(output)
    }

    /// # Safety
    /// All samples in the tail must be initialized before handing off the grid.
    pub unsafe fn install_tail(grid: &mut [MaybeUninit<u64>], tail: &[MaybeUninit<u64>]) {
        unsafe {
            lionel_ft8_install_tail(grid.as_mut_ptr().cast(), size_of_val(grid),
                tail.as_ptr().cast(), size_of_val(tail))
        };
    }

    pub fn residual_pass(&self) -> u32 {
        unsafe { lionel_ft8_residual_pass(self.state.as_ptr()) }
    }

    /// # Safety
    /// The grid must hold this slot's snapshot with its first `prefix` verified
    /// transmissions subtracted in publication order.
    pub unsafe fn exchange_residual(&mut self, grid: &mut [MaybeUninit<u64>], prefix: u32) -> bool {
        unsafe { lionel_ft8_exchange(self.state.as_ptr(), grid.as_mut_ptr().cast(), size_of_val(grid), prefix) }
    }

    pub fn snapshot_calls(&self, grid: &mut [MaybeUninit<u64>]) {
        unsafe { lionel_ft8_snapshot_calls(self.state.as_ptr(), grid.as_mut_ptr().cast(), size_of_val(grid)) }
    }

    /// # Safety
    /// Call once after a successful exchange and before rebuilding any spectral row.
    pub unsafe fn restore_calls(&mut self) {
        unsafe { lionel_ft8_restore_calls(self.state.as_ptr()) }
    }

    pub fn last_signal(&self) -> Option<VerifiedSignal> {
        let mut signal = MaybeUninit::uninit();
        unsafe { lionel_ft8_last_signal(self.state.as_ptr(), signal.as_mut_ptr()).then(|| signal.assume_init()) }
    }

    /// # Safety
    /// The entire residual half of the bound grid must contain initialized PCM.
    pub unsafe fn search_residual(&mut self) -> bool {
        unsafe { lionel_ft8_search_bounded_residual(self.state.as_ptr()) }
    }

    /// Choose the recording format before starting a fresh slot.
    pub fn set_capture_depth(&mut self, deep: bool) {
        unsafe { lionel_ft8_set_capture_depth(self.state.as_ptr(), deep) }
    }

    /// Reset and pad the missing start of a cycle. Returns false if the
    /// analysis window already ended and there is no room for live samples.
    pub fn start_after_silence(&mut self, samples: u32) -> bool {
        unsafe { lionel_ft8_start_after_silence(self.state.as_ptr(), samples) != 0 }
    }

    /// Returns true after one analysis window has been filled.
    pub fn push(&mut self, sample: i16) -> bool {
        unsafe { lionel_ft8_push(self.state.as_ptr(), sample) != 0 }
    }

    pub fn prepare(&mut self) -> u32 {
        unsafe { lionel_ft8_prepare(self.state.as_ptr()).max(0) as u32 }
    }

    pub(crate) fn js8_prepare_slice(&mut self) -> bool {
        unsafe { lionel_js8_prepare_slice(self.state.as_ptr()) }
    }

    pub(crate) fn next_js8_candidate(&mut self, metrics: &mut [i16; 174]) -> Option<(u16, i16)> {
        let mut start_ms = 0;
        let mut hz = 0;
        let found =
            unsafe { lionel_js8_candidate(self.state.as_ptr(), metrics.as_mut_ptr(), &mut hz, &mut start_ms) };
        (found != 0).then_some((hz as u16, start_ms as i16))
    }

    pub fn next_message(&mut self) -> Option<Message> {
        loop {
            if let core::task::Poll::Ready(result) = self.poll_message() {
                return result;
            }
        }
    }

    /// Start a UTC slot. A different tuning key (dial frequency and sideband)
    /// invalidates recent calls. A zero key disables callsign assistance.
    pub fn set_slot_context(&mut self, slot: u32, tuning: u32) {
        unsafe { lionel_ft8_slot(self.state.as_ptr(), slot, tuning) }
    }

    pub fn assisted_messages(&self) -> u32 {
        unsafe { lionel_ft8_assisted_messages(self.state.as_ptr()) }
    }

    pub fn deep_messages(&self) -> u32 {
        unsafe { lionel_ft8_deep_messages(self.state.as_ptr()) }
    }

    /// Run one bounded search or FEC step before servicing incoming PCM again.
    pub fn poll_message(&mut self) -> core::task::Poll<Option<Message>> {
        self.poll_message_with_depth(true)
    }

    pub fn poll_message_with_depth(&mut self, allow_deep: bool) -> core::task::Poll<Option<Message>> {
        use core::task::Poll;
        let mut text = [0u8; 44];
        let mut hz = 0i32;
        let mut start_ms = 0;
        let mut snr_db = 0i32;
        match unsafe { lionel_ft8_step(self.state.as_ptr(), allow_deep, text.as_mut_ptr(), &mut hz, &mut snr_db, &mut start_ms) } {
            -1 => return Poll::Pending,
            1 => {}
            _ => return Poll::Ready(None),
        }
        let len = text.iter().position(|&b| b == 0).unwrap_or(text.len());
        let Ok(message) = core::str::from_utf8(&text[..len]) else { return Poll::Pending };
        let Ok(text) = String::try_from(message) else { return Poll::Pending };
        Poll::Ready(Some(Message {
            start_ms: Some(start_ms as i16),
            audio_hz: hz.clamp(0, u16::MAX as i32) as u16,
            snr_db: i8::try_from(snr_db).ok(),
            text,
        }))
    }
}

/// Two messages per page, including their audio frequencies.
pub fn format_page(messages: &[Message], page: u8) -> String<96> {
    use core::fmt::Write;
    let mut result = String::new();
    let start = usize::from(page) * 2;
    if messages.is_empty() {
        let _ = result.push_str("NO MESSAGES");
    }
    for message in messages.iter().skip(start).take(2) {
        let _ = write!(result, "{} {}\n", message.audio_hz, message.text);
    }
    result
}
pub fn page_count(messages: &[Message]) -> u8 {
    ((messages.len() + 1) / 2).max(1) as u8
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::vec;
    #[test]
    fn message_pages_preserve_later_decodes() {
        let messages = [
            Message {
                audio_hz: 1234,
                start_ms: None,
                snr_db: None,
                text: String::try_from("CQ TEST AA00").unwrap(),
            },
            Message {
                audio_hz: 1500,
                start_ms: None,
                snr_db: None,
                text: String::try_from("K1ABC K2XYZ 73").unwrap(),
            },
            Message {
                audio_hz: 2300,
                start_ms: None,
                snr_db: None,
                text: String::try_from("CQ OTHER BB22").unwrap(),
            },
        ];
        assert_eq!(page_count(&messages), 2);
        assert!(format_page(&messages, 0).contains("K1ABC"));
        assert!(format_page(&messages, 1).contains("CQ OTHER"));
    }
    #[test]
    fn decodes_a_known_over_the_air_recording() {
        // Fixture and expected message are from ft8_lib's test/wav corpus.
        let wav = include_bytes!("../tests/data/ft8-191111_110130.wav");
        let words = Decoder::workspace_words();
        let mut workspace = vec![MaybeUninit::uninit(); words];
        assert!(Decoder::new(&mut workspace[..words - 1], false).is_none());

        for missing in [0, 18_001] {
            let mut decoder = Decoder::new(&mut workspace, false).unwrap();
            assert!(!decoder.start_after_silence(93 * 1920));
            assert!(decoder.start_after_silence(missing));
            for sample in wav[44 + 2 * missing as usize..].chunks_exact(2) {
                decoder.push(i16::from_le_bytes([sample[0], sample[1]]));
            }
            assert!(decoder.prepare() > 0);
            let mut found = false;
            while let Some(message) = decoder.next_message() {
                if message.text == "CQ R7IW LN35" {
                    assert!(message.snr_db.is_some());
                    found = true;
                }
            }
            assert!(found, "expected known CQ in recording");
            // The next session should work after another decoder used the same RAM.
            workspace.fill(MaybeUninit::new(u64::MAX));
        }
    }
    #[test]
    fn split_ft8_accepts_a_compact_grid_and_clears_the_residual_on_partial_entry() {
        let mode = FtMode::Ft8;
        let mut hot = vec![MaybeUninit::uninit(); Decoder::hot_words(mode)];
        let full = Decoder::grid_words(mode);
        let minimum = full / 2;
        let mut grid = vec![MaybeUninit::new(u64::MAX); full];
        assert!(Decoder::split(mode, &mut hot, &mut grid[..minimum - 1]).is_none());
        for words in [minimum, full] {
            grid.fill(MaybeUninit::new(u64::MAX));
            let mut decoder = Decoder::split(mode, &mut hot, &mut grid[..words]).unwrap();
            assert!(decoder.start_after_silence(12_001));
            for _ in 0..192_000 {
                if decoder.push(0) { break; }
            }
            assert!(decoder.next_message().is_none());
            if words == full {
                // Every residual sample was either padded or supplied as silence.
                assert!(grid[minimum..].iter().all(|word| unsafe { word.assume_init() } == 0));
            }
        }
    }

    #[test]
    fn extra_acquires_a_recorded_station_from_an_independent_snapshot() {
        let mode = FtMode::Ft8;
        let mut hot = vec![MaybeUninit::uninit(); Decoder::hot_words(mode)];
        let mut grid = vec![MaybeUninit::uninit(); Decoder::grid_words(mode)];
        let mut copy = vec![MaybeUninit::uninit(); grid.len()];
        let half = copy.len() / 2;
        let mut primary = Decoder::split(mode, &mut hot, &mut grid).unwrap();
        assert!(!primary.snapshot(&mut copy[half..]));
        let wav = include_bytes!("../tests/data/ft8-191111_110130.wav");
        let data = wav.windows(4).position(|w| w == b"data").unwrap() + 8;
        assert!(primary.start_after_silence(12_000));
        for sample in wav[data..].chunks_exact(2) {
            if primary.push(i16::from_le_bytes([sample[0], sample[1]])) { break; }
        }
        assert!(primary.snapshot(&mut copy[half..]));
        primary.reset();
        let mut hot = vec![MaybeUninit::uninit(); Decoder::auxiliary_hot_words()];
        assert!(Decoder::auxiliary(&mut hot, &mut copy[..half]).is_none());
        let mut second = Decoder::auxiliary(&mut hot, &mut copy).unwrap();
        // The snapshot above initialized the entire residual.
        assert!(unsafe { second.search_residual() });
        assert!(core::iter::from_fn(|| second.next_message()).any(|m| m.text == "OH3NIV ZS6S -03"
            && m.audio_hz.abs_diff(989) <= 5));
    }

    #[test]
    fn extra_accepts_a_late_transmission_without_moving_the_primary_window() {
        let mode = FtMode::Ft8;
        let words = Decoder::grid_words(mode);
        let mut hot = vec![MaybeUninit::uninit(); Decoder::hot_words(mode)];
        let mut grid = vec![MaybeUninit::uninit(); words];
        let mut primary = Decoder::split(mode, &mut hot, &mut grid).unwrap();
        let mut samples = vec![0i16; 192_000];
        let tones = b"3140652000000001005476704606021533433140652736011047517007334745455133543140652";
        // The first sample is one second before UTC. This station starts
        // nearly three seconds late, beyond the original candidate range.
        let onset = 47_040;
        let mut phase = 0.0_f64;
        for (i, sample) in samples[onset..].iter_mut().enumerate() {
            let Some(tone) = tones.get(i / 1920) else { break };
            phase += core::f64::consts::TAU * (1500.0 + 6.25 * f64::from(tone - b'0')) / 12_000.0;
            *sample = (6000.0 * phase.sin()) as i16;
        }
        let taken = samples.iter().position(|&s| primary.push(s)).unwrap() + 1;
        assert_eq!(taken, 175_680);
        let mut ordinary = vec![MaybeUninit::uninit(); words];
        assert!(primary.snapshot(&mut ordinary[words / 2..]));
        let mut extended = vec![MaybeUninit::uninit(); Decoder::late_grid_words()];
        let offset = extended.len() / 2;
        assert!(primary.snapshot(&mut extended[offset..offset + words / 2]));
        let mut tail = vec![MaybeUninit::uninit(); Decoder::late_tail_words()];
        let mut used = primary.tail_prefix(&mut tail);
        assert_eq!(used, 480);
        let total = tail.len() * 4;
        for &sample in &samples[taken..] {
            if let Some(value) = primary.tail_sample(sample) {
                // SAFETY: Each successive i16 is initialized once, within the tail.
                unsafe { tail.as_mut_ptr().cast::<i16>().add(used).write(value) };
                used += 1;
                if used == total { break; }
            }
        }
        assert_eq!(used, total);
        unsafe { Decoder::install_tail(&mut extended, &tail) };
        let mut aux = vec![MaybeUninit::uninit(); Decoder::auxiliary_hot_words()];
        for (grid, expected) in [(ordinary, false), (extended, true)] {
            let mut grid = grid;
            let mut worker = Decoder::auxiliary(&mut aux, &mut grid).unwrap();
            assert!(unsafe { worker.search_residual() });
            let found = core::iter::from_fn(|| worker.next_message())
                .any(|m| m.text == "CQ K1ABC FN42" && m.audio_hz.abs_diff(1500) <= 5);
            assert_eq!(found, expected);
        }
    }

    #[test]
    fn handing_back_a_partly_cleaned_waveform_preserves_primary_decodes() {
        let mode = FtMode::Ft8;
        let wav = include_bytes!("../tests/data/ft8-191111_110130.wav");
        let data = wav.windows(4).position(|w| w == b"data").unwrap() + 8;
        let replay = |share: bool| {
            let mut hot = vec![MaybeUninit::uninit(); Decoder::hot_words(mode)];
            let mut grid = vec![MaybeUninit::uninit(); Decoder::grid_words(mode)];
            let mut copy = vec![MaybeUninit::uninit(); grid.len()];
            let half = copy.len() / 2;
            let mut primary = Decoder::split(mode, &mut hot, &mut grid).unwrap();
            primary.start_after_silence(12_000);
            for sample in wav[data..].chunks_exact(2) {
                if primary.push(i16::from_le_bytes([sample[0], sample[1]])) { break; }
            }
            assert!(primary.snapshot(&mut copy[half..]));
            let mut prefix = 0;
            let mut exchanged = false;
            let mut messages = std::vec::Vec::new();
            loop {
                if share && !exchanged && primary.residual_pass() == 1 {
                    // Only the first verified station was subtracted by the worker.
                    exchanged = unsafe { primary.exchange_residual(&mut copy, prefix) };
                }
                match primary.poll_message() {
                    core::task::Poll::Ready(Some(m)) => {
                        if share && prefix == 0 && primary.residual_pass() == 0 {
                            // snapshot() initialized all samples in this half.
                            let samples = unsafe { core::slice::from_raw_parts_mut(
                                copy[half..].as_mut_ptr().cast::<i16>(), half * 4) };
                            primary.last_signal().unwrap().subtract(samples);
                            prefix += 1;
                        }
                        messages.push((m.text, m.audio_hz, m.snr_db, m.start_ms));
                    }
                    core::task::Poll::Ready(None) => break,
                    core::task::Poll::Pending => {}
                }
            }
            assert_eq!(share, exchanged);
            messages
        };
        let single = replay(false);
        assert!(single.len() > 1);
        assert_eq!(single, replay(true));
    }

    #[test]
    fn recovers_weaker_station_with_receiver_preroll() {
        let wav = include_bytes!("../tests/data/ft8-191111_110130.wav");
        // This fixture has extra RIFF metadata. Locate its PCM chunk.
        let mut header = 12;
        while &wav[header..header + 4] != b"data" {
            let len = u32::from_le_bytes(wav[header + 4..header + 8].try_into().unwrap()) as usize;
            header += 8 + len.next_multiple_of(2);
        }
        let mut memory = vec![MaybeUninit::uninit(); Decoder::workspace_words()];
        let mut decoder = Decoder::new(&mut memory, false).unwrap();
        assert!(decoder.start_after_silence(12_000));
        for sample in wav[header + 8..].chunks_exact(2) {
            decoder.push(i16::from_le_bytes([sample[0], sample[1]]));
        }
        decoder.prepare();
        // Confirmed independently by WSJT-X at 989 Hz and -16 dB.
        assert!(core::iter::from_fn(|| decoder.next_message()).any(|message|
            message.text == "OH3NIV ZS6S -03" && message.audio_hz.abs_diff(989) <= 5));
    }

    #[test]
    fn decodes_ft4_reference_with_slot_preroll() {
        // This Astra reference fixture independently decodes in WSJT-X as
        // CQ K1ABC FN42 at 1500 Hz.
        let wav = include_bytes!("../tests/data/ft4-k1abc.wav");
        let mut workspace = vec![MaybeUninit::uninit(); 160 * 1024 / 8];
        for (preroll, missing) in [(0, 0), (11_000, 0), (13_000, 10_001)] {
            let mut decoder = Decoder::new(&mut workspace, true).unwrap();
            assert!(!decoder.start_after_silence(301 * 288));
            assert!(decoder.start_after_silence(preroll + missing));
            let mut complete = false;
            for sample in wav[44 + 2 * missing as usize..].chunks_exact(2) {
                complete = decoder.push(i16::from_le_bytes([sample[0], sample[1]]));
            }
            assert!(complete);
            assert!(decoder.prepare() > 0);
            assert!(
                core::iter::from_fn(|| decoder.next_message())
                    .any(|m| { m.text == "CQ K1ABC FN42" && m.audio_hz.abs_diff(1500) <= 12 && m.snr_db.is_some() }),
                "FT4 reference decode with {preroll} preroll samples and {missing} missing"
            );
        }
    }
    #[test]
    fn four_tone_modes_recover_weak_references_with_half_symbol_offset() {
        let cases = [
            (false, &include_bytes!("../tests/data/ft4-k1abc.wav")[..], 288, 13, "CQ K1ABC FN42", 1500),
            (true, &include_bytes!("../tests/data/ft2-roundup.wav")[..], 144, 15, "KB0VHA KA1YQC R 539 MA", 1320),
        ];
        for (ft2, wav, half_symbol, attenuation, expected, hz) in cases {
            let mode = if ft2 { 3 } else { 1 };
            let words = if ft2 { Decoder::ft2_workspace_words() } else { Decoder::ft4_workspace_words() };
            let mut workspace = vec![MaybeUninit::uninit(); words];
            let mut decoder = Decoder::with_mode(&mut workspace, mode).unwrap();
            let mut rng = 1u32;
            // Keep the receiver's pre-roll and add noise even during silence.
            for n in 0..102_000usize {
                rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                let noise = (((rng >> 16) as i32 - 32768) >> 3) as i16;
                let signal = n.checked_sub(12_000 + half_symbol)
                    .and_then(|i| wav.get(44 + 2 * i..46 + 2 * i))
                    .map_or(0, |b| i16::from_le_bytes([b[0], b[1]]) / attenuation);
                if decoder.push(signal + noise) { break; }
            }
            let message = decoder.next_message().expect("weak station");
            assert_eq!(message.text, expected);
            assert!(message.audio_hz.abs_diff(hz) <= 11);
            assert!(decoder.next_message().is_none());
        }
    }

    #[test]
    fn four_tone_phase_search_recovers_weak_reference_messages_in_both_memory_layouts() {
        let cases = [
            (FtMode::Ft4, &include_bytes!("../tests/data/ft4-k1abc.wav")[..], 102_000, 1, 32, "CQ K1ABC FN42"),
            (FtMode::Ft2, &include_bytes!("../tests/data/ft2-roundup.wav")[..], 57_000, 2, 40, "KB0VHA KA1YQC R 539 MA"),
        ];
        for (mode, wave, length, seed, attenuation, expected) in cases {
            for split in [false, true] {
                let mut memory = vec![MaybeUninit::uninit(); match mode {
                    FtMode::Ft4 => Decoder::ft4_workspace_words(),
                    _ => Decoder::ft2_workspace_words(),
                }];
                let mut hot = vec![MaybeUninit::uninit(); Decoder::hot_words(mode)];
                let mut grid = vec![MaybeUninit::uninit(); Decoder::grid_words(mode)];
                let mut decoder = if split { Decoder::split(mode, &mut hot, &mut grid) }
                    else if matches!(mode, FtMode::Ft4) { Decoder::new(&mut memory, true) }
                    else { Decoder::ft2(&mut memory) }.unwrap();
                let mut rng: u32 = seed;
                for i in 0..length {
                    rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                    let noise = ((rng >> 16) as i32 - 32768) >> 4;
                    let signal = (i as usize).checked_sub(13_000)
                        .and_then(|n| wave.get(44 + 2*n..46 + 2*n))
                        .map_or(0, |bytes| i16::from_le_bytes([bytes[0],bytes[1]]) as i32 / attenuation);
                    decoder.push((noise + signal) as i16);
                }
                decoder.prepare();
                assert_eq!(decoder.next_message().unwrap().text, expected);
                assert!(decoder.next_message().is_none());
            }
        }
    }

    #[test]
    fn ft2_decodes_reference_gfsk_at_the_on_air_symbol_rate() {
        // Decodium gen_ft2wave, NSPS=288, known FT4/FT2 shared channel symbols.
        let wav = include_bytes!("../tests/data/ft2-roundup.wav");
        let words = Decoder::ft2_workspace_words();
        let mut workspace = vec![MaybeUninit::uninit(); words];
        assert!(Decoder::ft2(&mut workspace[..words - 1]).is_none());
        for (preroll, missing) in [(12_000, 0), (16_800, 1_003)] {
            let mut decoder = Decoder::ft2(&mut workspace).unwrap();
            assert!(decoder.start_after_silence(preroll + missing));
            for pair in wav[44 + 2 * missing as usize..].chunks_exact(2) {
                decoder.push(i16::from_le_bytes([pair[0], pair[1]]));
            }
            while !decoder.push(0) {}
            assert!(decoder.prepare() > 0);
            assert!(core::iter::from_fn(|| decoder.next_message()).any(|message|
                message.text == "KB0VHA KA1YQC R 539 MA" && message.audio_hz.abs_diff(1320) < 22
                && message.snr_db.is_some()));
        }
    }

    #[test]
    fn ft8_recovers_a_message_with_a_continuous_carrier_on_one_tone() {
        let tones = b"3140652000000001005476704606021533433140652736011047517007334745455133543140652";
        let mut workspace = vec![MaybeUninit::uninit(); Decoder::workspace_words()];
        let mut decoder = Decoder::new(&mut workspace, false).unwrap();
        let mut rng = 1u32;
        let mut phase = 0.0f64;
        let radians = core::f64::consts::TAU / 12000.0;
        for n in 0..192_000usize {
            rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let noise = ((rng >> 16) as i32 - 32768) as f64 * (900.0 / 32768.0);
            let carrier = 250.0 * (radians * (1250.0 + 3.0 * 6.25) * n as f64).cos();
            let tone = n.checked_sub(16_000).and_then(|pos| tones.get(pos / 1920));
            let ft8 = tone.map_or(0.0, |tone| {
                phase += radians * (1250.0 + f64::from(tone - b'0') * 6.25);
                100.0 * phase.cos()
            });
            if decoder.push((ft8 + carrier + noise) as i16) { break; }
        }
        decoder.prepare();
        let decoded = decoder.next_message().expect("FT8 reception under a carrier");
        assert_eq!(decoded.text, "CQ K1ABC FN42");
        assert!(decoded.audio_hz.abs_diff(1250) <= 4);
        assert!(decoded.start_ms.unwrap().abs_diff(1333) <= 80, "{decoded:?}");
        assert!(decoder.next_message().is_none());
    }

    #[test]
    fn ft8_deep_separates_overlapping_stations_and_can_yield_to_next_slot() {
        let tones = [
            b"3140652000000001005476704606021533433140652736011047517007334745455133543140652",
            b"3140652231056031656275762610563031443140652424564527763622264213305215363140652",
        ];
        let mut workspace = vec![MaybeUninit::uninit(); Decoder::workspace_words()];
        for (deep, expire_after_first) in [(false, false), (true, false), (true, true)] {
            let mut decoder = Decoder::new(&mut workspace, false).unwrap();
            let mut rng = 9u32;
            let mut phase = [0.0f64; 2];
            for n in 0..192_000usize {
                rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                let mut sample = ((rng >> 16) as i32 - 32768) as f64 * (500.0 / 32768.0);
                if let Some(i) = n.checked_sub(18_000).map(|p| p / 1920).filter(|&i| i < 79) {
                    for (j, (hz, amp)) in [(1250.0, 220.0), (1272.0, 52.0)].into_iter().enumerate() {
                        phase[j] += core::f64::consts::TAU / 12000.0 * (hz + 6.25 * f64::from(tones[j][i] - b'0'));
                        sample += amp * phase[j].cos();
                    }
                }
                if decoder.push(sample as i16) { break; }
            }
            let mut received = heapless::Vec::<String<43>, 4>::new();
            loop {
                let allowed = deep && !(expire_after_first && !received.is_empty());
                match decoder.poll_message_with_depth(allowed) {
                    core::task::Poll::Ready(Some(m)) => received.push(m.text).unwrap(),
                    core::task::Poll::Ready(None) => break,
                    core::task::Poll::Pending => {}
                }
            }
            assert_eq!(received[0], "CQ K1ABC FN42");
            if deep && !expire_after_first {
                assert_eq!(received[1], "DL1ABC S55X JN76");
                assert_eq!(decoder.deep_messages(), 1);
            } else {
                assert_eq!(received.len(), 1);
                assert_eq!(decoder.deep_messages(), 0);
            }
        }
    }

    #[test]
    fn ft8_subtracts_carriers_on_both_sides_of_a_search_bin() {
        let tones = b"3140652000000001005476704606021533433140652736011047517007334745455133543140652";
        let mut workspace = vec![MaybeUninit::uninit(); Decoder::workspace_words()];
        for carrier in [1248.55, 1251.45] {
            let mut decoder = Decoder::new(&mut workspace, false).unwrap();
            let mut pcm = vec![0i16; 96_000];
            let mut phase = 0.3;
            for n in 0usize..192_000 {
                let mut sample = 0;
                if let Some(tone) = n.checked_sub(18_000).and_then(|i| tones.get(i / 1920)) {
                    let hz = carrier + 6.25 * f64::from(tone - b'0');
                    phase += core::f64::consts::TAU * hz / 12_000.0;
                    sample = (8_000.0 * phase.cos()) as i16;
                }
                decoder.push(sample);
                if n % 2 == 0 {
                    pcm[n / 2] = sample;
                }
            }
            decoder.prepare();
            assert_eq!(decoder.next_message().unwrap().text, "CQ K1ABC FN42");
            // Compare the middle of each constant tone. The generator uses
            // abrupt transitions and the receiver models Gaussian transitions.
            let power = |samples: &[i16]| -> f64 {
                samples[9_000..][..tones.len() * 960].chunks_exact(960)
                    .flat_map(|symbol| &symbol[320..640])
                    .map(|&x| f64::from(x).powi(2)).sum()
            };
            let original = power(&pcm);
            decoder.last_signal().unwrap().subtract(&mut pcm);
            let fraction = power(&pcm) / original;
            assert!(fraction < 0.0025, "{carrier} Hz residual power fraction {fraction}");
        }
    }

    #[test]
    fn ft8_deep_recovers_fractional_carrier_with_multi_symbol_metrics() {
        let tones = b"3140652000000001005476704606021533433140652736011047517007334745455133543140652";
        let mut memory = vec![MaybeUninit::uninit(); Decoder::workspace_words()];
        let mut hot = vec![MaybeUninit::uninit(); Decoder::hot_words(FtMode::Ft8)];
        let mut grid = vec![MaybeUninit::uninit(); Decoder::grid_words(FtMode::Ft8)];
        // Keep the original fractional-bin cases and two weaker signals
        // at different offsets from the 16 ms timing grid.
        for (seed, amplitude, start) in [
            (5u32, 33.0, 18_813),
            (2, 33.0, 18_813),
            (19, 32.0, 18_323),
            (66, 32.0, 19_122),
        ] {
            for (deep, split) in [(false, false), (true, false), (true, true)] {
                let mut decoder = if split {
                    Decoder::split(FtMode::Ft8, &mut hot, &mut grid)
                } else {
                    Decoder::new(&mut memory, false)
                }.unwrap();
                decoder.set_capture_depth(deep);
                let mut rng = seed;
                let mut phase = 0.0f64;
                for n in 0..192_000usize {
                    rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                    let noise = ((rng >> 16) as i32 - 32768) as f64 * (650.0 / 32768.0);
                    let tone = n.checked_sub(start).and_then(|i| tones.get(i / 1920));
                    let signal = tone.map_or(0.0, |tone| {
                        phase += core::f64::consts::TAU / 12_000.0 * (1260.7 + 6.25 * f64::from(tone - b'0'));
                        amplitude * phase.cos()
                    });
                    if decoder.push((noise + signal) as i16) { break; }
                }
                decoder.prepare();
                let message = decoder.next_message();
                if deep {
                    let message = message.expect("fractional-bin FT8");
                    assert_eq!(message.text, "CQ K1ABC FN42");
                    assert_eq!(message.audio_hz, 1261);
                    assert_eq!(decoder.deep_messages(), 1);
                    assert!(decoder.next_message().is_none());
                } else {
                    assert!(message.is_none());
                }
            }
        }
    }

    #[test]
    fn ft8_uses_recent_contacts_for_a_weak_reply_and_forgets_them_on_retune() {
        let first = b"3140652032247523504061147017463336433140652624044724717772530112132027143140652";
        let ack = b"3140652020355725005476704627461334003140652221127376463374036063133570343140652";
        let end = b"3140652032247523504061147017426332613140652071301161600346511151226424023140652";
        let mut memory = vec![MaybeUninit::uninit(); Decoder::workspace_words()];
        let mut decoder = Decoder::new(&mut memory, false).unwrap();
        let mut receive = |slot, dial, tones: &[u8], amplitude, mut seed: u32| {
            decoder.reset();
            decoder.set_slot_context(slot, dial);
            let mut phase = 0.0;
            for n in 0..192_000usize {
                seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                let noise = ((seed >> 16) as i32 - 32768) as f64 * (650.0 / 32768.0);
                let signal = n.checked_sub(18_813).and_then(|i| tones.get(i / 1920)).map_or(0.0, |tone| {
                    phase += core::f64::consts::TAU / 12_000.0 * (1260.7 + 6.25 * f64::from(tone - b'0'));
                    amplitude * phase.cos()
                });
                if decoder.push((signal + noise) as i16) { break; }
            }
            decoder.prepare();
            let text = decoder.next_message().map(|message| message.text);
            assert!(decoder.next_message().is_none());
            (text, decoder.assisted_messages())
        };
        let dial = 3_573_000;
        assert_eq!(receive(50, dial, first, 560.0, 1).0.unwrap(), "K1ABC W9XYZ -10");
        assert_eq!(receive(51, dial, ack, 560.0, 2).0.unwrap(), "W9XYZ K1ABC R-14");
        let (reply, assisted) = receive(52, dial, end, 30.0, 6);
        assert_eq!(reply.unwrap(), "K1ABC W9XYZ RR73");
        assert_eq!(assisted, 1);
        assert_eq!(receive(54, dial, b"", 0.0, 6), (None, 0));
        assert_eq!(receive(56, 7_074_000, end, 30.0, 6), (None, 0));
    }

    #[test]
    fn ft8_tracks_frequency_drift_in_both_directions() {
        let tones = b"3140652000000001005476704606021533433140652736011047517007334745455133543140652";
        let mut workspace = vec![MaybeUninit::uninit(); Decoder::workspace_words()];
        for drift_hz in [-16.0, 16.0] {
            let mut decoder = Decoder::new(&mut workspace, false).unwrap();
            let mut rng = 9u32;
            let mut phase = 0.0f64;
            for n in 0..192_000usize {
                rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                let noise = ((rng >> 16) as i32 - 32768) as f64 * (500.0 / 32768.0);
                let signal = n.checked_sub(18_000).and_then(|i| {
                    let &tone = tones.get(i / 1920)?;
                    let elapsed = i as f64 / (tones.len() * 1920) as f64;
                    let hz = 1250.0 + f64::from(tone - b'0') * 6.25 + drift_hz * (elapsed - 0.5);
                    phase += core::f64::consts::TAU * hz / 12000.0;
                    Some(75.0 * phase.cos())
                });
                if decoder.push((signal.unwrap_or(0.0) + noise) as i16) { break; }
            }
            let message = decoder.next_message().expect("drifting FT8 station");
            assert_eq!(message.text, "CQ K1ABC FN42");
            assert!(message.audio_hz.abs_diff(1250) <= 10);
            assert!(decoder.next_message().is_none());
        }
    }

    #[test]
    fn recovers_ft_messages_outside_the_selected_voice_filter() {
        use crate::lionel::{Mode, Settings};
        use crate::lionel_dsp::ReceiveDsp;
        // WSJT-X channel symbols, including the first ramp symbol for FT4/FT2.
        let eight = b"3140652000000001005476704606021533433140652736011047517007334745455133543140652";
        let four = b"00132000033100311223001232122222301023133133212030010203302302123232310023013321010022120010111100133201";
        for (protocol, symbol_len, base, mode, tones, expected) in [
            (0, 1920, 125.0, Mode::Usb, &eight[..], "CQ K1ABC FN42"),
            (1, 576, 2875.0, Mode::Lsb, &four[..], "KB0VHA KA1YQC R 539 MA"),
            (3, 288, 2750.0, Mode::Usb, &four[..], "KB0VHA KA1YQC R 539 MA"),
        ] {
            let mut settings = Settings { mode, ..Settings::default() };
            settings.set_filter(1800);
            let lower = mode == Mode::Lsb;
            let mut dsp = ReceiveDsp::new(&settings).unwrap();
            let mut workspace = vec![MaybeUninit::uninit(); Decoder::workspace_words()];
            let mut decoder = Decoder::with_mode(&mut workspace, protocol).unwrap();
            assert!(decoder.start_after_silence(15000));
            let mut phase = 0.0_f64;
            for &tone in tones {
                let hz = base + f64::from(tone - b'0') * 12000.0 / symbol_len as f64;
                let step = core::f64::consts::TAU * hz / 24000.0;
                for _ in 0..symbol_len * 2 {
                    let i = (10000.0 * phase.cos()) as i16;
                    let q = (10000.0 * phase.sin()) as i16;
                    let frame = dsp.process_ft_sideband(i, if lower { -q } else { q }, lower);
                    if let Some(sample) = frame.decoder { decoder.push(sample); }
                    phase += step;
                }
            }
            while !decoder.push(0) {}
            decoder.prepare();
            assert!(core::iter::from_fn(|| decoder.next_message()).any(|message|
                message.text == expected && message.audio_hz.abs_diff(base as u16) <= 22),
                "protocol {protocol}, {mode:?}, {base} Hz");
        }
    }

    #[test]
    fn ft4_recovers_quiet_audio_before_baseband_quantization() {
        let wav = include_bytes!("../tests/data/ft4-k1abc.wav");
        let mut workspace = vec![MaybeUninit::uninit(); Decoder::ft4_workspace_words()];
        let mut decoder = Decoder::new(&mut workspace, true).unwrap();
        let mut rng = 733u32;
        for i in 0..102_000usize {
            rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let noise = (rng >> 29) as i16 - 4;
            let signal = i.checked_sub(12_288)
                .and_then(|n| wav.get(44 + 2*n..46 + 2*n))
                .map_or(0, |b| i16::from_le_bytes([b[0], b[1]]) / 3200);
            if decoder.push(signal + noise) { break; }
        }
        let m = decoder.next_message().expect("low-level FT4");
        assert_eq!(m.text, "CQ K1ABC FN42");
    }

    #[test]
    fn ft4_separates_overlapping_stations_and_clears_the_residual() {
        // Upstream ft8_lib and WSJT-X tones, without the two ramp symbols.
        let strong = b"0132103311233031311022211311130221023122331233121020312120023303212310121232302300012010023332113303201";
        let weak = b"0132000033100311223001232122222301023133133212030010203302302123232310023013321010022120010111100133201";
        let words = Decoder::ft4_workspace_words();
        assert!(words * 8 + 24_000 <= 234 * 1024);
        let mut workspace = vec![MaybeUninit::uninit(); words];
        let mut decoder = Decoder::new(&mut workspace, true).unwrap();
        let mut phases = [0.0; 2];
        decoder.set_slot_context(1, 7_047_500);
        for n in 0..102_000usize {
            let mut sample = 0.0;
            for (j, (tones, start, hz, level)) in [
                (strong, 16_000, 1320.0, 10000.0),
                (weak, 17_000, 1351.0, 2500.0),
            ].into_iter().enumerate() {
                if let Some(tone) = n.checked_sub(start).and_then(|i| tones.get(i / 576)) {
                    let drift = if j == 1 { (n as f64 - 47_000.0) / 20_000.0 } else { 0.0 };
                    phases[j] += core::f64::consts::TAU *
                        ((hz + drift) / 12_000.0 + f64::from(tone - b'0') / 576.0);
                    sample += level * libm::sin(phases[j]);
                }
            }
            if decoder.push(sample as i16) { break; }
        }
        let mut found = [false; 2];
        while let Some(m) = decoder.next_message() {
            match m.text.as_str() {
                "CQ K1ABC FN42" => found[0] = true,
                "KB0VHA KA1YQC R 539 MA" => found[1] = true,
                _ => panic!("unexpected FT4 message {:?}", m.text),
            }
        }
        assert_eq!(found, [true; 2]);
        decoder.reset();
        decoder.set_slot_context(2, 7_047_500);
        for _ in 0..102_000 {
            if decoder.push(0) { break; }
        }
        assert!(decoder.next_message().is_none());
    }

    #[test]
    fn decodes_ft4_roundup_exchange() {
        // WSJT-X genft4 tone sequence for KB0VHA KA1YQC R 539 MA.
        let tones = b"0132000033100311223001232122222301023133133212030010203302302123232310023013321010022120010111100133201";
        assert_eq!(tones.len(), 103);
        let mut workspace = vec![MaybeUninit::uninit(); 160 * 1024 / 8];
        let mut decoder = Decoder::new(&mut workspace, true).unwrap();
        let mut phase = 0.0f64;
        for _ in 0..15_000 {
            decoder.push(0);
        }
        // FT4 tone sequences omit the opening ramp symbol. Constant envelope
        // and discrete frequency steps are sufficient for testing the payload.
        for &tone in core::iter::once(&tones[0]).chain(tones) {
            let step = core::f64::consts::TAU * (1300.0 / 12000.0 + f64::from(tone - b'0') / 576.0);
            for _ in 0..576 {
                phase += step;
                decoder.push((libm::sin(phase) * 10000.0) as i16);
            }
        }
        for _ in 0..12000 {
            decoder.push(0);
        }
        assert!(decoder.prepare() > 0);
        assert!(
            core::iter::from_fn(|| decoder.next_message())
                .any(|m| m.text == "KB0VHA KA1YQC R 539 MA")
        );
    }
}
