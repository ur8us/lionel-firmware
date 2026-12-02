//! Receive-only wrapper around the FreeDV API in Codec 2.
use core::{ffi::c_void, ptr::NonNull};

const MAX_SAMPLES: usize = 2048;
pub const BLOCK_RATE: u32 = 12_000;

unsafe extern "C" {
    fn freedv_open(mode: i32) -> *mut c_void;
    fn freedv_close(context: *mut c_void);
    fn freedv_nin(context: *mut c_void) -> i32;
    fn freedv_rx(context: *mut c_void, output: *mut i16, input: *mut i16) -> i32;
    fn freedv_get_modem_sample_rate(context: *mut c_void) -> i32;
    fn freedv_get_speech_sample_rate(context: *mut c_void) -> i32;
    fn freedv_get_n_max_modem_samples(context: *mut c_void) -> i32;
    fn freedv_get_n_max_speech_samples(context: *mut c_void) -> i32;
    fn freedv_set_squelch_en(context: *mut c_void, enabled: bool);
    fn freedv_get_modem_stats(context: *mut c_void, sync: *mut i32, snr: *mut f32);
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Mode {
    Dv1600 = 0,
    Dv700d = 7,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Status {
    pub locked: bool,
    pub snr_db: f32,
    pub voice_frames: u32,
}

pub struct Buffers {
    modem: [i16; MAX_SAMPLES],
    speech: [i16; MAX_SAMPLES],
}

pub struct Decoder {
    context: NonNull<c_void>,
    input_phase: u8,
    input_last: i16,
    output_phase: bool,
    output_last: i16,
    input_len: usize,
    input_target: usize,
    status: Status,
}

impl Decoder {
    pub fn new(mode: Mode) -> Option<Self> {
        let context = NonNull::new(unsafe { freedv_open(mode as i32) })?;
        let mut decoder = Self {
            context,
            input_phase: 0,
            input_last: 0,
            output_phase: false,
            output_last: 0,
            input_len: 0,
            input_target: 0,
            status: Status::default(),
        };
        let context = context.as_ptr();
        let valid = unsafe {
            freedv_get_modem_sample_rate(context) == 8000
                && freedv_get_speech_sample_rate(context) == 8000
                && valid_count(freedv_get_n_max_modem_samples(context)).is_some()
                && valid_count(freedv_get_n_max_speech_samples(context)).is_some()
        };
        if !valid {
            return None;
        }
        decoder.input_target = valid_count(unsafe { freedv_nin(context) })?;
        unsafe { freedv_set_squelch_en(context, true) };
        Some(decoder)
    }

    pub fn status(&self) -> Status {
        self.status
    }

    /// Reclock the SSB bandlimited audio at 8 ksps. The SSB filter rejects
    /// energy above 4 kHz before this 3-to-2 interpolation stage.
    pub fn push(&mut self, buffers: &mut Buffers, pcm: i16, mut voice: impl FnMut(i16)) -> bool {
        let modem_sample = match self.input_phase {
            0 => Some(pcm),
            1 => {
                self.input_last = pcm;
                None
            }
            _ => Some(((i32::from(self.input_last) + i32::from(pcm)) / 2) as i16),
        };
        self.input_phase = (self.input_phase + 1) % 3;
        let Some(modem_sample) = modem_sample else {
            return false;
        };
        if self.input_target == 0 {
            return false;
        }
        buffers.modem[self.input_len] = modem_sample;
        self.input_len += 1;
        if self.input_len < self.input_target {
            return false;
        }

        let context = self.context.as_ptr();
        let count = unsafe {
            freedv_rx(
                context,
                buffers.speech.as_mut_ptr(),
                buffers.modem.as_mut_ptr(),
            )
        };
        self.input_len = 0;
        self.input_target = valid_count(unsafe { freedv_nin(context) }).unwrap_or(0);
        let mut sync = 0;
        unsafe { freedv_get_modem_stats(context, &mut sync, &mut self.status.snr_db) };
        self.status.locked = sync != 0;
        let count = valid_count(count).unwrap_or(0);
        if count != 0 && self.status.locked {
            self.status.voice_frames = self.status.voice_frames.saturating_add(1);
            // Interpolate speech to 12 ksps. The state spans codec frames.
            for &sample in &buffers.speech[..count] {
                let a = i32::from(self.output_last);
                let b = i32::from(sample);
                if self.output_phase {
                    voice(((a + b * 2) / 3) as i16);
                } else {
                    voice(((a * 2 + b) / 3) as i16);
                    voice(sample);
                }
                self.output_phase = !self.output_phase;
                self.output_last = sample;
            }
        } else {
            self.output_last = 0;
            self.output_phase = false;
        }
        true
    }
}

fn valid_count(count: i32) -> Option<usize> {
    (1..=MAX_SAMPLES as i32)
        .contains(&count)
        .then_some(count as usize)
}

impl Drop for Decoder {
    fn drop(&mut self) {
        unsafe { freedv_close(self.context.as_ptr()) };
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;

    #[test]
    #[ignore = "requires 12 ksps PCM modulated by the reference FreeDV transmitter"]
    fn replays_real_reference_speech() {
        for (mode, env) in [
            (Mode::Dv700d, "LIONEL_FREEDV_700D_PCM"),
            (Mode::Dv1600, "LIONEL_FREEDV_1600_PCM"),
        ] {
            let bytes = std::fs::read(std::env::var_os(env).unwrap()).unwrap();
            let mut rx = Decoder::new(mode).unwrap();
            let mut buffers = Buffers {
                modem: [0; MAX_SAMPLES],
                speech: [0; MAX_SAMPLES],
            };
            let mut output = 0;
            let mut locked_frames = 0;
            for pair in bytes.chunks_exact(2) {
                if rx.push(
                    &mut buffers,
                    i16::from_le_bytes([pair[0], pair[1]]),
                    |sample| output += usize::from(sample.unsigned_abs() > 30),
                ) && rx.status().locked
                {
                    locked_frames += 1;
                }
            }
            std::println!(
                "{mode:?}: locked {locked_frames}, {} voice frames, {output} PCM samples",
                rx.status().voice_frames
            );
            assert!(rx.status().voice_frames > 10);
            assert!(output > 10_000);
        }
    }
}
