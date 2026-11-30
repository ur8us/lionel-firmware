//! Native AMBE+2 bridge. State lives on the decoder core for the active slot.
use core::mem::MaybeUninit;

pub const FRAME_SAMPLES: usize = 240;

unsafe extern "C" {
    fn lionel_mbe_reset(state: *mut u32);
    fn lionel_mbe_decode(state: *mut u32, frame: *const u8, pcm: *mut i16) -> i32;
}

pub struct Voice {
    state: [MaybeUninit<u32>; 900],
}

impl Default for Voice {
    fn default() -> Self {
        let mut voice = Self {
            state: [MaybeUninit::uninit(); 900],
        };
        voice.reset();
        voice
    }
}

impl Voice {
    pub fn reset(&mut self) {
        // The C bridge initializes its state and asserts its size and alignment.
        unsafe { lionel_mbe_reset(self.state.as_mut_ptr().cast()) };
    }

    pub fn decode(&mut self, frame: &[u8; 9], output: &mut [i16; FRAME_SAMPLES]) -> i32 {
        // Each call gives the bridge unique state and both complete buffers.
        unsafe {
            lionel_mbe_decode(
                self.state.as_mut_ptr().cast(),
                frame.as_ptr(),
                output.as_mut_ptr(),
            )
        }
    }
}
