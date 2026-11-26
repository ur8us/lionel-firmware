//! Decode DRM access units with the separately built FDK implementation.
use crate::lionel_drm::Channel;
use alloc::vec::Vec;
use core::ffi::{c_int, c_void};
use core::ptr::NonNull;

unsafe extern "C" {
    fn lionel_fdk_open(config: *mut u8, size: u32) -> *mut c_void;
    fn lionel_fdk_close(handle: *mut c_void);
    fn lionel_fdk_decode(
        handle: *mut c_void,
        bytes: *mut u8,
        size: u32,
        pcm: *mut i16,
        capacity: c_int,
        channels: *mut c_int,
        rate: *mut c_int,
    ) -> c_int;
}

pub struct Audio {
    handle: NonNull<c_void>,
    output: Vec<i16>,
    phase: u32,
    accum: i32,
    count: i32,
    rate: u32,
}

impl Audio {
    pub fn new(config: &[u8]) -> Option<Self> {
        let mut config = config.to_vec();
        // SAFETY: FDK copies the configuration from the provided buffer.
        let handle =
            NonNull::new(unsafe { lionel_fdk_open(config.as_mut_ptr(), config.len() as u32) })?;
        Some(Self {
            handle,
            output: alloc::vec![0; 8192],
            phase: 0,
            accum: 0,
            count: 0,
            rate: 0,
        })
    }

    /// Decode, downmix and convert the resulting stream to 12 ksps mono.
    pub fn decode(
        &mut self,
        unit: &mut [u8],
        selection: Channel,
        mut pcm: impl FnMut(i16),
    ) -> bool {
        let mut channels = 0;
        let mut rate = 0;
        // SAFETY: The instance is live and the supplied PCM/access-unit slices
        // remain valid for the duration of the call.
        let count = unsafe {
            lionel_fdk_decode(
                self.handle.as_ptr(),
                unit.as_mut_ptr(),
                unit.len() as u32,
                self.output.as_mut_ptr(),
                self.output.len() as c_int,
                &mut channels,
                &mut rate,
            )
        };
        if count == 0 || !(8000..=96000).contains(&rate) {
            return false;
        }
        if self.rate != rate as u32 {
            self.rate = rate as u32;
            self.phase = 0;
            self.accum = 0;
            self.count = 0;
        }
        for frame in
            self.output[..count as usize * channels as usize].chunks_exact(channels as usize)
        {
            self.accum += match (frame, selection) {
                ([left, _], Channel::Left) => i32::from(*left),
                ([_, right], Channel::Right) => i32::from(*right),
                ([left, right], _) => (i32::from(*left) + i32::from(*right)) / 2,
                ([mono], _) => i32::from(*mono),
                _ => unreachable!(),
            };
            self.count += 1;
            self.phase += 12_000;
            if self.phase >= self.rate {
                let out = (self.accum / self.count) as i16;
                while self.phase >= self.rate {
                    self.phase -= self.rate;
                    pcm(out);
                }
                self.accum = 0;
                self.count = 0;
            }
        }
        true
    }
}

impl Drop for Audio {
    fn drop(&mut self) {
        // SAFETY: Audio owns its handle and closes it exactly once.
        unsafe { lionel_fdk_close(self.handle.as_ptr()) };
    }
}
