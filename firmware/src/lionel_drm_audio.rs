//! Decode DRM access units with the separately built FDK implementation.
use crate::lionel_drm::Channel;
use alloc::vec::Vec;
use core::ffi::{c_int, c_void};
use core::ptr::NonNull;

unsafe extern "C" {
    fn lionel_fdk_open(config: *mut u8, size: u32, speaker: c_int) -> *mut c_void;
    fn lionel_fdk_close(handle: *mut c_void);
    fn lionel_fdk_decode(
        handle: *mut c_void,
        bytes: *mut u8,
        size: u32,
        pcm: *mut i16,
        capacity: c_int,
        channels: *mut c_int,
        rate: *mut c_int,
        speaker_channel: c_int,
    ) -> c_int;
}

pub struct Audio {
    handle: NonNull<c_void>,
    output: Vec<i16>,
    phase: u32,
    accum: i32,
    count: i32,
    rate: u32,
    speaker_channel: c_int,
}

impl Audio {
    /// The mono speaker passes at most 6 kHz. A 24 kHz DRM AAC core
    /// already contains that band. Parametric stereo adds a stereo image
    /// and SBR reconstructs the upper band for 48 kHz playback.
    pub fn for_speaker(config: &[u8], selection: Channel) -> Option<Self> {
        const AAC_PS_SBR_24_KHZ: u8 = 0b00_1_01_011;
        const AAC_MONO_24_KHZ: u8 = 0b00_0_00_011;
        if let &[AAC_PS_SBR_24_KHZ, flags] = config
            && selection == Channel::Mix && flags & 0x38 == 0
        {
            return Self::new(&[AAC_MONO_24_KHZ, flags]);
        }
        Self::new(config)
    }

    pub fn for_mode_e_speaker(config: &[u8], selection: Channel) -> Option<Self> {
        // Only USAC needs the additional spectral working set.
        let mut audio = if config.first().is_some_and(|byte| byte >> 6 == 3) {
            Self::open(config, true)?
        } else {
            Self::for_speaker(config, selection)?
        };
        audio.speaker_channel = match selection {
            Channel::Mix => 0,
            Channel::Left => 1,
            Channel::Right => 2,
        };
        Some(audio)
    }

    pub fn new(config: &[u8]) -> Option<Self> {
        Self::open(config, false)
    }

    fn open(config: &[u8], speaker: bool) -> Option<Self> {
        let mut config = config.to_vec();
        // SAFETY: FDK copies the configuration from the provided buffer.
        let handle =
            NonNull::new(unsafe { lionel_fdk_open(config.as_mut_ptr(), config.len() as u32, c_int::from(speaker)) })?;
        Some(Self {
            handle,
            output: alloc::vec![0; 8192],
            phase: 0,
            accum: 0,
            count: 0,
            rate: 0,
            speaker_channel: -1,
        })
    }

    /// Decode, downmix and convert the resulting stream to 12 ksps mono.
    pub fn decode(
        &mut self,
        unit: &mut [u8],
        selection: Channel,
        mut pcm: impl FnMut(i16),
    ) -> bool {
        let Some((count, channels)) = self.decode_frame(unit) else {
            return false;
        };
        self.resample_frame_at(0, count, channels, selection, |_, sample| pcm(sample));
        true
    }

    /// Decode to 12 ksps mono in the codec's reusable scratch buffer.
    pub fn decode_mono(&mut self, unit: &mut [u8], selection: Channel) -> Option<&[i16]> {
        let (count, channels) = self.decode_frame(unit)?;
        // Most DRM programmes deliver complete 12, 24 or 48 kHz mono frames.
        // The general resampler averages exactly 1, 2 or 4 samples here.
        if channels == 1 && self.phase == 0 && self.count == 0 {
            let pcm = &mut self.output[..count];
            match self.rate {
                12_000 => return Some(&self.output[..count]),
                24_000 if count % 2 == 0 => {
                    for i in 0..count / 2 {
                        pcm[i] = ((i32::from(pcm[2 * i]) + i32::from(pcm[2 * i + 1])) / 2) as i16;
                    }
                    return Some(&self.output[..count / 2]);
                }
                48_000 if count % 4 == 0 => {
                    for i in 0..count / 4 {
                        let start = 4 * i;
                        let sum = i32::from(pcm[start]) + i32::from(pcm[start + 1])
                            + i32::from(pcm[start + 2]) + i32::from(pcm[start + 3]);
                        pcm[i] = (sum / 4) as i16;
                    }
                    return Some(&self.output[..count / 4]);
                }
                _ => {}
            }
        }
        let input_len = count * channels;
        let start = if channels == 1 && self.rate < 12_000 {
            let expanded = (count * 12_000 + self.phase as usize) / self.rate as usize;
            if expanded > self.output.len() {
                return None;
            }
            // Expansion consumes input more slowly than output is written.
            let start = self.output.len() - input_len;
            self.output.copy_within(..input_len, start);
            start
        } else {
            0
        };
        let mut written = 0;
        self.resample_frame_at(start, count, channels, selection, |audio, sample| {
            audio.output[written] = sample;
            written += 1;
        });
        Some(&self.output[..written])
    }

    fn decode_frame(&mut self, unit: &mut [u8]) -> Option<(usize, usize)> {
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
                self.speaker_channel,
            )
        };
        if count == 0 || !(8000..=96000).contains(&rate) {
            return None;
        }
        if self.rate != rate as u32 {
            self.rate = rate as u32;
            self.phase = 0;
            self.accum = 0;
            self.count = 0;
        }
        Some((count as usize, channels as usize))
    }

    fn resample_frame_at(
        &mut self,
        start: usize,
        count: usize,
        channels: usize,
        selection: Channel,
        mut pcm: impl FnMut(&mut Self, i16),
    ) {
        for index in (start..start + count * channels).step_by(channels) {
            let left = i32::from(self.output[index]);
            let sample = if channels == 1 || selection == Channel::Left {
                left
            } else {
                let right = i32::from(self.output[index + 1]);
                if selection == Channel::Right { right } else { (left + right) / 2 }
            };
            self.resample(sample, &mut pcm);
        }
    }

    #[inline]
    fn resample(&mut self, sample: i32, pcm: &mut impl FnMut(&mut Self, i16)) {
        if self.rate < 12_000 {
            // A 9.6 kHz USAC core yields five speaker samples for every four
            // decoded samples. Carry the last sample across frame boundaries.
            let previous = self.accum;
            self.accum = sample;
            self.phase += 12_000;
            while self.phase >= self.rate {
                self.phase -= self.rate;
                let back = self.phase as i32;
                pcm(self, ((previous * back + sample * (12_000 - back)) / 12_000) as i16);
            }
            return;
        }
        self.accum += sample;
        self.count += 1;
        self.phase += 12_000;
        if self.phase >= self.rate {
            let out = (self.accum / self.count) as i16;
            self.phase -= self.rate;
            pcm(self, out);
            self.accum = 0;
            self.count = 0;
        }
    }
}

impl Drop for Audio {
    fn drop(&mut self) {
        // SAFETY: Audio owns its handle and closes it exactly once.
        unsafe { lionel_fdk_close(self.handle.as_ptr()) };
    }
}
