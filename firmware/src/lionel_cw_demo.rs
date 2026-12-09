//! Flash-backed playback of a recorded CW passband.
pub const RATE: usize = 12_000;
pub const SECONDS: u8 = 140;
pub const BAND_LABEL: &str = "20 m";

#[cfg(not(feature = "basic-receiver"))]
mod replay {
    use super::{RATE, SECONDS};

    const BLOCK_BYTES: usize = 256;
    const BLOCK_SAMPLES: usize = 1 + (BLOCK_BYTES - 4) * 2;
    const SAMPLES: usize = RATE * SECONDS as usize;
    const DATA: &[u8; SAMPLES.div_ceil(BLOCK_SAMPLES) * BLOCK_BYTES] =
        include_bytes!("demos/cw-20m.ima");
    const INDEX_DELTA: [i32; 8] = [-1, -1, -1, -1, 2, 4, 6, 8];
    const STEP: [i32; 89] = [
        7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60,
        66, 73, 80, 88, 97, 107, 118, 130, 143, 157, 173, 190, 209, 230, 253, 279, 307, 337, 371,
        408, 449, 494, 544, 598, 658, 724, 796, 876, 963, 1060, 1166, 1282, 1411, 1552, 1707, 1878,
        2066, 2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358, 5894, 6484, 7132, 7845,
        8630, 9493, 10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086,
        29794, 32767,
    ];

    #[derive(Default)]
    pub struct Replay {
        position: usize,
        predictor: i32,
        index: usize,
    }

    impl Replay {
        pub fn seconds_left(&self) -> u8 {
            (SAMPLES - self.position).div_ceil(RATE) as u8
        }
    }

    impl Iterator for Replay {
        type Item = i16;

        fn next(&mut self) -> Option<i16> {
            if self.position == SAMPLES {
                return None;
            }
            let start = self.position / BLOCK_SAMPLES * BLOCK_BYTES;
            let index = self.position % BLOCK_SAMPLES;
            if index == 0 {
                self.predictor = i32::from(i16::from_le_bytes([DATA[start], DATA[start + 1]]));
                self.index = usize::from(DATA[start + 2]).min(STEP.len() - 1);
            } else {
                let nibble = index - 1;
                let code = usize::from((DATA[start + 4 + nibble / 2] >> (4 * (nibble % 2))) & 15);
                let magnitude = ((2 * (code & 7) + 1) as i32 * STEP[self.index]) >> 3;
                let delta = if code & 8 == 0 { magnitude } else { -magnitude };
                self.predictor = (self.predictor + delta).clamp(i16::MIN.into(), i16::MAX.into());
                self.index = (self.index as i32 + INDEX_DELTA[code & 7])
                    .clamp(0, STEP.len() as i32 - 1) as usize;
            }
            self.position += 1;
            Some(self.predictor as i16)
        }
    }
}

#[cfg(not(feature = "basic-receiver"))]
pub use replay::Replay;

#[cfg(all(test, not(feature = "basic-receiver")))]
mod tests {
    use super::*;
    use crate::lionel_cw::Decoder;
    use core::mem::{MaybeUninit, size_of};
    extern crate std;

    #[test]
    fn adpcm_matches_reference_and_ends_on_the_recorded_sample() {
        let mut replay = Replay::default();
        assert_eq!(replay.seconds_left(), SECONDS);
        assert_eq!(
            replay.by_ref().take(6).collect::<std::vec::Vec<_>>(),
            [0, 2, 8, 6, -7, -25]
        );
        assert_eq!(replay.by_ref().nth(498), Some(2081));
        assert_eq!(replay.next(), Some(2047));
        assert_eq!(replay.by_ref().count(), RATE * usize::from(SECONDS) - 506);
        assert_eq!(replay.seconds_left(), 0);
        assert_eq!(replay.next(), None);
    }

    #[test]
    fn the_recorded_audio_decodes_overlapping_station_lanes() {
        let mut workspace = std::vec![MaybeUninit::uninit(); size_of::<Decoder>().div_ceil(8)];
        let decoder = Decoder::in_workspace(&mut workspace).unwrap();
        let mut simultaneous = 0;
        let mut found = [false; 2];
        for sample in Replay::default() {
            if decoder.push(sample, 0, 0) {
                let view = decoder.view();
                simultaneous = simultaneous.max(view.stations.len());
                for station in view.stations {
                    if station.hz.abs_diff(2477) < 35 && station.text.contains("K9UIY") {
                        found[0] = true;
                    }
                    if station.hz.abs_diff(1275) < 35 && station.text.contains("K8TE") {
                        found[1] = true;
                    }
                }
            }
        }
        assert!(simultaneous >= 6, "only {simultaneous} stations in the demo");
        assert_eq!(found, [true; 2]);
    }
}
