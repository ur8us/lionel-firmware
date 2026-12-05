//! Multichannel Morse reception from the pre-filter, 12 ksps complex CW passband.
use crate::lionel_spectrum::FftAnalyzer;
use core::mem::{MaybeUninit, align_of, size_of};
use heapless::String;

const FFT: usize = 512;
const HOP: usize = 80;
const BINS: usize = 139;
pub const LANES: usize = 6;
type Fft = FftAnalyzer<FFT, { FFT / 2 }>;

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Station {
    pub hz: u16,
    pub text: String<96>,
}
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct View {
    pub spectrum: [u8; 32],
    pub stations: heapless::Vec<Station, LANES>,
}

#[derive(Default)]
struct Track {
    bin: usize,
    origin: usize,
    hz: f32,
    peak: f32,
    on: bool,
    age: u16,
    edge_frames: u8,
    idle_power: f32,
    dot: f32,
    last_mark: u16,
    last_dash: bool,
    code: u16,
    marks: u8,
    has_dash: bool,
    text: String<96>,
}

impl Track {
    fn append(&mut self, ch: char) {
        if self.text.len() == self.text.capacity() {
            // ASCII only. Retain the newest history when the screen scrolls.
            self.text.remove(0);
        }
        let _ = self.text.push(ch);
    }
    fn key(&mut self, on: bool) {
        // Confirm both edges for the same number of hops. A brief fade or
        // noise spike leaves the duration of the current Morse element intact.
        self.edge_frames = if on != self.on {
            self.edge_frames + 1
        } else {
            0
        };
        let on = if self.edge_frames >= 2 { on } else { self.on };
        self.age = self.age.saturating_add(1);
        if self.on && !on && self.age >= 3 {
            let duration = self.age as f32;
            let dash = duration > self.dot * 2.0;
            self.code = ((self.code << 1) | u16::from(dash)).min(255);
            self.marks = self.marks.saturating_add(1);
            self.has_dash |= dash;
            let unit = if dash { duration / 3.0 } else { duration };
            // A new slow caller's first dash can be several times longer
            // than our initial estimate. Accept that speed at acquisition,
            // or when the preceding mark also fits the proposed dot length.
            let previous = f32::from(self.last_mark);
            if dash
                && unit >= self.dot * 1.8
                && unit <= 40.0
                && (self.marks == 1 || (previous - unit).abs() <= unit * 0.3)
            {
                self.dot = unit;
            } else if unit > 0.45 * self.dot && unit < 1.8 * self.dot {
                self.dot += 0.14 * (unit.clamp(3.0, 40.0) - self.dot);
            }
            self.last_mark = self.age;
            self.last_dash = dash;
        }
        if !self.on && on && self.last_mark != 0 {
            let gap = self.age as f32;
            if gap > self.dot * 0.4 && gap < self.dot * 1.85 {
                // A short mark and its following space span two units (a dash
                // and space span four). Their sum cancels envelope edge bias.
                let unit =
                    (f32::from(self.last_mark) + gap) / if self.last_dash { 4.0 } else { 2.0 };
                self.dot += 0.24 * (unit.clamp(3.0, 40.0) - self.dot);
            }
        }
        if self.on != on {
            self.edge_frames = 0;
            self.age = 0;
            self.on = on;
        }
        if !on && self.code > 1 && self.age as f32 >= self.dot * 1.95 {
            const LETTERS: &[u8] = b"  ETIANMSURWDKGOHVF L PJBXCYZQ  ";
            let ch = match self.code {
                32 => b'5',
                33 => b'4',
                35 => b'3',
                39 => b'2',
                47 => b'1',
                48 => b'6',
                56 => b'7',
                60 => b'8',
                62 => b'9',
                63 => b'0',
                49 => b'=',
                50 => b'/',
                42 => b'+',
                76 => b'?',
                85 => b'.',
                115 => b',',
                97 => b'-',
                k => LETTERS
                    .get(k as usize)
                    .copied()
                    .filter(|c| *c != b' ')
                    .unwrap_or(b'?'),
            };
            self.append(char::from(ch));
            self.code = 1;
        }
        if !on
            && self.age as f32 > self.dot * 5.2
            && !self.text.is_empty()
            && !self.text.ends_with(' ')
        {
            self.append(' ');
        }
    }
}

pub struct Decoder {
    fft: Fft,
    ring: [(i16, i16); FFT],
    next: usize,
    hop: usize,
    frames: u32,
    band_peak: f32,
    tracks: [Track; LANES],
    spectrum: [u8; 32],
    dwell: [u8; BINS],
}

impl Decoder {
    pub fn in_workspace(words: &mut [MaybeUninit<u64>]) -> Option<&mut Self> {
        if size_of_val(words) < size_of::<Self>() || align_of::<Self>() > align_of::<u64>() {
            return None;
        }
        let p = words.as_mut_ptr().cast::<Self>();
        // Each field is initialized in the exclusive decoder arena, including the
        // FFT tables. No large temporary is placed on either MCU core's stack.
        unsafe {
            Fft::initialize(&mut *(&raw mut (*p).fft).cast::<MaybeUninit<Fft>>());
            (&raw mut (*p).ring).write_bytes(0, 1);
            (&raw mut (*p).next).write(0);
            (&raw mut (*p).hop).write(0);
            (&raw mut (*p).frames).write(0);
            (&raw mut (*p).band_peak).write(0.0);
            (&raw mut (*p).spectrum).write([0; 32]);
            (&raw mut (*p).dwell).write([0; BINS]);
            let tracks = (&raw mut (*p).tracks).cast::<Track>();
            for j in 0..LANES {
                tracks.add(j).write(Track::default());
            }
            Some(&mut *p)
        }
    }
    pub fn reset(&mut self) {
        self.ring.fill((0, 0));
        self.next = 0;
        self.hop = 0;
        self.frames = 0;
        self.band_peak = 0.0;
        self.dwell.fill(0);
        self.spectrum.fill(0);
        for t in &mut self.tracks {
            *t = Track::default();
        }
    }
    pub fn view(&self) -> View {
        let mut v = View {
            spectrum: self.spectrum,
            ..View::default()
        };
        for t in &self.tracks {
            if t.bin != 0 && t.marks >= 3 && t.has_dash && !t.text.is_empty() {
                let _ = v.stations.push(Station {
                    hz: libm::roundf(t.hz) as u16,
                    text: t.text.clone(),
                });
            }
        }
        v.stations.sort_unstable_by_key(|s| s.hz);
        v
    }

    /// Returns true at display cadence (about six updates/second).
    /// Pitch translates signed baseband to the same audio scale as the speaker.
    pub fn push(&mut self, i: i16, q: i16, pitch: u16) -> bool {
        self.ring[self.next] = (i, q);
        self.next = (self.next + 1) & (FFT - 1);
        self.hop += 1;
        if self.hop != HOP {
            return false;
        }
        self.hop = 0;
        for &(i, q) in self.ring[self.next..].iter().chain(&self.ring[..self.next]) {
            self.fft.push(i, q);
        }
        let first = -(i32::from(pitch) * FFT as i32 / 12000) - 5;
        let power = self.fft.power_bins::<BINS>(first);
        // Keying skirts and compression products of a dominant carrier must
        // not become stations during key-up. Retain the reference across gaps.
        self.band_peak =
            (self.band_peak * 0.996).max(power[4..BINS - 4].iter().copied().fold(0.0, f32::max));
        // Estimate background independently of keyed tones. Sparse evenly
        // spaced bins keep this cheap and resist several simultaneous carriers.
        let mut background: [f32; 17] = core::array::from_fn(|i| power[5 + i * 8]);
        let (_, median, _) = background.select_nth_unstable_by(8, f32::total_cmp);
        let noise = *median;
        let floor = (self.band_peak * 0.00055).max(noise * 14.0).max(0.000002);
        for k in 4..BINS - 4 {
            let p = power[k];
            let skirt = (power[k - 4] + power[k + 4]) * 0.5;
            let strongest = power[k - 4..=k + 4].iter().copied().fold(0.0, f32::max);
            let isolated = p >= power[k - 1]
                && p > power[k + 1]
                && p > floor
                && p > 6.0 * skirt
                && p > 0.0025 * strongest;
            self.dwell[k] = if isolated {
                self.dwell[k].saturating_add(1)
            } else {
                0
            };
        }
        // Reserve established tracks first, including across key-up intervals.
        let mut claimed = [false; BINS];
        for t in &mut self.tracks {
            if t.bin == 0 {
                continue;
            }
            let k = t.bin;
            // Acquisition needs an isolated spectral peak. Once a station is
            // tracked, measure its envelope even if a neighbouring caller lifts
            // one skirt or the signal fades below the acquisition threshold.
            let best = (k - 1..=k + 1)
                .filter(|&j| {
                    (4..BINS - 4).contains(&j)
                        && !claimed[j]
                        && j.abs_diff(t.origin) <= 1
                        && power[j] >= power[j - 1]
                        && power[j] > power[j + 1]
                })
                .max_by(|&a, &b| power[a].total_cmp(&power[b]));
            let j = best.unwrap_or(k);
            let level = power[j];
            // Forget the previous key-down amplitude faster during spaces, so
            // the next dot is audible to the detector even after a deep fade.
            t.peak = (t.peak * if t.on { 0.97 } else { 0.94 }).max(level);
            let left = power[j - 4];
            let right = power[j + 4];
            let quiet = left.min(right).max(noise);
            let local_floor = (0.5 * (left + right)).min(quiet * 2.5).max(noise);
            // The spectrum median can be very low for band-limited recordings.
            // Estimate the noise between marks at this exact carrier as well.
            // Limit the upward slew so a long dash cannot raise its own gate.
            t.idle_power = if level < t.idle_power {
                t.idle_power + 0.20 * (level - t.idle_power)
            } else {
                (t.idle_power * 1.025 + 0.00000001).min(level)
            };
            let local_floor = local_floor.max(t.idle_power * 0.8);
            let threshold = if t.on {
                (local_floor * 3.0).max(t.peak * 0.19)
            } else {
                (local_floor * 5.0).max(t.peak * 0.32)
            };
            let on =
                best.is_some() && level > threshold.max(self.band_peak * 0.00015).max(0.000002);
            if on {
                claimed[j] = true;
                t.bin = j;
                t.hz += 0.12 * (frequency(first, j, pitch, &power) - t.hz);
            }
            t.key(on);
            if (!t.on && t.age > if t.marks < 2 { 75 } else { 900 }) || (t.on && t.age > 200) {
                *t = Track::default();
            }
        }
        // A much stronger caller can claim a lane that has stopped receiving.
        // Leave active contacts and short Morse gaps alone.
        loop {
            let empty = self.tracks.iter().position(|t| t.bin == 0);
            let slot = empty.or_else(|| {
                self.tracks
                    .iter()
                    .enumerate()
                    .filter(|(_, t)| !t.on && t.age > 65)
                    .min_by(|(_, a), (_, b)| a.peak.total_cmp(&b.peak))
                    .map(|(i, _)| i)
            });
            let Some(slot) = slot else { break };
            let candidate = (4..BINS - 4)
                .filter(|&k| {
                    self.dwell[k] >= if empty.is_some() { 3 } else { 6 }
                        && self
                            .tracks
                            .iter()
                            .all(|t| t.bin == 0 || t.bin.abs_diff(k) > 2)
                })
                .filter(|&k| (0.0..=3000.0).contains(&frequency(first, k, pitch, &power)))
                .max_by(|&a, &b| power[a].total_cmp(&power[b]));
            let Some(k) = candidate else { break };
            if empty.is_none() && power[k] < 12.0 * self.tracks[slot].peak {
                break;
            }
            self.tracks[slot] = Track {
                bin: k,
                origin: k,
                hz: frequency(first, k, pitch, &power),
                peak: power[k],
                age: 3,
                on: true,
                code: 1,
                dot: 7.0, // Initial estimate in 80-sample hops (about 26 WPM).
                idle_power: noise,
                ..Track::default()
            };
        }
        self.frames = self.frames.wrapping_add(1);
        if self.frames % 24 != 0 {
            return false;
        }
        let max = power.iter().copied().fold(0.000002, f32::max);
        for (i, column) in self.spectrum.iter_mut().enumerate() {
            let k = 5 + i * 4;
            let peak = power[k..k + 4].iter().copied().fold(0.0, f32::max);
            *column = (12.0 * libm::sqrtf(peak / max)) as u8;
        }
        true
    }
}
fn frequency(first: i32, k: usize, pitch: u16, power: &[f32; BINS]) -> f32 {
    // Hann three-bin interpolation, using amplitudes (not logarithmic power).
    let a = libm::sqrtf(power[k - 1]);
    let b = libm::sqrtf(power[k]);
    let c = libm::sqrtf(power[k + 1]);
    let delta = 2.0 * (c - a) / (a + 2.0 * b + c).max(f32::MIN_POSITIVE);
    (first as f32 + k as f32 + delta) * (12000.0 / FFT as f32) + f32::from(pitch)
}

#[cfg(test)]
mod tests {
    use super::*;
    extern crate std;
    use std::vec;

    // "SOS" and "K" use different element patterns, speeds and amplitudes.
    // Complex input also exercises both sides of the CW tuning frequency.
    #[test]
    fn resolves_two_independent_keyed_carriers_and_rejects_mirror() {
        let mut words = vec![MaybeUninit::uninit(); size_of::<Decoder>().div_ceil(8)];
        let d = Decoder::in_workspace(&mut words).unwrap();
        let a = "1010100011101110111000101010000000";
        let b = "1110101110000000";
        for n in 0..44_000 {
            let mut i = 0.0;
            let mut q = 0.0;
            for (pattern, dot, offset, level) in [(a, 720, -290., 7000.), (b, 510, 1110., 1750.)] {
                if pattern.as_bytes()[n / dot % pattern.len()] == b'1' {
                    let phase = offset * n as f32 * core::f32::consts::TAU / 12000.0;
                    i += level * phase.cos();
                    q += level * phase.sin();
                }
            }
            d.push(i as i16, q as i16, 700);
        }
        let v = d.view();
        assert_eq!(v.stations.len(), 2, "{v:?}");
        assert!(
            v.stations[0].hz.abs_diff(410) < 4 && v.stations[0].text.contains("SOS"),
            "{v:?}"
        );
        assert!(
            v.stations[1].hz.abs_diff(1810) < 4 && v.stations[1].text.contains('K'),
            "{v:?}"
        );
        d.reset();
        assert!(d.view().stations.is_empty());
    }
    #[test]
    fn broadband_receiver_noise_does_not_print_messages() {
        let mut words = vec![MaybeUninit::uninit(); size_of::<Decoder>().div_ceil(8)];
        let d = Decoder::in_workspace(&mut words).unwrap();
        let mut rng = 7_u32;
        let mut noise = || {
            rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
            (rng as i32 >> 21) as i16
        };
        for _ in 0..180000 {
            if d.push(noise(), noise(), 700) {
                assert!(d.view().stations.is_empty());
            }
        }
    }
    #[test]
    fn six_simultaneous_stations_including_passband_edges() {
        let mut words = vec![MaybeUninit::uninit(); size_of::<Decoder>().div_ceil(8)];
        let d = Decoder::in_workspace(&mut words).unwrap();
        let tones = [55, 410, 920, 1045, 1830, 2950];
        let pattern = b"1110101110000000";
        for n in 0..36000 {
            let (mut i, mut q) = (0.0, 0.0);
            for (j, hz) in tones.iter().enumerate() {
                if pattern[(n / (730 - 18 * j)) % pattern.len()] == b'1' {
                    let phase = (*hz as f32 - 700.) * n as f32 * core::f32::consts::TAU / 12000.;
                    i += 2000. * phase.cos();
                    q += 2000. * phase.sin();
                }
            }
            d.push(i as i16, q as i16, 700);
        }
        let v = d.view();
        assert_eq!(v.stations.len(), tones.len(), "{v:?}");
        for (station, hz) in v.stations.iter().zip(tones) {
            assert!(
                station.hz.abs_diff(hz) < 8 && station.text.contains('K'),
                "{v:?}"
            );
        }
    }
    #[test]
    fn ignores_an_unkeyed_carrier_and_silence() {
        let mut words = vec![MaybeUninit::uninit(); size_of::<Decoder>().div_ceil(8)];
        let d = Decoder::in_workspace(&mut words).unwrap();
        for n in 0..60000 {
            let (i, q) = if n < 40000 { (4000, 0) } else { (0, 0) };
            if d.push(i, q, 700) {
                assert!(d.view().stations.is_empty());
            }
        }
        assert!(Decoder::in_workspace(&mut words[..5]).is_none());
    }
    #[test]
    fn acquires_slow_keying_after_starting_with_dots() {
        let mut track = Track {
            dot: 7.0,
            code: 1,
            ..Track::default()
        };
        // At 8 WPM a dot takes about 22 analysis hops, well above the initial
        // dash threshold. The first long mark supplies the missing speed cue.
        for _ in 0..4 {
            for &key in b"1010100011101110111000101010000000" {
                for _ in 0..22 {
                    track.key(key == b'1');
                }
            }
        }
        assert!(track.text.ends_with("SOS SOS "), "{}", track.text);
    }

    #[test]
    fn keeps_message_through_fading_and_a_close_caller() {
        let mut words = vec![MaybeUninit::uninit(); size_of::<Decoder>().div_ceil(8)];
        let d = Decoder::in_workspace(&mut words).unwrap();
        let wanted = b"1010100011101110111000101010000000"; // SOS at 30 WPM
        let caller = b"1110101110000000"; // K at 24 WPM
        let mut seed = 41_u32;
        let mut noise = || {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            (seed as i32 >> 19) as f32
        };
        for n in 0..144000 {
            let time = n as f32 / 12000.0;
            let turn = core::f32::consts::TAU * time;
            let keyed = |pattern: &[u8], dot: usize| pattern[n / dot % pattern.len()] == b'1';
            let fade = 0.1 + 0.9 * (0.5 + 0.5 * (turn * 0.8).cos());
            let weak = if keyed(wanted, 480) {
                6500.0 * fade
            } else {
                0.0
            };
            let strong = if keyed(caller, 600) { 6000.0 } else { 0.0 };
            let i = noise() + weak * (turn * 500.0).cos() + strong * (turn * 585.0).cos();
            let q = noise() + weak * (turn * 500.0).sin() + strong * (turn * 585.0).sin();
            d.push(i as i16, q as i16, 700);
        }
        let view = d.view();
        let wanted = view
            .stations
            .iter()
            .find(|s| s.hz.abs_diff(1200) < 15)
            .unwrap();
        assert!(wanted.text.matches("SOS").count() >= 4, "{view:?}");
        assert!(
            view.stations
                .iter()
                .any(|s| s.hz.abs_diff(1285) < 15 && s.text.contains('K'))
        );
    }
}
