//! Receive and format JS8 frames with the shared FT8 acquisition path.
use core::{fmt::Write, mem::MaybeUninit};
use heapless::String;

use crate::lionel_decoder::DecoderKind;
use crate::lionel_ft8::{self, Message};

#[path = "third_party/js8call/tables.rs"]
mod tables;
use tables::{CHECKS, COMMANDS, GROUPS, HUFFMAN};

const DICTIONARY: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/js8_dictionary.bin"));
const DICT_COUNT: usize = 262_144;
const ALPHABET: &[u8; 39] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ /@";
const WIRE: &[u8; 64] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz-+";

pub struct Decoder<'a> {
    slots_per_day: u64,
    tolerance_hz: u16,
    monitor: lionel_ft8::Decoder<'a>,
    assemblies: heapless::Vec<Assembly, 8>,
}

struct Assembly {
    audio_hz: u16,
    slot: u64,
    text: String<160>,
}

impl<'a> Decoder<'a> {
    pub fn new(memory: &'a mut [MaybeUninit<u64>]) -> Option<Self> {
        Self::with_speed(memory, DecoderKind::Js8)
    }

    pub fn with_speed(memory: &'a mut [MaybeUninit<u64>], kind: DecoderKind) -> Option<Self> {
        Some(Self {
            slots_per_day: 86_400_000_000 / kind.slot_period_us()?,
            // The same turbo frame can be recovered in adjacent 10 Hz bins.
            tolerance_hz: if kind == DecoderKind::Js8Turbo { 12 } else { 6 },
            monitor: lionel_ft8::Decoder::js8(memory, kind)?,
            assemblies: heapless::Vec::new(),
        })
    }

    pub fn reset(&mut self) {
        self.monitor.reset();
    }

    pub fn push(&mut self, sample: i16) -> bool {
        self.monitor.push(sample)
    }

    pub fn messages(&mut self, slot: u64, mut active: impl FnMut() -> bool) -> heapless::Vec<Message, 16> {
        // Yield between sync offsets so core 1 can drain the audio queue
        // during acquisition, even on a PSRAM-backed grid.
        while !self.monitor.js8_prepare_slice() {
            if !active() {
                return heapless::Vec::new();
            }
        }
        self.assemblies
            .retain(|entry| (entry.slot + 1) % self.slots_per_day == slot);
        let mut result = heapless::Vec::<Message, 16>::new();
        let mut seen = heapless::Vec::<(u16, [bool; 75]), 16>::new();
        let mut metrics = [0i16; 174];
        while !result.is_full() && !seen.is_full() && active() {
            let Some((audio_hz, start_ms)) = self.monitor.next_js8_candidate(&mut metrics) else {
                break;
            };
            let Some(frame) = crate::lionel_ldpc::decode(metrics, &CHECKS, frame) else {
                continue;
            };
            if seen
                .iter()
                .any(|(hz, bits)| hz.abs_diff(audio_hz) <= self.tolerance_hz && *bits == frame)
            {
                continue;
            }
            let _ = seen.push((audio_hz, frame));
            let mut text = format_frame(&frame);
            let first = frame[74];
            let last = frame[73];
            if first && !last && !frame[0] && !text.ends_with(' ') {
                let _ = text.push(' ');
            }
            let complete = self.assemble(audio_hz, slot, first, last, &text);
            if let Some(complete) = complete {
                for (i, part) in split_message(&complete).into_iter().enumerate() {
                    if result
                        .push(Message {
                            audio_hz,
                            start_ms: (i == 0).then_some(start_ms),
                            snr_db: None,
                            text: part,
                        })
                        .is_err()
                    {
                        break;
                    }
                }
            } else {
                let _ = result.push(Message { audio_hz, start_ms: Some(start_ms), snr_db: None, text });
            }
        }
        result
    }

    fn assemble(
        &mut self,
        audio_hz: u16,
        slot: u64,
        first: bool,
        last: bool,
        text: &str,
    ) -> Option<String<160>> {
        // Do not combine raw frame displays or incomplete traffic after a gap.
        if text.starts_with("JS8 FRAME ") {
            return None;
        }
        let nearest = self
            .assemblies
            .iter()
            .enumerate()
            .filter(|(_, entry)| entry.audio_hz.abs_diff(audio_hz) <= self.tolerance_hz.max(8))
            .min_by_key(|(_, entry)| entry.audio_hz.abs_diff(audio_hz))
            .map(|(index, _)| index);
        if first {
            if let Some(index) = nearest {
                self.assemblies.swap_remove(index);
            }
            if !last {
                let text = String::try_from(text).ok()?;
                let _ = self.assemblies.push(Assembly {
                    audio_hz,
                    slot,
                    text,
                });
            }
            return None;
        }

        let index = nearest?;
        let pending = &mut self.assemblies[index];
        if pending.slot == slot {
            return None;
        }
        pending.slot = slot;
        pending.audio_hz = audio_hz;
        if pending.text.push_str(text).is_err() {
            self.assemblies.swap_remove(index);
            return None;
        }
        last.then(|| self.assemblies.swap_remove(index).text)
    }
}

fn split_message(mut text: &str) -> impl Iterator<Item = String<43>> + '_ {
    core::iter::from_fn(move || {
        if text.is_empty() {
            return None;
        }
        let mut end = text.len().min(41);
        while !text.is_char_boundary(end) {
            end -= 1;
        }
        let (part, rest) = text.split_at(end);
        text = rest;
        String::try_from(part).ok()
    })
}

fn frame(codeword: &[bool; 174]) -> Option<[bool; 75]> {
    let data = &codeword[87..];
    // Boost augmented CRC over 88 bits, with the final 13 bits zero, then XOR 42.
    let mut reg = 0u16;
    for bit in data[..75]
        .iter()
        .copied()
        .chain(core::iter::repeat_n(false, 13))
    {
        reg = (reg << 1) | u16::from(bit);
        if reg & 0x1000 != 0 {
            reg ^= 0x1c06;
        }
    }
    ((reg ^ 42) == number(&data[75..]) as u16).then(|| data[..75].try_into().unwrap())
}

fn number(bits: &[bool]) -> u64 {
    bits.iter().fold(0, |n, &bit| n << 1 | u64::from(bit))
}

fn dictionary(index: usize) -> Option<&'static str> {
    if index >= DICT_COUNT {
        return None;
    }
    let (offsets, text) = DICTIONARY.split_at_checked((DICT_COUNT + 1) * 3)?;
    let at = |index| {
        let p = index * 3;
        u32::from_le_bytes([offsets[p], offsets[p + 1], offsets[p + 2], 0]) as usize
    };
    core::str::from_utf8(text.get(at(index)..at(index + 1))?).ok()
}

fn decode_text(bits: &[bool], compressed: bool) -> Option<String<43>> {
    let mut result = String::new();
    if compressed {
        let mut pos = 0;
        while pos < bits.len() {
            let mut value = 0usize;
            loop {
                let nibble = number(bits.get(pos..pos + 4)?) as usize;
                pos += 4;
                if nibble < 7 {
                    let index = value.checked_mul(7)?.checked_add(nibble)?;
                    result.push_str(dictionary(index)?).ok()?;
                    if *bits.get(pos)? {
                        result.push(' ').ok()?;
                    }
                    pos += 1;
                    break;
                }
                // Bijective base-9 continuation digits, followed by base-7 terminator.
                value = value.checked_mul(9)?.checked_add(nibble - 6)?;
            }
        }
    } else {
        let mut code = 1u16;
        for &bit in bits {
            code = code << 1 | u16::from(bit);
            if let Some((_, letter)) = HUFFMAN.iter().find(|&&(candidate, _)| candidate == code) {
                result.push(char::from(*letter)).ok()?;
                code = 1;
            } else if code >= 512 {
                return None;
            }
        }
        if code != 1 {
            return None;
        }
    }
    Some(result)
}

fn short_call(value: u32, portable: bool) -> Option<String<12>> {
    const BASE: u32 = 37 * 36 * 10 * 27 * 27 * 27;
    if let Some(group) = value.checked_sub(BASE) {
        let group = u8::try_from(group).ok()?;
        return GROUPS
            .iter()
            .find(|&&(index, _)| index == group)
            .and_then(|&(_, text)| String::try_from(text).ok());
    }
    let name = crate::lionel_wspr::call_chars(value)?;
    let name = core::str::from_utf8(&name).ok()?.trim();
    let mut call = String::new();
    if let Some(tail) = name.strip_prefix("3D0") {
        write!(call, "3DA0{tail}").ok()?;
    } else if name.starts_with('Q') && name.as_bytes().get(1).is_some_and(u8::is_ascii_uppercase) {
        write!(call, "3X{}", &name[1..]).ok()?;
    } else {
        call.push_str(name).ok()?;
    }
    if portable {
        call.push_str("/P").ok()?;
    }
    (!call.is_empty()).then_some(call)
}

fn long_call(mut value: u64) -> Option<String<12>> {
    let mut call = [0u8; 11];
    for i in (0..11).rev() {
        call[i] = if i == 3 || i == 7 {
            let ch = if value & 1 != 0 { b'/' } else { b' ' };
            value >>= 1;
            ch
        } else if i == 0 {
            *ALPHABET.get(value as usize)?
        } else {
            let ch = ALPHABET[(value % 38) as usize];
            value /= 38;
            ch
        };
    }
    let mut result = String::new();
    for ch in call {
        if ch != b' ' {
            result.push(char::from(ch)).ok()?;
        }
    }
    (!result.is_empty()).then_some(result)
}

fn grid(value: u64) -> Option<[char; 4]> {
    if value >= 180 * 180 {
        return None;
    }
    // The compact JS8 grid stores west longitude in reversed order.
    let longitude = 179 - value / 180;
    let latitude = value % 180;
    Some([
        char::from(b'A' + (longitude / 10) as u8),
        char::from(b'A' + (latitude / 10) as u8),
        char::from(b'0' + (longitude % 10) as u8),
        char::from(b'0' + (latitude % 10) as u8),
    ])
}

fn format_frame(bits: &[bool; 75]) -> String<43> {
    let result = if bits[0] {
        bits[..72]
            .iter()
            .rposition(|&v| !v)
            .filter(|&end| end >= 2)
            .and_then(|end| decode_text(&bits[2..end], bits[1]))
    } else {
        let mut message = String::new();
        format_structured(bits, &mut message).map(|()| message)
    };
    result.filter(|r| !r.is_empty()).unwrap_or_else(|| {
        let mut raw = String::new();
        let _ = raw.push_str("JS8 FRAME ");
        for word in bits[..72].chunks_exact(6) {
            let _ = raw.push(char::from(WIRE[number(word) as usize]));
        }
        raw
    })
}

fn format_structured(bits: &[bool; 75], out: &mut String<43>) -> Option<()> {
    let kind = number(&bits[..3]);
    if kind == 3 {
        let from = short_call(number(&bits[3..31]) as u32, bits[64])?;
        let to = short_call(number(&bits[31..59]) as u32, bits[65])?;
        let cmd = number(&bits[59..64]) as u8;
        let command = COMMANDS
            .iter()
            .find(|&&(id, _)| id == cmd)
            .map_or("", |&(_, s)| s);
        write!(out, "{from}>{to} {command}").ok()?;
        let extra = number(&bits[66..72]) as i32;
        if extra != 0 {
            write!(out, " {:+}", extra - 31).ok()?;
        }
        return Some(());
    }
    if kind > 2 {
        return None;
    }
    let call = long_call(number(&bits[3..53]))?;
    let extra = number(&bits[53..69]);
    match kind {
        0 => {
            let label = if extra & (1 << 15) != 0 { "CQ" } else { "HB" };
            write!(out, "{call} {label}").ok()?;
        }
        1 => write!(out, "{call}").ok()?,
        _ => write!(out, "{call} DIRECTED").ok()?,
    }
    if kind != 2
        && let Some([a, b, c, d]) = grid(extra & 0x7fff)
    {
        write!(out, " {a}{b}{c}{d}").ok()?;
    }
    Some(())
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;

    fn replay(tones: &[u8; 79], expected: &str) {
        let mut memory = std::vec![MaybeUninit::uninit(); lionel_ft8::Decoder::other_workspace_words()];
        let mut rx = Decoder::new(&mut memory).unwrap();
        let mut phase = 0.0f64;
        let mut state = 3u32;
        for sample in 0usize..15 * 12_000 {
            let signal = sample
                .checked_sub(17_653)
                .and_then(|i| tones.get(i / 1920))
                .map_or(0.0, |tone| {
                    phase += core::f64::consts::TAU * (1468.43 + f64::from(tone - b'0') * 6.25)
                        / 12_000.0;
                    phase %= core::f64::consts::TAU;
                    libm::sin(phase) * 950.0
                });
            state = state.wrapping_mul(1664525).wrapping_add(1013904223);
            let noise = f64::from((state >> 16) as i32 - 32768) * 0.13;
            if rx.push((signal + noise) as i16) {
                break;
            }
        }
        let messages = rx.messages(0, || true);
        assert!(
            messages
                .iter()
                .any(|m| m.text == expected && m.audio_hz.abs_diff(1469) <= 4),
            "{messages:?}"
        );
    }

    #[test]
    fn receives_reference_js8_normal_huffman_frame() {
        // JS8Call reference encoder, Normal, XpFFxbuQKful with first/last type.
        replay(
            b"4256130321336535311151245071612040144256130416317177345703224517057367524256130",
            "HELLO VIA JS8",
        );
    }

    #[test]
    fn combines_text_in_adjacent_slots_without_crossing_a_gap() {
        let mut memory = std::vec![MaybeUninit::uninit(); lionel_ft8::Decoder::other_workspace_words()];
        let mut decoder = Decoder::new(&mut memory).unwrap();
        assert!(decoder.assemble(1500, 0, true, false, "HELLO ").is_none());
        assert!(decoder.assemble(1506, 1, false, false, "VIA ").is_none());
        assert_eq!(
            decoder.assemble(1503, 2, false, true, "JS8").unwrap(),
            "HELLO VIA JS8"
        );

        decoder.assemble(1500, 5, true, false, "UNFINISHED");
        assert!(decoder.messages(7, || true).is_empty());
        assert!(decoder.assemble(1500, 7, false, true, "NEW").is_none());
    }

    #[test]
    fn receives_reference_js8_normal_dictionary_frame() {
        if DICTIONARY.is_empty() {
            return;
        }
        // JS8Call reference encoder, Normal, mYV+++++++++, dictionary codes 0 and 1.
        replay(
            b"4256130542317501156442245536562074734256130604237777777777777777777306504256130",
            "E T",
        );
    }
    #[test]
    fn modified_sync_words_and_speed_specific_clocks() {
        let tones = b"0623541321336535311151245071612040141502364416317177345703224517057367522506413";
        for (kind, symbol, delay) in [
            (DecoderKind::Js8Fast, 1200, 200),
            (DecoderKind::Js8Turbo, 600, 100),
            (DecoderKind::Js8Slow, 3840, 500),
        ] {
            let mut memory = std::vec![MaybeUninit::uninit(); kind.timed_state_words().unwrap()];
            let mut rx = Decoder::with_speed(&mut memory, kind).unwrap();
            let start = 12 * (1000 + delay);
            let mut phase = 0.0f64;
            let mut state = 342u32;
            let mut filled = false;
            for n in 0usize..(1 + 86_400 / rx.slots_per_day) as usize * 12000 {
                let signal = n.checked_sub(start).and_then(|i| tones.get(i / symbol))
                    .map_or(0.0, |tone| {
                        phase += core::f64::consts::TAU * (1468.43 / 12000. + f64::from(tone - b'0') / symbol as f64);
                        phase %= core::f64::consts::TAU;
                        libm::sin(phase) * 1450.
                    });
                state = state.wrapping_mul(1664525).wrapping_add(1013904223);
                let noise = f64::from((state >> 16) as i32 - 32768) * 0.13;
                if rx.push((signal + noise) as i16) {
                    filled = true;
                    break;
                }
            }
            assert!(filled, "{kind:?}");
            let messages = rx.messages(0, || true);
            assert_eq!(messages.len(), 1, "{kind:?} {messages:?}");
            let msg = &messages[0];
            assert_eq!(msg.text, "HELLO VIA JS8", "{kind:?}");
            assert!(msg.audio_hz.abs_diff(1468) <= 6, "{kind:?} {msg:?}");
            assert!(msg.start_ms.unwrap().abs_diff((start/12) as i16) <= (symbol/24) as u16);
        }
    }
}
