//! Exercise the full 48 kHz discriminator-to-screen path with fixed over-air
//! codewords. Fixtures were encoded independently by polynomial long division
//! and column interleave. IDs are the ETSI TS 102 490 Annex A examples.
use astra918_firmware::lionel_dpmr::Decoder;

const HI: u128 = 0x858b5d838a452fcd86bd11dcdca5b5;
const CCH: [u128; 4] = [
    0xdf87fef22a088f51fe,
    0xdd8ffeb13209884d8f,
    0x1e979f343a490955be,
    0x1c978e343a680a45ee,
];
const CC: u128 = 0x577577;

struct Signal {
    decoder: Decoder,
    noise: u32,
    polarity: i32,
    offset: i32,
    symbol: u32,
    previous: i32,
}

impl Signal {
    fn new(polarity: i32, offset: i32, phase: u32) -> Self {
        let mut s = Self {
            decoder: Decoder::default(),
            noise: 42,
            symbol: 0,
            polarity,
            offset,
            previous: 0,
        };
        for _ in 0..phase {
            s.decoder.push(offset as i16);
        }
        for _ in 0..12 {
            s.word(0x5f, 4);
        }
        s
    }
    fn word(&mut self, bits: u128, symbols: usize) {
        for n in (0..symbols).rev() {
            let dibit = ((bits >> (2 * n)) & 3) as usize;
            let level = [350, 1050, -350, -1050][dibit] * self.polarity + self.offset;
            self.symbol += 1;
            // Deliberate fractional clock offset, finite rise time, and noise.
            for k in 0..20 + u32::from(self.symbol % 519 == 0) {
                self.noise = self.noise.wrapping_mul(1664525).wrapping_add(1013904223);
                let noise = (self.noise >> 24) as i32 - 128;
                let weight = (k as i32 + 1).min(6);
                let filtered = (level * weight + self.previous * (6 - weight)) / 6;
                self.decoder.push((filtered + noise) as i16);
            }
            self.previous = level;
        }
    }
    fn payload(&mut self) {
        for _ in 0..24 {
            self.word(0x1b72, 6);
        }
    }
    fn traffic(&mut self, f: usize, code: u128) {
        self.word(if f % 2 == 0 { 0x5ff77d } else { CC }, 12);
        self.word(code, 36);
        self.payload();
    }
}

#[test]
fn late_entry_decodes_ids_with_both_polarities_and_keeps_adjacent_halves_together() {
    for sign in [-1, 1] {
        for phase in 0..20 {
            let mut s = Signal::new(sign, 430 * sign, phase);
            for (f, code) in CCH.into_iter().enumerate() {
                s.traffic(f, code ^ (1 << 20));
            }
            let text = s.decoder.report();
            assert!(
                text.starts_with("LOCK  4"),
                "phase={phase} sign={sign}: {text}"
            );
            assert!(
                text.contains("SRC 1234567\nDST 468956*\nVOICE+DATA CC 1"),
                "{text}"
            );
            for _ in 0..30_000 {
                s.decoder.push(0);
            }
            assert!(s.decoder.report().starts_with("SEARCH  4"));
        }
    }
}

#[test]
fn header_crc_accepts_the_repeated_copy_even_if_the_first_is_lost() {
    for sign in [-1, 1] {
        let mut s = Signal::new(sign, -210, 7);
        s.word(0x57ff5f75d577, 24);
        s.word(0, 60);
        s.word(CC, 12);
        s.word(HI, 60);
        s.payload();
        let text = s.decoder.report();
        assert!(
            text.starts_with("LOCK  1") && text.contains("SRC 1234567\nDST 468956*"),
            "{text}"
        );
    }
}

#[test]
fn bad_crc_cannot_supply_an_id_or_join_halves_across_superframes() {
    let mut s = Signal::new(1, 0, 3);
    s.traffic(0, 0xdf87fef22a098f51bf); // Valid Hamming words, intentionally wrong CRC.
    s.traffic(1, CCH[1]);
    assert_eq!(s.decoder.report().as_str(), "SEARCH  0");
    s.traffic(0, CCH[0]);
    s.traffic(1, 0xdd8ffeb13208884dce);
    s.traffic(2, CCH[2]);
    s.traffic(3, CCH[3]);
    let text = s.decoder.report();
    assert!(text.contains("SRC 1234567\nDST -"), "{text}");
}
