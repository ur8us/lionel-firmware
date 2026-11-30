//! DMR repeater downlink and mobile bursts (ETSI TS 102 361-1).
//! The receiver supplies 48 ksps signed FM deviation in Hz, before audio filtering.

const SAMPLES_PER_SYMBOL: u32 = 10;
pub const SAMPLE_RATE: u32 = 48_000;
const SLOT_SYMBOLS: u32 = 144;
const SYNC_TO_END: u32 = 54 * SAMPLES_PER_SYMBOL;
const HISTORY: usize = 2048;
const SYNC_COMPLEMENT: u64 = 0xaaaa_aaaa_aaaa;
const SYNC_MASK: u32 = 0x00ff_ffff;
const TACT: [u32; 4] = [0x45, 0x27, 0x16, 0x0b];
const TACT_POS: [usize; 7] = [0, 4, 8, 12, 14, 18, 22];
const GOLAY: [u32; 8] = [
    0x8003da, 0x400d99, 0x2006cd, 0x100367, 0x080dc6, 0x040a97, 0x02093e, 0x0108eb,
];
const QR: [u32; 7] = [0x804f, 0x411e, 0x21b7, 0x11e2, 0x09c9, 0x04e5, 0x0273];
const ROW: [u8; 11] = [9, 13, 15, 14, 7, 10, 5, 11, 12, 6, 3];
const COLUMN: [u8; 9] = [15, 14, 7, 10, 5, 11, 12, 6, 3];
const EMB_ROW: [u8; 11] = [19, 26, 31, 30, 14, 21, 11, 22, 25, 13, 7];

const fn sign_pattern(pattern: u64) -> u32 {
    let mut bits = 0;
    let mut k = 0;
    while k < 24 {
        bits = bits << 1 | ((pattern >> (46 - 2 * k + 1)) & 1) as u32;
        k += 1;
    }
    bits
}
const SYNC_PATTERNS: [(Sync, u32); 4] = [
    (Sync::Repeater, sign_pattern(Sync::Repeater.voice())),
    (Sync::Mobile, sign_pattern(Sync::Mobile.voice())),
    (Sync::Direct1, sign_pattern(Sync::Direct1.voice())),
    (Sync::Direct2, sign_pattern(Sync::Direct2.voice())),
];

#[derive(Clone, Copy, PartialEq, Eq)]
enum Sync {
    Repeater,
    Mobile,
    Direct1,
    Direct2,
}

impl Sync {
    const fn voice(self) -> u64 {
        match self {
            Self::Repeater => 0x755f_d7df_75f7,
            Self::Mobile => 0x7f7d_5dd5_7dfd,
            Self::Direct1 => 0x5d57_7f77_57ff,
            Self::Direct2 => 0x7dff_d5f5_5d5f,
        }
    }

    fn lane(self) -> usize {
        usize::from(self == Self::Direct2)
    }

    fn period(self) -> u32 {
        let slots = if self == Self::Repeater { 1 } else { 2 };
        slots * SLOT_SYMBOLS * SAMPLES_PER_SYMBOL
    }

    fn air(self) -> Air {
        match self {
            Self::Repeater => Air::Repeater,
            Self::Mobile => Air::Mobile,
            Self::Direct1 | Self::Direct2 => Air::Direct,
        }
    }
}

fn word(bits: &[u8]) -> u32 {
    bits.iter()
        .fold(0, |value, &bit| value << 1 | u32::from(bit))
}

fn nearest(code: u32, rows: &[u32], max_errors: u32) -> Option<u8> {
    let mut best = max_errors + 1;
    let mut result = None;
    for value in 0..1_u32 << rows.len() {
        let encoded = rows
            .iter()
            .fold((0, value), |(out, bits), &row| {
                (
                    out ^ if bits & (1 << (rows.len() - 1)) != 0 {
                        row
                    } else {
                        0
                    },
                    bits << 1,
                )
            })
            .0;
        let errors = (encoded ^ code).count_ones();
        if errors < best {
            best = errors;
            result = Some(value as u8);
            if errors == 0 {
                break;
            }
        }
    }
    result
}

fn hamming_syndrome(bits: &[u8], parity_rows: &[u8]) -> u8 {
    let (data, parity) = bits.split_at(parity_rows.len());
    data.iter()
        .zip(parity_rows)
        .fold(word(parity) as u8, |sum, (&bit, &column)| {
            sum ^ (column * bit)
        })
}

fn correct(bits: &mut [u8], parity_rows: &[u8]) {
    let error = hamming_syndrome(bits, parity_rows);
    if let Some(index) = parity_rows.iter().position(|&column| column == error) {
        bits[index] ^= 1;
    } else if error.is_power_of_two() && (error as usize) < 1 << (bits.len() - parity_rows.len()) {
        bits[bits.len() - 1 - error.trailing_zeros() as usize] ^= 1;
    }
}

fn bptc(bits: &[u8; 264]) -> Option<[u8; 12]> {
    let mut matrix = [0_u8; 196];
    for (index, value) in matrix.iter_mut().enumerate() {
        let transmitted = index * 181 % 196;
        *value = bits[if transmitted < 98 {
            transmitted
        } else {
            transmitted + 68
        }];
    }
    let matrix = &mut matrix[1..];
    let mut col = [0_u8; 13];
    for _ in 0..3 {
        for row in matrix.chunks_exact_mut(15).take(9) {
            correct(row, &ROW);
        }
        for column in 0..15 {
            for (value, row) in col.iter_mut().zip(matrix.chunks_exact(15)) {
                *value = row[column];
            }
            correct(&mut col, &COLUMN);
            for (&value, row) in col.iter().zip(matrix.chunks_exact_mut(15)) {
                row[column] = value;
            }
        }
    }
    if matrix
        .chunks_exact(15)
        .take(9)
        .any(|row| hamming_syndrome(row, &ROW) != 0)
    {
        return None;
    }
    let mut bytes = [0_u8; 12];
    for (index, &bit) in matrix
        .chunks_exact(15)
        .take(9)
        .flat_map(|row| &row[..11])
        .skip(3)
        .enumerate()
    {
        bytes[index / 8] |= bit << (7 - index % 8);
    }
    Some(bytes)
}

fn gf_mul(mut x: u8, mut y: u8) -> u8 {
    let mut product = 0;
    while y != 0 {
        if y & 1 != 0 {
            product ^= x;
        }
        x = (x << 1) ^ if x & 0x80 == 0 { 0 } else { 0x1d };
        y >>= 1;
    }
    product
}

fn valid_full_lc(data: &[u8; 12], mask: u8) -> bool {
    [2, 4, 8].iter().all(|&root| {
        data.iter().enumerate().fold(0, |sum, (index, &byte)| {
            gf_mul(sum, root) ^ (byte ^ if index >= 9 { mask } else { 0 })
        }) == 0
    })
}

fn full_lc(bits: &[u8; 264], kind: u8) -> Option<Link> {
    let mask = match kind {
        1 => 0x96,
        2 => 0x99,
        _ => return None,
    };
    let data = bptc(bits)?;
    valid_full_lc(&data, mask)
        .then(|| Link::read(&data))
        .flatten()
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct Link {
    pub source: u32,
    pub destination: u32,
    pub private_call: bool,
    pub privacy: bool,
}

impl Link {
    fn read(bytes: &[u8]) -> Option<Self> {
        let opcode = bytes[0] & 0x3f;
        if !matches!(opcode, 0 | 3) {
            return None;
        }
        let id = |offset: usize| {
            u32::from_be_bytes([0, bytes[offset], bytes[offset + 1], bytes[offset + 2]])
        };
        Some(Self {
            source: id(6),
            destination: id(3),
            private_call: opcode == 3,
            privacy: bytes[2] & 0x40 != 0,
        })
    }
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum Activity {
    #[default]
    None,
    Idle,
    Data,
    Voice,
    End,
    Protected,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Air {
    Repeater,
    /// A mobile transmission with no numbered slot in its sync pattern.
    Mobile,
    Direct,
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct SlotInfo {
    pub bursts: u32,
    pub voice_bursts: u32,
    pub colour: Option<u8>,
    pub activity: Activity,
    pub link: Option<Link>,
    pub air: Option<Air>,
}

impl SlotInfo {
    /// The displayed identity and whether it belongs to a previous call.
    pub fn displayed_link(self, last: Option<Link>) -> Option<(Link, bool)> {
        if matches!(self.activity, Activity::Voice | Activity::Data | Activity::Protected)
            && let Some(link) = self.link
        {
            Some((link, false))
        } else {
            last.map(|link| (link, true))
        }
    }
}

#[derive(Default)]
struct Embedded {
    data: [u32; 4],
    fragments: u8,
}

impl Embedded {
    fn push(&mut self, lcss: u8, part: u32) -> Option<Link> {
        match lcss {
            1 => self.fragments = 0,
            3 if matches!(self.fragments, 1 | 2) => {}
            2 if self.fragments == 3 => {}
            _ => {
                self.fragments = 0;
                return None;
            }
        }
        self.data[self.fragments as usize] = part;
        self.fragments += 1;
        if lcss != 2 {
            return None;
        }
        self.fragments = 0;
        let mut matrix = [0_u8; 128];
        for air in 0..128 {
            matrix[(air % 8) * 16 + air / 8] = (self.data[air / 32] >> (31 - air % 32)) as u8 & 1;
        }
        for row in matrix.chunks_exact_mut(16).take(7) {
            correct(row, &EMB_ROW);
            if hamming_syndrome(row, &EMB_ROW) != 0 {
                return None;
            }
        }
        for column in 0..16 {
            if matrix
                .chunks_exact(16)
                .fold(0, |parity, row| parity ^ row[column])
                != 0
            {
                return None;
            }
        }
        let mut payload = [0_u8; 9];
        let mut index = 0;
        let mut checksum = 0;
        for (i, row) in matrix.chunks_exact(16).take(7).enumerate() {
            let width = if i < 2 { 11 } else { 10 };
            for &bit in &row[..width] {
                payload[index / 8] |= bit << (7 - index % 8);
                index += 1;
            }
            if i >= 2 {
                checksum = (checksum << 1) | u16::from(row[10]);
            }
        }
        let sum: u16 = payload.iter().map(|&value| u16::from(value)).sum();
        (sum % 31 == checksum)
            .then(|| Link::read(&payload))
            .flatten()
    }
}

#[derive(Default)]
struct Slot {
    info: SlotInfo,
    voice_left: u8,
    privacy: bool,
    voice_clear: bool,
    embedded: Embedded,
    last: u32,
}

#[derive(Clone, Copy, Debug)]
pub struct Burst {
    pub slot: u8,
    pub info: SlotInfo,
    /// Three channel-coded 72-bit AMBE+2 frames, in on-air dibit order.
    pub voice: Option<[[u8; 9]; 3]>,
}

#[derive(Clone, Copy)]
struct Timing {
    sync: Sync,
    sync_end: u32,
    dc: i32,
    amplitude: i32,
    error: u64,
}

#[derive(Clone, Copy)]
struct Tracking {
    timing: Timing,
    next_end: u32,
}

pub struct Decoder {
    samples: [i16; HISTORY],
    signs: [u32; SAMPLES_PER_SYMBOL as usize],
    index: u32,
    mean: i32,
    pending: Option<(u32, Timing)>,
    tracking: [Option<Tracking>; 2],
    slots: [Slot; 2],
    inverted: [bool; 2],
    expected_slot: Option<u8>,
}

impl Default for Decoder {
    fn default() -> Self {
        Self {
            samples: [0; HISTORY],
            signs: [0; SAMPLES_PER_SYMBOL as usize],
            index: 0,
            mean: 0,
            pending: None,
            tracking: [None; 2],
            slots: [Slot::default(), Slot::default()],
            inverted: [false; 2],
            expected_slot: None,
        }
    }
}

impl Decoder {
    pub fn info(&self, slot: u8) -> SlotInfo {
        let s = &self.slots[usize::from(slot.min(1))];
        let mut info = s.info;
        if self.index.wrapping_sub(s.last) >= SAMPLE_RATE * 2 {
            info.activity = Activity::None;
        }
        info
    }

    fn sample(&self, index: u32) -> i32 {
        i32::from(self.samples[index as usize & (HISTORY - 1)])
    }

    fn fit(&self, sync: Sync, known: u32) -> Option<Timing> {
        let mut sums = [0_i32; 2];
        let mut counts = [0_i32; 2];
        let mut squares = [0_i64; 2];
        for offset in 0..24 {
            let i = ((known >> offset) & 1) as usize;
            let value = self.sample(self.index.wrapping_sub(offset * SAMPLES_PER_SYMBOL));
            sums[i] += value;
            counts[i] += 1;
            squares[i] += i64::from(value) * i64::from(value);
        }
        let high = sums[0] / counts[0];
        let low = sums[1] / counts[1];
        let amplitude = (high - low) / 2;
        if !(550..=4_000).contains(&amplitude) {
            return None;
        }
        let error = squares[0] + squares[1]
            - i64::from(sums[0]) * i64::from(high)
            - i64::from(sums[1]) * i64::from(low);
        if error > i64::from(amplitude) * i64::from(amplitude) * 5 {
            return None;
        }
        Some(Timing {
            sync,
            sync_end: self.index,
            dc: (high + low) / 2,
            amplitude,
            error: error.max(0) as u64 * 1024 / (amplitude as u64).pow(2),
        })
    }

    pub fn push(&mut self, deviation: i16) -> Option<Burst> {
        self.index = self.index.wrapping_add(1);
        let now = self.index;
        self.samples[now as usize & (HISTORY - 1)] = deviation;
        let sample = i32::from(deviation);
        if now == 1 {
            self.mean = sample * 64;
        }
        self.mean += sample - self.mean / 64;
        let phase = &mut self.signs[(now % SAMPLES_PER_SYMBOL) as usize];
        *phase = (*phase << 1 | u32::from(sample < self.mean / 64)) & SYNC_MASK;
        let signs = *phase;
        if now >= 78 * SAMPLES_PER_SYMBOL {
            for (sync, pattern) in SYNC_PATTERNS {
                let difference = (signs ^ pattern).count_ones();
                if (3..=21).contains(&difference)
                    || sync == Sync::Repeater && now < 90 * SAMPLES_PER_SYMBOL
                {
                    continue;
                }
                // Each voice pattern and its data complement share a template.
                let known = if difference < 3 {
                    pattern
                } else {
                    pattern ^ SYNC_MASK
                };
                if let Some(fit) = self.fit(sync, known) {
                    match &mut self.pending {
                        Some((start, best))
                            if fit.error < best.error
                                || fit.error == best.error
                                    && fit.sync_end.wrapping_sub(*start).abs_diff(4)
                                        < best.sync_end.wrapping_sub(*start).abs_diff(4) =>
                        {
                            *best = fit
                        }
                        Some(_) => {}
                        None => self.pending = Some((now, fit)),
                    }
                }
            }
        }
        if self
            .pending
            .is_some_and(|(start, _)| now.wrapping_sub(start) >= SAMPLES_PER_SYMBOL - 1)
        {
            let (_, fit) = self.pending.take().unwrap();
            // The two direct TDMA transmitters can have independent offsets and timing.
            if self
                .tracking
                .iter()
                .flatten()
                .any(|track| track.timing.sync.air() != fit.sync.air())
            {
                self.tracking = [None; 2];
                self.expected_slot = None;
                for slot in &mut self.slots {
                    slot.voice_left = 0;
                    slot.embedded = Embedded::default();
                }
            }
            self.tracking[fit.sync.lane()] = Some(Tracking {
                timing: fit,
                next_end: fit.sync_end.wrapping_add(SYNC_TO_END + 1),
            });
        }
        let lane = self
            .tracking
            .iter()
            .position(|track| track.is_some_and(|t| t.next_end == now))?;
        let timing = self.tracking[lane].unwrap().timing;
        if now.wrapping_sub(timing.sync_end) >= SAMPLE_RATE {
            self.tracking[lane] = None;
            self.slots[lane].voice_left = 0;
            if timing.sync == Sync::Repeater {
                self.slots[1].voice_left = 0;
                self.expected_slot = None;
            }
            return None;
        }
        self.tracking[lane].as_mut().unwrap().next_end = now.wrapping_add(timing.sync.period());
        let expected = if timing.sync == Sync::Repeater {
            let expected = self.expected_slot;
            self.expected_slot = expected.map(|slot| slot ^ 1);
            expected
        } else {
            None
        };
        self.burst(timing, now.wrapping_sub(1), expected)
    }

    fn slice(&self, at: u32, timing: Timing, invert: bool) -> u8 {
        let value = (self.sample(at.wrapping_sub(1))
            + 2 * self.sample(at)
            + self.sample(at.wrapping_add(1)))
            / 4
            - timing.dc;
        let outer = value.abs() * 3 > timing.amplitude * 2;
        ((u8::from(value < 0) << 1) | u8::from(outer)) ^ if invert { 2 } else { 0 }
    }

    fn cach(&self, burst_start: u32, timing: Timing, invert: bool) -> Option<u8> {
        let first = burst_start.wrapping_sub(12 * SAMPLES_PER_SYMBOL);
        let mut coded = 0;
        for position in TACT_POS {
            let dibit = self.slice(
                first.wrapping_add((position as u32 / 2) * SAMPLES_PER_SYMBOL),
                timing,
                invert,
            );
            coded = coded << 1 | u32::from(dibit >> (1 - position % 2) & 1);
        }
        nearest(coded, &TACT, 1).map(|tact| (tact >> 2) & 1)
    }

    fn burst(&mut self, timing: Timing, end: u32, mut expected: Option<u8>) -> Option<Burst> {
        let lane = timing.sync.lane();
        let voice_sync = timing.sync.voice();
        let data_sync = voice_sync ^ SYNC_COMPLEMENT;
        let start = end.wrapping_sub(131 * SAMPLES_PER_SYMBOL);
        let mut bits = [0_u8; 264];
        for (symbol, pair) in bits.chunks_exact_mut(2).enumerate() {
            let dibit = self.slice(
                start.wrapping_add(symbol as u32 * SAMPLES_PER_SYMBOL),
                timing,
                self.inverted[lane],
            );
            pair[0] = dibit >> 1;
            pair[1] = dibit & 1;
        }
        let mut sync = (u64::from(word(&bits[108..132])) << 24) | u64::from(word(&bits[132..156]));
        let header = |data: &[u8; 264]| {
            nearest(
                word(&data[98..108]) << 10 | word(&data[156..166]),
                &GOLAY,
                2,
            )
        };
        // Opposite spectral sense makes voice sync resemble data sync. Only a
        // Reed-Solomon-verified link-control word can change this decision.
        if (sync ^ voice_sync).count_ones() <= 4 {
            let mut opposite = bits;
            for pair in opposite.chunks_exact_mut(2) {
                pair[0] ^= 1;
            }
            if header(&opposite)
                .and_then(|slot_type| full_lc(&opposite, slot_type & 15))
                .is_some()
            {
                self.inverted[lane] = !self.inverted[lane];
                bits = opposite;
                sync ^= SYNC_COMPLEMENT;
                self.slots[lane] = Slot::default();
                if timing.sync == Sync::Repeater {
                    self.slots[1] = Slot::default();
                }
                expected = None;
            }
        }
        let slot_id = if timing.sync == Sync::Repeater {
            self.cach(start, timing, self.inverted[lane])?
        } else {
            lane as u8
        };
        let sync_data = (sync ^ data_sync).count_ones() <= 4;
        let sync_voice = (sync ^ voice_sync).count_ones() <= 4;
        let data_header = sync_data.then(|| header(&bits)).flatten();
        let link = data_header.and_then(|slot_type| full_lc(&bits, slot_type & 15));
        if expected.is_some_and(|slot| slot != slot_id) && link.is_none() {
            return None;
        }
        let s = &mut self.slots[usize::from(slot_id)];

        let voice;
        if sync_data {
            voice = false;
            let st = data_header?;
            let data_type = st & 15;
            s.info.colour = Some(st >> 4);
            s.voice_left = 0;
            s.embedded = Embedded::default();
            s.info.activity = match data_type {
                2 => Activity::End,
                9 => Activity::Idle,
                _ => Activity::Data,
            };
            if matches!(data_type, 1 | 2) {
                s.info.link = link;
                s.privacy = s.info.link.is_some_and(|link| link.privacy);
                s.voice_clear = s.info.link.is_some_and(|link| !link.privacy);
            } else if data_type == 0 {
                s.privacy = true;
                s.voice_clear = false;
                s.info.activity = Activity::Protected;
            } else {
                s.info.link = None;
                s.privacy = false;
                s.voice_clear = false;
            }
        } else if sync_voice {
            if matches!(s.info.activity, Activity::End | Activity::Idle) {
                s.info.link = None;
            }
            if self.index.wrapping_sub(s.last) >= SAMPLE_RATE / 2 {
                s.info.link = None;
                s.privacy = false;
                s.voice_clear = false;
            }
            s.voice_left = 5;
            voice = true;
        } else {
            if s.voice_left == 0 {
                return None;
            }
            s.voice_left -= 1;
            let emb = nearest(word(&bits[108..116]) << 8 | word(&bits[148..156]), &QR, 2)?;
            s.info.colour = Some(emb >> 3);
            s.privacy |= emb & 4 != 0;
            s.voice_clear = !s.privacy;
            if let Some(link) = s.embedded.push(emb & 3, word(&bits[116..148])) {
                s.info.link = Some(link);
                s.privacy |= link.privacy;
            }
            voice = true;
        }
        if voice {
            s.info.voice_bursts = s.info.voice_bursts.wrapping_add(1);
            s.info.activity = if s.privacy {
                Activity::Protected
            } else {
                Activity::Voice
            };
        }
        s.last = self.index;
        s.info.bursts = s.info.bursts.wrapping_add(1);
        s.info.air = Some(timing.sync.air());
        if timing.sync == Sync::Repeater {
            self.expected_slot = Some(slot_id ^ 1);
        }
        let voice = (voice && s.voice_clear && !s.privacy).then(|| {
            let mut frames = [[0_u8; 9]; 3];
            for (index, &bit) in bits[..108].iter().chain(&bits[156..]).enumerate() {
                frames[index / 72][index / 8 % 9] |= bit << (7 - index % 8);
            }
            frames
        });
        Some(Burst {
            slot: slot_id,
            info: s.info,
            voice,
        })
    }
}
