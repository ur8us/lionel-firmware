//! Mode E multiplex cell deinterleaving and multilevel decoding.
use alloc::vec::Vec;
use decdrm_embedded_core::{
    fec::{
        mlc::{MODE_E_MSC_CELLS, MlcDecoder, MlcParams, ModeEBankLayout, ModeEOrders},
        qam::{EqCell, Mapping, PackedEqCell},
    },
    mux::sdc::MultiplexDescription,
    rx::MscFrame,
};

const CELLS: usize = MODE_E_MSC_CELLS;
const DEPTH: usize = ModeEBankLayout::DEPTH;

/// Both Mode E MSC mappings carry two coded bits per cell at each level.
#[repr(C)]
pub struct MscMetrics {
    weights: [i16; CELLS * 2],
    order: ModeEOrders,
}

impl MscMetrics {
    pub fn set_refinement_guard(&mut self, allow: fn(bool) -> bool) {
        self.order.allow_refinement = Some(allow);
    }
}

// Group adjacent writes to each delay bank. Alternating six individual
// PSRAM writes for every six carriers stalls the RP2350 bus.
const BURST: usize = 8;
pub(super) struct CellBanks {
    staging: [[PackedEqCell; BURST]; DEPTH],
    banks: [Vec<PackedEqCell>; DEPTH],
    peaks: [f32; DEPTH],
    base: usize,
    position: usize,
    cell_index: usize,
}

impl CellBanks {
    pub(super) fn new() -> Self {
        Self {
            staging: [[PackedEqCell::default(); BURST]; DEPTH],
            banks: core::array::from_fn(|_| alloc::vec![PackedEqCell::default(); CELLS]),
            peaks: [0.0; DEPTH],
            base: 0,
            position: 4 * CELLS,
            cell_index: 0,
        }
    }

    #[inline(always)]
    fn store(&mut self, index: usize, cell: EqCell) {
        let bank = self.base + index % DEPTH;
        let bank = if bank >= DEPTH { bank - DEPTH } else { bank };
        let packed = PackedEqCell::pack(cell);
        self.peaks[bank] = self.peaks[bank].max(packed.gain());
        let slot = (index / DEPTH) % BURST;
        self.staging[bank][slot] = packed;
        // Flush the short final burst for each delay as well. A rejected
        // frame restarts at slot zero and cannot publish any stale cells.
        if slot + 1 == BURST || index + DEPTH >= CELLS {
            let end = ModeEBankLayout::delay_slot(index) + 1;
            self.banks[bank][end - (slot + 1)..end]
                .copy_from_slice(&self.staging[bank][..=slot]);
        }
    }

    // Leave the symbol that could complete a block for the MSC owner.
    pub fn can_advance(&self) -> bool {
        self.cell_index + (super::CARRIER_COUNT as usize) < CELLS
    }

    pub fn start_superframe(&mut self) {
        self.position = 0;
        self.cell_index = 0;
    }

    #[inline(always)]
    pub fn push(&mut self, cell: EqCell) -> bool {
        if self.position == 4 * CELLS {
            return false;
        }
        self.position += 1;
        self.store(self.cell_index, cell);
        self.cell_index += 1;
        if self.cell_index == CELLS {
            self.cell_index = 0;
            return true;
        }
        false
    }

    pub(super) fn clear_peaks(&mut self) {
        self.peaks.fill(0.0);
    }

    fn finish(&mut self) -> (&[PackedEqCell], f32) {
        self.base = if self.base == 0 {
            DEPTH - 1
        } else {
            self.base - 1
        };
        (&self.banks[self.base], core::mem::take(&mut self.peaks[self.base]))
    }
}

pub struct ModeEMsc {
    pub second_half: bool,
    pub frame: MscFrame,
}

pub(super) struct Decoder {
    pub multiplex: MultiplexDescription,
    pub bits_per_cell: u8,
    blocks: usize,
    pub decoder: Option<MlcDecoder>,
}

impl Decoder {
    pub fn new(bits_per_cell: u8, multiplex: MultiplexDescription) -> Option<Self> {
        let mapping = if bits_per_cell == 4 {
            Mapping::Qam16
        } else {
            Mapping::Qam4
        };
        let params = MlcParams::msc_mode_e(
            mapping,
            multiplex.protection(false),
            multiplex.part_a_bytes(false),
        )?;
        let decoder = MlcDecoder::new(params, 1);
        Some(Self {
            multiplex,
            bits_per_cell,
            blocks: 0,
            decoder: Some(decoder),
        })
    }

    pub fn finish_block(
        &mut self,
        interleaver: &mut CellBanks,
        spare: &mut Vec<PackedEqCell>,
    ) -> Option<Ready> {
        let (_, peak) = interleaver.finish();
        self.blocks += 1;
        if self.blocks < DEPTH { return None; }
        // The next symbol can write into this bank immediately. Swap in
        // a spare so demapping never races those writes or copies a bank.
        let decoder = self.decoder.take()?;
        spare.resize(CELLS, PackedEqCell::default());
        let cells = core::mem::replace(
            &mut interleaver.banks[interleaver.base],
            core::mem::take(spare),
        );
        Some(Ready { cells, peak, second_half: (self.blocks - DEPTH) % 2 != 0, decoder })
    }
}

/// A completed MSC bank and its independently owned soft decoder.
pub struct Ready {
    pub(super) cells: Vec<PackedEqCell>,
    pub(super) decoder: MlcDecoder,
    peak: f32,
    second_half: bool,
}

impl Ready {
    #[inline(never)]
    pub fn decode(&mut self, metrics: Option<&mut MscMetrics>, buffer: &mut Vec<u8>) -> ModeEMsc {
        let cells = &self.cells;
        let peak = self.peak;
        let mut bits = core::mem::take(buffer);
        let decoded = metrics.is_some_and(|metrics| {
            self.decoder.decode_mode_e_bank(
                cells,
                peak,
                &mut bits,
                &mut metrics.weights,
                &mut metrics.order,
                ModeEBankLayout::ByDelay,
            )
        });
        let score = if decoded {
            0.0
        } else {
            let mut expanded = alloc::vec![EqCell::default(); CELLS];
            for (arrival, logical) in ModeEBankLayout::logical_indices().enumerate() {
                expanded[logical] = cells[ModeEBankLayout::delay_slot(arrival)].unpack();
            }
            self.decoder
                .decode(&expanded, &mut bits)
                .path_metrics
                .last()
                .copied()
                .unwrap_or_default()
        };
        ModeEMsc {
            second_half: self.second_half,
            frame: MscFrame {
                vspp: Vec::new(),
                bits,
                hpp_bits: self.decoder.params().bits_hpp,
                path_metric: score,
                complete: true,
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use decdrm_embedded_core::{Cplx, interleave::CellDeinterleaver};

    #[test]
    fn packed_banks_match_reference_after_reuse_mid_frame() {
        let mut reused = CellBanks::new();
        let mut reference = CellDeinterleaver::new(CELLS, DEPTH);
        let stale = EqCell {
            sig: Cplx::new(-1.0, 0.0),
            chan: 1.0,
        };
        for _ in 0..DEPTH + 1 {
            for index in 0..CELLS {
                reused.store(index, stale);
            }
            reused.finish();
        }
        // A tentative first frame can be rejected by the FAC. Restart
        // at the next candidate without reusing its partial block.
        reused.start_superframe();
        for _ in 0..CELLS / 3 {
            assert!(!reused.push(stale));
        }
        reused.clear_peaks();

        for frame in 0..2 * DEPTH {
            if frame % 4 == 0 {
                reused.start_superframe();
            }
            for index in 0..CELLS {
                let cell = EqCell {
                    sig: Cplx::new(index as f32, frame as f32),
                    chan: (index + 1) as f32,
                };
                reference.store_cell(index, PackedEqCell::pack(cell).unpack());
                assert_eq!(reused.push(cell), index + 1 == CELLS);
            }
            let expected = reference.finish_frame();
            let (actual, peak) = reused.finish();
            if frame + 1 >= DEPTH {
                assert_eq!(peak, actual.iter().fold(0.0f32, |max, cell| max.max(cell.gain())));
                for (arrival, logical) in ModeEBankLayout::logical_indices().enumerate() {
                    let a = actual[ModeEBankLayout::delay_slot(arrival)].unpack();
                    let b = expected[logical];
                    assert!(a.sig == b.sig && a.chan == b.chan);
                }
            }
        }
    }
}
