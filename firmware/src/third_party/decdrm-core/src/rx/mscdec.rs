#![allow(unused_imports)]
//! The MSC decoding stage: the cell deinterleaver and the multilevel decoder that turn
//! a multiplex frame's equalised cells into its bits (ES 201 980 §7.6, §7.3). The
//! symbol chain feeds it its own cells, the diversity combiner the combined cells of
//! two branches (see `diversity`).

use super::chain::{MscConfig, MscFrame};
use crate::fac::Interleaving;
use crate::fec::mlc::{MlcDecoder, MlcParams};
use crate::fec::qam::{EqCell, MetricKind};
use crate::interleave::CellDeinterleaver;
use alloc::{
    borrow::ToOwned,
    boxed::Box,
    format,
    string::{String, ToString},
    vec,
    vec::Vec,
};
use num_traits::Float;

pub(crate) struct MscDecoder {
    config: MscConfig,
    deint: CellDeinterleaver,
    dec: MlcDecoder,
    /// Cells per multiplex frame.
    cells: usize,
    /// Frames pushed since the deinterleaver was (re)started.
    since_reset: usize,
    /// Firmware consumers only use complete frames after deinterleaver fill.
    complete_only: bool,
}

impl MscDecoder {
    /// A decoder for multiplex frames of `cells` cells.
    pub fn new(config: MscConfig, cells: usize, iterations: usize, metric: MetricKind) -> Self {
        let depth = if config.interleaving == Interleaving::Long {
            5
        } else {
            1
        };
        let mut dec = MlcDecoder::new(
            MlcParams::msc(
                config.mode.mapping(),
                cells,
                config.protection,
                config.part_a_bytes,
            ),
            iterations,
        );
        dec.metric = metric;
        Self {
            config,
            deint: CellDeinterleaver::new(cells, depth),
            dec,
            cells,
            since_reset: 0,
            complete_only: false,
        }
    }

    pub fn complete_only(mut self, complete_only: bool) -> Self {
        self.complete_only = complete_only;
        self
    }

    pub(super) fn set_iterations(&mut self, iterations: usize) {
        self.dec.set_iterations(iterations);
    }

    pub(super) fn with_quantized_trellis(mut self, enabled: bool) -> Self {
        self.dec = self.dec.with_quantized_trellis(enabled);
        self
    }

    pub fn config(&self) -> MscConfig {
        self.config
    }

    /// Cells per multiplex frame.
    pub fn cells(&self) -> usize {
        self.cells
    }

    /// Decode the next multiplex frame from its cells; `gap`: frames were lost before
    /// it, so the deinterleaver starts afresh. `None` while it fills.
    pub fn decode(&mut self, frame: &[EqCell], gap: bool) -> Option<MscFrame> {
        self.decode_with_metrics(frame, gap, None)
    }

    pub fn decode_with_metrics(
        &mut self, frame: &[EqCell], gap: bool, metrics: Option<&mut [crate::fec::BitMetric]>,
    ) -> Option<MscFrame> {
        if frame.len() != self.cells {
            return None;
        }
        if gap {
            self.deint.reset(!self.complete_only);
            self.since_reset = 0;
        }
        self.since_reset = self.since_reset.saturating_add(1);
        let complete = self.since_reset >= self.deint.depth();
        for (index, &cell) in frame.iter().enumerate() {
            self.deint.store_cell(index, cell);
        }
        let cells = self.deint.finish_frame();
        if !complete && self.complete_only {
            return None;
        }
        let mut bits = Vec::new();
        let count = self.dec.params().mapping.coded_bits_per_level(cells.len());
        let info = if let Some(metrics) = metrics.and_then(|metrics| metrics.get_mut(..count)) {
            self.dec.decode_with_metrics(cells, &mut bits, metrics)
        } else {
            self.dec.decode(cells, &mut bits)
        };
        let p = self.dec.params();
        let (vspp_len, hpp_bits) = (p.bits_vspp, p.bits_hpp);
        let (vspp, rest) = if vspp_len == 0 {
            (Vec::new(), bits)
        } else {
            let rest = bits.split_off(vspp_len);
            (bits, rest)
        };
        Some(MscFrame {
            vspp,
            bits: rest,
            hpp_bits,
            path_metric: info.path_metrics.last().copied().unwrap_or(0.0),
            complete,
        })
    }
}
