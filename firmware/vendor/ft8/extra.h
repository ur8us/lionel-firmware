#ifndef LIONEL_FT8_EXTRA_H
#define LIONEL_FT8_EXTRA_H
#include <stddef.h>
#include "decode.h"

void ft8_offset_residual(int16_t *audio, size_t count);

// A verified on-air signal, sufficient to reconstruct and subtract its waveform.
typedef struct {
    ftx_candidate_t candidate;
    uint8_t word[FTX_LDPC_N_BYTES];
} lionel_ft8_signal_t;
_Static_assert(sizeof(lionel_ft8_signal_t) == 30, "Rust VerifiedSignal layout");
#endif
