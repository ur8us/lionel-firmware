#ifndef LIONEL_FT8_COHERENT_H
#define LIONEL_FT8_COHERENT_H
#include "decode.h"
#include "callsigns.h"

// Candidate-local complex samples at 125 Hz.
#define FT8_BASEBAND_SPS 20
typedef struct {
    int16_t re, im;
} ft8_baseband_t;
bool ft8_broad_support(const ftx_waterfall_t *wf, const ftx_candidate_t *candidate, const uint8_t *word);
float ft8_waveform_support(const ftx_waterfall_t *wf, const ftx_candidate_t *c, const uint16_t *scale,
                           ft8_baseband_t *bb, const uint8_t *word);
typedef struct { float re, im; } ft8_phasor_t;
typedef struct {
    ft8_phasor_t tones[58][8], sync[3][7];
    int pos, frequency_step;
} ft8_refined_t;
// State may overlay baseband. Preparation consumes all samples before publishing it.
bool ft8_prepare_coherent(const ftx_waterfall_t *wf, const ftx_candidate_t *candidate, const uint16_t *scale,
                          ft8_baseband_t *baseband, ft8_refined_t *state);
bool ft8_decode_coherent_pass(const ftx_waterfall_t *wf, const ftx_candidate_t *candidate, ft8_refined_t *state,
                              unsigned symbols, const ft8_call_history_t *history, bool *assisted,
                              ftx_message_t *message, ftx_decode_status_t *status);
bool ft8_decode_whitened(const ftx_waterfall_t *wf, const ftx_candidate_t *c, ftx_message_t *msg,
                         ftx_decode_status_t *status);
void ft8_bit_metrics(const float s2[8], float logl[3]);
bool ft8_decode_soft(const ftx_waterfall_t *wf, float llr[FTX_LDPC_N], ftx_message_t *msg,
                     ftx_decode_status_t *status);
void ft8_subtract(uint8_t *audio, int samples, const ftx_candidate_t *c, const uint8_t *codeword);
int ft4_bands(const ftx_waterfall_t *wf, ftx_candidate_t *out, int capacity);
bool ft4_acquire(ftx_candidate_t *c, const int8_t *pcm, const uint16_t *scale, ft8_baseband_t *bb);
bool ft4_verify(const int8_t *pcm, const uint16_t *scale, int blocks, const ftx_candidate_t *peak,
                const uint8_t *word, ft8_baseband_t *bb);
void ft4_subtract(int8_t *pcm, const uint16_t *scale, int blocks, const ftx_candidate_t *peak,
                  const uint8_t *word, ft8_baseband_t *bb);
bool ft4_fine_decode(const ftx_waterfall_t *wf, const ftx_candidate_t *c, const int8_t *audio,
                     const uint16_t *scales, int symbol, ft8_baseband_t *bb, ftx_message_t *msg,
                     ftx_decode_status_t *status, const ft8_call_history_t *calls, bool crowded, bool *assisted);
#endif
