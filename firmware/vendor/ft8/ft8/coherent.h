#ifndef LIONEL_FT8_COHERENT_H
#define LIONEL_FT8_COHERENT_H
#include "decode.h"

// Candidate-local complex samples at 125 Hz.
#define FT8_BASEBAND_SPS 20
typedef struct {
    int16_t re, im;
} ft8_baseband_t;
float ft8_waveform_support(const ftx_waterfall_t *wf, const ftx_candidate_t *c, const uint16_t *scale,
                           ft8_baseband_t *bb, const uint8_t *word);
bool ft8_decode_coherent(const ftx_waterfall_t *wf, const ftx_candidate_t *candidate,
                         const uint16_t *scale, ft8_baseband_t *baseband, ftx_message_t *message,
                         ftx_decode_status_t *status);
bool ft8_decode_whitened(const ftx_waterfall_t *wf, const ftx_candidate_t *c, ftx_message_t *msg,
                         ftx_decode_status_t *status);
void ft8_bit_metrics(const float s2[8], float logl[3]);
bool ft8_decode_soft(const ftx_waterfall_t *wf, float llr[FTX_LDPC_N], ftx_message_t *msg,
                     ftx_decode_status_t *status);
void ft8_subtract(uint8_t *audio, int samples, const ftx_candidate_t *c, const uint8_t *codeword);
#endif
