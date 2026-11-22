#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include "decode.h"
#include "message.h"
#include "kiss_fftr.h"

#define NFFT 1920
#define NBINS 480
#define MAX_BLOCKS 150
#define WATERFALL_BYTES (MAX_BLOCKS * 144 * 4)
#define MAX_CANDIDATES 64

typedef struct {
    uint8_t waterfall[WATERFALL_BYTES];
    float samples[NFFT], window[NFFT], timebuf[NFFT];
    kiss_fft_cpx freqbuf[NFFT / 2 + 1];
    union { double align; uint8_t bytes[30000]; } workspace;
    kiss_fftr_cfg fft;
    int used, blocks, phase, candidates_count, next_candidate, decoded_count;
    int fft_size, symbol_samples;
    bool ft4;
    ftx_candidate_t candidates[MAX_CANDIDATES];
    ftx_message_t decoded[16];
    ftx_waterfall_t wf;
} lionel_ft8_t;

_Static_assert(_Alignof(lionel_ft8_t) <= 8, "FT8 workspace requires more than 8-byte alignment");

void lionel_ft8_reset(lionel_ft8_t *decoder)
{
    int oversampling = decoder->ft4 ? 2 : 1;
    int bins = decoder->ft4 ? 144 : NBINS;
    decoder->wf = (ftx_waterfall_t){
        .max_blocks = decoder->ft4 ? MAX_BLOCKS : 93,
        .num_blocks = 0, .num_bins = bins,
        .time_osr = oversampling, .freq_osr = oversampling, .mag = decoder->waterfall,
        .block_stride = bins * oversampling * oversampling,
        .protocol = decoder->ft4 ? FTX_PROTOCOL_FT4 : FTX_PROTOCOL_FT8,
    };
    decoder->used = decoder->blocks = decoder->phase = decoder->candidates_count = 0;
    decoder->next_candidate = decoder->decoded_count = 0;
}

lionel_ft8_t *lionel_ft8_init(void *memory, size_t bytes, int ft4)
{
    if (bytes < sizeof(lionel_ft8_t) || (uintptr_t)memory % _Alignof(lionel_ft8_t) != 0) {
        return NULL;
    }

    lionel_ft8_t *decoder = memory;
    decoder->ft4 = ft4 != 0;
    decoder->symbol_samples = ft4 ? 576 : NFFT;
    decoder->fft_size = ft4 ? 1152 : NFFT;
    size_t fft_bytes = sizeof(decoder->workspace.bytes);
    decoder->fft = kiss_fftr_alloc(decoder->fft_size, 0, decoder->workspace.bytes, &fft_bytes);
    if (!decoder->fft) {
        return NULL;
    }
    for (int i = 0; i < decoder->symbol_samples; i++) {
        float s = sinf(3.14159265358979323846f * i / decoder->symbol_samples);
        decoder->window[i] = s * s * 2.0f / decoder->symbol_samples;
    }
    lionel_ft8_reset(decoder);
    return decoder;
}

int lionel_ft8_push(lionel_ft8_t *decoder, int16_t sample)
{
    if (decoder->blocks >= decoder->wf.max_blocks) {
        return 1;
    }
    int symbol = decoder->symbol_samples;
    decoder->samples[decoder->used++] = (float)sample / 32768.f;
    if (decoder->used == symbol) {
        for (int i = 0; i < symbol; i++) {
            decoder->timebuf[i] = decoder->samples[i] * decoder->window[i];
        }
        memset(decoder->timebuf + symbol, 0, (decoder->fft_size - symbol) * sizeof(float));
        kiss_fftr(decoder->fft, decoder->timebuf, decoder->freqbuf);
        int bins = decoder->wf.num_bins;
        int osr = decoder->wf.freq_osr;
        uint8_t *row = decoder->waterfall + decoder->blocks * decoder->wf.block_stride
            + decoder->phase * osr * bins;
        for (int bin = 0; bin < bins; bin++) {
            for (int sub = 0; sub < osr; sub++) {
                kiss_fft_cpx z = decoder->freqbuf[bin * osr + sub];
                float db = 10.f * log10f(1.e-12f + z.r * z.r + z.i * z.i);
                int value = (int)(2.f * db + 240.f);
                row[sub * bins + bin] = (uint8_t)(value < 0 ? 0 : value > 255 ? 255 : value);
            }
        }
        decoder->used = decoder->ft4 ? symbol / 2 : 0;
        if (decoder->ft4) {
            memmove(decoder->samples, decoder->samples + decoder->used, decoder->used * sizeof(float));
        }
        if (++decoder->phase == decoder->wf.time_osr) {
            decoder->phase = 0;
            decoder->wf.num_blocks = ++decoder->blocks;
        }
    }
    return decoder->blocks >= decoder->wf.max_blocks;
}

int lionel_ft8_prepare(lionel_ft8_t *decoder)
{
    decoder->candidates_count = ftx_find_candidates(
        &decoder->wf, decoder->ft4 ? MAX_CANDIDATES : 30, decoder->candidates, 10);
    decoder->next_candidate = 0;
    return decoder->candidates_count;
}

int lionel_ft8_next(lionel_ft8_t *decoder, char out[FTX_MAX_MESSAGE_LENGTH], int *hz)
{
    while (decoder->next_candidate < decoder->candidates_count) {
        ftx_candidate_t *candidate = &decoder->candidates[decoder->next_candidate++];
        ftx_message_t message;
        ftx_decode_status_t status;
        if (!ftx_decode_candidate(&decoder->wf, candidate, 10, &message, &status)) {
            continue;
        }

        bool duplicate = false;
        for (int i = 0; i < decoder->decoded_count; i++) {
            if (memcmp(decoder->decoded[i].payload, message.payload, sizeof(message.payload)) == 0) {
                duplicate = true;
                break;
            }
        }
        if (duplicate) {
            continue;
        }

        ftx_message_offsets_t offsets;
        if (ftx_message_decode(&message, 0, out, &offsets) != FTX_MESSAGE_RC_OK) {
            continue;
        }
        if (decoder->decoded_count < 16) {
            decoder->decoded[decoder->decoded_count++] = message;
        }
        float spacing = decoder->ft4 ? 1.0f / FT4_SYMBOL_PERIOD : 6.25f;
        *hz = (int)((candidate->freq_offset + (float)candidate->freq_sub / decoder->wf.freq_osr)
            * spacing + 0.5f);
        return 1;
    }
    return 0;
}
