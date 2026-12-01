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
    bool ft4, js8;
    ftx_candidate_t candidates[MAX_CANDIDATES];
    ftx_message_t decoded[16];
    ftx_waterfall_t wf;
} lionel_ft8_t;

_Static_assert(_Alignof(lionel_ft8_t) <= 8, "FT8 workspace requires more than 8-byte alignment");

size_t lionel_ft8_workspace_bytes(void)
{
    return sizeof(lionel_ft8_t);
}

void lionel_ft8_reset(lionel_ft8_t *decoder)
{
    int frequency_osr = decoder->ft4 ? 2 : 1;
    int time_osr = decoder->ft4 || decoder->js8 ? 2 : 1;
    int bins = decoder->ft4 ? decoder->symbol_samples / 4 : decoder->js8 ? 432 : NBINS;
    // FT2 includes the receiver's one-second pre-roll plus up to
    // 3.5 seconds of the slot, in the same workspace used by FT4.
    int blocks = decoder->symbol_samples == 288 ? 188 : decoder->ft4 ? MAX_BLOCKS : 93;
    decoder->wf = (ftx_waterfall_t){
        .max_blocks = blocks,
        .num_blocks = 0, .num_bins = bins,
        .time_osr = time_osr, .freq_osr = frequency_osr, .mag = decoder->waterfall,
        .block_stride = bins * time_osr * frequency_osr,
        .protocol = decoder->ft4 ? FTX_PROTOCOL_FT4 : decoder->js8 ? FTX_PROTOCOL_JS8 : FTX_PROTOCOL_FT8,
    };
    decoder->used = decoder->blocks = decoder->phase = decoder->candidates_count = 0;
    decoder->next_candidate = decoder->decoded_count = 0;
}

lionel_ft8_t *lionel_ft8_init(void *memory, size_t bytes, int mode)
{
    if (bytes < sizeof(lionel_ft8_t) || (uintptr_t)memory % _Alignof(lionel_ft8_t) != 0) {
        return NULL;
    }

    lionel_ft8_t *decoder = memory;
    decoder->ft4 = mode == 1 || mode == 3;
    decoder->js8 = mode == 2;
    decoder->symbol_samples = mode == 3 ? 288 : decoder->ft4 ? 576 : NFFT;
    decoder->fft_size = decoder->ft4 ? 2 * decoder->symbol_samples : NFFT;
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
        decoder->used = decoder->wf.time_osr == 2 ? symbol / 2 : 0;
        if (decoder->used) {
            memmove(decoder->samples, decoder->samples + decoder->used, decoder->used * sizeof(float));
        }
        if (++decoder->phase == decoder->wf.time_osr) {
            decoder->phase = 0;
            decoder->wf.num_blocks = ++decoder->blocks;
        }
    }
    return decoder->blocks >= decoder->wf.max_blocks;
}

int lionel_ft8_start_after_silence(lionel_ft8_t *decoder, uint32_t samples)
{
    lionel_ft8_reset(decoder);
    uint32_t symbol = decoder->symbol_samples;
    uint32_t hop = symbol / decoder->wf.time_osr;
    uint32_t rows = samples < symbol ? 0 : 1 + (samples - symbol) / hop;
    uint32_t limit = decoder->wf.max_blocks * decoder->wf.time_osr;
    if (rows >= limit) {
        return 0;
    }

    // The FFT of silence yields magnitude zero in every waterfall bin.
    // Advance the overlap and row counters as if those samples were pushed.
    decoder->blocks = decoder->wf.num_blocks = rows / decoder->wf.time_osr;
    decoder->phase = rows % decoder->wf.time_osr;
    decoder->used = samples - rows * hop;
    memset(decoder->waterfall, 0, rows * decoder->wf.num_bins * decoder->wf.freq_osr);
    memset(decoder->samples, 0, decoder->used * sizeof(float));
    return 1;
}

int lionel_ft8_prepare(lionel_ft8_t *decoder)
{
    decoder->candidates_count = ftx_find_candidates(
        &decoder->wf, decoder->ft4 ? MAX_CANDIDATES : 30, decoder->candidates, 10);
    decoder->next_candidate = 0;
    return decoder->candidates_count;
}

static int estimate_snr(const ftx_waterfall_t *wf, const ftx_candidate_t *candidate, float spacing)
{
    bool ft4 = wf->protocol == FTX_PROTOCOL_FT4;
    int groups = ft4 ? FT4_NUM_SYNC : FT8_NUM_SYNC;
    int length = ft4 ? FT4_LENGTH_SYNC : FT8_LENGTH_SYNC;
    int stride = ft4 ? FT4_SYNC_OFFSET : FT8_SYNC_OFFSET;
    int highest = ft4 ? 3 : 7;
    int neighbors[] = {-5, -3, highest + 3, highest + 5};
    float on = 0.0f, off = 0.0f;
    for (int group = 0; group < groups; ++group) {
        for (int i = 0; i < length; ++i) {
            int block = candidate->time_offset + group * stride + i + (ft4 ? 1 : 0);
            if (block < 0 || block >= wf->num_blocks) {
                continue;
            }
            const uint8_t *row = wf->mag + block * wf->block_stride
                + (candidate->time_sub * wf->freq_osr + candidate->freq_sub) * wf->num_bins;
            int tone = ft4 ? kFT4_Costas_pattern[group][i] : kFT8_Costas_pattern[i];
            uint8_t peak = row[candidate->freq_offset + tone];
            float noise = 0.0f;
            int count = 0;
            for (unsigned n = 0; n < sizeof(neighbors) / sizeof(neighbors[0]); ++n) {
                int bin = candidate->freq_offset + neighbors[n];
                if (bin >= 0 && bin < wf->num_bins) {
                    noise += powf(10.0f, 0.05f * row[bin]);
                    ++count;
                }
            }
            // Ignore rows consisting entirely of zero padding.
            if (count && (peak || noise > count)) {
                on += powf(10.0f, 0.05f * peak);
                off += noise / count;
            }
        }
    }
    if (off == 0.0f) {
        return INT32_MIN;
    }
    // A Hann-windowed FFT bin integrates 1.5 times the symbol bandwidth.
    float ratio = (on / off - 1.0f) * (1.5f * spacing / 2500.0f);
    float db = 10.0f * log10f(fmaxf(ratio, 1e-5f));
    return (int)roundf(fminf(db, 49.0f));
}

int lionel_ft8_next(lionel_ft8_t *decoder, char out[FTX_MAX_MESSAGE_LENGTH], int *hz, int *snr_db)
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
        float spacing = 12000.0f / decoder->symbol_samples;
        *hz = (int)((candidate->freq_offset + (float)candidate->freq_sub / decoder->wf.freq_osr)
            * spacing + 0.5f);
        *snr_db = estimate_snr(&decoder->wf, candidate, spacing);
        return 1;
    }
    return 0;
}


// JS8 Normal shares the FT8 Costas sequence and tone spacing. Its data
// tones carry binary indices, with a different LDPC code and CRC.
int lionel_js8_candidate(lionel_ft8_t *decoder, int16_t out[174], int *hz)
{
    while (decoder->next_candidate < decoder->candidates_count) {
        const ftx_candidate_t *candidate = &decoder->candidates[decoder->next_candidate++];
        if (candidate->time_offset < 0 || candidate->time_offset + 78 >= decoder->wf.num_blocks) {
            continue;
        }
        for (int symbol = 0; symbol < 58; ++symbol) {
            int row = candidate->time_offset + symbol + (symbol < 29 ? 7 : 14);
            const uint8_t *levels = decoder->waterfall + row * decoder->wf.block_stride
                + candidate->time_sub * decoder->wf.num_bins + candidate->freq_offset;
            for (int bit = 0; bit < 3; ++bit) {
                int strongest[2] = {0, 0};
                for (int tone = 0; tone < 8; ++tone) {
                    int index = (tone >> (2 - bit)) & 1;
                    if (levels[tone] > strongest[index]) strongest[index] = levels[tone];
                }
                out[symbol * 3 + bit] = strongest[0] - strongest[1];
            }
        }
        *hz = (int)(candidate->freq_offset * 6.25f + 0.5f);
        return 1;
    }
    return 0;
}
