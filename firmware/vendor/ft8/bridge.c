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
#define FT8_BLOCKS 91
#define FT2_BLOCKS 188
#define FT2_CANDIDATES 32
#define FT8_WATERFALL_BYTES (FT8_BLOCKS * NBINS * 4)
#define OTHER_WATERFALL_BYTES (MAX_BLOCKS * 144 * 4)
#define FTX_SYNC_PEAKS 192
#define DECODE_CANDIDATES 64
#define FT8_MESSAGES 32
#define DEEP_CANDIDATES 12

typedef struct {
    // Collection and post-capture search never use this storage together.
    union {
        int16_t samples[NFFT];
        struct {
            ftx_candidate_t peaks[FT8_MESSAGES];
            uint8_t words[FT8_MESSAGES][FTX_LDPC_N_BYTES];
            uint8_t active_bins[NBINS];
        } residual;
    };
    float window[NFFT / 2 + 1];
    int16_t fir[32];
    unsigned fir_pos, input_phase;
    kiss_fft_cpx freqbuf[NFFT / 2 + 1];
    union { double align; uint8_t bytes[20000]; } workspace;
    kiss_fftr_cfg fft;
    int used, blocks, phase, candidates_count, next_candidate, decoded_count;
    int fft_size, symbol_samples;
    int search_slice;
    bool ft4, js8, prepared, deep_pass;
    int suppressed;
    unsigned deep_messages;
    ftx_candidate_t candidates[FTX_SYNC_PEAKS];
    ftx_message_t decoded[FT8_MESSAGES];
    ftx_waterfall_t wf;
    float amplitude[256];
    uint8_t waterfall[];
} lionel_ft8_t;

_Static_assert(_Alignof(lionel_ft8_t) <= 8, "FT8 workspace requires more than 8-byte alignment");

// One second of 12 kHz PCM and this backend share the 234 KiB SRAM arena.
_Static_assert(sizeof(lionel_ft8_t) + FT8_WATERFALL_BYTES + 24000 <= 234 * 1024,
               "FT8 no longer fits Lionel without PSRAM");

size_t lionel_ft8_workspace_bytes(void)
{
    return sizeof(lionel_ft8_t) + FT8_WATERFALL_BYTES;
}

size_t lionel_ftx_other_workspace_bytes(void)
{
    return sizeof(lionel_ft8_t) + OTHER_WATERFALL_BYTES;
}

size_t lionel_ft2_workspace_bytes(void)
{
    // At 288 samples per symbol, FT2 covers 3 kHz in 72 tone bins.
    return sizeof(lionel_ft8_t) + FT2_BLOCKS * 72 * 4;
}

void lionel_ft8_reset(lionel_ft8_t *decoder)
{
    int frequency_osr = decoder->js8 ? 1 : 2;
    const int time_osr = 2;
    int bins = decoder->ft4 ? decoder->symbol_samples / 4 : decoder->js8 ? 432 : NBINS;
    // FT2 includes the receiver's one-second pre-roll plus up to
    // 3.5 seconds of the slot, in the same workspace used by FT4.
    int blocks = decoder->symbol_samples == 288 ? FT2_BLOCKS : decoder->ft4 ? MAX_BLOCKS : decoder->js8 ? 93 : FT8_BLOCKS;
    decoder->wf = (ftx_waterfall_t){
        .max_blocks = blocks,
        .num_blocks = 0, .num_bins = bins,
        .time_osr = time_osr, .freq_osr = frequency_osr, .mag = decoder->waterfall,
        .block_stride = bins * time_osr * frequency_osr,
        .amplitude = decoder->amplitude,
        .protocol = decoder->ft4 ? FTX_PROTOCOL_FT4 : decoder->js8 ? FTX_PROTOCOL_JS8 : FTX_PROTOCOL_FT8,
    };
    memset(decoder->fir, 0, sizeof(decoder->fir));
    decoder->fir_pos = decoder->input_phase = 0;
    decoder->used = decoder->blocks = decoder->phase = decoder->candidates_count = 0;
    decoder->next_candidate = decoder->decoded_count = decoder->search_slice = 0;
    decoder->prepared = false;
    decoder->deep_pass = false;
    decoder->suppressed = 0;
    decoder->deep_messages = 0;
}

lionel_ft8_t *lionel_ft8_init(void *memory, size_t bytes, int mode)
{
    size_t required = mode == 0 ? lionel_ft8_workspace_bytes() :
                      mode == 3 ? lionel_ft2_workspace_bytes() : lionel_ftx_other_workspace_bytes();
    if (bytes < required || (uintptr_t)memory % _Alignof(lionel_ft8_t) != 0) {
        return NULL;
    }

    lionel_ft8_t *decoder = memory;
    decoder->ft4 = mode == 1 || mode == 3;
    decoder->js8 = mode == 2;
    decoder->symbol_samples = mode == 3 ? 288 : decoder->ft4 ? 576 : decoder->js8 ? NFFT : NFFT / 2;
    decoder->fft_size = decoder->ft4 ? 2 * decoder->symbol_samples : NFFT;
    size_t fft_bytes = sizeof(decoder->workspace.bytes);
    decoder->fft = kiss_fftr_alloc(decoder->fft_size, 0, decoder->workspace.bytes, &fft_bytes);
    if (!decoder->fft) {
        return NULL;
    }
    if (!decoder->js8) {
        // Each stored half dB is a voltage ratio of 10^(1/40).
        decoder->amplitude[0] = 1.0f;
        for (int i = 1; i < 256; ++i)
            decoder->amplitude[i] = decoder->amplitude[i-1] * 1.059253725f;
    }
    for (int i = 0; i <= decoder->symbol_samples / 2; i++) {
        float s = sinf(3.14159265358979323846f * i / decoder->symbol_samples);
        decoder->window[i] = (decoder->js8 ? s * s * 2.0f : (0.8f + 0.4f * s * s) * 4.0f) / (32768.f * decoder->symbol_samples);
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
    if (!decoder->js8 && !decoder->ft4) {
        // Half-band FIR before 2:1 decimation. Half of its taps are zero.
        unsigned pos = decoder->fir_pos;
        decoder->fir[pos] = sample;
        decoder->fir_pos = (pos + 1) & 31;
        decoder->input_phase ^= 1;
        if (decoder->input_phase) return 0;
        static const int weights[] = {93, -280, 960, -2677, 10141};
        int32_t sum = 16384 * decoder->fir[(pos - 9) & 31];
        for (unsigned j = 0; j < 5; j++) {
            sum += weights[j] * (decoder->fir[(pos - 2*j) & 31] + decoder->fir[(pos - 18 + 2*j) & 31]);
        }
        int value = sum / 32768;
        sample = (int16_t)(value < -32768 ? -32768 : value > 32767 ? 32767 : value);
    }
    decoder->samples[decoder->used++] = sample;
    if (decoder->used == symbol) {
        float timebuf[NFFT];
        for (int i = 0; i < symbol; i++) {
            timebuf[i] = decoder->samples[i] * decoder->window[i <= symbol / 2 ? i : symbol - i];
        }
        memset(timebuf + symbol, 0, (decoder->fft_size - symbol) * sizeof(float));
        kiss_fftr(decoder->fft, timebuf, decoder->freqbuf);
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
            memmove(decoder->samples, decoder->samples + decoder->used, decoder->used * sizeof(decoder->samples[0]));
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
    if (!decoder->js8 && !decoder->ft4) {
        decoder->input_phase = samples & 1;
        samples /= 2;
    }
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
    memset(decoder->samples, 0, decoder->used * sizeof(decoder->samples[0]));
    return 1;
}

static bool prepare_slice(lionel_ft8_t *decoder)
{
    bool refine_peaks = !decoder->js8;
    int capacity = refine_peaks ? FTX_SYNC_PEAKS : 30;
    if (!ftx_search_slice(&decoder->wf, capacity, decoder->candidates, refine_peaks ? 4 : 10,
                          decoder->search_slice++, &decoder->candidates_count,
                          decoder->deep_pass ? decoder->residual.active_bins : NULL)) return false;
    ftx_sort_peaks(decoder->candidates, decoder->candidates_count);
    // A strong station often wins several neighboring time/frequency cells.
    // Spend the bounded LDPC budget on distinct peaks across the passband.
    if (refine_peaks) {
        int kept = 0;
        int limit = decoder->symbol_samples == 288 ? FT2_CANDIDATES : DECODE_CANDIDATES;
        if (decoder->deep_pass) limit = DEEP_CANDIDATES;
        for (int i = 0; i < decoder->candidates_count && kept < limit; ++i) {
            ftx_candidate_t c = decoder->candidates[i];
            int t = 2 * c.time_offset + c.time_sub;
            int f = 2 * c.freq_offset + c.freq_sub;
            bool nearby = false;
            for (int j = 0; j < kept; ++j) {
                ftx_candidate_t other = decoder->candidates[j];
                int dt = t - (2 * other.time_offset + other.time_sub);
                int df = f - (2 * other.freq_offset + other.freq_sub);
                if (dt >= -1 && dt <= 1 && df >= -1 && df <= 1) {
                    nearby = true;
                    break;
                }
            }
            if (!nearby) decoder->candidates[kept++] = c;
        }
        decoder->candidates_count = kept;
    }
    decoder->prepared = true;
    return true;
}

int lionel_ft8_prepare(lionel_ft8_t *decoder)
{
    while (!decoder->prepared) prepare_slice(decoder);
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
    // The analysis window is 1 - 0.2 cos(2 pi n/N) in these modes.
    float enbw = 1.02f;
    float ratio = (on / off - 1.0f) * (enbw * spacing / 2500.0f);
    if (!(ratio > 0.0f)) return INT32_MIN;
    float db = 10.0f * log10f(ratio);
    return (int)roundf(fminf(db, 49.0f));
}

// Remove a verified transmission's tone peaks from the stored magnitude
// spectrum. At a half-symbol boundary the FFT sees two successive tones.
static void suppress_ft8(lionel_ft8_t *decoder, int index)
{
    const ftx_candidate_t *peak = &decoder->residual.peaks[index];
    const uint8_t *word = decoder->residual.words[index];
    int bit = 0;
    for (int symbol = 0; symbol < FT8_NN; ++symbol) {
        int k = symbol % FT8_SYNC_OFFSET;
        int tone;
        if (k < FT8_LENGTH_SYNC) {
            tone = kFT8_Costas_pattern[k];
        } else {
            unsigned value = 0;
            for (int j = 0; j < 3; ++j, ++bit)
                value = 2 * value + ((word[bit / 8] >> (7 - bit % 8)) & 1);
            tone = kFT8_Gray_map[value];
        }
        int center = 2 * (peak->freq_offset + tone) + peak->freq_sub;
        int time = 2 * (peak->time_offset + symbol) + peak->time_sub;
        for (int t = time - 1; t <= time + 1; ++t) {
            if (t < 0 || t >= 2 * decoder->wf.num_blocks) continue;
            uint8_t *row = decoder->waterfall + t * 2 * NBINS;
            // Estimate the nearby background on both sides of the tone.
            int sum = 0, count = 0;
            for (int d = -7; d <= 7; ++d) {
                if (d > -4 && d < 4) continue;
                int f = center + d;
                if (f < 0 || f >= 2 * NBINS) continue;
                sum += row[(f % 2) * NBINS + f / 2];
                ++count;
            }
            int floor = sum / count;
            for (int d = -2; d <= 2; ++d) {
                int f = center + d;
                if (f < 0 || f >= 2 * NBINS) continue;
                uint8_t *bin = &row[(f % 2) * NBINS + f / 2];
                if (*bin > floor) *bin = floor;
            }
        }
    }
    for (int f = peak->freq_offset - 10; f <= peak->freq_offset + 10; ++f)
        if (f >= 0 && f < NBINS) decoder->residual.active_bins[f] = 1;
}

int lionel_ft8_step(lionel_ft8_t *decoder, bool allow_deep, char out[FTX_MAX_MESSAGE_LENGTH], int *hz, int *snr_db)
{
    if (decoder->deep_pass && !allow_deep) return 0;
    if (decoder->deep_pass && decoder->suppressed < decoder->decoded_count && !decoder->prepared) {
        suppress_ft8(decoder, decoder->suppressed++);
        return -1;
    }
    if (!decoder->prepared) {
        prepare_slice(decoder);
        return -1;
    }
    if (decoder->next_candidate < decoder->candidates_count && decoder->decoded_count < FT8_MESSAGES) {
        ftx_candidate_t *candidate = &decoder->candidates[decoder->next_candidate++];
        ftx_message_t message;
        ftx_decode_status_t status;
        if (!ftx_decode_candidate(&decoder->wf, candidate, 20, &message, &status)) {
            return -1;
        }

        bool duplicate = false;
        for (int i = 0; i < decoder->decoded_count; i++) {
            if (memcmp(decoder->decoded[i].payload, message.payload, sizeof(message.payload)) == 0) {
                duplicate = true;
                break;
            }
        }
        if (duplicate) {
            return -1;
        }

        ftx_message_offsets_t offsets;
        if (ftx_message_decode(&message, 0, out, &offsets) != FTX_MESSAGE_RC_OK) {
            return -1;
        }
        if (decoder->wf.protocol == FTX_PROTOCOL_FT8 && !decoder->deep_pass) {
            decoder->residual.peaks[decoder->decoded_count] = *candidate;
            memcpy(decoder->residual.words[decoder->decoded_count], status.codeword, sizeof(status.codeword));
        }
        if (decoder->deep_pass) ++decoder->deep_messages;
        decoder->decoded[decoder->decoded_count++] = message;
        float spacing = (decoder->ft4 ? 12000.0f : 6000.0f) / decoder->symbol_samples;
        *hz = (int)((candidate->freq_offset + (float)candidate->freq_sub / decoder->wf.freq_osr)
            * spacing + 0.5f);
        *snr_db = estimate_snr(&decoder->wf, candidate, spacing);
        return 1;
    }
    if (allow_deep && decoder->wf.protocol == FTX_PROTOCOL_FT8 && !decoder->deep_pass &&
        decoder->decoded_count > 0 && decoder->decoded_count < FT8_MESSAGES) {
        memset(decoder->residual.active_bins, 0, sizeof(decoder->residual.active_bins));
        decoder->deep_pass = true;
        decoder->prepared = false;
        decoder->search_slice = decoder->next_candidate = decoder->candidates_count = 0;
        return -1;
    }
    return 0;
}


unsigned lionel_ft8_deep_messages(const lionel_ft8_t *decoder)
{
    return decoder->deep_messages;
}

int lionel_ft8_next(lionel_ft8_t *decoder, char out[FTX_MAX_MESSAGE_LENGTH], int *hz, int *snr_db)
{
    int result;
    do { result = lionel_ft8_step(decoder, true, out, hz, snr_db); } while (result < 0);
    return result;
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
