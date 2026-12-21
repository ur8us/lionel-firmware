#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include "decode.h"
#include "coherent.h"
#include "extra.h"
#include "power.h"
#include "callsigns.h"
#include "message.h"
#include "kiss_fftr.h"

#define NFFT 1920
#define NBINS 480
#define MAX_BLOCKS 150
#define FT8_BLOCKS FTX_FT8_BLOCKS
#define FT8_LATE_BLOCKS (FT8_BLOCKS + FTX_FT8_LATE_BLOCKS)
#define FT2_BLOCKS 188
#define FT2_CANDIDATES 32
#define FT8_WATERFALL_BYTES (FT8_BLOCKS * NBINS * 4)
#define FT8_LATE_WATERFALL_BYTES (FT8_LATE_BLOCKS * NBINS * 4)
// All JS8 speeds use the same arena. The largest grid is Normal.
#define JS8_GRID_BYTES (93 * 432 * 4)
enum { JS8_NORMAL = 2, JS8_FAST = 5, JS8_TURBO = 6, JS8_SLOW = 7 };
#define OTHER_WATERFALL_BYTES (MAX_BLOCKS * 144 * 4)
#define FTX_SYNC_PEAKS 192
#define DECODE_CANDIDATES 64
#define FT8_MESSAGES 96
#define FT4_MESSAGES 64
#define OTHER_MESSAGES 32
#define FT8_RESIDUAL_PASSES 3
#define DEEP_CANDIDATES 40

typedef enum {
    RETRY_IDLE, RETRY_WHITEN, RETRY_PREPARE, RETRY_ONE, RETRY_TWO, RETRY_THREE, RETRY_PHASE, RETRY_WINDOW3, RETRY_WINDOW7, RETRY_CALLS
} ft8_retry_t;

typedef struct {
    // FT8 uses a half-length sample window and coefficient table. Reuse the
    // space the longer modes need for those tables to retain verified signals.
    union {
        struct {
            int16_t samples[NFFT];
            float weights[NFFT / 2 + 1];
        } other;
        struct {
            int16_t samples[576];
            float weights[289];
            ftx_candidate_t peaks[FT4_MESSAGES];
            uint8_t words[FT4_MESSAGES][FTX_LDPC_N_BYTES];
        } four;
        struct {
            int16_t window[NFFT / 2];
            float weights[NFFT / 4 + 1];
            uint16_t pcm_scale[2 * FT8_LATE_BLOCKS];
            ftx_candidate_t peaks[FT8_MESSAGES];
            uint8_t words[FT8_MESSAGES][FTX_LDPC_N_BYTES];
        } ft8;
    } capture;
    int16_t *samples;
    float *window;
    int8_t *four_audio;
    uint16_t *four_scales;
    int16_t fir[32];
    unsigned fir_pos, input_phase;
    // Collection and residual reconstruction use the FFT. Candidate
    // analysis reuses its output space for the 125 Hz complex baseband.
    union {
        ft8_refined_t refined;
        kiss_fft_cpx freqbuf[NFFT / 2 + 1];
        ft8_baseband_t baseband[FT8_LATE_BLOCKS * FT8_BASEBAND_SPS];
    };
    union { double align; uint8_t bytes[20000]; } workspace;
    kiss_fftr_cfg fft;
    int used, blocks, phase, candidates_count, next_candidate, decoded_count;
    int fft_size, symbol_samples;
    int search_slice, late_candidates;
    ft8_retry_t retry;
    unsigned retry_candidate;
    uint32_t deferred_retries;
    unsigned deep_pass;
    uint8_t js8;
    bool ft4, prepared, capture_deep, bounded_residual, late_auxiliary;
    int unpacked, suppressed, rebuilt;
    unsigned deep_messages, assisted_messages, call_index, call_targets;
    ft8_call_history_t calls;
    ftx_candidate_t candidates[FTX_SYNC_PEAKS];
    ftx_message_t decoded[FT8_MESSAGES];
    ftx_waterfall_t wf;
    float amplitude[256];
    uint8_t *waterfall, *pcm_nibbles, *residual_pcm;
    uint8_t storage[];
} lionel_ft8_t;

_Static_assert(_Alignof(lionel_ft8_t) <= 8, "FT8 workspace requires more than 8-byte alignment");

// The FT8 backend and its 24,000-byte pre-roll share the 234 KiB SRAM arena.
_Static_assert(sizeof(lionel_ft8_t) + FT8_WATERFALL_BYTES + 24000 <= 234 * 1024,
               "FT8 no longer fits Lionel without PSRAM");

size_t lionel_ft8_workspace_bytes(void)
{
    return sizeof(lionel_ft8_t) + FT8_WATERFALL_BYTES;
}

size_t lionel_ft_grid_bytes(int mode)
{
    if (mode == 3) return FT2_BLOCKS * 72 * 4;
    if (mode == 1) return OTHER_WATERFALL_BYTES;
    return mode == 0 ? 2 * FT8_WATERFALL_BYTES : FT8_WATERFALL_BYTES;
}

size_t lionel_ft8_late_grid_bytes(void)
{
    return 2 * FT8_LATE_WATERFALL_BYTES;
}

size_t lionel_ft8_tail_samples(void)
{
    return (FT8_LATE_BLOCKS - FT8_BLOCKS) * NFFT / 2;
}

size_t lionel_ft_hot_bytes(int mode)
{
    if (mode == 4) return sizeof(lionel_ft8_t); // Auxiliary FT8 reads 16-bit residual PCM.
    // One byte per sample and one scale per half-symbol. FT4 retains
    // the 12 kHz waveform for cancellation. FT2 uses 6 kHz.
    if (mode == 1) return sizeof(lionel_ft8_t) + MAX_BLOCKS * (576 + 4);
    if (mode == 3) return sizeof(lionel_ft8_t) + FT2_BLOCKS * (144 + 4);
    return sizeof(lionel_ft8_t) + FT8_WATERFALL_BYTES / 4;
}

_Static_assert(sizeof(lionel_ft8_t) + JS8_GRID_BYTES + 24000 <= 234 * 1024,
               "JS8 and history must fit in the shared arena without PSRAM");
size_t lionel_ftx_other_workspace_bytes(void)
{
    return sizeof(lionel_ft8_t) + JS8_GRID_BYTES;
}

_Static_assert(sizeof(lionel_ft8_t) + MAX_BLOCKS * 580 + OTHER_WATERFALL_BYTES + 24000 <= 234 * 1024,
               "FT4 no longer fits Lionel without PSRAM");

size_t lionel_ft4_workspace_bytes(void)
{
    return lionel_ft_hot_bytes(1) + lionel_ft_grid_bytes(1);
}

size_t lionel_ft2_workspace_bytes(void)
{
    return lionel_ft_hot_bytes(3) + lionel_ft_grid_bytes(3);
}

void lionel_ft8_reset(lionel_ft8_t *decoder)
{
    decoder->bounded_residual = false;
    int frequency_osr = decoder->js8 == JS8_SLOW ? 1 : 2;
    const int time_osr = 2;
    int bins = decoder->ft4 ? decoder->symbol_samples / 4 : NBINS;
    // FT2 includes the receiver's one-second pre-roll plus up to
    // 3.5 seconds of the slot, in the same workspace used by FT4.
    int blocks = decoder->symbol_samples == 288 ? FT2_BLOCKS : decoder->ft4 ? MAX_BLOCKS :
                 decoder->late_auxiliary ? FT8_LATE_BLOCKS : FT8_BLOCKS;
    // 0..2700 Hz, two hop phases per symbol. Capture includes pre-roll.
    if (decoder->js8) {
        bins = decoder->symbol_samples * 9 / 20;
        blocks = decoder->js8 == JS8_SLOW ? 90 : decoder->js8 == JS8_TURBO ? 121 :
                 decoder->js8 == JS8_FAST ? 98 : 93;
    }
    decoder->wf = (ftx_waterfall_t){
        .max_blocks = blocks,
        .num_blocks = 0, .num_bins = bins,
        .time_osr = time_osr, .freq_osr = frequency_osr, .mag = decoder->waterfall,
        .block_stride = bins * time_osr * frequency_osr,
        .amplitude = decoder->amplitude, .pcm_nibbles = decoder->pcm_nibbles,
        .protocol = decoder->ft4 ? FTX_PROTOCOL_FT4 : decoder->js8 == JS8_NORMAL ? FTX_PROTOCOL_JS8 :
                    decoder->js8 ? FTX_PROTOCOL_JS8_MODIFIED : FTX_PROTOCOL_FT8,
    };
    if (decoder->wf.protocol == FTX_PROTOCOL_FT8)
        memset(decoder->capture.ft8.pcm_scale, 0, sizeof(decoder->capture.ft8.pcm_scale));
    memset(decoder->fir, 0, sizeof(decoder->fir));
    decoder->fir_pos = decoder->input_phase = 0;
    decoder->used = decoder->blocks = decoder->phase = decoder->candidates_count = 0;
    decoder->next_candidate = decoder->decoded_count = decoder->search_slice = 0;
    decoder->retry = RETRY_IDLE;
    decoder->prepared = false;
    decoder->deep_pass = 0;
    decoder->unpacked = decoder->suppressed = decoder->rebuilt = 0;
    decoder->deep_messages = decoder->assisted_messages = 0;
    decoder->call_index = decoder->call_targets = 0;
}

static lionel_ft8_t *init_decoder(void *memory, size_t bytes, int mode, uint8_t *grid)
{
    const bool auxiliary = mode == 4;
    if (auxiliary) mode = 0;
    size_t required = mode == 0 ? lionel_ft8_workspace_bytes() :
                      mode == 3 ? lionel_ft2_workspace_bytes() :
                      mode == 1 ? lionel_ft4_workspace_bytes() : lionel_ftx_other_workspace_bytes();
    bool four_capture = (mode == 1 || mode == 3) && (grid || bytes >= required);
    // Previous callers with a smaller arena can still use the ordinary
    // four-tone decoder. The normal receiver requests the refined workspace.
    if (!grid && mode == 1) required = sizeof(lionel_ft8_t) + lionel_ft_grid_bytes(mode);
    if (grid) required = lionel_ft_hot_bytes(auxiliary ? 4 : mode);
    if (bytes < required || (uintptr_t)memory % _Alignof(lionel_ft8_t) != 0) {
        return NULL;
    }

    lionel_ft8_t *decoder = memory;
    decoder->calls = (ft8_call_history_t){0};
    decoder->waterfall = grid ? grid : decoder->storage;
    decoder->residual_pcm = NULL;
    decoder->pcm_nibbles = grid && mode == 0 && !auxiliary ? decoder->storage : NULL;
    decoder->ft4 = mode == 1 || mode == 3;
    decoder->js8 = (mode == JS8_NORMAL || (mode >= JS8_FAST && mode <= JS8_SLOW)) ? mode : 0;
    decoder->four_audio = NULL;
    decoder->four_scales = NULL;
    decoder->late_auxiliary = false;
    if (four_capture) {
        uint8_t *capture = grid ? decoder->storage : decoder->storage + lionel_ft_grid_bytes(mode);
        decoder->four_scales = (uint16_t *)capture;
        decoder->four_audio = (int8_t *)(decoder->four_scales + 2 * (mode == 3 ? FT2_BLOCKS : MAX_BLOCKS));
    }
    decoder->capture_deep = mode == 0;
    decoder->samples = mode == 0 ? decoder->capture.ft8.window : decoder->capture.other.samples;
    decoder->window = mode == 0 ? decoder->capture.ft8.weights : decoder->capture.other.weights;
    if (mode == 1) {
        decoder->samples = decoder->capture.four.samples;
        decoder->window = decoder->capture.four.weights;
    }
    decoder->symbol_samples = mode == 3 ? 288 : decoder->ft4 ? 576 :
                              mode == JS8_FAST ? 600 : mode == JS8_TURBO ? 300 :
                              mode == JS8_SLOW ? NFFT : NFFT / 2;
    decoder->fft_size = mode == JS8_SLOW ? NFFT : 2 * decoder->symbol_samples;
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
        decoder->window[i] = (0.8f + 0.4f * s * s) * (decoder->js8 ? 1.0f : 4.0f) / (32768.f * decoder->symbol_samples);
    }
    lionel_ft8_reset(decoder);
    return decoder;
}

lionel_ft8_t *lionel_ft8_init(void *memory, size_t bytes, int mode)
{
    return init_decoder(memory, bytes, mode, NULL);
}

// On PSRAM-equipped boards DRM reserves part of the linker arena. Keep the
// FFT, hypotheses and packed audio in the remaining SRAM. The external
// grid can also hold the full-resolution residual during the FT8 session.
lionel_ft8_t *lionel_ft8_init_split(void *memory, size_t bytes, void *grid, size_t grid_bytes, int mode)
{
    size_t minimum = mode == 4 ? 2 * FT8_WATERFALL_BYTES : mode == 0 ? FT8_WATERFALL_BYTES : lionel_ft_grid_bytes(mode);
    if ((mode != 0 && mode != 1 && mode != 3 && mode != 4) || !grid || grid_bytes < minimum) return NULL;
    lionel_ft8_t *decoder = init_decoder(memory, bytes, mode, grid);
    if (decoder && (mode == 0 || mode == 4) && grid_bytes >= 2 * FT8_WATERFALL_BYTES) {
        decoder->late_auxiliary = mode == 4 && grid_bytes >= 2 * FT8_LATE_WATERFALL_BYTES;
        decoder->residual_pcm = (uint8_t *)grid +
            (decoder->late_auxiliary ? FT8_LATE_WATERFALL_BYTES : FT8_WATERFALL_BYTES);
        if (decoder->late_auxiliary) lionel_ft8_reset(decoder);
    }
    return decoder;
}

static void ft8_store_row(lionel_ft8_t *decoder, uint8_t *destination, unsigned hop)
{
    // PSRAM writes go over the flash bus. Build both interleaved frequency
    // phases locally and publish one contiguous row.
    uint8_t staged[2 * NBINS];
    uint8_t *row = (decoder->residual_pcm || decoder->pcm_nibbles || decoder->four_audio) ? staged : destination;
    int symbol = decoder->symbol_samples;
    if (decoder->four_audio && !decoder->deep_pass) {
        int8_t *dst = decoder->four_audio + hop * (symbol == 576 ? 288 : symbol / 4);
        int peak=1;
        for(int i=0;i<symbol/2;++i){int v=decoder->samples[i];if(v>peak)peak=v;if(-v>peak)peak=-v;}
        decoder->four_scales[hop]=peak;
        int gain=(127<<16)/peak;
        if (symbol == 576) {
            for (int i = 0; i < 288; ++i) dst[i] = (decoder->samples[i] * gain + 32768) >> 16;
        } else for (int i=0;i<symbol/4;++i) dst[i]=(((decoder->samples[2*i]+decoder->samples[2*i+1])/2)*gain+32768)>>16;
    }
    float timebuf[NFFT];
    for (int i = 0; i < symbol; i++) {
        timebuf[i] = decoder->samples[i] * decoder->window[i <= symbol / 2 ? i : symbol - i];
    }
    memset(timebuf + symbol, 0, (decoder->fft_size - symbol) * sizeof(float));
    kiss_fftr(decoder->fft, timebuf, decoder->freqbuf);
    int bins = decoder->wf.num_bins;
    int osr = decoder->wf.freq_osr;

    for (int bin = 0; bin < bins; bin++) {
        for (int sub = 0; sub < osr; sub++) {
            kiss_fft_cpx z = decoder->freqbuf[bin * osr + sub];
            row[sub * bins + bin] = ft8_power_cell(1.e-12f + z.r * z.r + z.i * z.i);
        }
    }
    if (decoder->capture_deep) {
        // Each half symbol has 480 real samples and 960 magnitude cells.
        // The SRAM-only layout stores four-bit audio in the low two bits
        // of each pair of cells. Split storage keeps half-dB grid precision.
        int peak = 1;
        for (int i = 0; i < symbol / 2; ++i) {
            int x = decoder->samples[i];
            if (x > peak)
                peak = x;
            if (-x > peak)
                peak = -x;
        }

        if (decoder->residual_pcm && !decoder->deep_pass)
            memcpy(decoder->residual_pcm + hop * 2 * NBINS, decoder->samples, 2 * NBINS);
        decoder->capture.ft8.pcm_scale[hop] = peak;
        if (decoder->wf.residual) {
            // Coherent retries read full-resolution PCM directly.
            memcpy(destination, row, bins * osr);
            return;
        }
        uint8_t *packed = decoder->pcm_nibbles ? decoder->pcm_nibbles + hop * (NBINS / 2) : NULL;
        int gain = (7 << 16) / peak;
        for (int i = 0; i < symbol / 2; ++i) {
            unsigned q = 8 + ((decoder->samples[i] * gain + 32768) >> 16);
            if (!packed) {
                row[2 * i] = (row[2 * i] & ~3) | (q & 3);
                row[2 * i + 1] = (row[2 * i + 1] & ~3) | (q >> 2);
            } else {
                if (i & 1) packed[i / 2] |= q << 4;
                else packed[i / 2] = q;
            }
        }
    }
    if (row != destination) memcpy(destination, row, bins * osr);
}

// Half-band FIR before 2:1 decimation. Half of its taps are zero.
static inline bool ft8_decimate(lionel_ft8_t *decoder, int16_t *sample)
{
    unsigned pos = decoder->fir_pos;
    decoder->fir[pos] = *sample;
    decoder->fir_pos = (pos + 1) & 31;
    decoder->input_phase ^= 1;
    if (decoder->input_phase) return false;
    static const int weights[] = {93, -280, 960, -2677, 10141};
    int32_t sum = 16384 * decoder->fir[(pos - 9) & 31];
    for (unsigned j = 0; j < 5; j++) {
        sum += weights[j] * (decoder->fir[(pos - 2*j) & 31] + decoder->fir[(pos - 18 + 2*j) & 31]);
    }
    int value = sum / 32768;
    *sample = (int16_t)(value < -32768 ? -32768 : value > 32767 ? 32767 : value);
    return true;
}

int lionel_ft8_push(lionel_ft8_t *decoder, int16_t sample)
{
    if (decoder->blocks >= decoder->wf.max_blocks) {
        return 1;
    }
    int symbol = decoder->symbol_samples;
    if (!decoder->ft4 && !ft8_decimate(decoder, &sample)) return 0;
    decoder->samples[decoder->used++] = sample;
    if (decoder->used == symbol) {
        unsigned hop = decoder->wf.time_osr*decoder->blocks + decoder->phase;
        uint8_t *row = decoder->waterfall + hop*decoder->wf.freq_osr*decoder->wf.num_bins;
        ft8_store_row(decoder, row, hop);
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

size_t lionel_ft8_tail_prefix(const lionel_ft8_t *decoder, int16_t *tail, size_t count)
{
    // The final FFT window already consumed an overlapping half symbol
    // beyond the last row in the primary PCM snapshot.
    if (decoder->wf.protocol != FTX_PROTOCOL_FT8 || decoder->deep_pass ||
        decoder->blocks != FT8_BLOCKS || decoder->used != NBINS || count < NBINS) return 0;
    memcpy(tail, decoder->samples, NBINS * sizeof(*tail));
    return NBINS;
}

bool lionel_ft8_tail_sample(lionel_ft8_t *decoder, int16_t sample, int16_t *output)
{
    if (!ft8_decimate(decoder, &sample)) return false;
    *output = sample;
    return true;
}

void lionel_ft8_set_capture_depth(lionel_ft8_t *decoder, bool deep)
{
    decoder->capture_deep = deep && decoder->wf.protocol == FTX_PROTOCOL_FT8;
}

int lionel_ft8_start_after_silence(lionel_ft8_t *decoder, uint32_t samples)
{
    lionel_ft8_reset(decoder);
    if (!decoder->ft4) {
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
    if (decoder->residual_pcm) memset(decoder->residual_pcm, 0, rows * 2 * NBINS);
    if (decoder->pcm_nibbles) memset(decoder->pcm_nibbles, 0x88, rows * (NBINS / 2));
    if (decoder->four_audio) {
        memset(decoder->four_scales, 0, rows * sizeof(uint16_t));
        memset(decoder->four_audio, 0, rows * (symbol == 576 ? 288 : symbol / 4));
    }
    memset(decoder->samples, 0, decoder->used * sizeof(decoder->samples[0]));
    return 1;
}

static int keep_distinct_peaks(ftx_candidate_t selected[], int kept, const ftx_candidate_t peaks[],
                               int count, int limit)
{
    for (int i = 0; i < count && kept < limit; ++i) {
        ftx_candidate_t candidate = peaks[i];
        int t = 2 * candidate.time_offset + candidate.time_sub;
        int f = 2 * candidate.freq_offset + candidate.freq_sub;
        bool nearby = false;
        for (int j = 0; j < kept; ++j) {
            ftx_candidate_t other = selected[j];
            int dt = t - (2 * other.time_offset + other.time_sub);
            int df = f - (2 * other.freq_offset + other.freq_sub);
            if (dt >= -1 && dt <= 1 && df >= -1 && df <= 1) {
                nearby = true;
                break;
            }
        }
        if (!nearby) selected[kept++] = candidate;
    }
    return kept;
}

static bool prepare_slice(lionel_ft8_t *decoder)
{
    enum { LATE_PEAKS = 64, LATE_CANDIDATES = 10, FIRST_LATE_SYMBOL = 13 };
    bool refine_peaks = !decoder->js8;
    bool separate_late = decoder->late_auxiliary && decoder->bounded_residual && decoder->deep_pass == 1;
    int capacity = refine_peaks ? FTX_SYNC_PEAKS : 40;
    int slice = decoder->search_slice++;
    if (slice == 0) decoder->late_candidates = 0;
    ftx_candidate_t *peaks = decoder->candidates;
    int *count = &decoder->candidates_count;
    if (separate_late) {
        int offsets = 30 + decoder->wf.max_blocks - FTX_FT8_BLOCKS;
        if (slice % offsets - 10 >= FIRST_LATE_SYMBOL) {
            capacity = LATE_PEAKS;
            count = &decoder->late_candidates;
        } else {
            capacity -= LATE_PEAKS;
            peaks += LATE_PEAKS;
        }
    }
    if (!ftx_search_slice(&decoder->wf, capacity, peaks, refine_peaks ? 4 : 6,
                          slice, count, NULL)) return false;
    ftx_candidate_t *ordinary = decoder->candidates + (separate_late ? LATE_PEAKS : 0);
    ftx_sort_peaks(ordinary, decoder->candidates_count);
    if (refine_peaks) {
        int kept = 0;
        int limit = decoder->symbol_samples == 288 ? FT2_CANDIDATES : DECODE_CANDIDATES;
        if (decoder->deep_pass) limit = DEEP_CANDIDATES;
        // Once the last strong interferers are removed, the remaining
        // stations can rank below the usual 40 residual peaks.
        if (decoder->symbol_samples == 576 && decoder->deep_pass == 3 && decoder->decoded_count >= 8)
            limit = 48;
        if (separate_late) {
            // Reserve a few retries for signals that need the extended window.
            ftx_sort_peaks(decoder->candidates, decoder->late_candidates);
            kept = keep_distinct_peaks(decoder->candidates, 0, decoder->candidates,
                                       decoder->late_candidates, LATE_CANDIDATES);
            limit += kept;
        }
        decoder->candidates_count = keep_distinct_peaks(decoder->candidates, kept, ordinary,
                                                        decoder->candidates_count, limit);
    }
    if (decoder->symbol_samples == 576 && decoder->four_audio && decoder->wf.num_blocks == MAX_BLOCKS) {
        // The last residual passes mostly contain noise. Prioritize
        // full-band acquisition on the original and first residual grids.
        int bands = decoder->deep_pass >= 2 && decoder->decoded_count >= 8 ? 12 : 16;
        decoder->late_candidates = ft4_bands(&decoder->wf, decoder->candidates + decoder->candidates_count, bands);
        decoder->candidates_count += decoder->late_candidates;
    }
    decoder->deferred_retries = 0;
    decoder->prepared = true;
    return true;
}

bool lionel_js8_prepare_slice(lionel_ft8_t *decoder)
{
    return decoder->prepared || prepare_slice(decoder);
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

static void unpack_ft8_hop(lionel_ft8_t *decoder, int hop)
{
    uint8_t *row = decoder->waterfall + 2 * NBINS * hop;
    int16_t *samples = decoder->samples;
    const uint8_t *packed = decoder->pcm_nibbles ? decoder->pcm_nibbles + (NBINS / 2) * hop : NULL;
    int scale = decoder->capture.ft8.pcm_scale[hop];
    for (int j = 0; j < NBINS; ++j) {
        int q = packed ? (packed[j / 2] >> (4 * (j & 1))) & 15 :
                        (row[2*j] & 3) | ((row[2*j+1] & 3) << 2);
        samples[j] = (q - 8) * scale / 7;
    }
    memcpy(row, samples, NBINS * sizeof(*samples));
}

// UTC alignment is owned by the Rust capture path. Report the first symbol
// relative to sample zero of this waterfall, including any synthetic silence.
static int candidate_start_ms(const lionel_ft8_t *decoder, const ftx_candidate_t *candidate)
{
    int phases = decoder->wf.time_osr;
    int half_symbols = phases * candidate->time_offset + candidate->time_sub;
    int rate = decoder->ft4 ? 12000 : 6000;
    return half_symbols * decoder->symbol_samples * 1000 / (phases * rate);
}

// On busy FT4 slots, noise peaks far from the observed slot timing
// otherwise consume the time needed to cancel the strongest stations.
// Follow the local clock offset, and still try outliers with good sync.
static bool ft4_timing_outlier(const lionel_ft8_t *decoder, const ftx_candidate_t *candidate)
{
    if (decoder->decoded_count < 8 || candidate->score >= 16) return false;
    int total = 0;
    for (int j = 0; j < decoder->decoded_count; ++j) {
        const ftx_candidate_t *peak = &decoder->capture.four.peaks[j];
        total += 2 * peak->time_offset + peak->time_sub;
    }
    int dt = 2 * candidate->time_offset + candidate->time_sub - total / decoder->decoded_count;
    // Sixteen half-symbols = 384 ms on either side of the verified signals.
    return (dt < -16 || dt > 16) && !ft4_supports_retry(&decoder->wf, candidate);
}

int lionel_ft8_step(lionel_ft8_t *decoder, bool allow_deep, char out[FTX_MAX_MESSAGE_LENGTH], int *hz,
                    int *snr_db, int *start_ms)
{
    bool four = decoder->symbol_samples == 576 && decoder->four_audio;
    bool extend_four = four && allow_deep;
    allow_deep = allow_deep && decoder->capture_deep;
    if (four && decoder->deep_pass && !extend_four) return 0;
    if (four && decoder->deep_pass && !decoder->prepared) {
        if (decoder->suppressed < decoder->decoded_count) {
            int station = decoder->suppressed++;
            ft4_subtract(decoder->four_audio, decoder->four_scales, decoder->wf.num_blocks,
                         &decoder->capture.four.peaks[station], decoder->capture.four.words[station], decoder->baseband);
            return -1;
        }
        if (decoder->rebuilt < 2 * decoder->wf.num_blocks) {
            int h = decoder->rebuilt++;
            for (int j = 0; j < 2; ++j) {
                int16_t *dst = decoder->samples + 288 * j;
                if (h && !j) {
                    // Consecutive FFT windows share a half symbol.
                    memcpy(dst, dst + 288, 288 * sizeof(*dst));
                    continue;
                }
                if (h + j == 2 * decoder->wf.num_blocks) {
                    memset(dst, 0, 288 * sizeof(*dst));
                    continue;
                }
                int scale = decoder->four_scales[h + j];
                const int8_t *src = decoder->four_audio + 288 * (h + j);
                for (int k = 0; k < 288; ++k) {
                    int value = src[k] * scale / 127;
                    dst[k] = value > INT16_MAX ? INT16_MAX : value;
                }
            }
            ft8_store_row(decoder, decoder->waterfall + 2 * decoder->wf.num_bins * h, h);
            return -1;
        }
    }
    if (!four && decoder->deep_pass && !allow_deep)
        return 0;
    // Each FT8 pass removes only newly decoded signals. With a separate PCM
    // buffer the residual stays at 16 bits across all passes. The compact
    // fallback reconstructs it from the previous pass before subtraction.
    if (!four && decoder->deep_pass && !decoder->prepared) {
        uint8_t *audio = decoder->residual_pcm ? decoder->residual_pcm : decoder->waterfall;
        if (!decoder->residual_pcm && decoder->unpacked < 2 * decoder->wf.num_blocks) {
            for (int i = 0; i < 4 && decoder->unpacked < 2 * decoder->wf.num_blocks; ++i)
                unpack_ft8_hop(decoder, decoder->unpacked++);
            return -1;
        }
        if (decoder->suppressed < decoder->decoded_count) {
            int station = decoder->suppressed++;
            ft8_subtract(audio, NBINS * 2 * decoder->wf.num_blocks,
                         &decoder->capture.ft8.peaks[station], decoder->capture.ft8.words[station]);
            return -1;
        }
        if (decoder->rebuilt < 2 * decoder->wf.num_blocks) {
            int h = decoder->rebuilt++;
            uint8_t *row = decoder->waterfall + 2 * NBINS * h;
            const size_t hop_bytes = NBINS * sizeof(int16_t);
            size_t n = h + 1 < 2 * decoder->wf.num_blocks ? 2 * hop_bytes : hop_bytes;
            memcpy(decoder->samples, audio + h * hop_bytes, n);
            if (n == hop_bytes)
                memset(decoder->samples + NBINS, 0, hop_bytes);
            ft8_store_row(decoder, row, h);
            return -1;
        }
    }
    if (!decoder->prepared) {
        prepare_slice(decoder);
        return -1;
    }
    ftx_candidate_t target;
    ft8_retry_t retry = decoder->retry;
    decoder->retry = RETRY_IDLE;
    if (retry != RETRY_IDLE && !allow_deep)
        return -1;
    // The shifted-grid worker shares core 0 with audio and the display.
    // Check ordinary LDPC across the whole residual before spending multiple
    // attempts on any one peak. Keep the original ranking for deferred work.
    if (allow_deep && retry == RETRY_IDLE && decoder->next_candidate == decoder->candidates_count &&
        decoder->deferred_retries) {
        decoder->retry_candidate = __builtin_ctz(decoder->deferred_retries);
        decoder->deferred_retries &= decoder->deferred_retries - 1;
        retry = RETRY_WHITEN;
    }
    bool targeted = retry == RETRY_IDLE && allow_deep && !decoder->deep_pass && decoder->next_candidate >= decoder->candidates_count &&
                    decoder->call_index < decoder->calls.count && decoder->call_targets < 20;
    int message_limit = decoder->wf.protocol == FTX_PROTOCOL_FT8 ? FT8_MESSAGES :
                        four ? FT4_MESSAGES : OTHER_MESSAGES;
    if ((retry != RETRY_IDLE || targeted || decoder->next_candidate < decoder->candidates_count) && decoder->decoded_count < message_limit) {
        ftx_candidate_t *candidate;
        if (retry != RETRY_IDLE) {
            candidate = &decoder->candidates[decoder->retry_candidate];
        } else if (targeted) {
            if (!ft8_call_target(&decoder->calls, decoder->call_index++, &decoder->wf, &target)) return -1;
            ++decoder->call_targets;
            candidate = &target;
        } else {
            decoder->retry_candidate = decoder->next_candidate++;
            candidate = &decoder->candidates[decoder->retry_candidate];
        }
        ftx_message_t message;
        ftx_decode_status_t status = {0};
        bool band = four && decoder->next_candidate > decoder->candidates_count - decoder->late_candidates;
        if (band && (!extend_four ||
            !ft4_acquire(candidate, decoder->four_audio, decoder->four_scales, decoder->baseband))) return -1;
        if (four && ft4_timing_outlier(decoder, candidate)) return -1;
        bool four_assisted = false;
        // Spend fewer iterations on coarse FT4 peaks. Refined candidates
        // get a full soft decode with the original samples.
        bool ordinary = retry == RETRY_IDLE && !targeted &&
            ftx_decode_candidate(&decoder->wf, candidate, four ? 9 : 20, &message, &status);
        // On crowded FT4 slots, real signals extend further down the ranked
        // sync peaks. Expand only after several verified decodes.
        bool crowded = four && decoder->decoded_count >= 6;
        int fine_limit = four ? (crowded ? 48 : 20) : 24;
        if (!ordinary && decoder->four_audio && candidate->score >= 7 && (decoder->next_candidate <= fine_limit || band)) {
            ordinary = ft4_fine_decode(&decoder->wf, candidate, decoder->four_audio, decoder->four_scales,
                                       four ? 576 : decoder->symbol_samples / 2, decoder->baseband,
                                       &message, &status, &decoder->calls, crowded, &four_assisted);
        }
        bool coherent = false, assisted = false;
        int retry_limit = decoder->deep_pass ? 26 : 32;
        // Drain newly arrived audio between the independent FEC attempts.
        // The refined tone cache reuses the candidate baseband scratch space.
        if (!ordinary && !targeted && allow_deep && candidate->score >= 9 &&
            decoder->retry_candidate < (unsigned)retry_limit && retry != RETRY_CALLS) {
            switch (retry) {
            case RETRY_IDLE:
                if (decoder->bounded_residual)
                    decoder->deferred_retries |= UINT32_C(1) << decoder->retry_candidate;
                else
                    decoder->retry = RETRY_WHITEN;
                return -1;
            case RETRY_WHITEN:
                coherent = ft8_decode_whitened(&decoder->wf, candidate, &message, &status);
                decoder->retry = RETRY_PREPARE;
                break;
            case RETRY_PREPARE:
                decoder->retry = ft8_prepare_coherent(&decoder->wf, candidate, decoder->capture.ft8.pcm_scale,
                                                      decoder->baseband, &decoder->refined) ? RETRY_ONE : RETRY_CALLS;
                return -1;
            default:
                coherent = ft8_decode_coherent_pass(&decoder->wf, candidate, &decoder->refined, retry - RETRY_ONE + 1,
                                                    &decoder->calls, &assisted, &message, &status);
                decoder->retry = retry + 1;
                break;
            }
            if (!coherent)
                return -1;
            decoder->retry = RETRY_IDLE;
        }
        assisted = assisted || (!ordinary && !coherent && allow_deep && candidate->score >= 6 &&
            ft8_try_calls(&decoder->calls, &decoder->wf, candidate, &message, &status));
        if (!ordinary && !coherent && !assisted)
            return -1;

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

        // Additional hypotheses can occasionally yield a CRC-valid codeword
        // on noise. Confirm marginal matches against the received phase.
        // A type-4 nonstandard call can contain eleven arbitrary letters and
        // digits plus an unresolved hash. For a coherent-only recovery, require
        // soft evidence in every quarter of the transmitted codeword.
        if (coherent && ftx_message_get_i3(&message) == 4 &&
            !ft8_broad_support(&decoder->wf, candidate, status.codeword))
            return -1;
        int support_threshold = (coherent || decoder->deep_pass) ? 28 : 21;
        bool marginal_phase = status.phase_tracked && !ft8_broad_support(&decoder->wf, candidate, status.codeword);
        if (decoder->capture_deep && (assisted || marginal_phase || candidate->score < support_threshold) &&
            ft8_waveform_support(&decoder->wf, candidate, decoder->capture.ft8.pcm_scale, decoder->baseband,
                                 status.codeword) < ((assisted || marginal_phase) ? 0.27f : 0.22f))
            return -1;
        ftx_message_offsets_t offsets;
        if (ftx_message_decode(&message, 0, out, &offsets) != FTX_MESSAGE_RC_OK) {
            return -1;
        }
        if (decoder->wf.protocol == FTX_PROTOCOL_FT8) {
            decoder->capture.ft8.peaks[decoder->decoded_count] = *candidate;
            memcpy(decoder->capture.ft8.words[decoder->decoded_count], status.codeword, sizeof(status.codeword));
        }
        if (four) {
            if (!ft4_verify(decoder->four_audio, decoder->four_scales, decoder->wf.num_blocks,
                            candidate, status.codeword, decoder->baseband)) return -1;
            decoder->capture.four.peaks[decoder->decoded_count] = *candidate;
            memcpy(decoder->capture.four.words[decoder->decoded_count], status.codeword, sizeof(status.codeword));
        }
        if (decoder->deep_pass || coherent || assisted)
            ++decoder->deep_messages;
        decoder->decoded[decoder->decoded_count++] = message;
        float spacing = (decoder->ft4 ? 12000.0f : 6000.0f) / decoder->symbol_samples;
        *hz = (int)((candidate->freq_offset + (float)candidate->freq_sub / decoder->wf.freq_osr) * spacing +
                    status.freq + 0.5f - (decoder->wf.residual ? 1.5625f : 0.f));
        if (assisted || four_assisted) ++decoder->assisted_messages;
        else if (decoder->capture_deep || four)
            ft8_calls_remember(&decoder->calls, &message, *hz, 2 * candidate->time_offset + candidate->time_sub);
        *start_ms = candidate_start_ms(decoder, candidate);
        if (four) *start_ms += (int)roundf(status.time * 1000);
        *snr_db = estimate_snr(&decoder->wf, candidate, spacing);
        return 1;
    }
    // A third cancellation pass can expose more overlapping FT4 stations.
    // Keep the normal two passes for sparse slots and respect allow_deep.
    unsigned four_passes = decoder->decoded_count >= 8 ? 3 : 2;
    if (((extend_four && decoder->deep_pass < four_passes) ||
         (allow_deep && decoder->wf.protocol == FTX_PROTOCOL_FT8 && decoder->deep_pass < FT8_RESIDUAL_PASSES)) &&
        decoder->decoded_count > decoder->suppressed && decoder->decoded_count < message_limit) {
        ++decoder->deep_pass;
        decoder->unpacked = decoder->rebuilt = 0;
        decoder->prepared = false;
        decoder->search_slice = decoder->next_candidate = decoder->candidates_count = 0;
        return -1;
    }
    return 0;
}

// The flash and both external RAM buffers share one serial bus on Lionel.
// Stage the waveform in short SRAM bursts instead of alternating a serial
// read and write for every word. Work backwards for an overlapping delay.
static void copy_waveform(void *destination, const void *source, size_t bytes)
{
    uint8_t *dst = destination;
    const uint8_t *src = source;
    const bool backwards = (uintptr_t)dst > (uintptr_t)src &&
                            (uintptr_t)dst - (uintptr_t)src < bytes;
    uint32_t block[128];
    size_t copied = 0;
    while (copied < bytes) {
        size_t n = bytes - copied;
        if (n > sizeof(block)) n = sizeof(block);
        size_t offset = backwards ? bytes - copied - n : copied;
        memcpy(block, src + offset, n);
        __asm__ volatile ("" : "+m" (block));
        memcpy(dst + offset, block, n);
        copied += n;
    }
}

void lionel_ft8_install_tail(uint8_t *grid, size_t grid_bytes, const uint8_t *tail, size_t tail_bytes)
{
    if (grid_bytes != 2 * FT8_LATE_WATERFALL_BYTES ||
        tail_bytes != FT8_LATE_WATERFALL_BYTES - FT8_WATERFALL_BYTES) return;
    copy_waveform(grid + grid_bytes - tail_bytes, tail, tail_bytes);
}

// Copy the complete 6 kHz waveform before the primary decoder begins cancellation.
// A worker owns the copy, so it can finish or abandon a pass independently.
bool lionel_ft8_snapshot(const lionel_ft8_t *decoder, int16_t *audio, size_t count)
{
    if (!decoder->capture_deep || decoder->deep_pass || decoder->wf.num_blocks != FT8_BLOCKS ||
        !decoder->residual_pcm || count != FT8_WATERFALL_BYTES / sizeof(int16_t)) return false;
    copy_waveform(audio, decoder->residual_pcm, FT8_WATERFALL_BYTES);
    return true;
}

unsigned lionel_ft8_residual_pass(const lionel_ft8_t *decoder)
{
    return decoder->deep_pass;
}

// Both cores remove the verified words in exactly the same order. Adopt
// a more advanced prefix, finish the remaining removals on the primary,
// then give the worker a separate copy of the complete first-pass residual.
bool lionel_ft8_exchange(lionel_ft8_t *decoder, uint8_t *grid, size_t bytes, unsigned prefix)
{
    if (!decoder->residual_pcm ||
        (bytes != 2 * FT8_WATERFALL_BYTES && bytes != 2 * FT8_LATE_WATERFALL_BYTES) ||
        decoder->wf.num_blocks != FT8_BLOCKS || prefix > (unsigned)decoder->decoded_count) return false;
    uint8_t *pcm = grid + bytes / 2;
    bool identical = false;
    if (decoder->deep_pass == 1 && !decoder->rebuilt && !decoder->prepared &&
        prefix > (unsigned)decoder->suppressed) {
        copy_waveform(decoder->residual_pcm, pcm, FT8_WATERFALL_BYTES);
        identical = true;
        decoder->suppressed = prefix;
    }
    if (decoder->deep_pass && !decoder->prepared && !decoder->rebuilt &&
        decoder->suppressed < decoder->decoded_count) return false;
    if (!identical) copy_waveform(pcm, decoder->residual_pcm, FT8_WATERFALL_BYTES);
    memcpy(grid, &decoder->calls, sizeof(decoder->calls));
    return true;
}

void lionel_ft8_restore_calls(lionel_ft8_t *decoder)
{
    memcpy(&decoder->calls, decoder->waterfall, sizeof(decoder->calls));
}

void lionel_ft8_snapshot_calls(const lionel_ft8_t *decoder, uint8_t *grid, size_t bytes)
{
    if (bytes >= sizeof(decoder->calls)) memcpy(grid, &decoder->calls, sizeof(decoder->calls));
}

bool lionel_ft8_last_signal(const lionel_ft8_t *decoder, lionel_ft8_signal_t *signal)
{
    int i = decoder->decoded_count - 1;
    if (i < 0 || decoder->wf.protocol != FTX_PROTOCOL_FT8) return false;
    signal->candidate = decoder->capture.ft8.peaks[i];
    memcpy(signal->word, decoder->capture.ft8.words[i], sizeof(signal->word));
    return true;
}

void lionel_ft8_cancel_signal(int16_t *audio, size_t count, const lionel_ft8_signal_t *signal)
{
    ft8_subtract((uint8_t *)audio, count, &signal->candidate, signal->word);
}

// Start directly on the residual. Each subsequent step rebuilds at most one
// spectral row or evaluates one candidate before yielding to the caller.
bool lionel_ft8_residual_search(lionel_ft8_t *decoder, const int16_t *audio, size_t count)
{
    if (!decoder->residual_pcm || count != (size_t)decoder->wf.max_blocks * NFFT / 2) return false;
    lionel_ft8_reset(decoder);
    // Offset by a quarter symbol to resolve signals between the primary time bins.
    const size_t shift = NBINS / 2 - 15;
    copy_waveform(decoder->residual_pcm + shift * sizeof(*audio), audio, (count - shift) * sizeof(*audio));
    memset(decoder->residual_pcm, 0, shift * sizeof(*audio));
    ft8_offset_residual((int16_t *)decoder->residual_pcm, count);
    decoder->wf.num_blocks = decoder->blocks = decoder->wf.max_blocks;
    decoder->deep_pass = 1;
    decoder->wf.residual = (const int16_t *)decoder->residual_pcm;
    return true;
}

bool lionel_ft8_search_in_place(lionel_ft8_t *decoder)
{
    return lionel_ft8_residual_search(decoder, (const int16_t *)decoder->residual_pcm,
                                      (size_t)decoder->wf.max_blocks * NFFT / 2);
}

// A live auxiliary job has a UTC cutoff. Unpaced callers can retain
// score order throughout, including callsign learning and later SIC passes.
bool lionel_ft8_search_bounded_residual(lionel_ft8_t *decoder)
{
    if (!lionel_ft8_search_in_place(decoder)) return false;
    decoder->bounded_residual = true;
    return true;
}

unsigned lionel_ft8_deep_messages(const lionel_ft8_t *decoder)
{
    return decoder->deep_messages;
}

int lionel_ft8_next(lionel_ft8_t *decoder, char out[FTX_MAX_MESSAGE_LENGTH], int *hz, int *snr_db)
{
    int result, start_ms;
    do { result = lionel_ft8_step(decoder, true, out, hz, snr_db, &start_ms); } while (result < 0);
    return result;
}

// JS8 submodes have their own sync words and tone spacing. Their data
// tones carry binary indices, with a different LDPC code and CRC.
int lionel_js8_candidate(lionel_ft8_t *decoder, int16_t out[174], int *hz, int *start_ms)
{
    while (decoder->next_candidate < decoder->candidates_count) {
        const ftx_candidate_t *candidate = &decoder->candidates[decoder->next_candidate++];
        if (candidate->time_offset < 0 || candidate->time_offset + 78 >= decoder->wf.num_blocks) {
            continue;
        }
        for (int symbol = 0; symbol < 58; ++symbol) {
            int row = candidate->time_offset + symbol + (symbol < 29 ? 7 : 14);
            const uint8_t *levels = decoder->waterfall + row * decoder->wf.block_stride
                + (candidate->time_sub * decoder->wf.freq_osr + candidate->freq_sub) * decoder->wf.num_bins
                + candidate->freq_offset;
            for (int bit = 0; bit < 3; ++bit) {
                int strongest[2] = {0, 0};
                for (int tone = 0; tone < 8; ++tone) {
                    int index = (tone >> (2 - bit)) & 1;
                    if (levels[tone] > strongest[index]) strongest[index] = levels[tone];
                }
                out[symbol * 3 + bit] = strongest[0] - strongest[1];
            }
        }
        *start_ms = candidate_start_ms(decoder, candidate);
        int bin = candidate->freq_offset * decoder->wf.freq_osr + candidate->freq_sub;
        *hz = (bin * 6000 + decoder->fft_size / 2) / decoder->fft_size;
        return 1;
    }
    return 0;
}

void lionel_ft8_slot(lionel_ft8_t *decoder, unsigned slot, uint32_t tuning)
{
    ft8_calls_slot(&decoder->calls, slot % 5760, tuning);
}

unsigned lionel_ft8_assisted_messages(const lionel_ft8_t *decoder)
{
    return decoder->assisted_messages;
}
