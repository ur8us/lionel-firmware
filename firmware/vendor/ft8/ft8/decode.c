#include "decode.h"
#include "coherent.h"
#include "callsigns.h"
#include <stdlib.h>
#include "constants.h"
#include "crc.h"
#include "ldpc.h"

#include <stdbool.h>
#include <math.h>
#include <string.h>

// #define LOG_LEVEL LOG_DEBUG
// #include "debug.h"

// Lookup table for y = 10*log10(1 + 10^(x/10)), where
//   y - increase in signal level dB when adding a weaker independent signal
//   x - specific relative strength of the weaker signal in dB
// Table index corresponds to x in dB (index 0: 0 dB, index 1: -1 dB etc)
static const float db_power_sum[40] = {
    3.01029995663981f, 2.53901891043867f, 2.1244260279434f, 1.76434862436485f, 1.45540463109294f,
    1.19331048066095f, 0.973227937086954f, 0.790097496525665f, 0.638920341433796f, 0.514969420252302f,
    0.413926851582251f, 0.331956199884278f, 0.265723755961025f, 0.212384019142551f, 0.16954289279533f,
    0.135209221080382f, 0.10774225511957f, 0.085799992300358f, 0.06829128312453f, 0.054333142200458f,
    0.043213737826426f, 0.034360947517284f, 0.027316043349389f, 0.021711921641451f, 0.017255250287928f,
    0.013711928326833f, 0.010895305999614f, 0.008656680827934f, 0.006877654943187f, 0.005464004928574f,
    0.004340774793186f, 0.003448354310253f, 0.002739348814965f, 0.002176083232619f, 0.001728613409904f,
    0.001373142636584f, 0.001090761428665f, 0.000866444976964f, 0.000688255828734f, 0.000546709946839f
};

/// Compute log likelihood log(p(1) / p(0)) of 174 message bits for later use in soft-decision LDPC decoding
/// @param[in] wf Waterfall data collected during message slot
/// @param[in] cand Candidate to extract the message from
/// @param[in] code_map Symbol encoding map
/// @param[out] log174 Output of decoded log likelihoods for each of the 174 message bits
static void ft4_extract_likelihood(const ftx_waterfall_t* wf, const ftx_candidate_t* cand, float* log174);
static void ft8_extract_likelihood(const ftx_waterfall_t* wf, const ftx_candidate_t* cand, float* log174);

/// Packs a string of bits each represented as a zero/non-zero byte in bit_array[],
/// as a string of packed bits starting from the MSB of the first byte of packed[]
/// @param[in] plain Array of bits (0 and nonzero values) with num_bits entires
/// @param[in] num_bits Number of bits (entries) passed in bit_array
/// @param[out] packed Byte-packed bits representing the data in bit_array
static void pack_bits(const uint8_t bit_array[], int num_bits, uint8_t packed[]);

static float max2(float a, float b);
static float max4(float a, float b, float c, float d);
static void heapify_down(ftx_candidate_t heap[], int heap_size);
static void heapify_up(ftx_candidate_t heap[], int heap_size);

static bool ftx_normalize_logl(float* log174);
static void ft4_extract_symbol(const WF_ELEM_T* wf, const float* amplitude, float* logl);
static void ft8_extract_symbol(const WF_ELEM_T* wf, const float* amplitude, float* logl);
static void ft8_decode_multi_symbols(const WF_ELEM_T* wf, int num_bins, int n_syms, int bit_idx, float* log174);

static const WF_ELEM_T* get_row_mag(const ftx_waterfall_t* wf, const ftx_candidate_t* candidate, int block)
{
    int offset = block;
    offset = (offset * wf->time_osr) + candidate->time_sub;
    offset = (offset * wf->freq_osr) + candidate->freq_sub;
    offset = (offset * wf->num_bins) + candidate->freq_offset;
    return wf->mag + offset;
}

static int ft8_sync_score(const ftx_waterfall_t* wf, const ftx_candidate_t* candidate)
{
    int score = 0;
    int num_average = 0;


    static const uint8_t js8_pattern[7] = {4, 2, 5, 6, 1, 3, 0};
    // JS8Call B, C and E each use three different synchronization words.
    static const uint8_t modified[3][7] = {
        {0, 6, 2, 3, 5, 4, 1}, {1, 5, 0, 2, 3, 6, 4}, {2, 5, 0, 6, 4, 1, 3}
    };
    // Compute average score over sync symbols (m+k = 0-7, 36-43, 72-79)
    for (int m = 0; m < FT8_NUM_SYNC; ++m)
    {
        for (int k = 0; k < FT8_LENGTH_SYNC; ++k)
        {
            int block = (FT8_SYNC_OFFSET * m) + k;          // relative to the message
            int block_abs = candidate->time_offset + block; // relative to the captured signal
            // Check for time boundaries
            if (block_abs < 0)
                continue;
            if (block_abs >= wf->num_blocks)
                break;

            // Get the pointer to symbol 'block' of the candidate
            const WF_ELEM_T* p8 = get_row_mag(wf, candidate, block_abs);

            // Weighted difference between the expected and all other symbols
            // Does not work as well as the alternative score below
            // score += 8 * p8[kFT8_Costas_pattern[k]] -
            //          p8[0] - p8[1] - p8[2] - p8[3] -
            //          p8[4] - p8[5] - p8[6] - p8[7];
            // ++num_average;

            // Check only the neighbors of the expected symbol frequency- and time-wise
            int sm = wf->protocol == FTX_PROTOCOL_JS8_MODIFIED ? modified[m][k] :
                 wf->protocol == FTX_PROTOCOL_JS8 ? js8_pattern[k] : kFT8_Costas_pattern[k]; // Index of the expected bin
            if (sm > 0)
            {
                // look at one frequency bin lower
                score += WF_ELEM_MAG_INT(p8[sm]) - WF_ELEM_MAG_INT(p8[sm - 1]);
                ++num_average;
            }
            if (sm < 7)
            {
                // look at one frequency bin higher
                score += WF_ELEM_MAG_INT(p8[sm]) - WF_ELEM_MAG_INT(p8[sm + 1]);
                ++num_average;
            }
            if ((k > 0) && (block_abs > 0))
            {
                // look one symbol back in time
                score += WF_ELEM_MAG_INT(p8[sm]) - WF_ELEM_MAG_INT(p8[sm - wf->block_stride]);
                ++num_average;
            }
            if (((k + 1) < FT8_LENGTH_SYNC) && ((block_abs + 1) < wf->num_blocks))
            {
                // look one symbol forward in time
                score += WF_ELEM_MAG_INT(p8[sm]) - WF_ELEM_MAG_INT(p8[sm + wf->block_stride]);
                ++num_average;
            }
        }
    }

    if (num_average > 0)
        score /= num_average;

    return score;
}

// Rank by mean excess of each known tone over the other tones of the
// same symbol. Limit outliers so a single impulse cannot win the search.
static int ft8_tone_contrast(const uint8_t *row, int tone, int total)
{
    int delta = 8 * row[tone] - total;
    return delta < -224 ? -224 : delta > 224 ? 224 : delta;
}

static int ft8_group_contrast(const ftx_waterfall_t *wf, const ftx_candidate_t *c,
                              int group, int *count)
{
    int sum = 0;
    for (int k = 0; k < FT8_LENGTH_SYNC; ++k) {
        int block = c->time_offset + group * FT8_SYNC_OFFSET + k;
        if (block < 0 || block >= wf->num_blocks) continue;
        const uint8_t *p = get_row_mag(wf, c, block);
        int total = p[0]+p[1]+p[2]+p[3]+p[4]+p[5]+p[6]+p[7];
        sum += ft8_tone_contrast(p, kFT8_Costas_pattern[k], total);
        ++*count;
    }
    return sum;
}

static int ft8_costas_score(const ftx_waterfall_t *wf, const ftx_candidate_t *c)
{
    int sum = 0, count = 0;
    for (int group = 0; group < FT8_NUM_SYNC; ++group)
        sum += ft8_group_contrast(wf, c, group, &count);
    return count ? sum / (count * 4) : 0;
}

// Adjacent search cells share seven of the eight tone powers. Slide their
// sum across each sync row while that row is in cache.
static void ft8_score_bins(const ftx_waterfall_t *wf, const ftx_candidate_t *first,
                           int bins, int16_t scores[])
{
    memset(scores, 0, bins * sizeof(*scores));
    int count = 0;
    for (int group = 0; group < FT8_NUM_SYNC; ++group) {
        for (int k = 0; k < FT8_LENGTH_SYNC; ++k) {
            int block = first->time_offset + group * FT8_SYNC_OFFSET + k;
            if (block < 0 || block >= wf->num_blocks) continue;
            const uint8_t *p = get_row_mag(wf, first, block);
            int total = 0;
            for (int tone = 0; tone < 7; ++tone) total += p[tone];
            for (int bin = 0; bin < bins; ++bin, ++p) {
                total += p[7];
                scores[bin] += ft8_tone_contrast(p, kFT8_Costas_pattern[k], total);
                total -= p[0];
            }
            ++count;
        }
    }
    if (count)
        for (int bin = 0; bin < bins; ++bin) scores[bin] /= count * 4;
}

// Accumulate the Costas contrast across adjacent frequencies while the
// sync row is hot. Missing neighbors contribute zero (subtract the peak
// itself) and are excluded from the divisor, including at the slot edges.
// At most 16 symbols * 4 differences * 255 fit in a signed halfword.
static void ft4_score_bins(const ftx_waterfall_t *wf, const ftx_candidate_t *first,
                           int bins, int16_t scores[])
{
    memset(scores, 0, bins * sizeof(*scores));
    int count = 0;
    for (int g = 0; g < FT4_NUM_SYNC; ++g) {
        for (int k = 0; k < FT4_LENGTH_SYNC; ++k) {
            int block = first->time_offset + 1 + g * FT4_SYNC_OFFSET + k;
            if (block < 0 || block >= wf->num_blocks) continue;
            int tone = kFT4_Costas_pattern[g][k];
            const WF_ELEM_T *p = get_row_mag(wf, first, block) + tone;
            bool prev = k > 0 && block > 0;
            bool next = k + 1 < FT4_LENGTH_SYNC && block + 1 < wf->num_blocks;
            const WF_ELEM_T *left = tone > 0 ? p - 1 : p;
            const WF_ELEM_T *right = tone < 3 ? p + 1 : p;
            const WF_ELEM_T *before = prev ? p - wf->block_stride : p;
            const WF_ELEM_T *after = next ? p + wf->block_stride : p;
            count += (tone > 0) + (tone < 3) + prev + next;
            for (int i = 0; i < bins; ++i) {
                scores[i] += 4 * WF_ELEM_MAG_INT(p[i])
                    - WF_ELEM_MAG_INT(left[i]) - WF_ELEM_MAG_INT(right[i])
                    - WF_ELEM_MAG_INT(before[i]) - WF_ELEM_MAG_INT(after[i]);
            }
        }
    }
    if (count)
        for (int i = 0; i < bins; ++i) scores[i] /= count;
}

static int ft4_sync_score(const ftx_waterfall_t *wf, const ftx_candidate_t *candidate)
{
    int16_t score;
    ft4_score_bins(wf, candidate, 1, &score);
    return score;
}

// A noise peak can win the search on one or two outliers. Before the
// expensive list decode, require consistent energy on the known sync tones.
bool ft4_supports_retry(const ftx_waterfall_t *wf, const ftx_candidate_t *candidate)
{
    float expected_fraction = 0.0f;
    unsigned count = 0, strongest = 0;
    for (int group = 0; group < FT4_NUM_SYNC; ++group) {
        for (int k = 0; k < FT4_LENGTH_SYNC; ++k) {
            int block = candidate->time_offset + 1 + FT4_SYNC_OFFSET * group + k;
            if (block < 0 || block >= wf->num_blocks) continue;
            const uint8_t *row = get_row_mag(wf, candidate, block);
            unsigned tone = kFT4_Costas_pattern[group][k];
            float expected = wf->amplitude[row[tone]];
            float total = 0.0f;
            uint8_t peak = 0;
            for (unsigned j = 0; j < 4; ++j) {
                float a = wf->amplitude[row[j]];
                total += a * a;
                if (row[j] > peak) peak = row[j];
            }
            if (!peak) continue;  // Padded time before joining a slot.
            expected_fraction += expected * expected / total;
            strongest += row[tone] == peak;
            ++count;
        }
    }
    return count >= 8 && strongest * 2 > count && expected_fraction >= 0.48f * count;
}

// One time/frequency phase at one symbol offset. Lionel drains incoming
// PCM between slices, including while searching a completely empty band.
bool ftx_search_slice(const ftx_waterfall_t *wf, int capacity, ftx_candidate_t heap[],
                      int min_score, int slice, int *size, const uint8_t *active_bins)
{
    int last_offset = wf->protocol == FTX_PROTOCOL_FT4 ? wf->max_blocks - 98 : 20;
    if (wf->protocol == FTX_PROTOCOL_FT8 && wf->max_blocks > FTX_FT8_BLOCKS)
        last_offset += wf->max_blocks - FTX_FT8_BLOCKS;
    bool js8 = wf->protocol == FTX_PROTOCOL_JS8 || wf->protocol == FTX_PROTOCOL_JS8_MODIFIED;
    // JS8 stores only complete 79-symbol frames, including a one second
    // pre-roll (20 symbols in Turbo). Don't let partials fill the heap.
    int first_offset = js8 ? 0 : -10;
    if (js8) last_offset = wf->max_blocks - 78;
    int offsets = last_offset - first_offset;
    int phase = slice / offsets;
    ftx_candidate_t candidate = {
        .time_offset = slice % offsets + first_offset,
        .time_sub = phase / wf->freq_osr,
        .freq_sub = phase % wf->freq_osr,
    };
    int tones = wf->protocol == FTX_PROTOCOL_FT4 ? 4 : 8;
    enum { TILE = 64 };
    int16_t scores[TILE];
    int end = wf->num_bins - tones + 1;
    int first = 0, next = 0;
    for (candidate.freq_offset = 0; candidate.freq_offset < end; ++candidate.freq_offset) {
        int f = candidate.freq_offset;
        if (active_bins && !active_bins[f]) continue;
        if (!js8) {
            if (f >= next) {
                first = f;
                next = f + 1;
                while (next < end && next - first < TILE && (!active_bins || active_bins[next])) ++next;
                if (wf->protocol == FTX_PROTOCOL_FT4)
                    ft4_score_bins(wf, &candidate, next - first, scores);
                else
                    ft8_score_bins(wf, &candidate, next - first, scores);
            }
            candidate.score = scores[f - first];
        } else {
            candidate.score = ft8_sync_score(wf, &candidate);
        }
        if (candidate.score < min_score) continue;
        if (*size < capacity) {
            heap[*size] = candidate;
            ++*size;
            heapify_up(heap, *size);
        } else if (candidate.score > heap[0].score) {
            heap[0] = candidate;
            heapify_down(heap, *size);
        }
    }
    return slice + 1 == offsets * wf->time_osr * wf->freq_osr;
}

void ftx_sort_peaks(ftx_candidate_t heap[], int heap_size)
{
    // Sort the candidates by sync strength - here we benefit from the heap structure
    int len_unsorted = heap_size;
    while (len_unsorted > 1)
    {
        // Take the top (index 0) element which is guaranteed to have the smallest score,
        // exchange it with the last element in the heap, and decrease the heap size.
        // Then restore the heap property in the new, smaller heap.
        // At the end the elements will be sorted in descending order.
        ftx_candidate_t tmp = heap[len_unsorted - 1];
        heap[len_unsorted - 1] = heap[0];
        heap[0] = tmp;
        len_unsorted--;
        heapify_down(heap, len_unsorted);
    }

}

static void ft4_extract_likelihood(const ftx_waterfall_t* wf, const ftx_candidate_t* cand, float* log174)
{

    // Go over FSK tones and skip Costas sync symbols
    for (int k = 0; k < FT4_ND; ++k)
    {
        // Skip either 5, 9 or 13 sync symbols
        // TODO: replace magic numbers with constants
        int sym_idx = k + ((k < 29) ? 5 : ((k < 58) ? 9 : 13));
        int bit_idx = 2 * k;

        // Check for time boundaries
        int block = cand->time_offset + sym_idx;
        if ((block < 0) || (block >= wf->num_blocks))
        {
            log174[bit_idx + 0] = 0;
            log174[bit_idx + 1] = 0;
        }
        else
        {
            ft4_extract_symbol(get_row_mag(wf, cand, block), wf->amplitude, log174 + bit_idx);
        }
    }
}

static void ft8_extract_likelihood(const ftx_waterfall_t* wf, const ftx_candidate_t* cand, float* log174)
{

    // Go over FSK tones and skip Costas sync symbols
    for (int k = 0; k < FT8_ND; ++k)
    {
        // Skip either 7 or 14 sync symbols
        // TODO: replace magic numbers with constants
        int sym_idx = k + ((k < 29) ? 7 : 14);
        int bit_idx = 3 * k;

        // Check for time boundaries
        int block = cand->time_offset + sym_idx;
        if ((block < 0) || (block >= wf->num_blocks))
        {
            log174[bit_idx + 0] = 0;
            log174[bit_idx + 1] = 0;
            log174[bit_idx + 2] = 0;
        }
        else
        {
            ft8_extract_symbol(get_row_mag(wf, cand, block), wf->amplitude, log174 + bit_idx);
        }
    }
}

static bool ftx_normalize_logl(float* log174)
{
    // Compute the variance of log174
    float sum = 0;
    float sum2 = 0;
    for (int i = 0; i < FTX_LDPC_N; ++i)
    {
        sum += log174[i];
        sum2 += log174[i] * log174[i];
    }
    float inv_n = 1.0f / FTX_LDPC_N;
    float variance = (sum2 - (sum * sum * inv_n)) * inv_n;

    // Normalize log174 distribution and scale it with experimentally found coefficient
    if (!(variance > 0.0f)) return false;
    float norm_factor = sqrtf(24.0f / variance);
    for (int i = 0; i < FTX_LDPC_N; ++i)
    {
        log174[i] *= norm_factor;
    }
    return true;
}

static bool check_message(const ftx_waterfall_t *wf, const uint8_t plain174[], ftx_message_t *message, ftx_decode_status_t *status)
{
    // Extract payload + CRC (first FTX_LDPC_K bits) packed into a byte array
    uint8_t a91[FTX_LDPC_K_BYTES];
    pack_bits(plain174, FTX_LDPC_K, a91);

    // Extract CRC and check it
    status->crc_extracted = ftx_extract_crc(a91);
    // [1]: 'The CRC is calculated on the source-encoded message, zero-extended from 77 to 82 bits.'
    a91[9] &= 0xF8;
    a91[10] &= 0x00;
    status->crc_calculated = ftx_compute_crc(a91, 96 - 14);

    if (status->crc_extracted != status->crc_calculated)
    {
        return false;
    }

    // Reuse CRC value as a hash for the message (TODO: 14 bits only, should perhaps use full 16 or 32 bits?)
    message->hash = status->crc_calculated;
    pack_bits(plain174, FTX_LDPC_N, status->codeword);

    if (wf->protocol == FTX_PROTOCOL_FT4)
    {
        // '[..] for FT4 only, in order to avoid transmitting a long string of zeros when sending CQ messages,
        // the assembled 77-bit message is bitwise exclusive-OR’ed with [a] pseudorandom sequence before computing the CRC and FEC parity bits'
        for (int i = 0; i < 10; ++i)
        {
            message->payload[i] = a91[i] ^ kFT4_XOR_sequence[i];
        }
    }
    else
    {
        for (int i = 0; i < 10; ++i)
        {
            message->payload[i] = a91[i];
        }
    }

    // LOG(LOG_DEBUG, "Decoded message (CRC %04x), trying to unpack...\n", status->crc_extracted);
    return true;
}

static bool ftx_try_ldpc(const ftx_waterfall_t *wf, const float llr[], int iterations, bool osd,
                    ftx_message_t *message, ftx_decode_status_t *status)
{
    uint8_t bits[FTX_LDPC_N];
    float belief[FTX_LDPC_N];
    status->ldpc_errors = ft8_layered_decode(llr, iterations, bits, belief);
    if (!status->ldpc_errors && check_message(wf, bits, message, status)) return true;
    if (!osd) return false;
    status->ldpc_errors = ft8_osd(llr, belief, bits, wf->residual != NULL || (wf->protocol == FTX_PROTOCOL_FT4 && wf->num_bins == 144));
    return !status->ldpc_errors && check_message(wf, bits, message, status);
}

// Each Gray-mapped bit compares the strongest of four tones with the
// strongest of the complementary four.
void ft8_bit_metrics(const float s2[8], float logl[3])
{
    logl[0] = max4(s2[4], s2[5], s2[6], s2[7]) - max4(s2[0], s2[1], s2[2], s2[3]);
    logl[1] = max4(s2[2], s2[3], s2[6], s2[7]) - max4(s2[0], s2[1], s2[4], s2[5]);
    logl[2] = max4(s2[1], s2[3], s2[5], s2[7]) - max4(s2[0], s2[2], s2[4], s2[6]);
}

// A persistent carrier or uneven noise floor can bias one of the eight
// frequency bins throughout a transmission. Estimate each bin's baseline
// across the data symbols, then retry with their log-power excesses.
static bool ft8_try_equalized(const ftx_waterfall_t *wf, const ftx_candidate_t *cand,
                              int iterations, ftx_message_t *message, ftx_decode_status_t *status)
{
    float baseline[8] = {0};
    unsigned observed = 0;
    for (int k = 0; k < FT8_ND; ++k) {
        int block = cand->time_offset + k + (k < 29 ? 7 : 14);
        if (block < 0 || block >= wf->num_blocks) continue;
        const uint8_t *row = get_row_mag(wf, cand, block);
        unsigned total = 0;
        for (int tone = 0; tone < 8; ++tone) {
            baseline[tone] += row[tone];
            total += row[tone];
        }
        // A missing part of the slot is represented by zeros.
        if (total) ++observed;
    }
    if (!observed) return false;
    for (int tone = 0; tone < 8; ++tone) baseline[tone] /= observed;

    float llr[FTX_LDPC_N] = {0};
    for (int k = 0; k < FT8_ND; ++k) {
        int block = cand->time_offset + k + (k < 29 ? 7 : 14);
        if (block < 0 || block >= wf->num_blocks) continue;
        const uint8_t *row = get_row_mag(wf, cand, block);
        float excess[8];
        unsigned total = 0;
        for (int j = 0; j < 8; ++j) {
            unsigned tone = kFT8_Gray_map[j];
            excess[j] = row[tone] - baseline[tone];
            total += row[tone];
        }
        if (total) ft8_bit_metrics(excess, &llr[3 * k]);
    }
    return ftx_normalize_logl(llr) && ftx_try_ldpc(wf, llr, iterations, true, message, status);
}

// A transmitter can lie between the half-symbol / half-tone search cells.
// Combine soft decisions from the winning cell and its best Costas neighbor.
// Retry only after the normal decode failed and only on a strong sync peak.
static bool ftx_try_neighbor(const ftx_waterfall_t *wf, const ftx_candidate_t *peak,
                             const float primary[], int iterations,
                             ftx_message_t *message, ftx_decode_status_t *status)
{
    bool ft4 = wf->protocol == FTX_PROTOCOL_FT4;
    int tones = ft4 ? 4 : 8;
    ftx_candidate_t neighbor = *peak;
    int best_score = -1000;
    for (int dt = -1; dt <= 1; ++dt) {
        for (int df = -1; df <= 1; ++df) {
            if (dt == 0 && df == 0) continue;
            ftx_candidate_t trial = *peak;
            int time_phase = peak->time_sub + dt;
            // Keep the subdivision non-negative even before the slot boundary.
            trial.time_offset += (time_phase + 2) / 2 - 1;
            trial.time_sub = (time_phase + 2) % 2;
            int bin = 2 * peak->freq_offset + peak->freq_sub + df;
            if (bin < 0 || bin / 2 + tones > wf->num_bins) continue;
            trial.freq_offset = bin / 2;
            trial.freq_sub = bin % 2;
            int score = ft4 ? ft4_sync_score(wf, &trial) : ft8_costas_score(wf, &trial);
            if (score > best_score) {
                best_score = score;
                neighbor = trial;
            }
        }
    }
    float combined[FTX_LDPC_N];
    if (ft4) ft4_extract_likelihood(wf, &neighbor, combined);
    else ft8_extract_likelihood(wf, &neighbor, combined);
    if (!ftx_normalize_logl(combined)) return false;
    for (int i = 0; i < FTX_LDPC_N; ++i) combined[i] += primary[i];
    return ftx_try_ldpc(wf, combined, iterations, true, message, status);
}

// A borderline peak needs identifiable sync throughout the transmission.
// Silent pre-roll and ties do not count as tone wins.
static bool ft8_has_sync_across_slot(const ftx_waterfall_t *wf, const ftx_candidate_t *c)
{
    int wins = 0, count = 0;
    for (int group = 0; group < FT8_NUM_SYNC; ++group) {
        int group_wins = 0;
        for (int k = 0; k < FT8_LENGTH_SYNC; ++k) {
            int block = c->time_offset + group * FT8_SYNC_OFFSET + k;
            if (block < 0 || block >= wf->num_blocks) continue;
            const uint8_t *row = get_row_mag(wf, c, block);
            int expected = kFT8_Costas_pattern[k];
            int t = 0;
            while (t < 8 && (t == expected || row[t] < row[expected])) ++t;
            group_wins += t == 8;
            ++count;
        }
        if (!group_wins) return false;
        wins += group_wins;
    }
    return wins * 3 > count;
}

// A drifting signal can cross several half-tone cells in one transmission.
// Fit a straight line to its three known sync groups. Follow the line only
// when it fits better than a stationary carrier, then check parity and CRC.
static bool ft8_try_drift(const ftx_waterfall_t *wf, const ftx_candidate_t *peak,
                          int iterations, ftx_message_t *message, ftx_decode_status_t *status)
{
    enum { RADIUS = 3, WIDTH = 2 * RADIUS + 1 };
    const int center = 2 * peak->freq_offset + peak->freq_sub;
    int scores[FT8_NUM_SYNC][WIDTH];
    ftx_candidate_t c = *peak;
    int low = center < RADIUS ? -center : -RADIUS;
    int high = 2 * (wf->num_bins - 8) + 1 - center;
    if (high > RADIUS) high = RADIUS;
    int symbols = 0;
    for (int d = low; d <= high; ++d) {
        c.freq_offset = (center + d) / 2;
        c.freq_sub = (center + d) % 2;
        symbols = 0;
        for (int group = 0; group < FT8_NUM_SYNC; ++group)
            scores[group][RADIUS + d] = ft8_group_contrast(wf, &c, group, &symbols);
    }
    int best = scores[0][RADIUS] + scores[1][RADIUS] + scores[2][RADIUS] + 100;
    int middle = 0, slope = 0;
    for (int m = -1; m <= 1; ++m) {
        for (int step = -RADIUS; step <= RADIUS; ++step) {
            int first = m - step, last = m + step;
            if (!step || first < low || first > high || last < low || last > high) continue;
            int contrast = scores[0][RADIUS + first] + scores[1][RADIUS + m] + scores[2][RADIUS + last];
            if (contrast > best) {
                best = contrast;
                middle = m;
                slope = step;
            }
        }
    }
    if (!slope || best < 18 * 4 * symbols) return false;

    float llr[FTX_LDPC_N] = {0};
    const int sync_center = FT8_SYNC_OFFSET + FT8_LENGTH_SYNC / 2;
    for (int k = 0; k < FT8_ND; ++k) {
        int symbol = k + (k < 29 ? 7 : 14);
        int block = peak->time_offset + symbol;
        if (block < 0 || block >= wf->num_blocks) continue;
        int offset = slope * (symbol - sync_center);
        int rounding = offset < 0 ? -FT8_SYNC_OFFSET / 2 : FT8_SYNC_OFFSET / 2;
        int bin = center + middle + (offset + rounding) / FT8_SYNC_OFFSET;
        c.freq_offset = bin / 2;
        c.freq_sub = bin % 2;
        ft8_extract_symbol(get_row_mag(wf, &c, block), wf->amplitude, llr + 3 * k);
    }
    return ftx_normalize_logl(llr) && ftx_try_ldpc(wf, llr, iterations, true, message, status);
}

bool ft8_decode_soft(const ftx_waterfall_t *wf, float llr[FTX_LDPC_N], ftx_message_t *message,
                     ftx_decode_status_t *status)
{
    // The full-resolution FT8 residual shares core 0 with audio and USB.
    // Move on to the next tone/phase estimate sooner on this worker.
    int iterations = wf->residual ? 10 : 16;
    return ftx_normalize_logl(llr) && ftx_try_ldpc(wf, llr, iterations, true, message, status);
}

bool ft8_decode_whitened(const ftx_waterfall_t *wf, const ftx_candidate_t *c, ftx_message_t *msg,
                         ftx_decode_status_t *status)
{
    float llr[174], mean[8] = {0};
    for (int k = 0; k < 58; k++) {
        int b = c->time_offset + k + (k < 29 ? 7 : 14);
        if (b < 0 || b >= wf->num_blocks)
            continue;
        const uint8_t *row = get_row_mag(wf, c, b);
        for (int j = 0; j < 8; j++)
            mean[j] += row[kFT8_Gray_map[j]];
    }
    for (int k = 0; k < 58; k++) {
        int b = c->time_offset + k + (k < 29 ? 7 : 14);
        float s[8] = {0};
        if (b >= 0 && b < wf->num_blocks) {
            const uint8_t *row = get_row_mag(wf, c, b);
            float sum = 1;
            for (int j = 0; j < 8; j++) {
                int val = (int)(128 + row[kFT8_Gray_map[j]] - mean[j] / 58);
                s[j] = wf->amplitude[val < 0 ? 0 : val > 255 ? 255 : val];
                sum += s[j] * s[j];
            }
            float gain = 1 / sqrtf(sum);
            for (int j = 0; j < 8; j++)
                s[j] *= gain;
        }
        ft8_bit_metrics(s, llr + 3 * k);
    }
    return ft8_decode_soft(wf, llr, msg, status);
}

bool ftx_decode_candidate(const ftx_waterfall_t* wf, const ftx_candidate_t* cand, int max_iterations, ftx_message_t* message, ftx_decode_status_t* status)
{
    float llr[FTX_LDPC_N];
    if (wf->protocol == FTX_PROTOCOL_FT4) {
        ft4_extract_likelihood(wf, cand, llr);
        if (!ftx_normalize_logl(llr)) return false;
        bool strong_sync = cand->score >= 10 && ft4_supports_retry(wf, cand);
        if (ftx_try_ldpc(wf, llr, max_iterations, strong_sync, message, status)) return true;
        return strong_sync && ftx_try_neighbor(wf, cand, llr, max_iterations, message, status);
    }
    ft8_extract_likelihood(wf, cand, llr);
    if (!ftx_normalize_logl(llr)) return false;
    // Reprocessing can construct parity-valid words even on noise. Reserve
    // it for peaks with clear Costas contrast before the independent CRC.
    bool strong_sync = cand->score >= 18;
    if (ftx_try_ldpc(wf, llr, max_iterations, strong_sync, message, status)) return true;
    if (wf->protocol == FTX_PROTOCOL_FT8) {
        bool retry_neighbor = strong_sync || (cand->score >= 16 && ft8_has_sync_across_slot(wf, cand));
        if (retry_neighbor && ftx_try_neighbor(wf, cand, llr, max_iterations, message, status)) return true;
        if (strong_sync && ft8_try_equalized(wf, cand, max_iterations, message, status)) return true;
        if (cand->score >= 12 && ft8_try_drift(wf, cand, max_iterations, message, status)) return true;
    }
    if (!strong_sync) return false;

    // A standard CQ fixes the 28-bit token to 2, its suffix flag to 0
    // and the message type to 1. Only try this hypothesis when the received
    // soft bits support it. All callsign and locator bits remain unknown.
    float support = 0, magnitude = 0;
    for (int i = 0; i < 29; ++i) {
        support += i == 26 ? llr[i] : -llr[i];
        magnitude += fabsf(llr[i]);
    }
    if (support <= 0.30f * magnitude) return false;
    // Eight consecutive zero tones encode the start of CQ. Check their
    // energy against the seven other tones before imposing any known bits.
    // Random candidate peaks can have a positive soft-bit vote by chance.
    float expected = 0.0f, others = 0.0f;
    for (int k = 0; k < 8; ++k) {
        int block = cand->time_offset + FT8_LENGTH_SYNC + k;
        if (block < 0 || block >= wf->num_blocks) continue;
        const uint8_t *row = get_row_mag(wf, cand, block);
        float a = wf->amplitude[row[0]];
        expected += a * a;
        for (int tone = 1; tone < 8; ++tone) {
            a = wf->amplitude[row[tone]];
            others += a * a;
        }
    }
    if (7.0f * expected <= 2.0f * others) return false;
    for (int i = 0; i < 29; ++i) llr[i] = i == 26 ? 12.0f : -12.0f;
    llr[74] = llr[75] = -12.0f;
    llr[76] = 12.0f;
    return ftx_try_ldpc(wf, llr, max_iterations, true, message, status);
}

// A phase search can occasionally produce a CRC-valid false word on noise.
// Check evidence in each quarter against the original unconditioned FFT.
bool ft8_broad_support(const ftx_waterfall_t *wf, const ftx_candidate_t *candidate, const uint8_t *word)
{
    float raw[FTX_LDPC_N];
    ft8_extract_likelihood(wf, candidate, raw);
    for (int start = 0; start < FTX_LDPC_N; start += 44) {
        float vote = 0, magnitude = 0;
        for (int i = start; i < start + 44 && i < FTX_LDPC_N; ++i) {
            vote += (word[i / 8] & (0x80 >> (i % 8))) ? raw[i] : -raw[i];
            magnitude += fabsf(raw[i]);
        }
        if (vote < 0.10f * magnitude || magnitude == 0) return false;
    }
    return true;
}

// A standard type-1 payload starts with two 29-bit callsign fields (including
// the suffix flag). 4 is plain CQ. Ignore hashed, special and portable type-2
// calls here rather than guessing the expanded identity.
static uint32_t payload_field(const uint8_t *bytes, unsigned offset, unsigned length)
{
    uint32_t value = 0;
    for (unsigned i = offset; i < offset + length; ++i)
        value = (value << 1) | ((bytes[i / 8] >> (7 - i % 8)) & 1);
    return value;
}

void ft8_calls_slot(ft8_call_history_t *h, unsigned slot, uint32_t tuning)
{
    if (tuning != h->tuning || (5760 + slot - h->slot) % 5760 > 6)
        h->count = h->next = 0;
    // Slot numbers wrap at midnight. Retire old entries while time advances
    // so yesterday's calls cannot become eligible again on a quiet band.
    for (unsigned i = 0; i < h->count; ++i) {
        if ((5760 + slot - h->recent[i].slot) % 5760 > 6)
            h->recent[i].from = 0;
    }
    h->tuning = tuning;
    h->slot = slot;
}

void ft8_calls_remember(ft8_call_history_t *h, const ftx_message_t *msg, int hz, int half_symbol)
{
    if (!h->tuning || ((msg->payload[9] >> 3) & 7) != 1)
        return;
    uint32_t to = payload_field(msg->payload, 0, 29);
    uint32_t from = payload_field(msg->payload, 29, 29);
    const uint32_t first_standard = 2u * (2063592u + 4194304u);
    if ((to != 4 && to < first_standard) || from < first_standard || to == from)
        return;
    ft8_exchange_t item = {to, from, h->slot, hz, payload_field(msg->payload, 58, 16), half_symbol};
    for (unsigned i = 0; i < h->count; ++i) {
        if (h->recent[i].from == from && h->recent[i].to == to) {
            h->recent[i] = item;
            return;
        }
    }
    h->recent[h->next] = item;
    h->next = (h->next + 1) % FT8_RECENT_EXCHANGES;
    if (h->count < FT8_RECENT_EXCHANGES)
        ++h->count;
}

bool ft8_call_target(const ft8_call_history_t *h, unsigned index, const ftx_waterfall_t *wf,
                     ftx_candidate_t *peak)
{
    const ft8_exchange_t *e = &h->recent[(h->next + FT8_RECENT_EXCHANGES - 1 - index) % FT8_RECENT_EXCHANGES];
    unsigned age = (5760 + h->slot - e->slot) % 5760;
    if (!e->from || !age || age > 6 || (age & 1))
        return false;
    // Search near the last transmission on this audio frequency. Rank on
    // both the Costas groups and the nine whole tones of the sending call.
    int best = 0;
    const int center = (e->hz * 8 + 12) / 25;
    for (int f = center - 2; f <= center + 2; ++f) {
        if (f < 0 || f / 2 + 7 >= wf->num_bins)
            continue;
        for (int t = e->half_symbol - 5; t <= e->half_symbol + 5; ++t) {
            ftx_candidate_t c = {
                .freq_offset = f / 2, .freq_sub = f % 2, .time_offset = (t - (t & 1)) / 2, .time_sub = t & 1};
            c.score = ft8_costas_score(wf, &c);
            if (c.score < 4)
                continue;
            int votes = 0;
            for (int k = 10; k <= 18; ++k) {
                int block = c.time_offset + 7 + k;
                if (block < 0 || block >= wf->num_blocks)
                    continue;
                const uint8_t *row = get_row_mag(wf, &c, block);
                int tone = kFT8_Gray_map[(e->from >> (55 - 3 * k)) & 7];
                int total = 0;
                for (int j = 0; j < 8; ++j)
                    total += row[j];
                votes += ft8_tone_contrast(row, tone, total);
            }
            int score = 2 * c.score + votes / 36;
            if (score > best) {
                best = score;
                *peak = c;
            }
        }
    }
    return best > 20;
}

typedef struct {
    uint32_t to, from;
    uint16_t exchange;
    float rank;
} ft8_prior_t;

static float call_vote(const float *llr, uint32_t call, float scale)
{
    float vote = 0;
    for (int i = 28; i >= 0; --i, call >>= 1)
        vote += (call & 1) ? llr[i] : -llr[i];
    return vote * scale;
}

enum { FT8_CALL_PRIORS = 2 };

static void rank_prior(ft8_prior_t best[FT8_CALL_PRIORS], uint32_t to, uint32_t from, uint16_t exchange, float rank)
{
    if (rank <= 0.45f || rank <= best[FT8_CALL_PRIORS - 1].rank)
        return;
    for (int i = 0; i < FT8_CALL_PRIORS; ++i) {
        if (best[i].to == to && best[i].from == from && best[i].rank >= rank)
            return;
        if (rank > best[i].rank) {
            // Remove an older copy before inserting this hypothesis.
            int end = i;
            while (end < FT8_CALL_PRIORS - 1 && !(best[end].to == to && best[end].from == from))
                ++end;
            for (int j = end; j > i; --j)
                best[j] = best[j - 1];
            best[i] = (ft8_prior_t){to, from, exchange, rank};
            return;
        }
    }
}

static void apply_field(float *soft, int bits, uint32_t value)
{
    for (int i = bits - 1; i >= 0; --i, value >>= 1)
        soft[i] = (value & 1) ? 14.f : -14.f;
}

bool ft8_try_calls(const ft8_call_history_t *h, const ftx_waterfall_t *wf, const ftx_candidate_t *c,
                   ftx_message_t *msg, ftx_decode_status_t *status)
{
    if (!h->count || !h->tuning)
        return false;
    float raw[FTX_LDPC_N];
    ft8_extract_likelihood(wf, c, raw);
    if (!ftx_normalize_logl(raw))
        return false;
    return ft8_call_soft(h, wf, c, raw, msg, status, false);
}
bool ft8_call_soft(const ft8_call_history_t *h, const ftx_waterfall_t *wf, const ftx_candidate_t *c,
                   const float raw[], ftx_message_t *msg, ftx_decode_status_t *status, bool crowded)
{
    bool four = wf->protocol == FTX_PROTOCOL_FT4;
    if (!h || (!four && (!h->count || !h->tuning))) return false;
    // FT4 scrambles the 77 information bits before CRC and LDPC. Rank
    // calls in plain text, then restore the channel polarity for the FEC.
    float plain[77];
    const float *votes = raw;
    if (four) {
        for (int i = 0; i < 77; ++i)
            plain[i] = (kFT4_XOR_sequence[i/8] & (128 >> (i%8))) ? -raw[i] : raw[i];
        votes = plain;
    }
    float scale[2] = {0, 0};
    for (int i = 0; i < 58; ++i)
        scale[i / 29] += fabsf(raw[i]);
    for (int i = 0; i < 2; ++i)
        scale[i] = 1.f / (0.001f + scale[i]);
    int bin = 2 * c->freq_offset + c->freq_sub;
    int hz = four ? (bin * 125 + 6) / 12 : bin * 25 / 8;
    ft8_prior_t best[FT8_CALL_PRIORS] = {0};
    if (four) {
        float cq = call_vote(votes, 4, scale[0]);
        if (cq > .30f) rank_prior(best, 4, 0, 0, cq);
    }
    for (unsigned i = 0; i < h->count; ++i) {
        const ft8_exchange_t *e = &h->recent[i];
        unsigned age = (5760 + h->slot - e->slot) % 5760;
        if (!e->from || !age || age > 6)
            continue;
        // A sender often keeps its audio offset. A reply can arrive anywhere.
        bool near = abs(hz - (int)e->hz) <= 12;
        // With many unrelated stations a chance match can evict a valid
        // CQ from the two priors. Keep CQ and same-frequency repeats in
        // that case. On quieter slots replies can still be anywhere.
        if (crowded && (!near || (age & 1) || best[0].to == 4)) continue;
        uint32_t to = age & 1 ? e->from : e->to;
        uint32_t from = age & 1 ? e->to : e->from;
        float a = call_vote(votes, to, scale[0]);
        float b = from == 4 ? -1.f : call_vote(votes + 29, from, scale[1]);
        float bonus = near && !(age & 1) ? 0.14f : 0.f;
        if (a > -0.02f && b > -0.02f && a + b > (bonus ? 0.22f : 0.42f))
            rank_prior(best, to, from, e->exchange, (a + b) * 0.5f + 0.19f + bonus);
        if (to != 4 && a > 0.38f)
            rank_prior(best, to, 0, 0, a);
        if (from != 4 && b > (bonus ? 0.18f : 0.38f))
            rank_prior(best, 0, from, 0, b + bonus);
    }
    for (int k = 0; k < FT8_CALL_PRIORS && best[k].rank > 0; ++k) {
        const ft8_prior_t p = best[k];
        float soft[FTX_LDPC_N];
        memcpy(soft, raw, sizeof(soft));
        if (four) memcpy(soft, plain, sizeof(plain));
        if (p.to)
            apply_field(soft, 29, p.to);
        if (p.from)
            apply_field(soft + 29, 29, p.from);
        apply_field(soft + 74, 3, 1);
        for (int attempt = 0; attempt < 6; ++attempt) {
            if (attempt) {
                if (!p.to || p.to == 4 || !p.from)
                    break;
                // For reports assume only the common high grid/report bits.
                // After an acknowledged report, try the shared RRR/RR73/73
                // prefix; decode the actual ending from the channel.
                if (attempt >= 2) {
                    // Only try exact exchanges for a strongly supported top
                    // pair. Weak hypotheses otherwise consume four more LDPC
                    // searches apiece before the next station gets a turn.
                    if (k != 0 || p.rank < 0.70f) break;
                    const uint16_t replies[] = {p.exchange, 32403, 32404, 32402};
                    apply_field(soft + 58, 16, replies[attempt - 2]);
                } else if (p.exchange & 0x8000 || (p.exchange >= 32402 && p.exchange <= 32404))
                    apply_field(soft + 58, 13, 32403 >> 3);
                else
                    apply_field(soft + 59, 8, 32435 >> 7);
            }
            float encoded[FTX_LDPC_N];
            if (four) {
                memcpy(encoded, soft, sizeof(encoded));
                for (int i = 0; i < 77; ++i)
                    if (kFT4_XOR_sequence[i/8] & (128 >> (i%8))) encoded[i] = -soft[i];
            }
            if (!ftx_try_ldpc(wf, four ? encoded : soft, 10, attempt == 0 && k == 0 && p.rank > 0.55f, msg, status))
                continue;
            if ((p.to && payload_field(msg->payload, 0, 29) != p.to) ||
                (p.from && payload_field(msg->payload, 29, 29) != p.from) ||
                payload_field(msg->payload, 74, 3) != 1)
                continue;
            // None of the 14 CRC and 83 parity bits were supplied by a prior.
            float support = 0, energy = 0;
            for (int i = 77; i < FTX_LDPC_N; ++i) {
                support += (status->codeword[i / 8] & (0x80 >> (i % 8))) ? raw[i] : -raw[i];
                energy += fabsf(raw[i]);
            }
            if (support > 0.36f * energy)
                return true;
        }
    }
    return false;
}

static float max2(float a, float b)
{
    return (a >= b) ? a : b;
}

static float max4(float a, float b, float c, float d)
{
    return max2(max2(a, b), max2(c, d));
}

static void heapify_down(ftx_candidate_t heap[], int heap_size)
{
    // heapify from the root down
    int current = 0; // root node
    while (true)
    {
        int left = 2 * current + 1;
        int right = left + 1;

        // Find the smallest value of (parent, left child, right child)
        int smallest = current;
        if ((left < heap_size) && (heap[left].score < heap[smallest].score))
        {
            smallest = left;
        }
        if ((right < heap_size) && (heap[right].score < heap[smallest].score))
        {
            smallest = right;
        }

        if (smallest == current)
        {
            break;
        }

        // Exchange the current node with the smallest child and move down to it
        ftx_candidate_t tmp = heap[smallest];
        heap[smallest] = heap[current];
        heap[current] = tmp;
        current = smallest;
    }
}

static void heapify_up(ftx_candidate_t heap[], int heap_size)
{
    // heapify from the last node up
    int current = heap_size - 1;
    while (current > 0)
    {
        int parent = (current - 1) / 2;
        if (!(heap[current].score < heap[parent].score))
        {
            break;
        }

        // Exchange the current node with its parent and move up
        ftx_candidate_t tmp = heap[parent];
        heap[parent] = heap[current];
        heap[current] = tmp;
        current = parent;
    }
}

// Compute unnormalized log likelihood log(p(1) / p(0)) of 2 message bits (1 FSK symbol)
static void ft4_extract_symbol(const WF_ELEM_T* wf, const float* amplitude, float* logl)
{
    // Cleaned up code for the simple case of n_syms==1
    float s2[4];

    for (int j = 0; j < 4; ++j)
    {
        uint8_t sample = wf[kFT4_Gray_map[j]];
        s2[j] = amplitude[sample];
    }

    logl[0] = max2(s2[2], s2[3]) - max2(s2[0], s2[1]);
    logl[1] = max2(s2[1], s2[3]) - max2(s2[0], s2[2]);
}

// Compute unnormalized log likelihood log(p(1) / p(0)) of 3 message bits (1 FSK symbol)
static void ft8_extract_symbol(const WF_ELEM_T* wf, const float* amplitude, float* logl)
{
    // Cleaned up code for the simple case of n_syms==1
#if 1
    float s2[8];

    for (int j = 0; j < 8; ++j)
    {
        s2[j] = amplitude[wf[kFT8_Gray_map[j]]];
    }

    ft8_bit_metrics(s2, logl);
#else
    float a[7] = {
        // (float)wf[7] - (float)wf[0], // 0: p(111) / p(000)
        (float)wf[5] - (float)wf[2], // 0: p(100) / p(011)
        (float)wf[3] - (float)wf[0], // 1: p(010) / p(000)
        (float)wf[6] - (float)wf[3], // 2: p(101) / p(010)
        (float)wf[6] - (float)wf[2], // 3: p(101) / p(011)
        (float)wf[7] - (float)wf[4], // 4: p(111) / p(110)
        (float)wf[4] - (float)wf[1], // 5: p(110) / p(001)
        (float)wf[5] - (float)wf[1]  // 6: p(100) / p(001)
    };
    float k = 1.0f;

    // logl[0] = k * (a[0] + a[2] + a[3] + a[5] + a[6]) / 5;
    // logl[1] = k * (a[0] / 4 + (a[1] - a[3]) * 5 / 24 + (a[5] - a[2]) / 6 + (a[4] - a[6]) / 24);
    // logl[2] = k * (a[0] / 4 + (a[1] - a[3]) / 24 + (a[2] - a[5]) / 6 + (a[4] - a[6]) * 5 / 24);
    logl[0] = k * (a[1] / 6 + a[2] / 3 + a[3] / 6 + a[4] / 6 + a[5] / 3 + a[6] / 6);
    logl[1] = k * (-a[0] / 4 + a[1] * 7 / 24 + (a[4] - a[3]) / 8 + a[5] / 3 + a[6] / 24);
    logl[2] = k * (-a[0] / 4 + (a[1] - a[6]) / 8 + a[2] / 3 + a[3] / 24 + a[4] * 7 / 24 - a[5] * 5 / 18);
#endif
    // for (int i = 0; i < 8; ++i)
    //     printf("%d ", WF_ELEM_MAG_INT(wf[i]));
    // for (int i = 0; i < 3; ++i)
    //     printf("%.1f ", logl[i]);
    // printf("\n");
}

// Compute unnormalized log likelihood log(p(1) / p(0)) of bits corresponding to several FSK symbols at once
static void ft8_decode_multi_symbols(const WF_ELEM_T* wf, int num_bins, int n_syms, int bit_idx, float* log174)
{
    const int n_bits = 3 * n_syms;
    const int n_tones = (1 << n_bits);

    float s2[n_tones];

    for (int j = 0; j < n_tones; ++j)
    {
        int j1 = j & 0x07;
        if (n_syms == 1)
        {
            s2[j] = WF_ELEM_MAG(wf[kFT8_Gray_map[j1]]);
            continue;
        }
        int j2 = (j >> 3) & 0x07;
        if (n_syms == 2)
        {
            s2[j] = WF_ELEM_MAG(wf[kFT8_Gray_map[j2]]);
            s2[j] += WF_ELEM_MAG(wf[kFT8_Gray_map[j1] + 4 * num_bins]);
            continue;
        }
        int j3 = (j >> 6) & 0x07;
        s2[j] = WF_ELEM_MAG(wf[kFT8_Gray_map[j3]]);
        s2[j] += WF_ELEM_MAG(wf[kFT8_Gray_map[j2] + 4 * num_bins]);
        s2[j] += WF_ELEM_MAG(wf[kFT8_Gray_map[j1] + 8 * num_bins]);
    }

    // Extract bit significance (and convert them to float)
    // 8 FSK tones = 3 bits
    for (int i = 0; i < n_bits; ++i)
    {
        if (bit_idx + i >= FTX_LDPC_N)
        {
            // Respect array size
            break;
        }

        uint16_t mask = (n_tones >> (i + 1));
        float max_zero = -1000, max_one = -1000;
        for (int n = 0; n < n_tones; ++n)
        {
            if (n & mask)
            {
                max_one = max2(max_one, s2[n]);
            }
            else
            {
                max_zero = max2(max_zero, s2[n]);
            }
        }

        log174[bit_idx + i] = max_one - max_zero;
    }
}

// Packs a string of bits each represented as a zero/non-zero byte in plain[],
// as a string of packed bits starting from the MSB of the first byte of packed[]
static void pack_bits(const uint8_t bit_array[], int num_bits, uint8_t packed[])
{
    int num_bytes = (num_bits + 7) / 8;
    for (int i = 0; i < num_bytes; ++i)
    {
        packed[i] = 0;
    }

    uint8_t mask = 0x80;
    int byte_idx = 0;
    for (int i = 0; i < num_bits; ++i)
    {
        if (bit_array[i])
        {
            packed[byte_idx] |= mask;
        }
        mask >>= 1;
        if (!mask)
        {
            mask = 0x80;
            ++byte_idx;
        }
    }
}
