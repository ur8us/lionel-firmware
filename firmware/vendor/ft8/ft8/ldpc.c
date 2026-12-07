//
// LDPC decoder for FT8.
//
// given a 174-bit codeword as an array of log-likelihood of zero,
// return a 174-bit corrected codeword, or zero-length array.
// last 87 bits are the (systematic) plain-text.
// this is an implementation of the sum-product algorithm
// from Sarah Johnson's Iterative Error Correction book.
// codeword[i] = log ( P(x=0) / P(x=1) )
//

#include "ldpc.h"
#include "constants.h"

#include <float.h>
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>

static int ldpc_check(uint8_t codeword[]);
static float fast_tanh(float x);
static float fast_atanh(float x);

// codeword is 174 log-likelihoods.
// plain is a return value, 174 ints, to be 0 or 1.
// max_iters is how hard to try.
// ok == 87 means success.
void ldpc_decode(float codeword[], int max_iters, uint8_t plain[], int* ok)
{
    float m[FTX_LDPC_M][FTX_LDPC_N]; // ~60 kB
    float e[FTX_LDPC_M][FTX_LDPC_N]; // ~60 kB
    int min_errors = FTX_LDPC_M;

    for (int j = 0; j < FTX_LDPC_M; j++)
    {
        for (int i = 0; i < FTX_LDPC_N; i++)
        {
            m[j][i] = codeword[i];
            e[j][i] = 0.0f;
        }
    }

    for (int iter = 0; iter < max_iters; iter++)
    {
        for (int j = 0; j < FTX_LDPC_M; j++)
        {
            for (int ii1 = 0; ii1 < kFTX_LDPC_Num_rows[j]; ii1++)
            {
                int i1 = kFTX_LDPC_Nm[j][ii1] - 1;
                float a = 1.0f;
                for (int ii2 = 0; ii2 < kFTX_LDPC_Num_rows[j]; ii2++)
                {
                    int i2 = kFTX_LDPC_Nm[j][ii2] - 1;
                    if (i2 != i1)
                    {
                        a *= fast_tanh(-m[j][i2] / 2.0f);
                    }
                }
                e[j][i1] = -2.0f * fast_atanh(a);
            }
        }

        for (int i = 0; i < FTX_LDPC_N; i++)
        {
            float l = codeword[i];
            for (int j = 0; j < 3; j++)
                l += e[kFTX_LDPC_Mn[i][j] - 1][i];
            plain[i] = (l > 0) ? 1 : 0;
        }

        int errors = ldpc_check(plain);

        if (errors < min_errors)
        {
            // Update the current best result
            min_errors = errors;

            if (errors == 0)
            {
                break; // Found a perfect answer
            }
        }

        for (int i = 0; i < FTX_LDPC_N; i++)
        {
            for (int ji1 = 0; ji1 < 3; ji1++)
            {
                int j1 = kFTX_LDPC_Mn[i][ji1] - 1;
                float l = codeword[i];
                for (int ji2 = 0; ji2 < 3; ji2++)
                {
                    if (ji1 != ji2)
                    {
                        int j2 = kFTX_LDPC_Mn[i][ji2] - 1;
                        l += e[j2][i];
                    }
                }
                m[j1][i] = l;
            }
        }
    }

    *ok = min_errors;
}

//
// does a 174-bit codeword pass the FT8's LDPC parity checks?
// returns the number of parity errors.
// 0 means total success.
//
static int ldpc_check(uint8_t codeword[])
{
    int errors = 0;

    for (int m = 0; m < FTX_LDPC_M; ++m)
    {
        uint8_t x = 0;
        for (int i = 0; i < kFTX_LDPC_Num_rows[m]; ++i)
        {
            x ^= codeword[kFTX_LDPC_Nm[m][i] - 1];
        }
        if (x != 0)
        {
            ++errors;
        }
    }
    return errors;
}

void bp_decode(float codeword[], int max_iters, uint8_t plain[], int* ok)
{
    float tov[FTX_LDPC_N][3];
    float toc[FTX_LDPC_M][7];

    int min_errors = FTX_LDPC_M;

    // initialize message data
    for (int n = 0; n < FTX_LDPC_N; ++n)
    {
        tov[n][0] = tov[n][1] = tov[n][2] = 0;
    }

    for (int iter = 0; iter < max_iters; ++iter)
    {
        // Do a hard decision guess (tov=0 in iter 0)
        int plain_sum = 0;
        for (int n = 0; n < FTX_LDPC_N; ++n)
        {
            plain[n] = ((codeword[n] + tov[n][0] + tov[n][1] + tov[n][2]) > 0) ? 1 : 0;
            plain_sum += plain[n];
        }

        if (plain_sum == 0)
        {
            // message converged to all-zeros, which is prohibited
            break;
        }

        // Check to see if we have a codeword (check before we do any iter)
        int errors = ldpc_check(plain);

        if (errors < min_errors)
        {
            // we have a better guess - update the result
            min_errors = errors;

            if (errors == 0)
            {
                break; // Found a perfect answer
            }
        }

        // Send messages from bits to check nodes
        for (int m = 0; m < FTX_LDPC_M; ++m)
        {
            for (int n_idx = 0; n_idx < kFTX_LDPC_Num_rows[m]; ++n_idx)
            {
                int n = kFTX_LDPC_Nm[m][n_idx] - 1;
                // for each (n, m)
                float Tnm = codeword[n];
                for (int m_idx = 0; m_idx < 3; ++m_idx)
                {
                    if ((kFTX_LDPC_Mn[n][m_idx] - 1) != m)
                    {
                        Tnm += tov[n][m_idx];
                    }
                }
                toc[m][n_idx] = fast_tanh(-Tnm / 2);
            }
        }

        // send messages from check nodes to variable nodes
        for (int n = 0; n < FTX_LDPC_N; ++n)
        {
            for (int m_idx = 0; m_idx < 3; ++m_idx)
            {
                int m = kFTX_LDPC_Mn[n][m_idx] - 1;
                // for each (n, m)
                float Tmn = 1.0f;
                for (int n_idx = 0; n_idx < kFTX_LDPC_Num_rows[m]; ++n_idx)
                {
                    if ((kFTX_LDPC_Nm[m][n_idx] - 1) != n)
                    {
                        Tmn *= toc[m][n_idx];
                    }
                }
                tov[n][m_idx] = -2 * fast_atanh(Tmn);
            }
        }
    }

    *ok = min_errors;
}

// Ideas for approximating tanh/atanh:
// * https://varietyofsound.wordpress.com/2011/02/14/efficient-tanh-computation-using-lamberts-continued-fraction/
// * http://functions.wolfram.com/ElementaryFunctions/ArcTanh/10/0001/
// * https://mathr.co.uk/blog/2017-09-06_approximating_hyperbolic_tangent.html
// * https://math.stackexchange.com/a/446411

static float fast_tanh(float x)
{
    if (x < -4.97f)
    {
        return -1.0f;
    }
    if (x > 4.97f)
    {
        return 1.0f;
    }
    float x2 = x * x;
    // float a = x * (135135.0f + x2 * (17325.0f + x2 * (378.0f + x2)));
    // float b = 135135.0f + x2 * (62370.0f + x2 * (3150.0f + x2 * 28.0f));
    // float a = x * (10395.0f + x2 * (1260.0f + x2 * 21.0f));
    // float b = 10395.0f + x2 * (4725.0f + x2 * (210.0f + x2));
    float a = x * (945.0f + x2 * (105.0f + x2));
    float b = 945.0f + x2 * (420.0f + x2 * 15.0f);
    return a / b;
}

static float fast_atanh(float x)
{
    float x2 = x * x;
    // float a = x * (-15015.0f + x2 * (19250.0f + x2 * (-5943.0f + x2 * 256.0f)));
    // float b = (-15015.0f + x2 * (24255.0f + x2 * (-11025.0f + x2 * 1225.0f)));
    // float a = x * (-1155.0f + x2 * (1190.0f + x2 * -231.0f));
    // float b = (-1155.0f + x2 * (1575.0f + x2 * (-525.0f + x2 * 25.0f)));
    float a = x * (945.0f + x2 * (-735.0f + x2 * 64.0f));
    float b = (945.0f + x2 * (-1050.0f + x2 * 225.0f));
    return a / b;
}

// The normalized min-sum check uses the sign parity of its inputs.
// Toggling the IEEE-754 sign bit avoids one floating-point comparison per
// edge and preserves the magnitude, including zero.
_Static_assert(sizeof(float) == sizeof(uint32_t) && FLT_RADIX == 2 &&
               FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128, "FT8 uses binary32 soft decisions");

static inline uint32_t float_bits(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return bits;
}

static inline float signed_magnitude(float value, uint32_t sign)
{
    uint32_t bits = float_bits(value) ^ (sign & UINT32_C(0x80000000));
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static inline __attribute__((always_inline)) void update_check(const uint8_t indices[],
        int degree, float previous[], float belief[])
{
    float first = 1e9f, second = 1e9f, extrinsic[7];
    uint32_t signs = 0;
    for (int j = 0; j < degree; ++j) {
        float v = belief[indices[j] - 1] - previous[j];
        extrinsic[j] = v;
        signs ^= float_bits(v);
        float a = fabsf(v);
        // FPv5 has single instructions for these finite-input minima/maxima.
        // On desktop targets plain comparisons also inline without libm calls.
#if defined(__ARM_ARCH_8M_MAIN__) && defined(__ARM_FP)
        second = fminf(second, fmaxf(a, first));
        first = fminf(first, a);
#else
        float larger = a > first ? a : first;
        second = second < larger ? second : larger;
        first = first < a ? first : a;
#endif
    }
    const float ordinary = 0.8f * first;
    const float at_minimum = 0.8f * second;
    for (int j = 0; j < degree; ++j) {
        float v = fabsf(extrinsic[j]) == first ? at_minimum : ordinary;
        v = signed_magnitude(v, signs ^ float_bits(extrinsic[j]));
        previous[j] = v;
        belief[indices[j] - 1] = extrinsic[j] + v;
    }
}

// Layered normalized min-sum updates each parity row in place. The channel
// and beliefs here use positive values for bit zero.
int ft8_layered_decode(const float channel[], int iterations, uint8_t bits[], float belief[])
{
    float previous[FTX_LDPC_M][7] = {{0}};
    for (int i = 0; i < FTX_LDPC_N; ++i) belief[i] = -channel[i];
    int errors = FTX_LDPC_M;
    for (int it = 0; it < iterations; ++it) {
        for (int row = 0; row < FTX_LDPC_M; ++row) {
            if (kFTX_LDPC_Num_rows[row] == 6)
                update_check(kFTX_LDPC_Nm[row], 6, previous[row], belief);
            else
                update_check(kFTX_LDPC_Nm[row], 7, previous[row], belief);
        }
        // A failed check also proves the word contains a one. Only the
        // final iteration needs the number of failed checks for the retries.
        if (it + 1 < iterations) {
            int row = 0;
            for (; row < FTX_LDPC_M; ++row) {
                unsigned parity = 0;
                for (int j = 0; j < kFTX_LDPC_Num_rows[row]; ++j)
                    parity ^= belief[kFTX_LDPC_Nm[row][j] - 1] < 0;
                if (parity) break;
            }
            if (row < FTX_LDPC_M) continue;
        }
        int ones = 0;
        for (int i = 0; i < FTX_LDPC_N; ++i) ones += bits[i] = belief[i] < 0;
        if (!ones) return FTX_LDPC_M;
        errors = it + 1 < iterations ? 0 : ldpc_check(bits);
        if (!errors) break;
    }
    return errors;
}

// The FT CRC is linear and has zero initial state. For each of the 77
// payload bits this is the CRC of that single bit followed by the normal
// zero padding to 82 bits. The final 14 entries select the transmitted CRC.
static uint16_t osd_syndrome(const uint32_t word[])
{
    static const uint16_t contribution[91] = {
        0x2bf8, 0x15fc, 0x0afe, 0x057f, 0x3114, 0x188a, 0x0c45, 0x3589, 0x296f, 0x271c,
        0x138e, 0x09c7, 0x3748, 0x1ba4, 0x0dd2, 0x06e9, 0x30df, 0x2bc4, 0x15e2, 0x0af1,
        0x36d3, 0x28c2, 0x1461, 0x399b, 0x2f66, 0x17b3, 0x3872, 0x1c39, 0x3db7, 0x2d70,
        0x16b8, 0x0b5c, 0x05ae, 0x02d7, 0x32c0, 0x1960, 0x0cb0, 0x0658, 0x032c, 0x0196,
        0x00cb, 0x33ce, 0x19e7, 0x3f58, 0x1fac, 0x0fd6, 0x07eb, 0x305e, 0x182f, 0x3fbc,
        0x1fde, 0x0fef, 0x345c, 0x1a2e, 0x0d17, 0x3520, 0x1a90, 0x0d48, 0x06a4, 0x0352,
        0x01a9, 0x337f, 0x2a14, 0x150a, 0x0a85, 0x36e9, 0x28df, 0x27c4, 0x13e2, 0x09f1,
        0x3753, 0x2802, 0x1401, 0x39ab, 0x2f7e, 0x17bf, 0x3874, 0x2000, 0x1000, 0x0800,
        0x0400, 0x0200, 0x0100, 0x0080, 0x0040, 0x0020, 0x0010, 0x0008, 0x0004, 0x0002,
        0x0001,
    };
    uint16_t syndrome = 0;
    for (unsigned k = 0; k < 3; ++k) {
        uint32_t set = word[k];
        if (k == 2) set &= (1u << 27) - 1;
        while (set) {
            syndrome ^= contribution[32 * k + __builtin_ctz(set)];
            set &= set - 1;
        }
    }
    return syndrome;
}

// Most unsuccessful lists contain no candidate capable of passing the final
// CRC. Reject those lists before scoring distances. For a surviving list we
// still select the nearest word across *all* trials, then check its CRC.
static bool osd_list_has_crc(uint16_t base, const uint16_t changes[], unsigned count, bool triples)
{
    if (!base) return true;
    for (unsigned a = 0; a < count; ++a) {
        uint16_t one = base ^ changes[a];
        if (!one) return true;
        for (unsigned b = a + 1; b < count; ++b) {
            uint16_t two = one ^ changes[b];
            if (!two) return true;
            if (triples)
                for (unsigned c = b + 1; c < count; ++c)
                    if (two == changes[c]) return true;
        }
    }
    return false;
}

// For finite IEEE-754 beliefs the unsigned magnitude bits have the same order
// as fabsf(). Stable byte passes keep the original column order for ties.
struct reliability_sort_workspace {
    uint32_t magnitude[FTX_LDPC_N];
    uint8_t temporary[FTX_LDPC_N];
    uint8_t offset[256];
};

static inline void order_by_reliability(const float belief[], uint8_t order[],
                                        struct reliability_sort_workspace *work)
{
    _Static_assert(FTX_LDPC_N <= UINT8_MAX, "column offsets must fit in one byte");
    uint32_t varying = 0;
    for (unsigned i = 0; i < FTX_LDPC_N; ++i) {
        work->magnitude[i] = float_bits(belief[i]) & UINT32_C(0x7fffffff);
        varying |= work->magnitude[i] ^ work->magnitude[0];
        order[i] = i;
    }

    uint8_t *source = order;
    uint8_t *destination = work->temporary;
    for (unsigned shift = 0; shift < 32; shift += 8) {
        if (((varying >> shift) & 255) == 0) continue;
        memset(work->offset, 0, sizeof(work->offset));
        for (unsigned i = 0; i < FTX_LDPC_N; ++i)
            ++work->offset[(work->magnitude[i] >> shift) & 255];

        unsigned start = 0;
        for (unsigned bucket = 0; bucket < 256; ++bucket) {
            unsigned count = work->offset[bucket];
            work->offset[bucket] = start;
            start += count;
        }
        for (unsigned i = 0; i < FTX_LDPC_N; ++i) {
            unsigned column = source[i];
            unsigned bucket = (work->magnitude[column] >> shift) & 255;
            destination[work->offset[bucket]++] = column;
        }
        uint8_t *swap = source;
        source = destination;
        destination = swap;
    }
    if (source != order) memcpy(order, source, FTX_LDPC_N);
}

// Reprocess the most reliable independent bits after iterative decoding.
// The 83 least reliable independent columns of H are solved from parity;
// the other 91 form an information set. Score trials against the received
// channel and let the normal CRC test only the single best codeword.
int ft8_osd(const float channel[], const float belief[], uint8_t bits[], bool extra)
{
    enum { WORDS = (FTX_LDPC_N + 31) / 32, FLIPS = 16 };
    // Sorting is finished before elimination needs the matrix.
    union {
        struct reliability_sort_workspace sort;
        uint32_t rows[FTX_LDPC_M][WORDS];
    } workspace;
    uint8_t order[FTX_LDPC_N], dependent[FTX_LDPC_M], free_cols[FLIPS];
    unsigned free_count = 0, rank = 0;
    order_by_reliability(belief, order, &workspace.sort);
    uint32_t (*rows)[WORDS] = workspace.rows;
#ifdef LIONEL_OSD_PARITY_MASKS
    static const uint32_t parity[FTX_LDPC_M][WORDS] = {
#include "ft8_parity_words.inc"
    };
    memcpy(rows, parity, sizeof(parity));
#else
    memset(rows, 0, sizeof(workspace.rows));
    for (int r = 0; r < FTX_LDPC_M; ++r)
        for (int j = 0; j < kFTX_LDPC_Num_rows[r]; ++j) {
            unsigned c = kFTX_LDPC_Nm[r][j] - 1;
            rows[r][c / 32] |= 1u << (c % 32);
        }
#endif
    for (unsigned j = 0; j < FTX_LDPC_N; ++j) {
        unsigned c = order[j], w = c / 32;
        uint32_t mask = 1u << (c % 32);
        unsigned r = rank;
        while (r < FTX_LDPC_M && !(rows[r][w] & mask)) ++r;
        if (r == FTX_LDPC_M) {
            if (free_count < (extra ? FLIPS : 12)) free_cols[free_count++] = c;
            continue;
        }
        if (r != rank) {
            for (unsigned k = 0; k < WORDS; ++k) {
                uint32_t tmp = rows[r][k]; rows[r][k] = rows[rank][k]; rows[rank][k] = tmp;
            }
        }
        for (unsigned other = rank + 1; other < FTX_LDPC_M; ++other) {
            if (rows[other][w] & mask)
                for (unsigned k = 0; k < WORDS; ++k) rows[other][k] ^= rows[rank][k];
        }
        dependent[rank++] = c;
    }
    if (rank != FTX_LDPC_M) return 1;
    uint32_t base[WORDS] = {0}, changes[FLIPS][WORDS] = {{0}}, hard[WORDS] = {0};
    for (unsigned i = 0; i < FTX_LDPC_N; ++i) {
        if (channel[i] > 0) hard[i / 32] |= 1u << (i % 32);
        if (belief[i] < 0) base[i / 32] |= 1u << (i % 32);
    }
    for (unsigned r = 0; r < rank; ++r) {
        unsigned c = dependent[r];
        base[c / 32] &= ~(1u << (c % 32));
    }
    for (unsigned j = 0; j < free_count; ++j) {
        unsigned c = free_cols[j];
        changes[j][c / 32] = 1u << (c % 32);
    }
    // Solve the base and every selected information-bit flip together.
    // Bit 0 holds the base word. The upper bits hold the individual flips.
    uint32_t solved_columns[WORDS] = {0};
    uint8_t row_for_column[FTX_LDPC_N];
    uint32_t solution[FTX_LDPC_M];
    for (unsigned r = rank; r-- > 0;) {
        unsigned c = dependent[r], w = c / 32;
        uint32_t mask = UINT32_C(1) << (c % 32), parity = 0;
        for (unsigned k = 0; k < WORDS; ++k)
            parity ^= rows[r][k] & base[k];
        uint32_t rhs = __builtin_parity(parity);
        for (unsigned j = 0; j < free_count; ++j) {
            unsigned fc = free_cols[j];
            if (rows[r][fc / 32] & (UINT32_C(1) << (fc % 32)))
                rhs |= UINT32_C(2) << j;
        }
        for (unsigned k = 0; k < WORDS; ++k) {
            uint32_t known = rows[r][k] & solved_columns[k];
            while (known) {
                rhs ^= solution[row_for_column[k * 32 + __builtin_ctz(known)]];
                known &= known - 1;
            }
        }
        row_for_column[c] = r;
        solved_columns[w] |= mask;
        solution[r] = rhs;
    }
    for (unsigned r = 0; r < rank; ++r) {
        unsigned c = dependent[r], w = c / 32;
        uint32_t mask = UINT32_C(1) << (c % 32), rhs = solution[r];
        if (rhs & 1) base[w] |= mask;
        rhs >>= 1;
        while (rhs) {
            changes[__builtin_ctz(rhs)][w] |= mask;
            rhs &= rhs - 1;
        }
    }
    uint16_t syndrome[FLIPS];
    for (unsigned i = 0; i < free_count; ++i) syndrome[i] = osd_syndrome(changes[i]);
    if (!osd_list_has_crc(osd_syndrome(base), syndrome, free_count, extra)) return 1;
    float best_cost = 1e9f;
    // first == -1 gives the original order-0/1/2 list. Each nonnegative
    // first adds the triples first < a < b, once each.
    for (int first = -1; first < (extra ? (int)free_count - 2 : 0); ++first) {
        uint32_t prefix[WORDS];
        for (unsigned k = 0; k < WORDS; ++k)
            prefix[k] = base[k] ^ (first < 0 ? 0 : changes[first][k]);
        for (int a = first + (first >= 0); a < (int)free_count; ++a) {
            for (int b = a; b < (int)free_count; ++b) {
                // (-1,-1) is order 0, (-1,b) order 1, (a,b) order 2.
                if (a >= 0 && a == b) continue;
                uint32_t trial[WORDS];
                float cost = 0;
                for (unsigned k = 0; k < WORDS; ++k) {
                    trial[k] = prefix[k] ^ (a < 0 ? 0 : changes[a][k]) ^ (b < 0 ? 0 : changes[b][k]);
                    uint32_t delta = trial[k] ^ hard[k];
                    while (delta) {
                        cost += fabsf(channel[k*32 + __builtin_ctz(delta)]);
                        delta &= delta - 1;
                    }
                    if (cost >= best_cost) break;
                }
                if (cost < best_cost) {
                    best_cost = cost;
                    for (unsigned i = 0; i < FTX_LDPC_N; ++i) bits[i] = (trial[i / 32] >> (i % 32)) & 1;
                }
            }
        }
    }
    unsigned ones = 0;
    for (unsigned i = 0; i < FTX_LDPC_K; ++i) ones += bits[i];
    return ones == 0;
}
