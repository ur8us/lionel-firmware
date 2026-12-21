// Coherent FT8 reception and successive interference cancellation for Lionel.
#include "coherent.h"
#include "callsigns.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#if defined(__ARM_FEATURE_DSP) && defined(__GNUC__)
#include <arm_acle.h>
#endif


// Residual carrier phase advances in 1/32 cycle per 160 ms symbol (0.1953125 Hz).
static const float ft8_cos32[32] = {
    1,  .9807853f,  .9238795f,  .8314696f,  .7071068f,  .5555702f,  .3826834f,  .1950903f,
    0,  -.1950903f, -.3826834f, -.5555702f, -.7071068f, -.8314696f, -.9238795f, -.9807853f,
    -1, -.9807853f, -.9238795f, -.8314696f, -.7071068f, -.5555702f, -.3826834f, -.1950903f,
    0,  .1950903f,  .3826834f,  .5555702f,  .7071068f,  .8314696f,  .9238795f,  .9807853f};

static float ft8_energy(ft8_phasor_t p) { return p.re * p.re + p.im * p.im; }

static ft8_phasor_t ft8_rotate(ft8_phasor_t p, int angle)
{
    float a = ft8_cos32[angle & 31], b = ft8_cos32[(angle - 8) & 31];
    return (ft8_phasor_t){p.re * a - p.im * b, p.re * b + p.im * a};
}

// Mix a candidate to a small complex baseband. Twenty samples per symbol
// retain all eight tones and leave room for fractional timing correction.
static const int16_t ft8_sine480[481] = {
// round(32767 * sin(pi * i / 960)), i = 0..480.
#include "ft8_sine.inc"
};
static int ft8_sin1920(unsigned ph)
{
    unsigned n = ph % 480, q = ph / 480;
    int a = ft8_sine480[(q & 1) ? 480 - n : n];
    return q >= 2 ? -a : a;
}
// A quarter-bin carrier offset gives the second search independent frequency bins.
// This 31-tap antisymmetric Hilbert FIR has a delay of 15 samples at 6 kHz.
void ft8_offset_residual(int16_t *audio, size_t count)
{
    static const int weight[8] = {20651,6343,3213,1753,922,440,192,111};
    int16_t history[32] = {0};
    unsigned phase = 0;
    for (unsigned i = 0; i < count; ++i) {
        history[i & 31] = audio[i];
        unsigned center = i - 15;
        int64_t quadrature = 0;
        for (int j = 0; j < 8; ++j) {
            unsigned k = 2 * j + 1;
            quadrature += (int64_t)weight[j] * (history[(center-k)&31] - history[(center+k)&31]);
        }
        unsigned angle = phase >> 1;
        int32_t cosine = ft8_sin1920((angle + 480) % 1920);
        int32_t sine = ft8_sin1920(angle);
        int32_t mixed = (int32_t)(((int64_t)history[center & 31] * cosine - (quadrature >> 15) * sine) >> 15);
        audio[i] = mixed > 32767 ? 32767 : mixed < -32768 ? -32768 : mixed;
        if (++phase == 3840) phase = 0;
    }
}

// Mix 6 kHz PCM to complex 500 Hz and low-pass it before reducing to 125 Hz.
// This keeps strong stations outside the candidate channel from folding into it.
static void ft8_residual_baseband(const ftx_waterfall_t *wf, const ftx_candidate_t *c,
                                  const uint16_t *scale, ft8_baseband_t *out)
{
    // Kaiser-windowed 45 Hz low-pass at 500 Hz, Q15, group delay 24 samples.
    static const int16_t taps[49] = {
        3,4,-2,-16,-37,-55,-55,-20,54,154,245,273,189,-31,-357,-698,-911,-838,-358,
        566,1849,3292,4623,5561,5900,5561,4623,3292,1849,566,-358,-838,-911,-698,
        -357,-31,189,273,245,154,54,-20,-55,-55,-37,-16,-2,4,3
    };
    int step = 2 * (c->freq_offset + 3) + c->freq_sub;
    int16_t re_weight[12], im_weight[12];
    for (int i = 0; i < 12; ++i) {
        re_weight[i] = ft8_sin1920((480 + i * step) % 1920);
        im_weight[i] = -ft8_sin1920(i * step % 1920);
    }
#if defined(__ARM_FEATURE_DSP) && defined(__GNUC__)
    uint32_t wr[6], wi[6];
    memcpy(wr, re_weight, sizeof wr);
    memcpy(wi, im_weight, sizeof wi);
#endif
    unsigned peak = 1;
    for (int h = 0; h < 2 * wf->num_blocks; ++h) if (scale[h] > peak) peak = scale[h];
    const float gain = 28000.f / (peak * 12.f * 32768.f * 32768.f);
    ft8_phasor_t ring[64] = {{0}};
    const int groups = 80 * wf->num_blocks;
    unsigned phase = 0, advance = 12 * step % 1920;
    for (int g = 0; g < groups + 26; ++g) {
        ft8_phasor_t sample = {0, 0};
        if (g < groups) {
            int64_t re = 0, im = 0;
            const int16_t *pcm = wf->residual + 12 * g;
#if defined(__ARM_FEATURE_DSP) && defined(__GNUC__)
            // Two signed 16-bit products per instruction. Full-scale 12-tap
            // sums need a 64-bit accumulator on both the scalar and DSP paths.
            for (int i = 0; i < 6; ++i) {
                uint32_t pair;
                memcpy(&pair, pcm + 2 * i, sizeof pair);
                re = __smlald(pair, wr[i], re);
                im = __smlald(pair, wi[i], im);
            }
#else
            for (int i = 0; i < 12; ++i) {
                re += (int32_t)pcm[i] * re_weight[i];
                im += (int32_t)pcm[i] * im_weight[i];
            }
#endif
            float a = ft8_sin1920((phase + 480) % 1920) * gain;
            float b = -ft8_sin1920(phase) * gain;
            sample.re = (float)re * a - (float)im * b;
            sample.im = (float)re * b + (float)im * a;
            phase += advance;
            if (phase >= 1920) phase -= 1920;
        }
        ring[g & 63] = sample;
        if (g >= 26 && (g - 26) % 4 == 0) {
            float x = 0, y = 0;
            for (int k = 0; k < 49; ++k) {
                ft8_phasor_t v = ring[(g - k) & 63];
                x += taps[k] * v.re;
                y += taps[k] * v.im;
            }
            *out++ = (ft8_baseband_t){(int16_t)(x / 32768.f), (int16_t)(y / 32768.f)};
        }
    }
}
static void ft8_baseband(const ftx_waterfall_t *wf, const ftx_candidate_t *c, const uint16_t *scale,
                         ft8_baseband_t *bb)
{
    if (wf->residual) {
        ft8_residual_baseband(wf, c, scale, bb);
        return;
    }
    // At 6 kHz the coarse frequency grid repeats in 1,920 samples. Mix
    // short 48-sample blocks using the same weights, then rotate just the
    // block sum. Two samples fit one dual multiply-accumulate on Cortex-M33.
    unsigned step = 2 * (c->freq_offset + 3) + c->freq_sub, ph = 0;
    uint32_t wr[24], wi[24];
    int bias_re = 0, bias_im = 0;
    for (int k = 0; k < 24; k++) {
        int r[2], i[2];
        for (int j = 0; j < 2; j++) {
            r[j] = ft8_sin1920((ph + 480) % 1920);
            i[j] = -ft8_sin1920(ph);
            bias_re -= 8 * r[j];
            bias_im -= 8 * i[j];
            ph = (ph + step) % 1920;
        }
        wr[k] = (uint16_t)r[0] | ((uint32_t)(uint16_t)r[1] << 16);
        wi[k] = (uint16_t)i[0] | ((uint32_t)(uint16_t)i[1] << 16);
    }
    unsigned block_phase = 0, advance = ph;
    int index = 0;
    // A common scale across the candidate preserves weak signals in very
    // quiet PCM without overflowing on loud recordings.
    unsigned peak = 1;
    for (int h = 0; h < 2 * wf->num_blocks; h++)
        if (scale[h] > peak)
            peak = scale[h];
    float agc = 30000.f / peak;
    for (int h = 0; h < 2 * wf->num_blocks; h++) {
        const uint8_t *row = wf->mag + h * 2 * wf->num_bins;
        const uint8_t *packed = wf->pcm_nibbles ? wf->pcm_nibbles + h * (wf->num_bins / 2) : NULL;
        float gain = agc * scale[h] * (1.f / (7.f * 32768.f * 32768.f * 48.f));
        for (int block = 0; block < 10; block++) {
            int32_t re = bias_re, im = bias_im;
            for (int j = 0; j < 24; j++) {
                uint32_t q;
                if (packed) {
                    unsigned pair = *packed++;
                    q = (pair & 15) | ((pair >> 4) << 16);
                } else {
                    uint32_t cells;
                    memcpy(&cells, row, 4);
                    row += 4;
                    cells &= 0x03030303u;
                    q = (cells | (cells >> 6)) & 0x000f000fu;
                }
#if defined(__ARM_FEATURE_DSP) && defined(__GNUC__)
                re = __smlad(q, wr[j], re);
                im = __smlad(q, wi[j], im);
#else
                re += (int)(q & 15) * (int16_t)wr[j] + (int)(q >> 16) * (int16_t)(wr[j] >> 16);
                im += (int)(q & 15) * (int16_t)wi[j] + (int)(q >> 16) * (int16_t)(wi[j] >> 16);
#endif
            }
            float a = ft8_sin1920((block_phase + 480) % 1920) * gain;
            float b = -ft8_sin1920(block_phase) * gain;
            bb[index++] = (ft8_baseband_t){(int16_t)(re * a - im * b), (int16_t)(re * b + im * a)};
            block_phase += advance;
            if (block_phase >= 1920)
                block_phase -= 1920;
        }
    }
}

static ft8_phasor_t ft8_tone(const ft8_baseband_t *bb, int len, int pos, int tone)
{
    static const float cos20[20] = {1,  .9510565f,  .809017f,   .5877853f,  .309017f,
                                    0,  -.309017f,  -.5877853f, -.809017f,  -.9510565f,
                                    -1, -.9510565f, -.809017f,  -.5877853f, -.309017f,
                                    0,  .309017f,   .5877853f,  .809017f,   .9510565f};
    ft8_phasor_t s = {0, 0};
    if (pos < 0 || pos + 20 > len)
        return s;
    int ph = 0, step = (23 - tone) % 20;
    for (int i = 0; i < 20; i++) {
        float a = cos20[ph], b = cos20[(ph + 15) % 20];
        float re = bb[pos + i].re, im = bb[pos + i].im;
        s.re += re * a - im * b;
        s.im += re * b + im * a;
        ph += step;
        if (ph >= 20)
            ph -= 20;
    }
    return s;
}

// Sum each seven-tone Costas block coherently, allowing a different phase
// in each block. Search at 16 ms spacing, then check the two adjacent 8 ms
// positions around the coarse winner. Keep the same 0.195 Hz carrier grid.
static bool ft8_fine_sync(const ft8_baseband_t *bb, int len, int coarse, bool full_precision,
                          int *best_pos, int *best_f)
{
    float best = 0;
    enum { COARSE_STEPS = 9 };
    int center = coarse;
    for (int i = 0; i < COARSE_STEPS + 2; ++i) {
        if (i == COARSE_STEPS) {
            if (best == 0) return false;
            center = *best_pos;
            // Four-bit audio can produce a slightly higher peak from
            // quantization alone. Require a clear gain before moving off
            // the coarse grid. Both neighbors compete against this cutoff.
            if (!full_precision) best *= 1.03f;
        }
        int t = i < COARSE_STEPS ? coarse - 8 + 2 * i : center + (i == COARSE_STEPS ? -1 : 1);
        ft8_phasor_t v[3][7];
        for (int g = 0; g < 3; g++)
            for (int k = 0; k < 7; k++)
                v[g][k] = ft8_tone(bb, len, t + 20 * (36 * g + k), kFT8_Costas_pattern[k]);
        for (int f = -10; f <= 10; f++) {
            float score = 0;
            for (int g = 0; g < 3; g++) {
                ft8_phasor_t sum = {0, 0};
                for (int k = 0; k < 7; k++) {
                    ft8_phasor_t z = ft8_rotate(v[g][k], -k * f);
                    sum.re += z.re;
                    sum.im += z.im;
                }
                score += sqrtf(ft8_energy(sum));
            }
            if (score > best) {
                best = score;
                *best_pos = t;
                *best_f = f;
            }
        }
    }
    return best > 0;
}
// Enumerate tone sequences and take the strongest coherent sum for each
// bit hypothesis. Group symbols within each of the two 29-symbol data runs.
static bool ft8_block_decode(const ftx_waterfall_t *wf, ft8_phasor_t tones[58][8], int length, const ft8_call_history_t *h, const ftx_candidate_t *c, bool *assisted,
                             ftx_message_t *msg, ftx_decode_status_t *status)
{
    float llr[FTX_LDPC_N];
    for (int start = 0; start < 58;) {
        int n = (start < 29 ? 29 : 58) - start;
        if (n > length)
            n = length;
        ft8_phasor_t(*v)[8] = tones + start;
        float maxima[3][8] = {{0}};
        for (int a = 0; a < 8; a++) {
            if (n == 1) {
                maxima[0][a] = ft8_energy(v[0][a]);
                continue;
            }
            for (int b = 0; b < 8; b++) {
                ft8_phasor_t p = {v[0][a].re + v[1][b].re, v[0][a].im + v[1][b].im};
                float best = 0;
                if (n == 2)
                    best = ft8_energy(p);
                else
                    for (int d = 0; d < 8; d++) {
                        ft8_phasor_t q = {p.re + v[2][d].re, p.im + v[2][d].im};
                        float power = ft8_energy(q);
                        if (power > maxima[2][d])
                            maxima[2][d] = power;
                        if (power > best)
                            best = power;
                    }
                if (best > maxima[1][b])
                    maxima[1][b] = best;
                if (best > maxima[0][a])
                    maxima[0][a] = best;
            }
        }
        for (int k = 0; k < n; k++) {
            for (int j = 0; j < 8; j++)
                maxima[k][j] = sqrtf(maxima[k][j]);
            ft8_bit_metrics(maxima[k], llr + 3 * (start + k));
        }
        start += n;
    }
    if(ft8_decode_soft(wf,llr,msg,status)) return true;
    if(length == 2 && ft8_call_soft(h,wf,c,llr,msg,status,false)){*assisted=true;return true;}
    return false;
}

static int ft8_word_tone(const uint8_t *word, int k)
{
    int pos = k % 36;
    if (pos < 7)
        return kFT8_Costas_pattern[pos];
    int bit = 3 * (k - (k < 36 ? 7 : 14)), bits = 0;
    for (int j = 0; j < 3; j++, bit++)
        bits = 2 * bits + ((word[bit / 8] >> (7 - bit % 8)) & 1);
    return kFT8_Gray_map[bits];
}
float ft8_waveform_support(const ftx_waterfall_t *wf, const ftx_candidate_t *c, const uint16_t *scale,
                           ft8_baseband_t *bb, const uint8_t *word)
{
    ft8_baseband(wf, c, scale, bb);
    int len = FT8_BASEBAND_SPS * wf->num_blocks, coarse = 20 * c->time_offset + 10 * c->time_sub;
    float best = 0;
    for (int t = coarse - 8; t <= coarse + 8; t += 4) {
        ft8_phasor_t corr[4] = {{0}};
        ft8_phasor_t hist[4] = {{0}};
        for (int k = 0; k < 79; k++) {
            ft8_phasor_t v = ft8_tone(bb, len, t + 20 * k, ft8_word_tone(word, k));
            float e = ft8_energy(v);
            float gain = 1.f / sqrtf(e + 1.f);
            v.re *= gain;
            v.im *= gain;
            for (int j = 0; j < 4; j++) {
                ft8_phasor_t last = hist[(k + 3 - j) & 3];
                corr[j].re += v.re * last.re + v.im * last.im;
                corr[j].im += v.im * last.re - v.re * last.im;
            }
            hist[k & 3] = v;
        }
        // Validate phase across symbol boundaries over longer lags than
        // those used to form any of the individual two/three-symbol metrics.
        for (int f = -10; f <= 10; f++) {
            float sum = 0;
            for (int j = 0; j < 4; j++)
                sum += ft8_rotate(corr[j], -f * (j + 1)).re;
            if (sum > best)
                best = sum;
        }
    }
    return best / (4 * 79 - 10);
}

// Each FT8 tone occupies an integer number of cycles per symbol. Estimate
// channel phase from nearby symbols, anchoring each Costas group to its
// known tones. Exclude the symbol being tested from its own phase estimate.
static bool ft8_track_phase(const ftx_waterfall_t *wf, const ft8_refined_t *state,
                            ft8_phasor_t tones[58][8], const ft8_call_history_t *history,
                            const ftx_candidate_t *candidate, bool *assisted, ftx_message_t *msg,
                            ftx_decode_status_t *status)
{
    ft8_phasor_t phase[79], next[79];
    for (int k = 0; k < 79; ++k) {
        int in_group = k % 36;
        if (in_group < 7) {
            ft8_phasor_t p = state->sync[k / 36][in_group];
            float w = 2.f / sqrtf(1.f + ft8_energy(p));
            phase[k] = (ft8_phasor_t){p.re * w, p.im * w};
        } else {
            ft8_phasor_t sum = {0, 0};
            int data = k - (k < 36 ? 7 : 14);
            for (int j = 0; j < 8; ++j) {
                ft8_phasor_t v = tones[data][j];
                float w = ft8_energy(v);
                sum.re += w * w * v.re;
                sum.im += w * w * v.im;
            }
            float w = 1.f / sqrtf(.015f + ft8_energy(sum));
            phase[k] = (ft8_phasor_t){sum.re * w, sum.im * w};
        }
    }
    for (int pass = 0; pass < 2; ++pass) {
        float soft[FTX_LDPC_N];
        memcpy(next, phase, sizeof(next));
        for (int data = 0; data < 58; ++data) {
            int k = data + (data < 29 ? 7 : 14);
            ft8_phasor_t ref = {0, 0};
            for (int d = -7; d <= 7; ++d) {
                if (!d || k + d < 0 || k + d >= 79)
                    continue;
                float w = (8 - abs(d)) * (1.f / 8);
                ref.re += phase[k + d].re * w;
                ref.im += phase[k + d].im * w;
            }
            float confidence = 1.f / sqrtf(1.f + ft8_energy(ref));
            ref.re *= confidence;
            ref.im *= confidence;
            float metrics[8];
            int best = 0;
            for (int j = 0; j < 8; ++j) {
                ft8_phasor_t v = tones[data][j];
                metrics[j] = ref.re * v.re + ref.im * v.im + .35f * sqrtf(ft8_energy(v));
                if (metrics[j] > metrics[best])
                    best = j;
            }
            ft8_bit_metrics(metrics, soft + 3 * data);
            ft8_phasor_t v = tones[data][best];
            float gain = 1.f / sqrtf(.04f + ft8_energy(v));
            next[k] = (ft8_phasor_t){v.re * gain, v.im * gain};
        }
        if (ft8_decode_soft(wf, soft, msg, status))
            return true;
        if (pass == 1 && ft8_call_soft(history, wf, candidate, soft, msg, status, false)) {
            *assisted = true;
            return true;
        }
        memcpy(phase, next, sizeof(phase));
    }
    return false;
}

bool ft8_prepare_coherent(const ftx_waterfall_t *wf, const ftx_candidate_t *c, const uint16_t *scale,
                          ft8_baseband_t *bb, ft8_refined_t *state)
{
    if (c->score < 9)
        return false;

    int len = FT8_BASEBAND_SPS * wf->num_blocks, pos = 0, f = 0;
    ft8_baseband(wf, c, scale, bb);
    if (!ft8_fine_sync(bb, len, 20 * c->time_offset + 10 * c->time_sub, wf->residual != NULL, &pos, &f))
        return false;
    // Remove the residual carrier before correlating the eight tones.
    float phase_step = -6.28318530718f * f / (32 * 20);
    float a = cosf(phase_step), b = sinf(phase_step), x = 1, y = 0;
    for (int i = 0; i < len; i++) {
        float re = bb[i].re, im = bb[i].im;
        bb[i] = (ft8_baseband_t){(int16_t)(re * x - im * y), (int16_t)(re * y + im * x)};
        float next = x * a - y * b;
        y = x * b + y * a;
        x = next;
    }
    ft8_phasor_t tones[58][8];
    for (int k = 0; k < 58; k++) {
        int block = k + (k < 29 ? 7 : 14);
        for (int j = 0; j < 8; j++)
            tones[k][j] = ft8_tone(bb, len, pos + 20 * block, kFT8_Gray_map[j]);
    }
    // Equalize persistent tones. After equalization each tone has roughly
    // unit mean amplitude. Regularize by one unit of power per tone so a
    // fade has less influence, while limiting strong interference bursts.
    float floors[8] = {0};
    for (int k = 0; k < 58; k++)
        for (int j = 0; j < 8; j++)
            floors[j] += sqrtf(ft8_energy(tones[k][j]));
    for (int k = 0; k < 58; k++) {
        float power = 8.f;
        for (int j = 0; j < 8; j++) {
            float gain = 58.f / (1.f + floors[j]);
            tones[k][j].re *= gain;
            tones[k][j].im *= gain;
            power += ft8_energy(tones[k][j]);
        }
        float gain = 1.f / sqrtf(power);
        for (int j = 0; j < 8; j++) {
            tones[k][j].re *= gain;
            tones[k][j].im *= gain;
        }
    }
    ft8_phasor_t sync[3][7];
    for (int g = 0; g < 3; ++g)
        for (int k = 0; k < 7; ++k)
            sync[g][k] = ft8_tone(bb, len, pos + 20 * (36 * g + k), kFT8_Costas_pattern[k]);
    memcpy(state->sync, sync, sizeof(sync));
    memcpy(state->tones, tones, sizeof(tones));
    state->frequency_step = f;
    state->pos = pos;
    return true;
}

// For each possible carrier phase, the neighboring symbols can independently
// choose their strongest tone projection. A sliding sum over those choices
// estimates the phase support for each of the eight tones of the middle
// symbol. Known Costas tones anchor windows across the three sync groups.
static bool ft8_window_decode(const ftx_waterfall_t *wf, const ft8_refined_t *state,
                              int radius, ftx_message_t *message, ftx_decode_status_t *status)
{
    float maxima[58][8];
    float llr[FTX_LDPC_N];
    for (int k = 0; k < 58; ++k)
        for (int tone = 0; tone < 8; ++tone)
            maxima[k][tone] = -100.f;
    ft8_phasor_t sync[3][7];
    for (int g = 0; g < 3; ++g)
        for (int n = 0; n < 7; ++n) {
            ft8_phasor_t z = state->sync[g][n];
            float gain = 0.65f / sqrtf(1.f + ft8_energy(z));
            sync[g][n] = (ft8_phasor_t){z.re * gain, z.im * gain};
        }
    for (int phase = 0; phase < 16; ++phase) {
        ft8_phasor_t rot = ft8_rotate((ft8_phasor_t){1.f, 0.f}, phase * 2);
        float prefix[80] = {0};
        for (int k = 0; k < 79; ++k) {
            int n = k % 36;
            float best = -2.f;
            if (n < 7) {
                ft8_phasor_t z = sync[k / 36][n];
                best = z.re * rot.re + z.im * rot.im;
            } else {
                int data = k - (k < 36 ? 7 : 14);
                for (int tone = 0; tone < 8; ++tone) {
                    ft8_phasor_t z = state->tones[data][tone];
                    float projection = z.re * rot.re + z.im * rot.im;
                    if (projection > best) best = projection;
                }
            }
            prefix[k + 1] = prefix[k] + best;
        }
        for (int data = 0; data < 58; ++data) {
            int k = data + (data < 29 ? 7 : 14);
            float other = prefix[k + radius + 1] - prefix[k - radius] - (prefix[k + 1] - prefix[k]);
            for (int tone = 0; tone < 8; ++tone) {
                ft8_phasor_t z = state->tones[data][tone];
                float score = other + z.re * rot.re + z.im * rot.im;
                if (score > maxima[data][tone]) maxima[data][tone] = score;
            }
        }
    }
    for (int k = 0; k < 58; ++k) ft8_bit_metrics(maxima[k], llr + 3 * k);
    return ft8_decode_soft(wf, llr, message, status);
}

bool ft8_decode_coherent_pass(const ftx_waterfall_t *wf, const ftx_candidate_t *candidate, ft8_refined_t *state,
                              unsigned symbols, const ft8_call_history_t *history, bool *assisted,
                              ftx_message_t *message, ftx_decode_status_t *status)
{
    bool tracked = symbols == 4;
    bool ok;
    if (symbols >= 5)
        ok = ft8_window_decode(wf, state, symbols == 5 ? 1 : 3, message, status);
    else if (tracked)
        ok = ft8_track_phase(wf, state, state->tones, history, candidate, assisted, message, status);
    else
        ok = ft8_block_decode(wf, state->tones, symbols, history, candidate, assisted, message, status);
    if (ok) {
        status->phase_tracked = tracked;
        status->freq = state->frequency_step * (6.25f / 32);
        status->time = state->pos / 125.f;
    }
    return ok;
}

static const int16_t ft8_sin1024[1024] = {
// round(32767 * sin(2 * pi * i / 1024)), i = 0..1023.
#include "ft8_osc.inc"
};

// Integrated tail of the BT=2 Gaussian shaping pulse, in 1/65536 cycles
// per tone step. For u = i/960 and a = 2*pi*sqrt(2/ln(2)), each entry is
// round(65536 * (exp(-(a*u)^2)/(2*a*sqrt(pi)) - u*erfc(a*u)/2)).
static const uint16_t ft8_phase_tail[480] = {
#include "ft8_gaussian_phase.inc"
};

static int ft8_transition(const int tones[FT8_NN], int half_symbol)
{
    int k = half_symbol / 2;
    if (half_symbol & 1)
        return k + 1 < FT8_NN ? tones[k + 1] - tones[k] : 0;
    return k > 0 ? tones[k] - tones[k - 1] : 0;
}

static unsigned ft8_shaped_phase(uint32_t phase, int delta, int half_symbol, int sample)
{
    int offset = half_symbol & 1 ? 479 - sample : sample;
    return (phase + ((uint32_t)(delta * ft8_phase_tail[offset]) << 16)) >> 22;
}

// Read each contiguous section of external PCM in a burst. Samples outside
// the capture window have zero amplitude and still advance the oscillator.
static void ft8_load_audio(int16_t *dst, const uint8_t *audio, int pos, int count, int length)
{
    if (pos >= 0 && pos + count <= length) {
        memcpy(dst, audio + 2 * pos, count * sizeof(*dst));
        return;
    }
    memset(dst, 0, count * sizeof(*dst));
    int first = pos < 0 ? -pos : 0;
    int end = length - pos < count ? length - pos : count;
    if (first < end)
        memcpy(dst + first, audio + 2 * (pos + first), (end - first) * sizeof(*dst));
}

void ft8_subtract(uint8_t *audio, int length, const ftx_candidate_t *c, const uint8_t *word)
{
    int tones[FT8_NN];
    for (int k = 0; k < FT8_NN; ++k)
        tones[k] = ft8_word_tone(word, k);
    int base = 2 * c->freq_offset + c->freq_sub;
    int coarse = 960 * c->time_offset + 480 * c->time_sub;
    // Refine timing from alternate symbols of the verified 79-tone waveform. A
    // sliding 16-block rectangular filter avoids a separate mix per delay.
    float scores[13] = {0};
    ft8_phasor_t phase_change[13] = {0};
    for (int k = 0; k < 79; k += 2) {
        uint32_t step = (uint32_t)((uint64_t)(base + 2 * tones[k]) * (1ull << 32) / 1920);
        uint32_t phase = 0;
        float re[29] = {0}, im[29] = {0};
        for (int b = 0; b < 28; b++) {
            float x = 0, y = 0;
            int pos = coarse + 960 * k - 360 + 60 * b;
            int16_t block[60];
            ft8_load_audio(block, audio, pos, 60, length);
            for (int j = 0; j < 60; j += 2, phase += 2 * step) {
                int16_t a = block[j];
                x += (float)a * ft8_sin1024[((phase >> 22) + 256) & 1023];
                y += (float)a * ft8_sin1024[phase >> 22];
            }
            re[b + 1] = re[b] + x;
            im[b + 1] = im[b] + y;
        }
        for (int t = 0; t < 13; t++) {
            float x = re[t + 16] - re[t], y = im[t + 16] - im[t];
            scores[t] += sqrtf(x * x + y * y);
            // Correlate adjacent 80 ms halves of the same known tone. Its
            // unknown phase cancels, so different symbols can be accumulated.
            float ar = re[t + 8] - re[t], ai = im[t + 8] - im[t];
            float br = re[t + 16] - re[t + 8], bi = im[t + 16] - im[t + 8];
            phase_change[t].re += ar * br + ai * bi;
            phase_change[t].im += ai * br - ar * bi;
        }
    }
    int best = 0;
    for (int t = 1; t < 13; t++)
        if (scores[t] > scores[best])
            best = t;
    int start = coarse - 360 + 60 * best;
    // Convert the measured phase advance to oscillator counts per sample.
    // Outside +/- pi/2 the estimate is more than one 3.125 Hz search
    // interval away. Keep the candidate frequency in that case.
    float angle = atan2f(phase_change[best].im, phase_change[best].re);
    int32_t correction = 0;
    if (fabsf(angle) <= 1.57f)
        correction = (int32_t)(angle * (4294967296.f / (6.28318530718f * 480.f)));
    // Fit one half-symbol ahead so the amplitude interpolation can use
    // both neighbors. Keep the two original PCM slices in SRAM until use.
    int16_t blocks[2][480];
    ft8_phasor_t previous = {0}, current = {0};
    uint32_t fit_phase = 0, render_phase = 0;
    for (int h = 0; h <= 158; ++h) {
        ft8_phasor_t next = current;
        if (h < 158) {
            uint32_t step = (uint32_t)((uint64_t)(base + 2 * tones[h / 2]) * (1ull << 32) / 1920);
            step += (uint32_t)correction;
            int delta = ft8_transition(tones, h);
            int16_t *block = blocks[h & 1];
            ft8_load_audio(block, audio, start + 480 * h, 480, length);
            float x = 0, y = 0;
            for (int j = 0; j < 480; ++j, fit_phase += step) {
                unsigned ph = ft8_shaped_phase(fit_phase, delta, h, j);
                x += (float)block[j] * ft8_sin1024[(ph + 256) & 1023];
                y += (float)block[j] * ft8_sin1024[ph];
            }
            next.re = x * (2.f / (480.f * 32768.f * 32768.f));
            next.im = y * (2.f / (480.f * 32768.f * 32768.f));
        }
        if (h > 0) {
            int completed = h - 1;
            uint32_t step = (uint32_t)((uint64_t)(base + 2 * tones[completed / 2]) * (1ull << 32) / 1920);
            step += (uint32_t)correction;
            int pos = start + 480 * completed;
            int delta = ft8_transition(tones, completed);
            int first = pos < 0 ? -pos : 0;
            int end = length - pos < 480 ? length - pos : 480;
            int16_t *block = blocks[completed & 1];
            for (int half = 0; half < 2; ++half) {
                ft8_phasor_t p = half || !completed ? current : previous;
                ft8_phasor_t q = half ? next : current;
                float dx = (q.re - p.re) / 480, dy = (q.im - p.im) / 480;
                float x = half ? p.re : .5f * (p.re + q.re);
                float y = half ? p.im : .5f * (p.im + q.im);
                for (int j = 0; j < 240; ++j, render_phase += step, x += dx, y += dy) {
                    int offset = 240 * half + j;
                    if (offset < first || offset >= end) continue;
                    unsigned ph = ft8_shaped_phase(render_phase, delta, completed, offset);
                    float residual = block[offset] - x * ft8_sin1024[(ph + 256) & 1023]
                                                   - y * ft8_sin1024[ph];
                    block[offset] = (int16_t)(residual > 32767 ? 32767 : residual < -32768 ? -32768 : residual);
                }
            }
            if (first < end)
                memcpy(audio + 2 * (pos + first), block + first, (end - first) * sizeof(*block));
        }
        previous = current;
        current = next;
    }
}
