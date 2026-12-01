#include "coherent.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    float r, i;
} phasor_t;
static const float cosine[16] = {1,           .92387953f,  .70710678f, .38268343f,  0,           -.38268343f,
                                 -.70710678f, -.92387953f, -1,         -.92387953f, -.70710678f, -.38268343f,
                                 0,           .38268343f,  .70710678f, .92387953f};
static float energy(phasor_t v) { return v.r * v.r + v.i * v.i; }

static phasor_t tone_at(const ft8_baseband_t *bb, int pos, int tone)
{
    float r = 0, i = 0;
    for (int k = 0; k < 16; ++k) {
        int ph = (k * (1 - tone)) & 15;
        float a = cosine[ph], b = cosine[(ph + 12) & 15];
        r += bb[pos + k].re * a - bb[pos + k].im * b;
        i += bb[pos + k].im * a + bb[pos + k].re * b;
    }
    return (phasor_t){r, i};
}

// The FT2 waveform runs at twice the FT4 symbol rate. Use sixteen complex
// samples per symbol in both cases so the timing and phase searches are shared.
bool ft4_fine_decode(const ftx_waterfall_t *wf, const ftx_candidate_t *c, const int8_t *audio,
                     const uint16_t *scales, int symbol, ft8_baseband_t *bb, ftx_message_t *msg,
                     ftx_decode_status_t *status)
{
    enum { BLOCKS = 108, SPS = 16 };
    int hop = symbol / SPS, start = symbol * (c->time_offset - 1) + symbol / 2 * c->time_sub;
    int length = wf->num_blocks * symbol;
    float phase_step = -6.28318530718f * (1.f + c->freq_offset + .5f * c->freq_sub) / symbol;
    float cw[18], sw[18];
    for (int j = 0; j < hop; ++j) {
        cw[j] = cosf(j * phase_step) / hop;
        sw[j] = sinf(j * phase_step) / hop;
    }
    float a = cosf(hop * phase_step), b = sinf(hop * phase_step), x = 1, y = 0;
    for (int n = 0; n < BLOCKS * SPS; ++n) {
        float r = 0, i = 0;
        int pos = start + n * hop;
        if (pos >= 0 && pos + hop <= length)
            for (int j = 0; j < hop; ++j) {
                r += audio[pos + j] * cw[j];
                i += audio[pos + j] * sw[j];
            }
        float gain = (pos >= 0 && pos + hop <= length) ? scales[pos / (symbol / 2)] / 127.f : 0;
        bb[n] = (ft8_baseband_t){(int16_t)((r * x - i * y) * gain), (int16_t)((r * y + i * x) * gain)};
        float next = x * a - y * b;
        y = x * b + y * a;
        x = next;
    }
    int delay = 16, df = 0;
    float best = 0;
    for (int t = 8; t <= 24; t += 2) {
        phasor_t sync[4][4];
        for (int g = 0; g < 4; ++g)
            for (int j = 0; j < 4; ++j)
                sync[g][j] = tone_at(bb, t + 16 * (1 + 33 * g + j), kFT4_Costas_pattern[g][j]);
        for (int f = -5; f <= 5; ++f) {
            float score = 0;
            for (int g = 0; g < 4; ++g) {
                phasor_t sum = {0, 0};
                for (int j = 0; j < 4; ++j) {
                    int ph = (-f * j) & 15;
                    float a = cosine[ph], b = cosine[(ph + 12) & 15];
                    sum.r += sync[g][j].r * a - sync[g][j].i * b;
                    sum.i += sync[g][j].r * b + sync[g][j].i * a;
                }
                score += sqrtf(energy(sum));
            }
            if (score > best) {
                best = score;
                df = f;
                delay = t;
            }
        }
    }
    phase_step = -6.28318530718f * df / (16 * 16);
    a = cosf(phase_step);
    b = sinf(phase_step);
    x = 1;
    y = 0;
    for (int n = 0; n < BLOCKS * SPS; ++n) {
        float r = bb[n].re, i = bb[n].im;
        bb[n] = (ft8_baseband_t){(int16_t)(r * x - i * y), (int16_t)(r * y + i * x)};
        float next = x * a - y * b;
        y = x * b + y * a;
        x = next;
    }
    phasor_t tones[87][4], pilot[105] = {{0}};
    for (int k = 1; k <= 103; ++k) {
        int relative = k - 1, group = relative / 33, j = relative % 33;
        if (j < 4) {
            phasor_t p = tone_at(bb, delay + 16 * k, kFT4_Costas_pattern[group][j]);
            float gain = 1.6f / sqrtf(1 + energy(p));
            pilot[k] = (phasor_t){p.r * gain, p.i * gain};
            continue;
        }
        int data = group * 29 + j - 4;
        float total = 1;
        for (int tone = 0; tone < 4; ++tone) {
            tones[data][tone] = tone_at(bb, delay + 16 * k, kFT4_Gray_map[tone]);
            total += energy(tones[data][tone]);
        }
        float gain = 1.f / sqrtf(total);
        phasor_t sum = {0, 0};
        for (int tone = 0; tone < 4; ++tone) {
            phasor_t *p = &tones[data][tone];
            p->r *= gain;
            p->i *= gain;
            float w = energy(*p);
            sum.r += p->r * w * w;
            sum.i += p->i * w * w;
        }
        gain = 1.f / sqrtf(.015f + energy(sum));
        pilot[k] = (phasor_t){sum.r * gain, sum.i * gain};
    }
    for (int pass = 0; pass < 2; ++pass) {
        float soft[FTX_LDPC_N];
        for (int n = 0; n < 87; ++n) {
            int k = n + 5 + 4 * (n / 29);
            phasor_t ref = {0, 0};
            if (pass)
                for (int j = -7; j <= 7; ++j) {
                    if (!j || k + j < 1 || k + j > 103)
                        continue;
                    float w = (8 - abs(j)) / 8.f;
                    ref.r += w * pilot[k + j].r;
                    ref.i += w * pilot[k + j].i;
                }
            float gain = 1.f / sqrtf(1 + energy(ref));
            float metrics[4];
            for (int j = 0; j < 4; ++j) {
                phasor_t v = tones[n][j];
                metrics[j] = (pass ? .3f : 1.f) * sqrtf(energy(v)) + gain * (ref.r * v.r + ref.i * v.i);
            }
            soft[2 * n] = fmaxf(metrics[2], metrics[3]) - fmaxf(metrics[0], metrics[1]);
            soft[2 * n + 1] = fmaxf(metrics[1], metrics[3]) - fmaxf(metrics[0], metrics[2]);
        }
        if (!ft8_decode_soft(wf, soft, msg, status))
            continue;
        // Test the carrier phase of the decoded data tones over adjacent
        // symbol pairs. Restrict comparisons to the same data segment.
        phasor_t corr = {0, 0}, last = {0, 0};
        float tone_fraction = 0;
        for (int n = 0; n < 87; ++n) {
            int pair = (status->codeword[n / 4] >> (6 - 2 * (n % 4))) & 3;
            phasor_t p = tones[n][pair];
            float total = 0;
            for (int j = 0; j < 4; ++j) total += energy(tones[n][j]);
            tone_fraction += energy(p) / (total + 1.e-6f);
            float g = 1.f / sqrtf(.001f + energy(p));
            p.r *= g;
            p.i *= g;
            if (n % 29) {
                corr.r += last.r * p.r + last.i * p.i;
                corr.i += last.r * p.i - last.i * p.r;
            }
            last = p;
        }
        float agreement[3] = {0}, confidence[3] = {0};
        for (int n = 0; n < 87; ++n) {
            int pair = (status->codeword[n / 4] >> (6 - 2 * (n % 4))) & 3;
            for (int bit = 0; bit < 2; ++bit) {
                float evidence = soft[2 * n + bit];
                agreement[n / 29] += (pair & (2 >> bit)) ? evidence : -evidence;
                confidence[n / 29] += fabsf(evidence);
            }
        }
        bool credible = true;
        for (int j = 0; j < 3; ++j)
            if (agreement[j] < .24f * confidence[j])
                credible = false;
        if (!credible || tone_fraction < 87 * .38f || energy(corr) < (84 * .27f) * (84 * .27f))
            continue;
        status->freq = df * (6000.f / symbol) / 16;
        return true;
    }
    return false;
}
