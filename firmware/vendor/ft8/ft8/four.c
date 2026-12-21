#include "coherent.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

typedef struct
{
    float r, i;
} phasor_t;
static const float cosine[16] = {1,           .92387953f,  .70710678f, .38268343f,  0,           -.38268343f,
                                 -.70710678f, -.92387953f, -1,         -.92387953f, -.70710678f, -.38268343f,
                                 0,           .38268343f,  .70710678f, .92387953f};
static float energy(phasor_t v) { return v.r * v.r + v.i * v.i; }

static phasor_t tone_at(const ft8_baseband_t *bb, int pos, int tone)
{
    float r = 0, i = 0;
    for (int k = 0; k < 16; ++k)
    {
        int ph = (k * (1 - tone)) & 15;
        float a = cosine[ph], b = cosine[(ph + 12) & 15];
        r += bb[pos + k].re * a - bb[pos + k].im * b;
        i += bb[pos + k].im * a + bb[pos + k].re * b;
    }
    return (phasor_t){r, i};
}

// A 16-sample tone spans an integer number of cycles. Advance the
// projection by one sample for the timing sweep (at most 16 shifts).
static inline phasor_t slide_tone(phasor_t v, const ft8_baseband_t *p, int tone)
{
    int step = tone - 1;
    float a = cosine[step & 15], b = cosine[(step + 12) & 15];
    float r = v.r + (p[15].re - p[-1].re);
    float i = v.i + (p[15].im - p[-1].im);
    return (phasor_t){r * a - i * b, r * b + i * a};
}

// Q15 oscillator. At most 72 signed 8-bit samples contribute to a sum,
// so even a full-scale carrier cannot overflow a 32-bit accumulator.
typedef struct
{
    int16_t re[72], im[72];
    float ca, sa;
} mixer_t;

#if defined(__ARM_FEATURE_DSP) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
#define FT4_PACKED_MIXER 1
#endif

static void mixer_init(mixer_t *m, int bin, int hop)
{
    float angle = -6.28318530718f * (.5f * bin + 1) / 576;
    for (int j = 0; j < hop; ++j)
    {
        int k = j;
#ifdef FT4_PACKED_MIXER
        // SXTB16 extracts bytes 0,2 and 1,3. Arrange the oscillator
        // once per candidate in that order for both 36- and 72-sample hops.
        if ((j & 3) == 1) ++k;
        if ((j & 3) == 2) --k;
#endif
        m->re[k] = (int16_t)(32767.f * cosf(j * angle));
        m->im[k] = (int16_t)(32767.f * sinf(j * angle));
    }
    m->ca = cosf(hop * angle);
    m->sa = sinf(hop * angle);
}

static void mix_four(const ftx_candidate_t *c, const int8_t *pcm, const uint16_t *scale, int length,
                     ft8_baseband_t *bb, int start, int count, int hop)
{
    mixer_t m;
    mixer_init(&m, 2 * c->freq_offset + c->freq_sub, hop);
    // The local USB stream can have an RMS level of only a few ADC
    // counts. Use a single gain for the whole candidate before storing
    // integer I/Q. Changes in gain across symbols would bias the fit.
    int peak = 1;
    for (int j = 0; j < length / 288; ++j)
        if (scale[j] > peak) peak = scale[j];
    float boost = 1;
    while (peak < 8192) {
        peak *= 2;
        boost *= 2;
    }
    float x = 1, y = 0;
    for (int n = 0; n < count; ++n)
    {
        int pos = start + n * hop;
        int32_t r = 0, i = 0;
        if (pos >= 0 && pos + hop <= length)
        {
#ifdef FT4_PACKED_MIXER
            for (int j = 0; j < hop; j += 4)
            {
                uint32_t samples, even, odd, a[2], b[2];
                memcpy(&samples, pcm + pos + j, sizeof(samples));
                memcpy(a, m.re + j, sizeof(a));
                memcpy(b, m.im + j, sizeof(b));
                __asm__("sxtb16 %0,%1" : "=r"(even) : "r"(samples));
                __asm__("sxtb16 %0,%1,ror #8" : "=r"(odd) : "r"(samples));
                __asm__("smlad %0,%1,%2,%0" : "+r"(r) : "r"(even), "r"(a[0]));
                __asm__("smlad %0,%1,%2,%0" : "+r"(i) : "r"(even), "r"(b[0]));
                __asm__("smlad %0,%1,%2,%0" : "+r"(r) : "r"(odd), "r"(a[1]));
                __asm__("smlad %0,%1,%2,%0" : "+r"(i) : "r"(odd), "r"(b[1]));
            }
#else
            for (int j = 0; j < hop; j += 2)
            {
                r += pcm[pos + j] * m.re[j] + pcm[pos + j + 1] * m.re[j + 1];
                i += pcm[pos + j] * m.im[j] + pcm[pos + j + 1] * m.im[j + 1];
            }
#endif
            float gain = boost * scale[pos / 288] / (127.f * 32767 * hop);
            bb[n] = (ft8_baseband_t){(r * x - i * y) * gain, (i * x + r * y) * gain};
        }
        else
            bb[n] = (ft8_baseband_t){0, 0};
        float next = x * m.ca - y * m.sa;
        y = y * m.ca + x * m.sa;
        x = next;
    }
}

static void downmix(const ftx_candidate_t *c, const int8_t *audio, const uint16_t *scales, int symbol,
                    int length, ft8_baseband_t *bb)
{
    enum
    {
        BLOCKS = 108,
        SPS = 16
    };
    int hop = symbol / SPS, start = symbol * (c->time_offset - 1) + symbol / 2 * c->time_sub;
    if (symbol == 576)
    {
        mix_four(c, audio, scales, length, bb, start, BLOCKS * SPS, hop);
        return;
    }
    float phase_step = -6.28318530718f * (1.f + c->freq_offset + .5f * c->freq_sub) / symbol;
    float cw[18], sw[18];
    for (int j = 0; j < hop; ++j)
    {
        cw[j] = cosf(j * phase_step) / hop;
        sw[j] = sinf(j * phase_step) / hop;
    }
    float a = cosf(hop * phase_step), b = sinf(hop * phase_step), x = 1, y = 0;
    for (int n = 0; n < BLOCKS * SPS; ++n)
    {
        float r = 0, i = 0;
        int pos = start + n * hop;
        if (pos >= 0 && pos + hop <= length)
            for (int j = 0; j < hop; ++j)
            {
                r += audio[pos + j] * cw[j];
                i += audio[pos + j] * sw[j];
            }
        float gain = (pos >= 0 && pos + hop <= length) ? scales[pos / (symbol / 2)] / 127.f : 0;
        bb[n] = (ft8_baseband_t){(int16_t)((r * x - i * y) * gain), (int16_t)((r * y + i * x) * gain)};
        float next = x * a - y * b;
        y = x * b + y * a;
        x = next;
    }
}

static phasor_t correlate(phasor_t a, phasor_t b)
{
    return (phasor_t){a.r * b.r + a.i * b.i, a.i * b.r - a.r * b.i};
}

// A continuous-phase integer FSK symbol contributes a whole number of
// cycles. Fit the small carrier error to the phase change between symbols.
static float phase_slope(const phasor_t *v, int lag, float prior)
{
    phasor_t sum = {0, 0};
    for (int k = 1 + lag; k <= 103; ++k)
    {
        phasor_t d = correlate(v[k], v[k - lag]);
        sum.r += d.r;
        sum.i += d.i;
    }
    phasor_t d = correlate(sum, (phasor_t){cosf(prior * lag), sinf(prior * lag)});
    return prior + atan2f(d.i, d.r) / lag;
}

// Integrated Gaussian transition (BT=1), in cycles per tone step. Only
// half a symbol is needed by symmetry. Tabulated every 8 samples at 12 kHz.
static const float rounding[37] = {
    0.0528619194f,   0.0462075997f,   0.0401303567f,   0.034620775f,    0.0296635026f,   0.025237742f,
    0.0213178995f,   0.0178743621f,   0.014874359f,    0.0122828695f,   0.0100635343f,   0.00817953255f,
    0.00659439082f,  0.0052726978f,   0.00418070507f,  0.00328680312f,  0.00256186906f,  0.00197948965f,
    0.00151606881f,  0.00115083347f,  0.000865754169f, 0.000645398406f, 0.000476734907f, 0.000348905796f,
    0.000252982055f, 0.000181715226f, 0.000129295771f, 9.11258346e-05f, 6.36117147e-05f, 4.3979124e-05f,
    3.0112491e-05f,  2.0418101e-05f,  1.37098151e-05f, 9.11539534e-06f, 6.00106244e-06f, 3.91175371e-06f,
    2.52457606e-06f,
};

typedef struct
{
    int start;
    float carrier;
    uint8_t tones[FT4_NN];
} ft4_signal_t;

static bool fit_signal(const int8_t *pcm, const uint16_t *scale, int blocks, const ftx_candidate_t *peak,
                       const uint8_t *word, ft8_baseband_t *bb, ft4_signal_t *signal)
{
    uint8_t local[FT4_NN];
    uint8_t *tones = signal ? signal->tones : local;
    tones[0] = tones[104] = 0;
    for (int g = 0; g < 4; ++g)
        memcpy(tones + 1 + 33 * g, kFT4_Costas_pattern[g], 4);
    for (int n = 0; n < 87; ++n)
        tones[5 + n + 4 * (n / 29)] = kFT4_Gray_map[(word[n / 4] >> (6 - 2 * (n % 4))) & 3];

    downmix(peak, pcm, scale, 576, blocks * 576, bb);
    phasor_t fitted[104], trial[104];
    int delay = 16;
    float best = 0;
    for (int t = 9; t <= 23; ++t)
    {
        float score = 0;
        for (int k = 1; k <= 103; ++k)
        {
            int pos = t + 16 * k;
            trial[k] = t == 9 ? tone_at(bb, pos, tones[k])
                              : slide_tone(trial[k], bb + pos, tones[k]);
            score += sqrtf(energy(trial[k]));
        }
        if (score > best)
        {
            delay = t;
            best = score;
        }
    }
    if (best == 0) return false;
    // Recompute the winning projection directly so roundoff from the
    // sliding search does not propagate through successive cancellations.
    for (int k = 1; k <= 103; ++k)
        fitted[k] = tone_at(bb, delay + 16 * k, tones[k]);
    float slope = phase_slope(fitted, 1, 0);
    slope = phase_slope(fitted, 4, slope);
    slope = phase_slope(fitted, 12, slope);
    if (fabsf(slope) > 2.8f) return false;
    // Reject a chance CRC match unless adjacent symbols also support
    // a consistent phase change. Refit after subtracting stronger stations.
    if (!signal)
    {
        float re = 0, im = 0, norm = 1;
        for (int k = 2; k <= 103; ++k)
        {
            phasor_t d = correlate(fitted[k], fitted[k - 1]);
            re += d.r;
            im += d.i;
            norm += sqrtf(energy(d));
        }
        return re * re + im * im >= .04f * norm * norm;
    }
    signal->start = (2 * peak->time_offset + peak->time_sub) * 288 + 36 * (delay - 16);
    signal->carrier = peak->freq_offset + .5f * peak->freq_sub + slope / 6.28318530718f;

    return true;
}

bool ft4_verify(const int8_t *pcm, const uint16_t *scale, int blocks, const ftx_candidate_t *peak,
                const uint8_t *word, ft8_baseband_t *bb)
{
    return fit_signal(pcm, scale, blocks, peak, word, bb, NULL);
}

void ft4_subtract(int8_t *pcm, const uint16_t *scale, int blocks, const ftx_candidate_t *peak,
                  const uint8_t *word, ft8_baseband_t *bb)
{
    ft4_signal_t fit;
    if (!fit_signal(pcm, scale, blocks, peak, word, bb, &fit)) return;
    const uint8_t *tones = fit.tones;
    int start = fit.start;
    float carrier = fit.carrier;
    phasor_t fitted[104];
    // Project the original real samples on the regenerated GFSK waveform.
    // Reuse the downmix buffer for the oscillator and transition tables.
    ft8_baseband_t *osc = bb;
    float x = 1, y = 0;
    for (int i = 0; i < 512; ++i)
    {
        osc[i] = (ft8_baseband_t){x * 32767, y * 32767};
        float next = x * .99992470f - y * .012271538f;
        y = y * .99992470f + x * .012271538f;
        x = next;
    }
    uint32_t bend[288];
    for (int i = 0; i < 288; ++i)
    {
        float a = rounding[i / 8], b = rounding[i / 8 + 1];
        bend[i] = (uint32_t)((a + (b - a) * ((i % 8 + .5f) * .125f)) * 4294967296.f);
    }
    for (int pass = 0; pass < 2; ++pass)
    {
        uint32_t phase = 0;
        for (int k = 1; k <= 103; ++k)
        {
            uint32_t step = (uint32_t)(int32_t)((carrier + tones[k]) * (4294967296.f / 576));
            phasor_t sum = {0, 0};
            int first = k > 3 ? k - 2 : 1, last = k < 101 ? k + 2 : 103;
            if (pass)
            {
                for (int j = first; j <= last; ++j)
                {
                    sum.r += fitted[j].r;
                    sum.i += fitted[j].i;
                }
                float gain = 2.f / (576.f * (last - first + 1) * 32767.f * 32767.f);
                sum.r *= gain;
                sum.i *= gain;
            }
            for (int half = 0; half < 2; ++half)
            {
                int jump = half ? tones[k + 1] - tones[k] : tones[k] - tones[k - 1];
                int pos = start + 576 * k + 288 * half;
                for (int j = 0; j < 288; ++j, ++pos, phase += step)
                {
                    if ((unsigned)pos >= (unsigned)(blocks * 576)) continue;
                    unsigned idx = (phase + jump * bend[half ? 287 - j : j]) >> 23;
                    float a = osc[idx].re, b = osc[idx].im;
                    float g = scale[pos / 288];
                    if (!pass)
                    {
                        float value = pcm[pos] * g;
                        sum.r += a * value;
                        sum.i += b * value;
                    }
                    else if (g > 0)
                    {
                        float residual = pcm[pos] - (sum.r * a + sum.i * b) / g;
                        pcm[pos] = (int8_t)fmaxf(-127, fminf(127, roundf(residual)));
                    }
                }
            }
            if (!pass) fitted[k] = sum;
        }
    }
}

// Look for raised, approximately four-tone-wide regions in the average
// spectrum. This path can find a weak station even if no individual sync
// cell reaches the ordinary waterfall search's cutoff.
int ft4_bands(const ftx_waterfall_t *wf, ftx_candidate_t *out, int capacity)
{
    enum
    {
        BINS = 288
    };
    float spectrum[BINS] = {0}, strength[BINS] = {0};
    for (int h = 48; h < 248; h += 2)
    {
        const uint8_t *row = wf->mag + h * BINS;
        for (int i = 0; i < BINS; ++i)
            spectrum[i] += wf->amplitude[row[(i >> 1) + (i & 1) * 144]];
    }
    for (int i = 0; i <= BINS - 7; ++i)
    {
        float avg = 0, noise = 1;
        int n = 0;
        for (int j = 0; j < 7; ++j)
            avg += spectrum[i + j];
        for (int j = 6; j <= 23; ++j)
        {
            if (i >= j)
            {
                noise += spectrum[i - j];
                ++n;
            }
            if (i + 6 + j < BINS)
            {
                noise += spectrum[i + 6 + j];
                ++n;
            }
        }
        strength[i] = avg * n / (7 * noise);
    }
    int count = 0;
    for (int i = 1; i <= BINS - 7; ++i)
    {
        if (strength[i] < 1.025f || strength[i] < strength[i - 1] || strength[i] <= strength[i + 1]) continue;
        int j = count;
        while (j && strength[i] > strength[2 * out[j - 1].freq_offset + out[j - 1].freq_sub])
        {
            if (j < capacity) out[j] = out[j - 1];
            --j;
        }
        if (j < capacity)
        {
            out[j] = (ftx_candidate_t){.freq_offset = i / 2, .freq_sub = i & 1, .time_offset = 31};
            if (count < capacity) ++count;
        }
    }
    return count;
}

// Correlate all four sync words across time, coherently within each word.
// Eight samples per symbol suffice for coarse acquisition. A half-tone
// frequency offset turns the symbol phases by pi, hence the four DFT bins.
bool ft4_acquire(ftx_candidate_t *c, const int8_t *pcm, const uint16_t *scale, ft8_baseband_t *bb)
{
    mix_four(c, pcm, scale, 150 * 576, bb, 0, 1200, 72);
    float best = 0;
    int pos = 0, df = 0;
    phasor_t sync[4][4];
    for (int t = 84; t <= 368; ++t)
    {
        float power[4] = {0};
        for (int g = 0; g < 4; ++g)
        {
            phasor_t *v = sync[g];
            for (int j = 0; j < 4; ++j)
            {
                int tone = kFT4_Costas_pattern[g][j];
                const ft8_baseband_t *p = bb + t + (1 + g * 33 + j) * 8;
                // Slide the eight-sample DFT one sample. The outgoing
                // and incoming samples have identical phase modulo 2*pi.
                // Restart every 32 steps to bound accumulated roundoff.
                int step = 1 - tone;
                if ((t - 84) % 32 == 0)
                {
                    float r = 0, i = 0;
                    for (int k = 0; k < 8; ++k)
                    {
                        int ph = ((2 * k + 1) * step) & 15;
                        float a = cosine[ph], b = cosine[(ph + 12) & 15];
                        r += a * p[k].re - b * p[k].im;
                        i += b * p[k].re + a * p[k].im;
                    }
                    v[j] = (phasor_t){r, i};
                }
                else
                {
                    float dr = p[7].re - p[-1].re, di = p[7].im - p[-1].im;
                    float a = cosine[(-2 * step) & 15], b = cosine[(12 - 2 * step) & 15];
                    float x = cosine[(-step) & 15], y = cosine[(12 - step) & 15];
                    float r = v[j].r, i = v[j].i;
                    v[j] = (phasor_t){a * r - b * i + x * dr - y * di,
                                      b * r + a * i + y * dr + x * di};
                }
            }
            float a = v[0].r + v[2].r, b = v[0].i + v[2].i;
            float u = v[1].r + v[3].r, w = v[1].i + v[3].i;
            power[0] += sqrtf(energy((phasor_t){a + u, b + w}));
            power[2] += sqrtf(energy((phasor_t){a - u, b - w}));
            a = v[0].r - v[2].r;
            b = v[0].i - v[2].i;
            u = v[1].r - v[3].r;
            w = v[1].i - v[3].i;
            power[1] += sqrtf(energy((phasor_t){a + w, b - u}));
            power[3] += sqrtf(energy((phasor_t){a - w, b + u}));
        }
        for (int j = 0; j < 4; ++j)
        {
            if (power[j] > best)
            {
                best = power[j];
                pos = t;
                df = j == 3 ? -1 : j;
            }
        }
    }
    if (best == 0) return false;
    int half = (pos + 2) / 4;
    c->time_offset = half / 2;
    c->time_sub = half & 1;
    c->score = 10;
    if (df == 2 && 2 * c->freq_offset + c->freq_sub < 281)
    {
        c->freq_offset += c->freq_sub;
        c->freq_sub ^= 1;
    }
    return true;
}

// Max-log likelihood over a short window of continuous-phase symbols.
// For each trial carrier phase the best neighbouring symbol is independent.
// Maintain a rolling sum rather than enumerating 4^window tone sequences.
static void coherent_metrics(phasor_t tones[87][4], phasor_t pilot[105], float soft[], int radius)
{
    float metric[87][4];
    for (int p = 0; p < 16; ++p)
    {
        float a = cosine[p], b = cosine[(p + 12) & 15];
        float support[105] = {0};
        for (int k = 1; k <= 103; ++k)
        {
            int j = (k - 1) % 33;
            if (j < 4)
            {
                support[k] = pilot[k].r * a + pilot[k].i * b;
            }
            else
            {
                const phasor_t *v = tones[29 * ((k - 1) / 33) + j - 4];
                float best = -2;
                for (int m = 0; m < 4; ++m)
                    best = fmaxf(best, v[m].r * a + v[m].i * b);
                support[k] = best;
            }
        }
        float total = 0;
        for (int k = 1; k <= radius; ++k)
            total += support[k];
        for (int k = 1; k <= 103; ++k)
        {
            if (k + radius <= 103) total += support[k + radius];
            if (k > radius) total -= support[k - radius - 1];
            if ((k - 1) % 33 < 4) continue;
            int n = k - 5 - 4 * ((k - 1) / 33);
            for (int m = 0; m < 4; ++m)
            {
                phasor_t v = tones[n][m];
                float s = total - support[k] + v.r * a + v.i * b;
                if (!p || metric[n][m] < s) metric[n][m] = s;
            }
        }
    }
    for (int n = 0; n < 87; ++n)
    {
        const float *m = metric[n];
        soft[2 * n] = fmaxf(m[2], m[3]) - fmaxf(m[0], m[1]);
        soft[2 * n + 1] = fmaxf(m[1], m[3]) - fmaxf(m[0], m[2]);
    }
}

// The FT2 waveform runs at twice the FT4 symbol rate. Use sixteen complex
// samples per symbol in both cases so the timing and phase searches are shared.
bool ft4_fine_decode(const ftx_waterfall_t *wf, const ftx_candidate_t *c, const int8_t *audio,
                     const uint16_t *scales, int symbol, ft8_baseband_t *bb, ftx_message_t *msg,
                     ftx_decode_status_t *status, const ft8_call_history_t *calls, bool crowded, bool *assisted)
{
    enum
    {
        BLOCKS = 108,
        SPS = 16
    };
    downmix(c, audio, scales, symbol, wf->num_blocks * symbol, bb);
    bool ft4 = symbol == 576;
    int delay = 16, df = 0, drift = 0;
    float best = 0;
    phasor_t sync[4][4];
    for (int t = 8; t <= 24; t += ft4 ? 1 : 2)
    {
        for (int g = 0; g < 4; ++g)
            for (int j = 0; j < 4; ++j)
            {
                int pos = t + 16 * (1 + 33 * g + j);
                int tone = kFT4_Costas_pattern[g][j];
                sync[g][j] = ft4 && t > 8 ? slide_tone(sync[g][j], bb + pos, tone)
                                          : tone_at(bb, pos, tone);
            }
        float power[4][15];
        for (int f = -7; f <= 7; ++f)
        {
            for (int g = 0; g < 4; ++g)
            {
                phasor_t sum = {0, 0};
                for (int j = 0; j < 4; ++j)
                {
                    int ph = (-f * j) & 15;
                    float a = cosine[ph], b = cosine[(ph + 12) & 15];
                    sum.r += sync[g][j].r * a - sync[g][j].i * b;
                    sum.i += sync[g][j].r * b + sync[g][j].i * a;
                }
                power[g][f + 7] = sqrtf(energy(sum));
            }
        }
        // Try zero drift first, then +/-2.6 and +/-5.2 Hz across the burst.
        for (int d = 0; d < (ft4 ? 5 : 1); ++d)
        {
            int slope = (d & 1) ? (d + 1) / 2 : -d / 2;
            for (int f = -5; f <= 5; ++f)
            {
                float score = power[0][7 + f - slope] + power[1][7 + f - slope / 2] +
                              power[2][7 + f + slope / 2] + power[3][7 + f + slope];
                score *= 1.f - .015f * abs(slope);
                if (score > best)
                {
                    best = score;
                    df = f;
                    delay = t;
                    drift = slope;
                }
            }
        }
    }
    float a, b, x, y, phase_step;
    phase_step = -6.28318530718f * df / (16 * 16);
    a = cosf(phase_step);
    b = sinf(phase_step);
    // Linear frequency change across the 99-symbol pilot baseline.
    float accel = -6.28318530718f * (2 * drift) / (256 * 16 * 99);
    float da = cosf(accel), db = sinf(accel);
    if (drift)
    {
        float initial = phase_step - accel * (delay + 52 * 16);
        a = cosf(initial);
        b = sinf(initial);
    }
    x = 1;
    y = 0;
    for (int n = 0; n < BLOCKS * SPS; ++n)
    {
        float r = bb[n].re, i = bb[n].im;
        bb[n] = (ft8_baseband_t){(int16_t)(r * x - i * y), (int16_t)(r * y + i * x)};
        float next = x * a - y * b;
        y = x * b + y * a;
        x = next;
        if (drift)
        {
            next = a * da - b * db;
            b = b * da + a * db;
            a = next;
            if ((n & 63) == 63)
            {
                float gain = 1.f / sqrtf(a * a + b * b);
                a *= gain;
                b *= gain;
                gain = 1.f / sqrtf(x * x + y * y);
                x *= gain;
                y *= gain;
            }
        }
    }
    float sync_power = 0, sync_total = 1;
    phasor_t tones[87][4], pilot[105] = {{0}};
    // Test the 16 sync symbols before calculating 348 data-tone
    // correlations. A crowded residual contains many unrelated peaks.
    for (int group = 0; group < 4; ++group)
    {
        for (int j = 0; j < 4; ++j)
        {
            int k = 1 + 33 * group + j;
            int tone = kFT4_Costas_pattern[group][j];
            phasor_t p = tone_at(bb, delay + 16 * k, tone);
            if (ft4)
            {
                sync_power += energy(p);
                for (int m = 0; m < 4; ++m)
                    sync_total += energy(m == tone ? p : tone_at(bb, delay + 16 * k, m));
            }
            float gain = 1.6f / sqrtf(1 + energy(p));
            pilot[k] = (phasor_t){p.r * gain, p.i * gain};
        }
    }
    // Only spend extra FEC attempts on marginal sync in sparse slots.
    // History includes calls from this slot that cannot predict replies yet.
    float minimum = calls->count && !crowded ? .30f : .38f;
    if (ft4 && sync_power < minimum * sync_total) return false;
    for (int data = 0; data < 87; ++data)
    {
        int k = data + 5 + 4 * (data / 29);
        float total = 1;
        for (int tone = 0; tone < 4; ++tone)
        {
            tones[data][tone] = tone_at(bb, delay + 16 * k, kFT4_Gray_map[tone]);
            total += energy(tones[data][tone]);
        }
        float gain = 1.f / sqrtf(total);
        phasor_t sum = {0, 0};
        for (int tone = 0; tone < 4; ++tone)
        {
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
    for (int pass = 0; pass < (ft4 ? 4 : 2); ++pass)
    {
        float soft[FTX_LDPC_N];
        if (pass >= 2)
            coherent_metrics(tones, pilot, soft, pass == 2 ? 2 : 5);
        else
            for (int n = 0; n < 87; ++n)
            {
                int k = n + 5 + 4 * (n / 29);
                phasor_t ref = {0, 0};
                if (pass)
                    for (int j = -7; j <= 7; ++j)
                    {
                        if (!j || k + j < 1 || k + j > 103) continue;
                        float w = (8 - abs(j)) / 8.f;
                        ref.r += w * pilot[k + j].r;
                        ref.i += w * pilot[k + j].i;
                    }
                float gain = 1.f / sqrtf(1 + energy(ref));
                float metrics[4];
                for (int j = 0; j < 4; ++j)
                {
                    phasor_t v = tones[n][j];
                    metrics[j] = (pass ? .3f : 1.f) * sqrtf(energy(v)) + gain * (ref.r * v.r + ref.i * v.i);
                }
                soft[2 * n] = fmaxf(metrics[2], metrics[3]) - fmaxf(metrics[0], metrics[1]);
                soft[2 * n + 1] = fmaxf(metrics[1], metrics[3]) - fmaxf(metrics[0], metrics[2]);
            }
        *assisted = false;
        if (!ft8_decode_soft(wf, soft, msg, status))
        {
            if (!ft4 || pass != 2 || !ft8_call_soft(calls, wf, c, soft, msg, status, crowded)) continue;
            *assisted = true;
        }
        // Test the carrier phase of the decoded data tones over adjacent
        // symbol pairs. Restrict comparisons to the same data segment.
        phasor_t corr = {0, 0}, last = {0, 0};
        float tone_fraction = 0;
        for (int n = 0; n < 87; ++n)
        {
            int pair = (status->codeword[n / 4] >> (6 - 2 * (n % 4))) & 3;
            phasor_t p = tones[n][pair];
            float total = 0;
            for (int j = 0; j < 4; ++j)
                total += energy(tones[n][j]);
            tone_fraction += energy(p) / (total + 1.e-6f);
            float g = 1.f / sqrtf(.001f + energy(p));
            p.r *= g;
            p.i *= g;
            if (n % 29)
            {
                corr.r += last.r * p.r + last.i * p.i;
                corr.i += last.r * p.i - last.i * p.r;
            }
            last = p;
        }
        float agreement[3] = {0}, confidence[3] = {0};
        for (int n = 0; n < 87; ++n)
        {
            int pair = (status->codeword[n / 4] >> (6 - 2 * (n % 4))) & 3;
            for (int bit = 0; bit < 2; ++bit)
            {
                float evidence = soft[2 * n + bit];
                agreement[n / 29] += (pair & (2 >> bit)) ? evidence : -evidence;
                confidence[n / 29] += fabsf(evidence);
            }
        }
        bool credible = true;
        for (int j = 0; j < 3; ++j)
            if (agreement[j] < .24f * confidence[j]) credible = false;
        if (!credible || tone_fraction < 87 * .38f || energy(corr) < (84 * .27f) * (84 * .27f)) continue;
        status->time = (delay - 16) * .003f;
        status->freq = df * (symbol == 576 ? 12000.f : 6000.f) / symbol / 16;
        return true;
    }
    return false;
}
