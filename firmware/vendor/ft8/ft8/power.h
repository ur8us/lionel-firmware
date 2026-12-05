#ifndef LIONEL_FT8_POWER_H
#define LIONEL_FT8_POWER_H
#include <math.h>
#include <stdint.h>
#include <string.h>

// The spectrogram stores half-dB units. Reduce the mantissa to one of 16
// intervals. With |r| <= 1/32, the cubic log1p error is below 0.000003 units.
// Near a rounding boundary use the original expression to preserve its bin.
static inline uint8_t ft8_power_cell(float power)
{
    static const float segments[16][2] = {
        {0.969696970f, 0.267279231f},
        {0.914285714f, 0.778361321f},
        {0.864864865f, 1.261034915f},
        {0.820512821f, 1.718292574f},
        {0.780487805f, 2.152677568f},
        {0.744186047f, 2.566369545f},
        {0.711111111f, 2.961250709f},
        {0.680851064f, 3.338957592f},
        {0.653061224f, 3.700922034f},
        {0.627450980f, 4.048403956f},
        {0.603773585f, 4.382517826f},
        {0.581818182f, 4.704254223f},
        {0.561403509f, 5.014497547f},
        {0.542372881f, 5.314040666f},
        {0.524590164f, 5.603597134f},
        {0.507936508f, 5.883811423f},
    };
    uint32_t bits;
    memcpy(&bits, &power, sizeof(bits));
    unsigned index = (bits >> 19) & 15;
    int exponent = (int)(bits >> 23) - 127;
    bits = (bits & 0x7fffff) | 0x3f800000;
    float mantissa;
    memcpy(&mantissa, &bits, sizeof(mantissa));
    float r = mantissa * segments[index][0] - 1.f;
    float delta = r * (1.f + r * (-0.5f + r / 3.f));
    float level = (240.f + 6.020599913f * exponent) + (segments[index][1] + 8.685889638f * delta);
    if (level < 0.f) return 0;
    if (level > 255.001f) return 255;
    int cell = (int)level;
    float fraction = level - cell;
    if (fraction < .0002f || fraction > .9998f)
        cell = (int)(2.f * (10.f * log10f(power)) + 240.f);
    return cell < 0 ? 0 : cell > 255 ? 255 : (uint8_t)cell;
}
#endif
