#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "mbelib.h"
#define _MAIN
#include "dsd_dmr_interleave.h"
#undef _MAIN

typedef struct {
    mbe_parms current;
    mbe_parms previous;
    mbe_parms enhanced;
    int16_t last_sample;
} Voice;

_Static_assert(sizeof(Voice) <= 900 * sizeof(uint32_t), "Lionel AMBE state size");
_Static_assert(_Alignof(Voice) <= _Alignof(uint32_t), "Lionel AMBE state alignment");

void lionel_mbe_reset(void *memory)
{
    Voice *voice = memory;
    memset(voice, 0, sizeof(*voice));
    mbe_initMbeParms(&voice->current, &voice->previous, &voice->enhanced);
}

int lionel_mbe_decode(void *memory, const uint8_t *frame, int16_t *pcm)
{
    Voice *voice = memory;
    char rows[4][24] = {{0}};
    for (size_t i = 0; i < 36; ++i) {
        uint8_t dibit = (uint8_t)(frame[i / 4] >> (6 - (i % 4) * 2));
        rows[rW[i]][rX[i]] = (dibit >> 1) & 1;
        rows[rY[i]][rZ[i]] = dibit & 1;
    }
    int16_t audio[160];
    int errors, total;
    char flags[32], data[49];
    mbe_processAmbe3600x2450Frame(audio, &errors, &total, flags, rows, data,
        &voice->current, &voice->previous, &voice->enhanced, 3);
    /* Stream the 3:2 conversion with a single carried input sample. */
    for (size_t i = 0; i < 80; ++i) {
        int32_t first = audio[2 * i];
        int32_t second = audio[2 * i + 1];
        pcm[3 * i] = voice->last_sample;
        pcm[3 * i + 1] = (int16_t)((voice->last_sample + 2 * first) / 3);
        pcm[3 * i + 2] = (int16_t)((2 * first + second) / 3);
        voice->last_sample = (int16_t)second;
    }
    return total;
}
