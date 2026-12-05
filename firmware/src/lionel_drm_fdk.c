/* Lionel MIT glue for the separately supplied Fraunhofer FDK AAC codec. */
#include "aacdecoder_lib.h"
#include <stdint.h>
#include <stddef.h>

/* Optional entry point in the local band-limited speaker build. */
extern AAC_DECODER_ERROR lionel_fdk_speaker_frame(HANDLE_AACDECODER, INT_PCM *,
                                                  INT, int) __attribute__((weak));

extern HANDLE_AACDECODER lionel_fdk_open_speaker(void) __attribute__((weak));

void *lionel_fdk_open(uint8_t *config, uint32_t size, int speaker)
{
    HANDLE_AACDECODER handle = speaker && lionel_fdk_open_speaker
        ? lionel_fdk_open_speaker() : aacDecoder_Open(TT_DRM, 1);
    const UINT length = size;
    if (handle && (aacDecoder_ConfigRaw(handle, &config, &length) != AAC_DEC_OK ||
                   aacDecoder_SetParam(handle, AAC_PCM_MAX_OUTPUT_CHANNELS, 2) != AAC_DEC_OK)) {
        aacDecoder_Close(handle);
        return NULL;
    }
    return handle;
}

void lionel_fdk_close(void *handle)
{
    aacDecoder_Close(handle);
}

int lionel_fdk_decode(void *handle, uint8_t *input, uint32_t size,
                      int16_t *pcm, int capacity, int *channels, int *rate,
                      int speaker_channel)
{
    const UINT length = size;
    UINT valid = size;
    if (aacDecoder_Fill(handle, &input, &length, &valid) != AAC_DEC_OK || valid != 0) {
        aacDecoder_SetParam(handle, AAC_TPDEC_CLEAR_BUFFER, 1);
        return 0;
    }
    AAC_DECODER_ERROR result = speaker_channel >= 0 && lionel_fdk_speaker_frame
        ? lionel_fdk_speaker_frame(handle, pcm, capacity, speaker_channel)
        : aacDecoder_DecodeFrame(handle, pcm, capacity, 0);
    if (!IS_OUTPUT_VALID(result)) {
        aacDecoder_SetParam(handle, AAC_TPDEC_CLEAR_BUFFER, 1);
        return 0;
    }
    CStreamInfo *info = aacDecoder_GetStreamInfo(handle);
    if (!info || info->numChannels < 1 || info->numChannels > 2 ||
        info->frameSize < 1 || info->frameSize > capacity / info->numChannels) {
        return 0;
    }
    *channels = info->numChannels;
    *rate = info->sampleRate;
    return info->frameSize;
}
