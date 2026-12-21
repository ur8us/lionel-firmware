#ifndef LIONEL_FT8_CALLSIGNS_H
#define LIONEL_FT8_CALLSIGNS_H
#include "decode.h"

// Only ordinary, independently decoded type-1 messages seed other slots.
#define FT8_RECENT_EXCHANGES 64
typedef struct {
    uint32_t to, from;
    uint16_t slot, hz, exchange;
    int16_t half_symbol;
} ft8_exchange_t;
typedef struct {
    ft8_exchange_t recent[FT8_RECENT_EXCHANGES];
    uint32_t tuning;
    uint16_t slot;
    unsigned count, next;
} ft8_call_history_t;
void ft8_calls_slot(ft8_call_history_t *history, unsigned slot, uint32_t tuning);
void ft8_calls_remember(ft8_call_history_t *history, const ftx_message_t *msg, int hz, int half_symbol);
bool ft8_call_target(const ft8_call_history_t *history, unsigned index, const ftx_waterfall_t *wf,
                     ftx_candidate_t *peak);
bool ft8_try_calls(const ft8_call_history_t *history, const ftx_waterfall_t *wf, const ftx_candidate_t *c,
                   ftx_message_t *msg, ftx_decode_status_t *status);
bool ft8_call_soft(const ft8_call_history_t *h, const ftx_waterfall_t *wf, const ftx_candidate_t *c,
                   const float raw[], ftx_message_t *msg, ftx_decode_status_t *status, bool crowded);
#endif
