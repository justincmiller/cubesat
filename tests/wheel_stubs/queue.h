#pragma once
#include "FreeRTOS.h"
#include <cstring>
struct StaticQueue_t { unsigned size{}; std::uint8_t* storage{}; bool full{}; };
using QueueHandle_t = StaticQueue_t*;
inline QueueHandle_t xQueueCreateStatic(unsigned length, unsigned size, std::uint8_t* storage, StaticQueue_t* q) {
    assert(length == 1); *q = {size, storage, false}; return q;
}
inline int xQueueOverwrite(QueueHandle_t q, const void* item) {
    assert(critical_depth); std::memcpy(q->storage, item, q->size); q->full = true; return pdPASS;
}
inline int xQueueReceive(QueueHandle_t q, void* item, TickType_t timeout) {
    assert(critical_depth && timeout == 0);
    if (!q->full) return 0;
    std::memcpy(item, q->storage, q->size); q->full = false; return pdPASS;
}
inline void xQueueReset(QueueHandle_t q) { assert(critical_depth); q->full = false; }
