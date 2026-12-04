#pragma once
#include "FreeRTOS.h"
#include <cstring>
struct StaticQueue_t {
    unsigned capacity{}, size{}, head{}, count{};
    std::uint8_t* storage{};
};
using QueueHandle_t = StaticQueue_t*;
inline QueueHandle_t xQueueCreateStatic(unsigned capacity, unsigned size, std::uint8_t* storage, StaticQueue_t* q) {
    *q = {capacity, size, 0, 0, storage}; return q;
}
inline int xQueueSend(QueueHandle_t q, const void* item, TickType_t timeout) {
    assert(timeout == 0);
    if (q->count == q->capacity) return pdFALSE;
    std::memcpy(q->storage + ((q->head + q->count) % q->capacity) * q->size, item, q->size); ++q->count;
    return pdPASS;
}
inline int xQueueSendFromISR(QueueHandle_t q, const void* item, BaseType_t*) {
    return xQueueSend(q, item, 0);
}
inline int xQueueOverwrite(QueueHandle_t q, const void* item) {
    assert(q->capacity == 1); std::memcpy(q->storage, item, q->size); q->head = 0; q->count = 1; return pdPASS;
}
inline int xQueueReceive(QueueHandle_t q, void* item, TickType_t timeout) {
    (void)timeout; // Test queues return immediately when empty.
    if (!q->count) return pdFALSE;
    std::memcpy(item, q->storage + q->head * q->size, q->size); q->head = (q->head + 1) % q->capacity; --q->count;
    return pdPASS;
}
inline int xQueuePeek(QueueHandle_t q, void* item, TickType_t timeout) {
    assert(timeout == 0);
    if (!q->count) return pdFALSE;
    std::memcpy(item, q->storage + q->head * q->size, q->size); return pdPASS;
}
inline unsigned uxQueueMessagesWaiting(QueueHandle_t q) { return q->count; }
inline void xQueueReset(QueueHandle_t q) { q->head = q->count = 0; }
