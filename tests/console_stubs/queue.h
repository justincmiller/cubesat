
#pragma once
#include "FreeRTOS.h"
#include <cstddef>
#include <cstring>
struct StaticQueue_t {
    std::uint8_t* storage;
    std::size_t capacity, itemSize, nextRead, nextWrite, count;
};
using QueueHandle_t = StaticQueue_t*;
inline QueueHandle_t xQueueCreateStatic(std::size_t length, std::size_t itemSize,
                                        std::uint8_t* storage, StaticQueue_t* queue) {
    *queue = {storage, length, itemSize, 0U, 0U, 0U};
    return queue;
}
inline BaseType_t xQueueSendFromISR(QueueHandle_t q, const void* item, BaseType_t*) {
    if (q->count == q->capacity) return pdFALSE;
    std::memcpy(q->storage + q->nextWrite * q->itemSize, item, q->itemSize);
    q->nextWrite = (q->nextWrite + 1U) % q->capacity;
    ++q->count;
    return pdTRUE;
}
inline BaseType_t xQueueReceive(QueueHandle_t q, void* item, TickType_t) {
    if (q->count == 0U) return pdFALSE;
    std::memcpy(item, q->storage + q->nextRead * q->itemSize, q->itemSize);
    q->nextRead = (q->nextRead + 1U) % q->capacity;
    --q->count;
    return pdTRUE;
}
