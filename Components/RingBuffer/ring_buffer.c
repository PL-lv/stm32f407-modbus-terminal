#include "ring_buffer.h"

uint8_t RingBuffer_Init(RingBuffer_t *rb,
                        volatile uint8_t *buffer,
                        uint16_t capacity)
{
    if (rb == 0 || buffer == 0 || capacity < 2)
    {
        return 0;
    }

    rb->buffer = buffer;
    rb->capacity = capacity;
    rb->head = 0;
    rb->tail = 0;

    return 1;
}

uint8_t RingBuffer_Write(RingBuffer_t *rb,
                         uint8_t data)
{
    uint16_t next_head;

    next_head = (rb->head + 1U) % rb->capacity;

    // 缓冲区已满
    if (next_head == rb->tail)
    {
        return 0;
    }

    rb->buffer[rb->head] = data;
    rb->head = next_head;

    return 1;
}

uint8_t RingBuffer_Read(RingBuffer_t *rb,uint8_t *data)
{
    // 缓冲区为空
    if (rb->head == rb->tail)
    {
        return 0;
    }

    *data = rb->buffer[rb->tail];

    rb->tail = (rb->tail + 1U) % rb->capacity;

    return 1;
}