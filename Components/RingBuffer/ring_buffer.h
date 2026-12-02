#ifndef RING_BUFFER_H
#define RING_BUFFER_H

#include <stdint.h>

typedef struct
{
    volatile uint8_t *buffer; // 指向实际的数据存储空间
    uint16_t capacity; // 缓冲区数组容量

    volatile uint16_t head; // 下一次写入的位置
    volatile uint16_t tail; // 下一次读取的位置

} RingBuffer_t;

uint8_t RingBuffer_Init(RingBuffer_t *rb,volatile uint8_t *buffer,uint16_t capacity);

uint8_t RingBuffer_Write(RingBuffer_t *rb,uint8_t data);

uint8_t RingBuffer_Read(RingBuffer_t *rb,uint8_t *data);

#endif