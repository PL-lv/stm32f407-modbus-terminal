#include "modbus_rtu.h"
#include "modbus_crc.h"
#include "bsp_uart.h"
#include "bsp_time.h"

#define MODBUS_FRAME_MAX_SIZE 256U
#define MODBUS_T35_US 1750U

static uint8_t frame_buffer[MODBUS_FRAME_MAX_SIZE];

static uint16_t frame_len = 0;  // 当前已接收的字节数
static uint32_t last_rx_us = 0; // 最近一次从 Ring Buffer 读取数据的时间

static uint8_t frame_overflow = 0; // 接收缓冲区溢出标志，1表示溢出，0表示正常
    
// 报文统计
static volatile uint32_t crc_ok_count = 0;
static volatile uint32_t crc_error_count = 0;
static volatile uint32_t length_error_count = 0;
static volatile uint32_t overflow_count = 0;

// 调试变量
static volatile uint16_t last_frame_len = 0;
static volatile uint16_t received_crc = 0;
static volatile uint16_t calculated_crc = 0;

static void Modbus_RTU_HandleFrame(void)
{
    last_frame_len = frame_len;

    // 地址1字节 + 功能码1字节 + CRC2字节
    if (frame_len < 4U)
    {
        length_error_count++;
        return;
    }

    // 提取报文自带的CRC
    received_crc =
        (uint16_t)frame_buffer[frame_len - 2U] |
        ((uint16_t)frame_buffer[frame_len - 1U] << 8);

    // 重新计算CRC，不包含最后两个CRC字节
    calculated_crc = Modbus_CRC16(
        frame_buffer,
        frame_len - 2U
    );

    // 比较CRC
    if (received_crc != calculated_crc)
    {
        crc_error_count++;
        return;
    }

    crc_ok_count++;

    // 临时 RS485 整帧回显测试
    BSP_UART_Write(
        frame_buffer,
        frame_len,
        100U
    );

    // 后续在这里解析功能码
}

void Modbus_RTU_Process(void)
{
    uint8_t data;

    // 1. 从Ring Buffer中取出所有可读数据
    while (BSP_UART_Read(&data))
    {
        last_rx_us = BSP_Time_GetUs();

        // 当前报文已经溢出，丢弃后续数据
        if (frame_overflow != 0U)
        {
            continue;
        }

        // 将数据存入Modbus报文缓冲区
        if (frame_len < MODBUS_FRAME_MAX_SIZE)
        {
            frame_buffer[frame_len] = data;
            frame_len++;
        }
        else
        {
            frame_overflow = 1U;
            overflow_count++;
        }
    }

    // 2. 判断是否存在待处理的报文
    if (frame_len == 0U)
    {
        return;
    }

    // 3. 判断接收超时
    if (BSP_Time_GetUs() - last_rx_us >= MODBUS_T35_US)
    {
        // 4. 处理未溢出的报文
        if (frame_overflow == 0U)
        {
            Modbus_RTU_HandleFrame();
        }

        // 5. 重置接收状态
        frame_len = 0;
        frame_overflow = 0;
    }
}