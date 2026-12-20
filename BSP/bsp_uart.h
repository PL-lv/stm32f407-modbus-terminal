#ifndef BSP_UART_H
#define BSP_UART_H

#include "stm32f4xx_hal.h"

// 启动串口DMA接收服务
HAL_StatusTypeDef BSP_UART_Start(void);

// 读取一个字节
uint8_t BSP_UART_Read(uint8_t *data);

// 发送指定长度的数据
HAL_StatusTypeDef BSP_UART_Write(
    uint8_t *data,
    uint16_t len,
    uint32_t timeout
);
// 串口故障恢复处理函数，需在主循环中调用
void BSP_UART_Process(void);

uint32_t BSP_UART_GetLastRxUs(void);

// 开放异常状态接口
uint32_t BSP_UART_GetErrorCount(void);
uint8_t BSP_UART_IsRecovering(void);

#endif