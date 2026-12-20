#include "bsp_uart.h"
#include "usart.h"
#include "ring_buffer.h"
#include "bsp_time.h"

#define RX_BUFFER_SIZE   128U
#define RING_BUFFER_SIZE 512U

// 私有函数前置声明
static void BSP_UART_ObserveRx(void);
static void BSP_UART_ResetRxMonitor(void);
static void RS485_SetTxMode(void);
static void RS485_SetRxMode(void);

// DMA接收缓冲区
static uint8_t rx_buffer[RX_BUFFER_SIZE];

// DMA上一次处理的位置
static uint16_t old_pos = 0;

// 软件环形缓冲区
static volatile uint8_t ring_buffer[RING_BUFFER_SIZE];

static RingBuffer_t uart3_ring;

// 通信统计
static volatile uint32_t rx_total = 0;
static volatile uint32_t read_total = 0;
static volatile uint32_t rx_drop_count = 0;

// 接收事件类型数量统计
static volatile uint32_t rx_ht_count = 0;
static volatile uint32_t rx_tc_count = 0;
static volatile uint32_t rx_idle_count = 0;

// UART错误统计
static volatile uint32_t uart_error_count = 0;
static volatile uint32_t uart_last_error = 0;

static volatile uint32_t ore_count = 0;
static volatile uint32_t fe_count = 0;
static volatile uint32_t ne_count = 0;
static volatile uint32_t pe_count = 0;
static volatile uint32_t dma_error_count = 0;

// 恢复统计
static volatile uint32_t recovery_count = 0; // 成功恢复次数
static volatile uint32_t recovery_fail_count = 0; // 恢复失败次数
static volatile uint32_t recovery_discard_count = 0; // 恢复时主动丢弃的未读数据量

// 恢复请求标志
static volatile uint8_t recovery_pending = 0;

static volatile uint8_t test_force_ore = 0;
static volatile uint32_t test_dma_abort_status = 0; // DMA中止状态，0表示未中止，1表示中止成功，2表示中止失败

// 接收活动监测
static volatile uint16_t last_dma_ndtr = RX_BUFFER_SIZE; // 上一次观察到的 NDTR

static volatile uint32_t last_rx_activity_us = 0; // 最近一次观察到接收活动的时间

static volatile uint32_t rx_activity_count = 0; // 检测到 NDTR 变化的次数

HAL_StatusTypeDef BSP_UART_Start(void)
{
    old_pos = 0;

    rx_total = 0;
    read_total = 0;
    rx_drop_count = 0;

    if (!RingBuffer_Init(&uart3_ring,
                         ring_buffer,
                         RING_BUFFER_SIZE))
    {
        return HAL_ERROR;
    }

    RS485_SetRxMode(); // 设置为接收模式，默认为接受模式，因为 STM32 为从站，默认接收电脑端的数据

    BSP_UART_ResetRxMonitor(); 
    
    return HAL_UARTEx_ReceiveToIdle_DMA(
        &huart3,
        rx_buffer,
        RX_BUFFER_SIZE
    ); 
}

uint8_t BSP_UART_Read(uint8_t *data)
{
    // 如果正在进行恢复操作，则不允许读取数据
    if (recovery_pending != 0U)
    {
        return 0;
    }

    if (data == NULL)
    {
        return 0;
    }

    if (RingBuffer_Read(&uart3_ring, data))
    {
        read_total++;

        return 1;
    }

    return 0;
}

HAL_StatusTypeDef BSP_UART_Write(
    uint8_t *data,
    uint16_t len,
    uint32_t timeout)
{
    if (data == NULL || len == 0U)
    {
        return HAL_ERROR; // 参数错误
    }

    // 切换为发送模式
    RS485_SetTxMode();

    // 阻塞发送数据，只要返回 HAL_OK，就表示发送成功
    HAL_StatusTypeDef status =
        HAL_UART_Transmit(
            &huart3,
            data,
            len,
            timeout
        );

    // 释放总线，恢复接收模式
    RS485_SetRxMode();

    return status;
}

// 发现 Circular DMA 新接收到的数据，并按照接收顺序，将这些数据转移至软件环形缓冲区。
void HAL_UARTEx_RxEventCallback(
    UART_HandleTypeDef *huart,
    uint16_t Size)
{
    uint16_t pos;

    if (huart->Instance != USART3)
    {
        return;
    }
    if (recovery_pending != 0U)
    {
        return;
    }

    (void)Size;

    HAL_UART_RxEventTypeTypeDef event = HAL_UARTEx_GetRxEventType(huart); // 获取接收事件类型

    switch (event)
    {
        case HAL_UART_RXEVENT_HT:
            rx_ht_count++;
            break;

        case HAL_UART_RXEVENT_TC:
            rx_tc_count++;
            break;

        case HAL_UART_RXEVENT_IDLE:
            rx_idle_count++;
            break;

        default:
            break;
    }

    pos = RX_BUFFER_SIZE -
          __HAL_DMA_GET_COUNTER(huart->hdmarx); // BUFFER_SIZE - NDTR

    if (pos == RX_BUFFER_SIZE)
    {
        pos = 0;
    }

    while (old_pos != pos)
    {
        if (!RingBuffer_Write(&uart3_ring,
                              rx_buffer[old_pos])) // 判断是否写入成功，若失败则丢弃数据
        {
            rx_drop_count++;
        }

        rx_total++;

        old_pos = (old_pos + 1U) % RX_BUFFER_SIZE; // 更新old_pos，指向下一个软件取数据的位置
    }
}
// UART错误回调函数
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    uint32_t error;

    if (huart->Instance != USART3)
    {
        return;
    }

    // 获取本次错误信息
    error = HAL_UART_GetError(huart);

    uart_last_error = error;
    uart_error_count++;

    if (error & HAL_UART_ERROR_ORE)
    {
        ore_count++;
    }

    if (error & HAL_UART_ERROR_FE)
    {
        fe_count++;
    }

    if (error & HAL_UART_ERROR_NE)
    {
        ne_count++;
    }

    if (error & HAL_UART_ERROR_PE)
    {
        pe_count++;
    }

    if (error & HAL_UART_ERROR_DMA)
    {
        dma_error_count++;
    }

    // 通知主循环执行恢复操作
    recovery_pending = 1U;
}
// 主循环中调用此函数，执行UART恢复操作
void BSP_UART_Process(void)
{
    // // 仅用于故障注入实验
    // if (test_force_ore == 1U && recovery_pending == 0U) 
    // {
    //     test_force_ore = 0U;

    //     // 仅停止DMA Stream，不关闭USART接收
    //     test_dma_abort_status = HAL_DMA_Abort(huart3.hdmarx);
    // }

    if (recovery_pending == 0U)
    {
        BSP_UART_ObserveRx();
    }

    static uint32_t last_retry_tick = 0;

    if (recovery_pending == 0U)
    {
        return;
    }

    // 限制恢复频率，避免持续故障时反复重启
    if (HAL_GetTick() - last_retry_tick < 20U)
    {
        return;
    }

    last_retry_tick = HAL_GetTick();

    // 确保旧的接收任务已经结束
    if (HAL_UART_AbortReceive(&huart3) != HAL_OK)
    {
        recovery_fail_count++;
        return;
    }

    // 清除USART硬件错误标志及残留数据
    __HAL_UART_CLEAR_OREFLAG(&huart3);

    // 统计恢复时主动丢弃的未读数据
    recovery_discard_count +=
        (uart3_ring.head + RING_BUFFER_SIZE -
         uart3_ring.tail) % RING_BUFFER_SIZE;

    // 重置DMA数据提取位置
    old_pos = 0;

    // 重置软件环形缓冲区
    if (!RingBuffer_Init(&uart3_ring,
                         ring_buffer,
                         RING_BUFFER_SIZE))
    {
        recovery_fail_count++;
        return;
    }
    
    // 重置接收活动监测状态
    BSP_UART_ResetRxMonitor();

    // 先清除旧恢复请求
    recovery_pending = 0U;

    // 重新启动DMA接收
    if (HAL_UARTEx_ReceiveToIdle_DMA(
            &huart3,
            rx_buffer,
            RX_BUFFER_SIZE) == HAL_OK)
    {
        recovery_count++;
    }
    else
    {
        recovery_fail_count++;

        // 保留恢复请求，下次继续尝试
        recovery_pending = 1U;
    }
}
// 观察DMA接收活动，更新last_rx_activity_us和rx_activity_count
static void BSP_UART_ObserveRx(void)
{
    uint16_t current_ndtr = __HAL_DMA_GET_COUNTER(huart3.hdmarx);

    if (current_ndtr != last_dma_ndtr)
    {
        last_dma_ndtr = current_ndtr;

        last_rx_activity_us = BSP_Time_GetUs();

        rx_activity_count++;
    }  
}
// 重置接收活动监测状态
static void BSP_UART_ResetRxMonitor(void)
{
    last_dma_ndtr = RX_BUFFER_SIZE;

    last_rx_activity_us = BSP_Time_GetUs();
}
// 获取最近一次接收活动的时间（单位：微秒）
uint32_t BSP_UART_GetLastRxUs(void)
{
    return last_rx_activity_us;
}
// 发送模式
static void RS485_SetTxMode(void)
{
    HAL_GPIO_WritePin(
        RS485_EN_GPIO_Port,
        RS485_EN_Pin,
        GPIO_PIN_SET
    );
}
// 接收模式
static void RS485_SetRxMode(void)
{
    HAL_GPIO_WritePin(
        RS485_EN_GPIO_Port,
        RS485_EN_Pin,
        GPIO_PIN_RESET
    );
}
// 获取UART错误计数
uint32_t BSP_UART_GetErrorCount(void)
{
    return uart_error_count;
}
// 检查UART是否正在恢复中
uint8_t BSP_UART_IsRecovering(void)
{
    return recovery_pending;
}