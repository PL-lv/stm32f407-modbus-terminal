#include "bsp_time.h"
#include "tim.h"

// 先清空计数器，再启动计数器2（TIM2），如果启动失败，调用错误处理函数
void BSP_Time_Start(void)
{
    __HAL_TIM_SET_COUNTER(&htim2, 0U); // 清空计数器

    if (HAL_TIM_Base_Start(&htim2) != HAL_OK)
    {
        Error_Handler();
    }
}

uint32_t BSP_Time_GetUs(void)
{
    return __HAL_TIM_GET_COUNTER(&htim2);
}