#include "bsp_time.h"
#include "tim.h"

void BSP_Time_Start(void)
{
    __HAL_TIM_SET_COUNTER(&htim2, 0U);

    if (HAL_TIM_Base_Start(&htim2) != HAL_OK)
    {
        Error_Handler();
    }
}

uint32_t BSP_Time_GetUs(void)
{
    return __HAL_TIM_GET_COUNTER(&htim2);
}