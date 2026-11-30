#include "hall.h"
extern TIM_HandleTypeDef htim4;

HALL_Handle_t HALL_Handle = {0};

// ★ 坚守标准：锁定 218.0 度！
float hall_offset_deg = 218.0f; 
volatile uint32_t hall_capture_age = 0; 

void HALL_Init_Electrical_Angle(void)
{
    HALL_Handle_t *phandle = &HALL_Handle;
    phandle->Direction = POSITIVE;
    
    float phase_shift = hall_offset_deg / 180.0f * PI;

    phandle->HallState  = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8);
    phandle->HallState |= HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) << 1;
    phandle->HallState |= HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6) << 2;

    switch (phandle->HallState)
    {
        case STATE_5: phandle->HallElAngle = phase_shift + PI / 6.0f; break;
        case STATE_4: phandle->HallElAngle = phase_shift + PI / 2.0f; break;
        case STATE_6: phandle->HallElAngle = phase_shift + 5.0f * PI / 6.0f; break;
        case STATE_2: phandle->HallElAngle = phase_shift + 7.0f * PI / 6.0f; break;
        case STATE_3: phandle->HallElAngle = phase_shift + 9.0f * PI / 6.0f; break;
        case STATE_1: phandle->HallElAngle = phase_shift + 11.0f * PI / 6.0f; break;
        default: break;
    }

    while (phandle->HallElAngle < 0.0f)          phandle->HallElAngle += 2.0f * PI;
    while (phandle->HallElAngle >= (2.0f * PI))  phandle->HallElAngle -= 2.0f * PI;

    phandle->MeasuredElAngle = phandle->HallElAngle;
}

void HALL_Get_Electrical_Angle(HALL_Handle_t *phandle)
{
    uint32_t cap_val = HAL_TIM_ReadCapturedValue(&htim4, TIM_CHANNEL_1);

    uint8_t newHallState  = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8);
    newHallState |= HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) << 1;
    newHallState |= HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6) << 2;

    if (newHallState == 0 || newHallState == 7 || newHallState == phandle->HallState)
    {
        return;
    }

    int8_t prevDir = phandle->Direction;
    phandle->hHighSpeedCapture = (float)cap_val;
    phandle->bPrevHallState    = phandle->HallState;
    phandle->HallState         = newHallState;
    
    float phase_shift = hall_offset_deg / 180.0f * PI;

    switch (phandle->HallState)
    {
        case STATE_5:
            if (STATE_1 == phandle->bPrevHallState) { phandle->MeasuredElAngle = phase_shift; phandle->Direction = POSITIVE; }
            else if (STATE_4 == phandle->bPrevHallState) { phandle->MeasuredElAngle = phase_shift + PI / 3.0f; phandle->Direction = NEGATIVE; } break;
        case STATE_4:
            if (STATE_5 == phandle->bPrevHallState) { phandle->MeasuredElAngle = phase_shift + PI / 3.0f; phandle->Direction = POSITIVE; }
            else if (STATE_6 == phandle->bPrevHallState) { phandle->MeasuredElAngle = phase_shift + 2.0f * PI / 3.0f; phandle->Direction = NEGATIVE; } break;
        case STATE_6:
            if (STATE_4 == phandle->bPrevHallState) { phandle->MeasuredElAngle = phase_shift + 2.0f * PI / 3.0f; phandle->Direction = POSITIVE; }
            else if (STATE_2 == phandle->bPrevHallState) { phandle->MeasuredElAngle = phase_shift + PI; phandle->Direction = NEGATIVE; } break;
        case STATE_2:
            if (STATE_6 == phandle->bPrevHallState) { phandle->MeasuredElAngle = phase_shift + PI; phandle->Direction = POSITIVE; }
            else if (STATE_3 == phandle->bPrevHallState) { phandle->MeasuredElAngle = phase_shift + 4.0f * PI / 3.0f; phandle->Direction = NEGATIVE; } break;
        case STATE_3:
            if (STATE_2 == phandle->bPrevHallState) { phandle->MeasuredElAngle = phase_shift + 4.0f * PI / 3.0f; phandle->Direction = POSITIVE; }
            else if (STATE_1 == phandle->bPrevHallState) { phandle->MeasuredElAngle = phase_shift + 5.0f * PI / 3.0f; phandle->Direction = NEGATIVE; } break;
        case STATE_1:
            if (STATE_3 == phandle->bPrevHallState) { phandle->MeasuredElAngle = phase_shift + 5.0f * PI / 3.0f; phandle->Direction = POSITIVE; }
            else if (STATE_5 == phandle->bPrevHallState) { phandle->MeasuredElAngle = phase_shift; phandle->Direction = NEGATIVE; } break;
        default: break;
    }

    while (phandle->MeasuredElAngle < 0.0f)          phandle->MeasuredElAngle += 2.0f * PI;
    while (phandle->MeasuredElAngle >= (2.0f * PI))  phandle->MeasuredElAngle -= 2.0f * PI;

    hall_capture_age = 0; 
    phandle->HallElAngle = phandle->MeasuredElAngle;
    phandle->DeltaAngle  = 0.0f;

    if (phandle->Direction == prevDir && phandle->hHighSpeedCapture >= 1000.0f && phandle->hHighSpeedCapture < 65530.0f)
    {
        phandle->AvrElSpeedDpp = (PI / 3.0f) / ((phandle->hHighSpeedCapture / 3200000.0f) * 10000.0f);
        phandle->AvrElSpeedDpp *= phandle->Direction;

        // ★ 绝对不加干涉，让原本的转速极性直接输出！
        phandle->TempSpeed = ((PI / 3.0f) / (phandle->hHighSpeedCapture / 3200000.0f)) * 30.0f / (2.0f * PI);
        phandle->TempSpeed *= phandle->Direction; 

        FirstOrderRC_LPF(phandle->HallSpeed, phandle->TempSpeed, 0.2379f);
    }
}

/* HAL_TIM_IC_CaptureCallback 已移至 main.c 统一由 DWT 高精度时基处理，此处添加 __weak 防止链接冲突 */
__weak void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if (htim == &htim4)
    {
        HALL_Get_Electrical_Angle(&HALL_Handle);
    }
}