#ifndef __HALL_H
#define __HALL_H

#include "main.h"

#ifndef PI
#define PI                  3.14159265358979f
#endif

#define POSITIVE            (1)
#define NEGATIVE            (-1)

#define STATE_5             5
#define STATE_4             4
#define STATE_6             6
#define STATE_2             2
#define STATE_3             3
#define STATE_1             1

// 一阶RC低通滤波宏定义
#define FirstOrderRC_LPF(Yn_1, Xn, a)  ((Yn_1) = (1.0f - (a)) * (Yn_1) + (a) * (Xn))

typedef struct
{
    uint8_t HallState;          // 当前霍尔状态
    uint8_t bPrevHallState;     // 前一次霍尔状态
    int8_t  Direction;          // 电机方向 (1:正转, -1:反转)
    float   AvrElSpeedDpp;      // 10kHz下的单步平均电角速度
    float   MeasuredElAngle;    // 霍尔扇区边沿检测到的电角度 (弧度)
    float   HallElAngle;        // 电流环实时累加后的电角度 (0 ~ 2*PI)
    float   DeltaAngle;         // 角度误差补偿
    float   HallSpeed;          // 滤波后的机械转速 (rpm)
    float   TempSpeed;          // 未滤波的机械转速 (rpm)
    float   hHighSpeedCapture;  // 定时器捕获计数值
} HALL_Handle_t;

extern HALL_Handle_t HALL_Handle;

// 对外引出直观的【角度制】霍尔偏置变量，Keil中直接改 0~360 即可！
extern float hall_offset_deg; 
extern volatile uint32_t hall_capture_age; 

void HALL_Init_Electrical_Angle(void);
void HALL_Get_Electrical_Angle(HALL_Handle_t *phandle);

#endif /* __HALL_H */