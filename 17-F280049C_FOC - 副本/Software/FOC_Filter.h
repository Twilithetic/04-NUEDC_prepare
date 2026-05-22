#ifndef _FOC_FILTER_H
#define _FOC_FILTER_H

#include "FOC.h"
#include "FOC_Trans.h"

// 低通滤波器结构体
typedef struct {
    float alpha;        // 滤波系数
    float prev;   // 上一次滤波结果
} Filter_LowPass_typedef;

extern Filter_LowPass_typedef Filter_LowPass_D;
extern Filter_LowPass_typedef Filter_LowPass_Q_Torque;


void Filter_LPF_Apply_In_FOC_current_D_Q_torque();
void Filter_LPF_Apply_In_FOC_Speed();
void Filter_LPF_Apply_In_FOC_Speed_output();

#endif // LOWPASS_FILTER_H
