#ifndef _FOC_Mode_H
#define _FOC_Mode_H

#include "FOC.h"
#include "FOC_Trans.h"
#include "FOC_PID.h"
#include "FOC_Filter.h"

#define FOC_Updata_Measure_data() _FOC_Updata_Measure_data();


void FOC_Mode_Q_Torque_Current_Control(float Q_Torque_Current);
void FOC_Mode_Speed_Control(float Rad_Speed);
void FOC_Mode_Rad_Control(float Rad);
extern float test_I_Dead;
#endif
