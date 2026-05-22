#ifndef __FOC_PID_H
#define __FOC_PID_H

#include "FOC_Trans.h"
#include "FOC.h"

// PID控制器结构体
typedef struct {
    float kp, ki, kd;        // PID参数
    float setpoint, setpoint_min, setpoint_max;
    float output, output_min, output_max;
    float error_sum;        // 积分项累积
    float last_error;       // 微分项上一次误差
} PIDController;

// 电流环
#define Q_Current_MAX 0.5f // 单位 A
extern uint16_t PID_Speed_Control_Update_delay_ms_cnt;
extern PIDController PIDController_D;
extern PIDController PIDController_Q_Torque;
void PID_Updata_Current_D_Q_Torque_To_Vlot_D_Q_Torque();

// 速度环(建立在电流力矩（Q_Torque）环基础上)
extern uint16_t PID_Current_Vlot_Trans_Updata_delay_ms_cnt;
extern PIDController PIDController_Speed;
float PID_Update_Rad_Speed_To_Q_Torque();

//角度环 -- 速度环 -- 电流环
extern uint16_t PID_Rad_Control_Update_delay_ms_cnt;
extern PIDController PIDController_Rad;
float PID_Update_Rad_To_Speed();

#endif
