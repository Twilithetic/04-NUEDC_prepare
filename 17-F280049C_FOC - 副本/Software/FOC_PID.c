#include "FOC_PID.h"



float PID_Compute(PIDController *PID, float dt, float measured){
    // 防止后来的速度环之类的控制超过电机的额定电流，现在的是2805云台电机 0.5A额定电流
    if (PID->setpoint > PID->setpoint_max) {PID->setpoint = PID->setpoint_max;} 
    if (PID->setpoint < PID->setpoint_min) {PID->setpoint = PID->setpoint_min;} 
    // 计算误差
    float error = PID->setpoint - measured;
    // 计算比例项
    float kp_term = PID->kp * error;
    // 计算积分项（带积分限幅）
    PID->error_sum += error * dt;
    float ki_term = PID->ki * PID->error_sum;
    
    // 计算微分项
    float kd_term = 0.0f;
    if (dt > 0) {
        kd_term = PID->kd * (error - PID->last_error) / dt;
    }
    PID->last_error = error;

    PID->output = kp_term + ki_term + kd_term;

    if (PID->output > PID->output_max) {PID->output = PID->output_max;} 
    if (PID->output < PID->output_min) {PID->output = PID->output_min;} 

    return PID->output;
}

// 电流环相关
PIDController PIDController_Q_Torque = (PIDController){10.0f, 100.0f, 0.0f, 0.0f, -Q_Current_MAX, Q_Current_MAX, 0.0f, -2.6f, 2.6f};
PIDController PIDController_D = (PIDController){10.0f, 50.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, -2.6f, 2.6f};
static uint32_t Current_Vlot_Trans_Now_Time_us;
static uint32_t Current_Vlot_above_Time_us;
uint16_t PID_Current_Vlot_Trans_Updata_delay_ms_cnt;
void PID_Updata_Current_D_Q_Torque_To_Vlot_D_Q_Torque(){
    // 控制更新频率
    if (PID_Current_Vlot_Trans_Updata_delay_ms_cnt) return;
    PID_Current_Vlot_Trans_Updata_delay_ms_cnt = 1;
    Current_Vlot_Trans_Now_Time_us = Timestamp_us_period - Timestamp_us_Count(); //  0xFFFFFFFF到0x00000000000递减的然后重置为 0xFFFFFF继续
    // 不确定时间的微分 前后的两次的时间 在准确时间的计数中断里可以稳定为1ms更新一次
    float dt = (float)(Current_Vlot_Trans_Now_Time_us - Current_Vlot_above_Time_us) / 1000000.0f; // dt 单位：second
    // 过去(above_Time_us)在现在(Now_Time_us)前面 -> 发生溢出
    if(Current_Vlot_above_Time_us > Current_Vlot_Trans_Now_Time_us) {dt = ((Timestamp_us_period - Current_Vlot_Trans_Now_Time_us) + Current_Vlot_above_Time_us) / 1000000.0f;}

    FOC_Contorlled_Vlot_Vector_Show_IN_Abs_Elec_Rad_Torque.Abs_Elec_Rad_Pos = FOC_Current_Vector_Show_IN_Abs_elec_rad_Torque_Vector.Abs_Elec_Rad_Pos;
    FOC_Contorlled_Vlot_Vector_Show_IN_Abs_Elec_Rad_Torque.vlot_D = PID_Compute(&PIDController_D, dt,FOC_Current_Vector_Show_IN_Abs_elec_rad_Torque_Vector.current_D);
    FOC_Contorlled_Vlot_Vector_Show_IN_Abs_Elec_Rad_Torque.vlot_Q_Torque = PID_Compute(&PIDController_Q_Torque, dt,FOC_Current_Vector_Show_IN_Abs_elec_rad_Torque_Vector.current_Q_Torque);

    Current_Vlot_above_Time_us = Current_Vlot_Trans_Now_Time_us;
}

// 速度环(建立在电流力矩（Q_Torque）环基础上)
PIDController PIDController_Speed = (PIDController){0.0f, 1.0f, 0.0f, 0.0f, -999.0f, 999.0f, 0.0f, -Q_Current_MAX, Q_Current_MAX};
static uint32_t Speed_Now_Time_us;
static uint32_t Speed_above_Time_us;
uint16_t PID_Speed_Control_Update_delay_ms_cnt;
float PID_Update_Rad_Speed_To_Q_Torque(){
    // 控制更新频率
    if (PID_Speed_Control_Update_delay_ms_cnt) {return PIDController_Speed.output;}
    PID_Speed_Control_Update_delay_ms_cnt = 1;
    Speed_Now_Time_us = Timestamp_us_period - Timestamp_us_Count(); //  0xFFFFFFFF到0x00000000000递减的然后重置为 0xFFFFFF继续
    // 不确定时间的微分 前后的两次的时间 在准确时间的计数中断里可以稳定为1ms更新一次
    float dt = (float)(Speed_Now_Time_us - Speed_above_Time_us) / 1000000.0f; // dt 单位：second
    // 过去(above_Time_us)在现在(Now_Time_us)前面 -> 发生溢出
    if(Speed_above_Time_us > Speed_Now_Time_us) {dt = ( (Timestamp_us_period - Speed_Now_Time_us) + Speed_above_Time_us ) / 1000000.0f;}

    if(PIDController_Speed.setpoint > 0){
        PIDController_Q_Torque.setpoint_min = 0.03f;
        PIDController_Q_Torque.setpoint_max = 0.5f;
        PIDController_Q_Torque.output_max = 6.0f;
        PIDController_Q_Torque.output_min = -2.6f;
    }
    if(PIDController_Speed.setpoint < 0){
        PIDController_Q_Torque.setpoint_min = -0.5f;
        PIDController_Q_Torque.setpoint_max = -0.03f;
        PIDController_Q_Torque.output_min = -6.0f;
        PIDController_Q_Torque.output_max = 2.6f;
    }
    // Q旋转阈值 0.1A
    float Q_Torque_current = PID_Compute(&PIDController_Speed, dt, FOC_measured_data.Machine_Rad_Speed); // /1000.0是因为0.05A（50mA开始旋转）

    Speed_above_Time_us = Speed_Now_Time_us;
    return Q_Torque_current;
}

// 角度环相关
PIDController PIDController_Rad = (PIDController){10.0f, 0.0f, 1.0f, 0.0f, -999.0f, 999.0f, 0.0f, -50.0f, 50.0f};
static uint32_t Rad_Now_Time_us;
static uint32_t Rad_above_Time_us;
uint16_t PID_Rad_Control_Update_delay_ms_cnt;
static float ANGLE_THRESHOLD_PID = 0.001f;
float PID_Update_Rad_To_Speed(){
    // 控制更新频率
    if (PID_Rad_Control_Update_delay_ms_cnt) {return PIDController_Rad.output;}
    PID_Rad_Control_Update_delay_ms_cnt = 1;
    Rad_Now_Time_us = Timestamp_us_period - Timestamp_us_Count(); //  0xFFFFFFFF到0x00000000000递减的然后重置为 0xFFFFFF继续
    // 不确定时间的微分 前后的两次的时间 在准确时间的计数中断里可以稳定为1ms更新一次
    float dt = (float)(Rad_Now_Time_us - Rad_above_Time_us) / 1000000.0f; // dt 单位：second
    // 过去(above_Time_us)在现在(Now_Time_us)前面 -> 发生溢出
    if(Rad_above_Time_us > Rad_Now_Time_us) {dt = ((Timestamp_us_period - Rad_Now_Time_us) + Rad_above_Time_us) / 1000000.0f;}

    // Q旋转阈值 0.1A
    float Speed = PID_Compute(&PIDController_Rad, dt, FOC_measured_data.Machine_Rad_Total); // /1000.0是因为0.05A（50mA开始旋转）
    // 给点容差
    float diff  = fabs(PIDController_Speed.setpoint - Speed);
    if (diff < ANGLE_THRESHOLD_PID) {return PIDController_Speed.setpoint;}
    Rad_above_Time_us = Rad_Now_Time_us;
    return Speed;
}



