#include "FOC_Filter.h"



float Filter_Compute(Filter_LowPass_typedef *Filter, float dt, float measured){
    float alpha = dt / (Filter->alpha + dt);
    float result = (float)( (alpha * measured) + ((1.0f - alpha) * Filter->prev) );
    Filter->prev = result;
    return result;
}

static uint32_t Now_Time_us;
static uint32_t above_Time_us;
uint16_t Filter_Q_Torque_Updata_delay_ms_cnt;
Filter_LowPass_typedef Filter_LowPass_D = (Filter_LowPass_typedef){0.03f};
Filter_LowPass_typedef Filter_LowPass_Q_Torque = (Filter_LowPass_typedef){0.03f};
// 应用滤波器到电流数据
void Filter_LPF_Apply_In_FOC_current_D_Q_torque() {
    // 控制更新频率
    // if (Filter_Q_Torque_Updata_delay_ms_cnt) return;
    // Filter_Q_Torque_Updata_delay_ms_cnt = 1;
    Now_Time_us = Timestamp_us_period - Timestamp_us_Count(); //  0xFFFFFFFF到0x00000000000递减的然后重置为 0xFFFFFF继续
    // 不确定时间的微分 前后的两次的时间 在准确时间的计数中断里可以稳定为1ms更新一次
    float dt = (float)(Now_Time_us - above_Time_us) / 1000000.0f; // dt 单位：second
    // 过去(above_Time_us)在现在(Now_Time_us)前面 -> 发生溢出
    if(above_Time_us > Now_Time_us) {dt = ((Timestamp_us_period - Now_Time_us) + above_Time_us) / 1000000.0f;}
    // 对三相电流和角度分别应用低通滤波
    FOC_Current_Vector_Show_IN_Abs_elec_rad_Torque_Vector.current_D = Filter_Compute(&Filter_LowPass_D, dt, FOC_Current_Vector_Show_IN_Abs_elec_rad_Torque_Vector.current_D);
    FOC_Current_Vector_Show_IN_Abs_elec_rad_Torque_Vector.current_Q_Torque = Filter_Compute(&Filter_LowPass_Q_Torque, dt, FOC_Current_Vector_Show_IN_Abs_elec_rad_Torque_Vector.current_Q_Torque);

    above_Time_us = Now_Time_us;
}   


static uint32_t Now_Time_us_speed;
static uint32_t above_Time_us_speed;
Filter_LowPass_typedef Filter_LowPass_Speed = (Filter_LowPass_typedef){0.1f};
// 应用滤波器到电流数据
void Filter_LPF_Apply_In_FOC_Speed() {
    // 控制更新频率
    // if (Filter_Q_Torque_Updata_delay_ms_cnt) return;
    // Filter_Q_Torque_Updata_delay_ms_cnt = 1;
    Now_Time_us_speed = Timestamp_us_period - Timestamp_us_Count(); //  0xFFFFFFFF到0x00000000000递减的然后重置为 0xFFFFFF继续
    // 不确定时间的微分 前后的两次的时间 在准确时间的计数中断里可以稳定为1ms更新一次
    float dt = (float)(Now_Time_us_speed - above_Time_us_speed) / 1000000.0f; // dt 单位：second
    // 过去(above_Time_us)在现在(Now_Time_us)前面 -> 发生溢出
    if(above_Time_us_speed > Now_Time_us_speed) {dt = ((Timestamp_us_period - Now_Time_us_speed) + above_Time_us_speed) / 1000000.0f;}
    // 对三相电流和角度分别应用低通滤波
    FOC_measured_data.Machine_Rad_Speed = Filter_Compute(&Filter_LowPass_Speed, dt, FOC_measured_data.Machine_Rad_Speed);

    above_Time_us_speed = Now_Time_us_speed;
}

static uint32_t Now_Time_us_Rad;
static uint32_t above_Time_us_rad;
Filter_LowPass_typedef Filter_LowPass_Rad = (Filter_LowPass_typedef){0.0f};

// 应用滤波器到电流数据
void Filter_LPF_Apply_In_FOC_Speed_output() {
    // 控制更新频率
    // if (Filter_Q_Torque_Updata_delay_ms_cnt) return;
    // Filter_Q_Torque_Updata_delay_ms_cnt = 1;
    Now_Time_us_Rad = Timestamp_us_period - Timestamp_us_Count(); //  0xFFFFFFFF到0x00000000000递减的然后重置为 0xFFFFFF继续
    // 不确定时间的微分 前后的两次的时间 在准确时间的计数中断里可以稳定为1ms更新一次
    float dt = (float)(Now_Time_us_Rad - above_Time_us_rad) / 1000000.0f; // dt 单位：second
    // 过去(above_Time_us)在现在(Now_Time_us)前面 -> 发生溢出
    if(above_Time_us_rad > Now_Time_us_Rad) {dt = ((Timestamp_us_period - Now_Time_us_Rad) + above_Time_us_rad) / 1000000.0f;}
    // 对三相电流和角度分别应用低通滤波
    PIDController_Speed.setpoint = Filter_Compute(&Filter_LowPass_Rad, dt, PIDController_Speed.setpoint);

    above_Time_us_rad = Now_Time_us_Rad;
}   
