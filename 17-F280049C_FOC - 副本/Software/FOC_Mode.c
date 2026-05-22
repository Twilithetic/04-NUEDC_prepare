#include "FOC_Mode.h"





void FOC_Mode_Q_Current_Control_Pipe(){
    FOC_Updata_Measure_data(); // 数据采集
    FOC_Update_Current_Elec_Rad_Torque_From_Measure_Data(); // 采样的三相电流 -> DQ动坐标系
    Filter_LPF_Apply_In_FOC_current_D_Q_torque(); // 安装 动坐标系滤波器

    PID_Updata_Current_D_Q_Torque_To_Vlot_D_Q_Torque(); // PID 控制：将电流DQ -> 转电压DQ
    FOC_Update_three_phase_vlot_From_vlot_Elec_Rad_Torque();// 电压DQ -> 三相电压
    _FOC_three_phrase_Result_to_Drv8313();// 最后驱动DRV8313生成最终电压
}

void FOC_Mode_Q_Torque_Current_Control(float Q_Torque_Current){
    FOC_Mode_Q_Current_Control_Pipe();
    PIDController_Q_Torque.setpoint = Q_Torque_Current;
}
// 速度环 -- 电流环 (建立在电流力矩（Q_Torque）环基础上)
void FOC_Mode_Speed_Control(float Rad_Speed){
    FOC_Mode_Q_Current_Control_Pipe();
    PIDController_Speed.setpoint = Rad_Speed;
    PIDController_Q_Torque.setpoint = test_I_Dead + PID_Update_Rad_Speed_To_Q_Torque();
}

//角度环 -- 速度环 -- 电流环
void FOC_Mode_Rad_Control(float Rad){
    FOC_Mode_Q_Current_Control_Pipe();
    PIDController_Rad.setpoint = Rad;
    PIDController_Speed.setpoint = PID_Update_Rad_To_Speed();
    // Filter_LPF_Apply_In_FOC_Speed_output();// 安装 速度输出滤波器
    PIDController_Q_Torque.setpoint = test_I_Dead + PID_Update_Rad_Speed_To_Q_Torque();
    
}















