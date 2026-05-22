#include "FOC.h"
// debug 用
void FOC_Init(){
    DRV8313_Init();
    INA199A1_Init();
}


uint16_t Log_Delay_ms_cnt;
float dt_ms;
static char buffer[256];
uint8_t pos;
void Build_in_SCI_print(){
    if(Log_Delay_ms_cnt) return;
    Log_Delay_ms_cnt = 1;

  

    // 定义足够大的缓冲区存储格式化后的字符串
    
    
    // 使用snprintf安全格式化字符串（最多输出31个字符+终止符）
    snprintf(buffer, sizeof(buffer),
    "\rmotor angle:%4d sense_1:%05d sense_2:%05d sense_3:%05d sense_D:%05d sense_Q_Torque:%05d motor speed:%05d rad_Total:%05d\n", 
        (int16_t)(FOC_measured_data.Machine_Rad * (180.0f / M_PI)), 
        (int16_t)(FOC_measured_data.current_a * 1000),
        (int16_t)(FOC_measured_data.current_b * 1000),
        (int16_t)(FOC_measured_data.current_c * 1000),
        (int16_t)(FOC_Current_Vector_Show_IN_Abs_elec_rad_Torque_Vector.current_D * 1000),
        (int16_t)(FOC_Current_Vector_Show_IN_Abs_elec_rad_Torque_Vector.current_Q_Torque * 1000),
        (int16_t)(FOC_measured_data.Machine_Rad_Speed * 1000),
        (int16_t)(FOC_measured_data.Machine_Rad_Total * 1000)
    );


    // // 通过SCI发送字符串
    // log_SCI(buffer);
    SCI_writeCharBlockingNonFIFO(Build_in_SCI0_BASE, buffer[pos++]);

}

__interrupt void INT_Build_in_SCI0_TX_ISR(void){ 
    if(buffer[pos] != '\0'){SCI_writeCharBlockingNonFIFO(Build_in_SCI0_BASE, buffer[pos++]);}
    else{pos = 0;}
    Interrupt_clearACKGroup(INT_Build_in_SCI0_TX_INTERRUPT_ACK_GROUP);   
}
float rad_bias = (float)((321.0f / 4096.0f) * (2.0f * M_PI));
void _FOC_Updata_Measure_data(){
    _Updata_INA199A_Data();
    Updata_AS5600_Data();
    AS5600_Update_Angle_Rad_Speed();
    FOC_measured_data.current_a = INA199A1_Data.Sense_1_current;
    FOC_measured_data.current_b = INA199A1_Data.Sense_2_current;
    FOC_measured_data.current_c = INA199A1_Data.Sense_3_current;
    FOC_measured_data.Machine_Rad = AS5600_Data.Angle_Rad - rad_bias;
    FOC_measured_data.Machine_Rad_Speed = AS5600_Data.Angle_Rad_Speed;
    FOC_measured_data.Machine_Rad_Total = AS5600_Data.Angle_Rad_Total - rad_bias;
    
}

void _FOC_three_phrase_Result_to_Drv8313(){
    DRV8313_Data.VM_OUT1 = (VM_MAX / 2) + (FOC_Contorlled_Vlot_Vector_Show_IN_Three_Phase_Vlot_Percent.vlot_a / 2); //A相通电
    DRV8313_Data.VM_OUT2 = (VM_MAX / 2) + (FOC_Contorlled_Vlot_Vector_Show_IN_Three_Phase_Vlot_Percent.vlot_b / 2);
    DRV8313_Data.VM_OUT3 = (VM_MAX / 2) + (FOC_Contorlled_Vlot_Vector_Show_IN_Three_Phase_Vlot_Percent.vlot_c / 2);
    _DRV8313_Pull_Data();
}

float test_Rad = 0;
void test_Rad_Control(){
    FOC_Mode_Rad_Control(test_Rad);
}

float test_Rad_Speed = 0.0f;
void test_FOC_Mode_Speed_Control(){
    FOC_Mode_Speed_Control(test_Rad_Speed);
}

float test_Q_Current = 0.05;
float test_I_Dead = 0.05f;
void test_FOC_Q_Torque_Control(){
    FOC_Mode_Q_Torque_Current_Control(test_Q_Current);
}

uint16_t test_Dealy_ms_cnt;
void test_current_BQ(){
    if(test_Dealy_ms_cnt) return;
    test_Dealy_ms_cnt = 1;
    _FOC_Updata_Measure_data();
    FOC_Update_Current_Elec_Rad_Torque_From_Measure_Data();
    Filter_LPF_Apply_In_FOC_current_D_Q_torque();
}

float test_Q_vlot = 2.0;
void test_Vlot_BQ(){
    // if(test_Dealy_ms_cnt) return;
    // test_Dealy_ms_cnt = 1;
    
    _FOC_Updata_Measure_data();
    Filter_LPF_Apply_In_FOC_Speed();
    FOC_Update_Current_Elec_Rad_Torque_From_Measure_Data();
    Filter_LPF_Apply_In_FOC_current_D_Q_torque();
    FOC_Contorlled_Vlot_Vector_Show_IN_Abs_Elec_Rad_Torque = (FOC_Contorlled_Vlot_Vector_Show_IN_Abs_Elec_Rad_Torque_typedef) {0, test_Q_vlot, FOC_Current_Vector_Show_IN_Abs_elec_rad_Torque_Vector.Abs_Elec_Rad_Pos};
    FOC_Update_three_phase_vlot_From_vlot_Elec_Rad_Torque();
    _FOC_three_phrase_Result_to_Drv8313();

}



float test_bias_D_Vlot = 5;
void test_bias_Elec_Machine_Rad(){

    FOC_Contorlled_Vlot_Vector_Show_IN_Abs_Elec_Rad_Torque = (FOC_Contorlled_Vlot_Vector_Show_IN_Abs_Elec_Rad_Torque_typedef) {test_bias_D_Vlot, 0, 0};
    FOC_Update_three_phase_vlot_From_vlot_Elec_Rad_Torque();
    _FOC_three_phrase_Result_to_Drv8313();
    _FOC_Updata_Measure_data();
    // 测出来是95
}
uint8_t mode = 0;
uint8_t is_log = 1;
uint8_t is_test = 1;
void test(){
    uint32_t now  = CPUTimer_getTimerCount(Cnt_Timer_BASE);
    switch (mode) {
        case 0:
            test_current_BQ();
            break;
        case 1:
            test_Vlot_BQ();
            break;
        case 2:
            test_FOC_Q_Torque_Control();
            break;
        case 3:
            test_FOC_Mode_Speed_Control();
            break;
        case 4:
            test_bias_Elec_Machine_Rad();
            break;
        case 5:
            test_Rad_Control();
            break;

    }
    if (is_log) {Build_in_SCI_print();}
    // 假设PIDController_Q_Torque和PIDController_D是结构体，error_sum是它们的浮点型成员
    if (fabs(PIDController_Q_Torque.error_sum) > 0.5 
    || fabs(PIDController_D.error_sum) > 0.5
    || fabs(PIDController_Speed.error_sum) > 2) {
        PIDController_Q_Torque.error_sum = 0.0;
        PIDController_D.error_sum = 0.0;
        PIDController_Speed.error_sum = 0.0;
    }

    dt_ms = (now - CPUTimer_getTimerCount(Cnt_Timer_BASE)) / 1000.0f;
    if (is_test) {test_Switch();}
}

uint16_t test_switch_delay_ms_cnt;
void test_Switch(){
    if(test_switch_delay_ms_cnt) return;
    test_switch_delay_ms_cnt = 1;
    if(mode == 0){
        mode = 3;
    }
    else if(mode == 3){
        test_Rad_Speed += 6;

        if(test_Rad_Speed >= 13.0f){
            mode = 5;
            test_Rad_Speed = 0;
        }
    }
    else if(mode == 5){
        test_Rad += 1.57f;
        if(test_Rad > 6.29){
            mode = 0;
            test_Rad = 0;
        }
    }

    
    Build_in_LED_Toggle();
}


uint8_t LOG_Delay_set = 35;
uint8_t test_Switch_set = 3000;
// SCI用的中断
__interrupt void INT_FOC_PID_Freq_Timer_ISR(void){
    if (PID_Current_Vlot_Trans_Updata_delay_ms_cnt++ == 1) {PID_Current_Vlot_Trans_Updata_delay_ms_cnt = 0;}
    if (Log_Delay_ms_cnt++ == LOG_Delay_set) {Log_Delay_ms_cnt = 0;}
    if (test_Dealy_ms_cnt++ == 1) {test_Dealy_ms_cnt = 0;}
    if (AS5600_Updata_delay_ms_cnt++ == 1) {AS5600_Updata_delay_ms_cnt = 0;}
    if (PID_Speed_Control_Update_delay_ms_cnt++ == 1) {PID_Speed_Control_Update_delay_ms_cnt = 0;}
    if (Filter_Q_Torque_Updata_delay_ms_cnt++ == 1) {Filter_Q_Torque_Updata_delay_ms_cnt = 0;}
    if (PID_Rad_Control_Update_delay_ms_cnt++ == 1) {PID_Rad_Control_Update_delay_ms_cnt = 0;}
    if (test_switch_delay_ms_cnt++ == test_Switch_set) {test_switch_delay_ms_cnt = 0;}
    
    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP1);
}



































// void Drv8313_over_zero_when_Vlot_Control(){
//     if (DRV8313_Data.OUT1_VM_percent <= 0.0f) {DRV8313_Data.OUT1_VM_percent = 0.0f;}
//     if (DRV8313_Data.OUT2_VM_percent <= 0.0f) {DRV8313_Data.OUT2_VM_percent = 0.0f;}
//     if (DRV8313_Data.OUT3_VM_percent <= 0.0f) {DRV8313_Data.OUT3_VM_percent = 0.0f;}

// }

// void Drv8313_half_vlot_when_Vlot_Control(){
//     DRV8313_Data.OUT1_VM_percent = DRV8313_Data.OUT1_VM_percent / 3 + 0.5;
//     DRV8313_Data.OUT2_VM_percent = DRV8313_Data.OUT2_VM_percent / 3 + 0.5;
//     DRV8313_Data.OUT3_VM_percent = DRV8313_Data.OUT3_VM_percent / 3 + 0.5;
// }


// void test(){
//     DRV8313_Data.OUT1_VM_percent = 0.5;
//     DRV8313_Data.OUT2_VM_percent = 0.5;
//     DRV8313_Data.OUT3_VM_percent = 0.5;
//     _DRV8313_Pull_Data();
// }

// float now_abs_elec_rad = 0;
// float power_and_dir_percent = 0.125;// -1 ~ 1;


// uint32_t Now_Time_us;
// uint32_t above_Time_us;
// float target_FOC_Opening_Speed = 3;
// void test_FOC_Speed_Opening(){
//     Now_Time_us = 0xFFFFFFFF - CPUTimer_getTimerCount(FOC_Timer_BASE); //  0xFFFFFFFF到0x00000000000递减的然后重置为 0xFFFFFF继续
//     // 不确定时间的微分 前后的两次的时间
//     float diff_time_second = (float)(Now_Time_us - above_Time_us) / 1000000.0f;
//         // 过去(above_Time_us)在现在(Now_Time_us)前面 -> 发生溢出
//     if(above_Time_us > Now_Time_us) {diff_time_second = (0xFFFFFFFF - Now_Time_us) + above_Time_us;};
//     // 速度是target_angele_speed_Rad 单位机械弧度每秒 那在微分里机械角度要转多少弧度
//     float diff_rad = diff_time_second * target_FOC_Opening_Speed;
//     // 实际的电角度(磁场生成的实际角度) 电角度是小齿轮 机械角度是大齿轮,要让机械角度转5° 电角度要转35°（机械角度 x 极对数）
//     float diff_electon_rad = diff_rad * Pole_Pairs;
//     // 转换成[0, 2PI]的绝对电角度 磁场只能生成绝对角度
//     now_abs_elec_rad += diff_electon_rad; // 大于 2PI会用下面那个拉回来
//     now_abs_elec_rad = _normarlizeRad(now_abs_elec_rad);
    
//     // 数字处理 : 将绝对电角度分解成三相电流，电流通过线圈产生定向磁场，生成磁场的方向与最后的机械角度不挂钩！！！！定向磁场是为了形成力矩控制旋转
//     FOC_three_phrase_Result_to_Drv8313(
//         FOC_Abs_elec_Rad_POS_to_three_phase_current(
//             FOC_Now_Abs_elec_Rad_Force_POS_To_FOC_Abs_elec_Rad_POS(
//                 (FOC_Hope_Abs_elec_FORCE_typedef){0, power_and_dir_percent, now_abs_elec_rad} )));
//     Drv8313_over_zero_when_Vlot_Control();
//     //驱动
//     _DRV8313_Pull_Data();
//     //debug用
//     Build_in_LED_Toggle();

//     above_Time_us = Now_Time_us;

// }


// float target_FOC_control_Rad  = 0;
// float Pi_K = 0.5;
// int8_t dir = 1;
// void test_FOC_Rad_Control(){
    
//     now_abs_elec_rad = _normarlizeRad((float)( AS5600_Data.Angle_Rad * Pole_Pairs ));
//     power_and_dir_percent = (Pi_K) * ((target_FOC_control_Rad - (dir) *AS5600_Data.Angle_Rad_Total) / (2 * M_PI)); // 当power_and_dir_percent是负数时反向电压不好生成（真的？）
//     // 数字处理 : 将绝对电角度分解成三相电流，电流通过线圈产生定向磁场，生成磁场的方向与最后的机械角度不挂钩！！！！定向磁场是为了在abs_hope_elec_rad上形成力矩控制旋转
//     FOC_three_phrase_Result_to_Drv8313(
//         FOC_Abs_elec_Rad_POS_to_three_phase_current(
//             FOC_Now_Abs_elec_Rad_Force_POS_To_FOC_Abs_elec_Rad_POS( 
//                 (FOC_Hope_Abs_elec_FORCE_typedef){0, power_and_dir_percent, now_abs_elec_rad} )));
//     Drv8313_half_vlot_when_Vlot_Control();
//     //驱动
//     _DRV8313_Pull_Data();
//     //debug用
//     Build_in_LED_Toggle();
// }
