#ifndef __FOC_Trans_H
#define __FOC_Trans_H

#include "FOC.h"
#include "stdio.h"
#include "math.h"



#define  Pole_Pairs 7 // 极对数：7 dian角度 = 机械角度 x 极对数 

// 传感器收集到的数据 三相电流(电流向量) 和 机械角度
typedef struct 
{
    float current_a; // 0.0-1.0
    float current_b;
    float current_c;
    float Machine_Rad;
    float Machine_Rad_Speed;
    float Machine_Rad_Total;
} FOC_measured_data_typedef;

extern FOC_measured_data_typedef FOC_measured_data;

// 相同的电流向量 但是由 alpha 和 beta 表示 
typedef struct 
{
    float current_alpha;// alpha对应a相(x轴)（DRV8313里的OUT1)
    float current_beta;

} FOC_Current_Vector_Show_IN_alpha_beta_Vector_typedef;

extern FOC_Current_Vector_Show_IN_alpha_beta_Vector_typedef FOC_Curent_Vector_Show_IN_alpha_beta;

// 相同的电流向量 进一步用 电角度 和 力矩 表示
typedef struct 
{
    float current_D;// D对应磁铁N极(x轴) 单位是A
    float current_Q_Torque;// 力矩 0 - 1  单位是A 希望是0.5A就是0.5
    float Abs_Elec_Rad_Pos;
} FOC_Current_Vector_Show_IN_Abs_elec_rad_Torque_Vector_typedef;

extern FOC_Current_Vector_Show_IN_Abs_elec_rad_Torque_Vector_typedef FOC_Current_Vector_Show_IN_Abs_elec_rad_Torque_Vector;

// 被控制的 电压向量 （电角度 和 力矩 表示）
typedef struct 
{
    float vlot_D;// D对应磁铁N极(x轴) 单位是A
    float vlot_Q_Torque;// 力矩 0 - 1  单位是A 希望是0.5A就是0.5
    float Abs_Elec_Rad_Pos;
} FOC_Contorlled_Vlot_Vector_Show_IN_Abs_Elec_Rad_Torque_typedef;

extern FOC_Contorlled_Vlot_Vector_Show_IN_Abs_Elec_Rad_Torque_typedef FOC_Contorlled_Vlot_Vector_Show_IN_Abs_Elec_Rad_Torque;

// 被控制的 电压向量 （alpha 和 beta 表示）
typedef struct 
{
    float vlot_alpha;// alpha对应a相(x轴)（DRV8313里的OUT1)
    float vlot_beta;

} FOC_Contorlled_Vlot_Vector_Show_IN_alpha_beta_Vector_typedef;

extern FOC_Contorlled_Vlot_Vector_Show_IN_alpha_beta_Vector_typedef FOC_Contorlled_Vlot_Vector_Show_IN_alpha_beta_Vector;


// 被控制的 电压向量 （三相电压分量（有可能是负的） 表示）
typedef struct 
{
    float vlot_a; // 0.0-1.0
    float vlot_b;
    float vlot_c;

} FOC_Contorlled_Vlot_Vector_Show_IN_Three_Phase_Vlot_Percent_typedef;

extern FOC_Contorlled_Vlot_Vector_Show_IN_Three_Phase_Vlot_Percent_typedef FOC_Contorlled_Vlot_Vector_Show_IN_Three_Phase_Vlot_Percent;

void _FOC_three_phrase_Result_to_Drv8313();
void _FOC_Updata_Measure_data();
void FOC_Update_three_phase_vlot_From_vlot_Elec_Rad_Torque();
void FOC_Update_Current_Elec_Rad_Torque_From_Measure_Data();
void FOC_Current_Vector_Show_from_three_phase_current_to_alpha_beta_Vector();
void FOC_Current_Vector_Show_from_alpha_beta_Vector_to_Abs_elec_rad_Torque() ;
void FOC_Controlled_Vlot_Vector_Show_from_Abs_Elec_Rad_Torque_to_alpha_beta_Vector();
void FOC_Controlled_Vlot_Vector_Show_from_alpha_beta_Vector_to_three_phase_vlot();
float FOC_Machine_rad_to_Abs_Elec_Rad();
float FOC_normarlizeRad(float rad);




#endif
