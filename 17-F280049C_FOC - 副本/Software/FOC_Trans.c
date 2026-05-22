#include "FOC_Trans.h"



// 直接做两步 从测量的三相电流和角度直接到dq坐标系(旋转坐标系)
void FOC_Update_three_phase_vlot_From_vlot_Elec_Rad_Torque(){
    FOC_Controlled_Vlot_Vector_Show_from_Abs_Elec_Rad_Torque_to_alpha_beta_Vector();
    FOC_Controlled_Vlot_Vector_Show_from_alpha_beta_Vector_to_three_phase_vlot();
}


// 直接做两步 从测量的三相电流和角度直接到dq坐标系(旋转坐标系)
void FOC_Update_Current_Elec_Rad_Torque_From_Measure_Data(){
    FOC_Current_Vector_Show_from_three_phase_current_to_alpha_beta_Vector();
    FOC_Current_Vector_Show_from_alpha_beta_Vector_to_Abs_elec_rad_Torque();
}

///////////////////////
//      基础实现
////////////////////////

// 三相电流(a,b,c)到dq坐标系(旋转坐标系)
FOC_measured_data_typedef FOC_measured_data;
FOC_Current_Vector_Show_IN_alpha_beta_Vector_typedef FOC_Current_Vector_Show_IN_alpha_beta_Vector;
FOC_Current_Vector_Show_IN_Abs_elec_rad_Torque_Vector_typedef FOC_Current_Vector_Show_IN_Abs_elec_rad_Torque_Vector;
// 我想要名字能表意，如果结构体名字上不能表意，我就得在注释里写清楚了，我不想老是翻注释啊啊啊


// 将三相电流(a,b,c)转换到αβ坐标系(静止坐标系)
// 输入：三相电流
// 输出：αβ坐标系下的电流分量
void FOC_Current_Vector_Show_from_three_phase_current_to_alpha_beta_Vector() {  
    // Clarke变换公式
    // α = a
    // β = (a + 2b)/√3
    // 这里使用的是简化版的Clarke变换（不包含缩放因子2/3）
    FOC_Current_Vector_Show_IN_alpha_beta_Vector.current_alpha = FOC_measured_data.current_a - 0.5f * FOC_measured_data.current_b - 0.5 * FOC_measured_data.current_c;
    FOC_Current_Vector_Show_IN_alpha_beta_Vector.current_beta = sqrtf(3.0f) * 0.5f * FOC_measured_data.current_b - sqrtf(3.0f) * 0.5f * FOC_measured_data.current_c;
}

// 将αβ坐标系(静止坐标系)转换到dq坐标系(旋转坐标系)
// 输入：αβ坐标系下的电流分量，以及当前电角度
// 输出：dq坐标系下的电流分量（Id对应励磁电流，Iq对应转矩电流）
void FOC_Current_Vector_Show_from_alpha_beta_Vector_to_Abs_elec_rad_Torque() {  
    // Park变换公式
    // Id = α·cos(θ) + β·sin(θ)
    // Iq = -α·sin(θ) + β·cos(θ)
    float Abs_Elec_Rad = FOC_Machine_rad_to_Abs_Elec_Rad();
    FOC_Current_Vector_Show_IN_Abs_elec_rad_Torque_Vector.current_D = cosf(Abs_Elec_Rad) * FOC_Current_Vector_Show_IN_alpha_beta_Vector.current_alpha + sinf(Abs_Elec_Rad) * FOC_Current_Vector_Show_IN_alpha_beta_Vector.current_beta;
    FOC_Current_Vector_Show_IN_Abs_elec_rad_Torque_Vector.current_Q_Torque = -sinf(Abs_Elec_Rad) * FOC_Current_Vector_Show_IN_alpha_beta_Vector.current_alpha + cosf(Abs_Elec_Rad) * FOC_Current_Vector_Show_IN_alpha_beta_Vector.current_beta;
    FOC_Current_Vector_Show_IN_Abs_elec_rad_Torque_Vector.Abs_Elec_Rad_Pos = Abs_Elec_Rad; // 保存当前电角度

}


// 电压向量去三相电
FOC_Contorlled_Vlot_Vector_Show_IN_Abs_Elec_Rad_Torque_typedef FOC_Contorlled_Vlot_Vector_Show_IN_Abs_Elec_Rad_Torque;
FOC_Contorlled_Vlot_Vector_Show_IN_alpha_beta_Vector_typedef FOC_Contorlled_Vlot_Vector_Show_IN_alpha_beta_Vector;
FOC_Contorlled_Vlot_Vector_Show_IN_Three_Phase_Vlot_Percent_typedef FOC_Contorlled_Vlot_Vector_Show_IN_Three_Phase_Vlot_Percent;

// 将dq坐标系(旋转坐标系)转换到αβ坐标系(静止坐标系)
// 输入：dq坐标系下的电流分量（Id对应励磁电流，Iq对应转矩电流）
// 输出：αβ坐标系下的电流分量，以及当前电角度
// D对应磁铁N极(x轴) 期望电角度在abs_electronic_rad时，则在FOC_FORCE(通常是D=0的垂直方向)的方向生成一个力 生成磁场的方向与最后的机械角度不挂钩！！！FOC没法直接控制角度所以控制旋转是必要的
void FOC_Controlled_Vlot_Vector_Show_from_Abs_Elec_Rad_Torque_to_alpha_beta_Vector(){
    FOC_Contorlled_Vlot_Vector_Show_IN_alpha_beta_Vector.vlot_alpha = FOC_Contorlled_Vlot_Vector_Show_IN_Abs_Elec_Rad_Torque.vlot_D * cosf(FOC_Contorlled_Vlot_Vector_Show_IN_Abs_Elec_Rad_Torque.Abs_Elec_Rad_Pos) - FOC_Contorlled_Vlot_Vector_Show_IN_Abs_Elec_Rad_Torque.vlot_Q_Torque * sinf(FOC_Contorlled_Vlot_Vector_Show_IN_Abs_Elec_Rad_Torque.Abs_Elec_Rad_Pos);
    FOC_Contorlled_Vlot_Vector_Show_IN_alpha_beta_Vector.vlot_beta = FOC_Contorlled_Vlot_Vector_Show_IN_Abs_Elec_Rad_Torque.vlot_Q_Torque * cosf(FOC_Contorlled_Vlot_Vector_Show_IN_Abs_Elec_Rad_Torque.Abs_Elec_Rad_Pos) + FOC_Contorlled_Vlot_Vector_Show_IN_Abs_Elec_Rad_Torque.vlot_D * sinf(FOC_Contorlled_Vlot_Vector_Show_IN_Abs_Elec_Rad_Torque.Abs_Elec_Rad_Pos);
}
// αβ坐标系(静止坐标系)转换到将三相电流(a,b,c)
// 输入：αβ坐标系下的电流分量
// 输出：三相电流
// alpha对应a相(x轴)（DRV8313里的OUT1) 电角度不能控制电机的角度，这个电角度只是用来生成磁场的方向用的, 生成磁场的方向与最后的机械角度不挂钩！！！！定向磁场是为了形成力矩控制旋转
void FOC_Controlled_Vlot_Vector_Show_from_alpha_beta_Vector_to_three_phase_vlot(){

    FOC_Contorlled_Vlot_Vector_Show_IN_Three_Phase_Vlot_Percent.vlot_a = FOC_Contorlled_Vlot_Vector_Show_IN_alpha_beta_Vector.vlot_alpha;
    FOC_Contorlled_Vlot_Vector_Show_IN_Three_Phase_Vlot_Percent.vlot_b = ( sqrtf(3.0f) * FOC_Contorlled_Vlot_Vector_Show_IN_alpha_beta_Vector.vlot_beta - FOC_Contorlled_Vlot_Vector_Show_IN_alpha_beta_Vector.vlot_alpha ) / 2; ;
    FOC_Contorlled_Vlot_Vector_Show_IN_Three_Phase_Vlot_Percent.vlot_c = ( -FOC_Contorlled_Vlot_Vector_Show_IN_alpha_beta_Vector.vlot_alpha - sqrtf(3.0f) * FOC_Contorlled_Vlot_Vector_Show_IN_alpha_beta_Vector.vlot_beta ) / 2; ;
}




// 电角度还是715度处理按315处理
float FOC_Machine_rad_to_Abs_Elec_Rad(){
    return FOC_normarlizeRad((float)( FOC_measured_data.Machine_Rad * Pole_Pairs ));
}

float FOC_normarlizeRad(float rad){
    // 调整到 [0, 2π)
    while (rad >= 2.0f * M_PI) {
        rad -= 2.0f * M_PI;
    }
    while (rad < 0.0f) {
        rad += 2.0f * M_PI;
    }
    return rad;
}



