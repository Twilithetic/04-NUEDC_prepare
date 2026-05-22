#ifndef __INA199A1_H
#define __INA199A1_H

#define TMS32F280049C_version

#include "Build_in-Led.h"

// 根据选择的平台编译不同的代码
#ifdef TMS32F280049C_version
    // TI平台相关定义
    #include "device.h"
    #include "driverlib.h"
    
#elif defined(STM32f103_version)
    // STM32平台相关定义
    #define INA199A_SCL_PORT GPIOB
    #define INA199A_SCL_PIN GPIO_PIN_2

#else
    // 如果没有定义任何平台，给出错误提示
    #error "请定义USE_STM32或USE_TI来选择目标平台,例如#define TMS32F280049C_version"
#endif

extern float INA199A1_Rshunt; // 0.02Ω
extern float INA199A1_VREF; // 1.65V

typedef struct 
{       
    float Sense_1_current; // A
    float Sense_2_current;
    float Sense_3_current;

} INA199A1_Data_typedef;

typedef struct
{
    float Sense_1_current_bias;
    float Sense_2_current_bias;
    float Sense_3_current_bias;
} INA199A1_Bias_Data_typedef;

extern INA199A1_Data_typedef INA199A1_Data; // 显式初始化
extern INA199A1_Bias_Data_typedef INA199A1_Bias_Data;

void INA199A1_Init();
void _Updata_INA199A_Data();
void _Updata_INA199A_Data_no_bias();



#endif // !__INA199A1_H

