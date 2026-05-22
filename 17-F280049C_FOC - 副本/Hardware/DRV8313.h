#ifndef __DRV8313_H
#define __DRV8313_H

#define TMS32F280049C_version

#include "Build_in-Led.h"

// 根据选择的平台编译不同的代码
#ifdef TMS32F280049C_version
    // TI平台相关定义
    #include "device.h"
    #include "board.h"
    #include "driverlib.h"
    // 引脚定义
    #define DRV8313_EN1_PIN 30
    #define DRV8313_EN2_PIN 58
    #define DRV8313_EN3_PIN 25
    // 基础操作定义
    #define DRV8313_EN1_Clr()  GPIO_writePin(DRV8313_EN1_PIN, 0)
    #define DRV8313_EN1_Set()  GPIO_writePin(DRV8313_EN1_PIN, 1)

    #define DRV8313_EN2_Clr()  GPIO_writePin(DRV8313_EN2_PIN, 0)
    #define DRV8313_EN2_Set()  GPIO_writePin(DRV8313_EN2_PIN, 1)

    #define DRV8313_EN3_Clr()  GPIO_writePin(DRV8313_EN3_PIN, 0)
    #define DRV8313_EN3_Set()  GPIO_writePin(DRV8313_EN3_PIN, 1)


    // #define DRV8313_SDA_Read()  GPIO_readPin(DRV8313_SDA_PIN)
    // #define DRV8313_SCL_Read()  GPIO_readPin(DRV8313_SCL_PIN)

    
#elif defined(STM32f103_version)
    // STM32平台相关定义


#else
    // 如果没有定义任何平台，给出错误提示
    #error "请定义USE_STM32或USE_TI来选择目标平台,例如#define TMS32F280049C_version"
#endif




typedef struct 
{
    float VM_OUT1; // 0.0-1.0
    float VM_OUT2;
    float VM_OUT3;

} DRV8313_Data_typedef;

extern DRV8313_Data_typedef DRV8313_Data; // 显式初始化


void DRV8313_Init(void);

void _DRV8313_Pull_Data();

#endif // !__DRV8313_H

