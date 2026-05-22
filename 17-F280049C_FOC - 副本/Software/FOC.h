#ifndef __FOC_H
#define __FOC_H
#define TMS32F280049C_version
// 根据选择的平台编译不同的代码
#ifdef TMS32F280049C_version
    // TI平台相关定义
    #include "board.h"
    #include "device.h"
    #include "driverlib.h"

    #define Timestamp_us_Count() CPUTimer_getTimerCount(Cnt_Timer_BASE)
    #define Timestamp_us_period 0xFFFFFFFF
    
#elif defined(STM32f103_version)
    // STM32平台相关定义
    #define INA199A_SCL_PORT GPIOB
    #define INA199A_SCL_PIN GPIO_PIN_2

#else
    // 如果没有定义任何平台，给出错误提示
    #error "请定义USE_STM32或USE_TI来选择目标平台,例如#define TMS32F280049C_version"
#endif

#include "FOC_Mode.h"


#include "Build_in-Led.h"
#include "AS5600.h"
#include "INA199A1.h"
#include "DRV8313.h"


extern uint16_t PID_Current_Vlot_Trans_Current_Vlot_Trans_Updata_delay_ms_cnt;
extern uint16_t Filter_Q_Torque_Updata_delay_ms_cnt;
extern uint16_t Log_Delay_ms_cnt;
#define VM_MAX 12.6f


extern void FOC_Init();
extern void Build_in_SCI_print();

void test();






void test_FOC_Mode_Speed_Control();
void test_FOC_Q_Torque_Control();
void test_current_BQ();
void test_Vlot_BQ();
void test_Switch();
#endif



