#ifndef __BUILD_IN_LED_H
#define __BUILD_IN_LED_H

#define TMS32F280049C_version

#include "FOC.h"

// 根据选择的平台编译不同的代码
#ifdef TMS32F280049C_version
    // TI平台相关定义
    #include "driverlib.h"
    #include "device.h"
    #include "board.h"

    #define Build_in_LED_PIN 23
    #define Build_in_LED_Clr()  GPIO_writePin(Build_in_LED_PIN, 0)
    #define Build_in_LED_Set()  GPIO_writePin(Build_in_LED_PIN, 1)
    #define Build_in_LED_Toggle() GPIO_togglePin(Build_in_LED_PIN)

    #define Build_in_Delay_us(us) DEVICE_DELAY_US(us)
    #define Build_in_Delay_ms(ms) DEVICE_DELAY_US((unsigned long long)(ms) * 1000) // 将宏定义中的乘法结果转为 64 位整数（如 unsigned long long），确保运算不溢出

#elif defined(STM32f103_version)
    // STM32平台相关定义


#else
    // 如果没有定义任何平台，给出错误提示
    #error "请定义USE_STM32或USE_TI来选择目标平台,例如#define TMS32F280049C_version"
#endif

#define log_SCI(str) Build_in_SCI_WriteString(str)
extern void Build_in_SCI_WriteString(const char *str);

#endif /* LED_BLINK_H */    


