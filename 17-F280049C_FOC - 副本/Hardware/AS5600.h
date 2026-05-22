#ifndef __AS5600_H
#define __AS5600_H

#include "math.h"
#include "stdbool.h"
#include "Build_in-Led.h"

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

#define AS5600_ADDRESS_W 0x6C
#define AS5600_ADDRESS_R 0x6D


// #define AS5600_SCL_PORT GPIOB
// #define AS5600_SDA_PORT 3
#define AS5600_SCL_PIN 13 
#define AS5600_SDA_PIN 40

typedef struct 
{
    uint8_t AGC; //ex: 128 磁场强度正常范围: AGC=50-200, magnitude=500-4000
    uint16_t Raw; // 0 - 4096;
    float Angle; // ex: 19.1度
    float Angle_Rad;// 弧度制角度 [0, 2PI]
    float Angle_Rad_Total;
    float Angle_Rad_Speed;
    
} AS5600_Data_typedef;

extern AS5600_Data_typedef AS5600_Data; // 显式初始化
extern uint16_t AS5600_Updata_delay_ms_cnt;


#define AS5600_Delay_us(us) DEVICE_DELAY_US(us)
#define AS5600_SCL_Clr()  GPIO_writePin(AS5600_SCL_PIN, 0)
#define AS5600_SCL_Set()  GPIO_writePin(AS5600_SCL_PIN, 1)
#define AS5600_SDA_Clr()  GPIO_writePin(AS5600_SDA_PIN, 0)
#define AS5600_SDA_Set()  GPIO_writePin(AS5600_SDA_PIN, 1)
#define AS5600_SDA_Read()  GPIO_readPin(AS5600_SDA_PIN)
#define AS5600_SCL_Read()  GPIO_readPin(AS5600_SCL_PIN)

void AS5600_Init(void);

void AS5600_Configure_ZERO_Angle_in_Hardware(void);

void Updata_AS5600_Data();

void AS5600_Update_Angle_Rad_Speed();

void Updata_Angle_Data();

void Updata_AGC_Data();

void _init_config(void);

void _init_config_SF_FTH(void);

void AS5600_Test_ack();

void AS5600_Start(void);

void AS5600_SendByte(uint8_t byte);

bool AS5600_ReceiveAck(void);

uint8_t AS5600_ReceiveByte(void);

void AS5600_SendAck_Continue();

void AS5600_SendAck_Done();

void AS5600_Stop(void);

// AS5600寄存器地址定义
#define AS5600_ZMCO       0x00  // 自动调零配置
#define AS5600_ZPOS_H     0x01  // 零点位置高位
#define AS5600_ZPOS_L     0x02  // 零点位置低位
#define AS5600_MPOS_H     0x03  // 最大位置高位
#define AS5600_MPOS_L     0x04  // 最大位置低位
#define AS5600_MANG_H     0x05  // 最大角度高位
#define AS5600_MANG_L     0x06  // 最大角度低位
#define AS5600_CONF_H     0x07  // 配置寄存器高位
#define AS5600_CONF_L     0x08  // 配置寄存器低位
#define AS5600_RAWANG_H   0x0C  // 原始角度高位
#define AS5600_RAWANG_L   0x0D  // 原始角度低位
#define AS5600_ANGLE_H    0x0E  // 角度值高位（带动态校准）
#define AS5600_ANGLE_L    0x0F  // 角度值低位
#define AS5600_STATUS     0x0B  // 状态寄存器
#define AS5600_AGC        0x1A  // 自动增益控制

#define AS5600_MAGN_H     0x1B  // 磁场强度高位
#define AS5600_MAGN_L     0x1C  // 磁场强度低位
#endif // !__AS5600_H

