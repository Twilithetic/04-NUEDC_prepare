
#include "AS5600.h"


AS5600_Data_typedef AS5600_Data;

void AS5600_Init(void)
{
    AS5600_SDA_Set();
    AS5600_SCL_Set();

    // 配置参数说明:
    // - PWM频率: 11 = 10kHz (适用于高速电机)
    // - 输出模式: 00 = 模拟输出 (不适用于FOC，仅用于调试)
    // - 角度更新频率: 11 = 8192Hz (最高速，适合高速电机)
    // - 滤波设置: 11 = 快速滤波 (响应快，减少相位延迟)
    // - 慢速滤波: 000 = 禁用 (使用快速滤波)
    _init_config();

}

void AS5600_Configure_ZERO_Angle_in_Hardware(void){
    uint8_t DataL,DataH;
//     步骤1 启动AS5600
//     步骤2 将磁铁转到起始位置。
//     步骤3 读取RAWANGLE寄存器。
//           将RAWANGLE值写入ZPOS寄存器。
//           等待至少1毫秒。
//     步骤4 沿DIR引脚上的电平（GND为顺时针方向，VDD为逆时针方向）定义的方向旋转磁铁至停止位置。）
//           旋转量必须大于18度。
//     步骤5 读取RAWANGLE寄存器。
//           将RAWANGLE值写入MPOS寄存器。
//           等待至少1毫秒。
    // 读取RAW ANGLE的值 高位11:8在 DataH, 低位7:0在DataL
    AS5600_Start();
    AS5600_SendByte(AS5600_ADDRESS_W);
    AS5600_ReceiveAck();
    AS5600_SendByte(AS5600_RAWANG_H);
    AS5600_ReceiveAck();

    AS5600_SCL_Clr();// Start要额外拉低一次 完成AS5600_ReceiveAck的时序， AS5600_ReceiveAck在CLK置1后就不动了而start又不会把先CLK置0，其他的AS5600_SendByte也是在完成后CLK置1的
    AS5600_Delay_us(1);
    AS5600_Start();
    AS5600_SendByte(AS5600_ADDRESS_R);
    AS5600_ReceiveAck();
    // AS5600_Voltage_L
    DataH = AS5600_ReceiveByte();
    AS5600_SendAck_Continue();
    DataL = AS5600_ReceiveByte();
    AS5600_SendAck_Done();
    AS5600_Stop();

    // 把RAW ANGEL写入 MPOS
    AS5600_Start();
    AS5600_SendByte(AS5600_ADDRESS_W);
    AS5600_ReceiveAck();
    AS5600_SendByte(AS5600_ZPOS_H);
    AS5600_ReceiveAck();
    AS5600_SendByte(DataH);
    AS5600_ReceiveAck();
    AS5600_SendByte(DataL);
    AS5600_ReceiveAck();
    AS5600_Stop();
    
    DEVICE_DELAY_US(2000);

}

void Updata_AS5600_Data(){
    Updata_AGC_Data();
    Updata_Angle_Data();
}
const float ANGLE_THRESHOLD = 0.001f;
float above_abs_rad = 0.0f; // 上一次绝对角度（弧度，0~2π）
int32_t circle_cnt = 0;    // 圈数（正转+1，反转-1）
void Updata_Angle_Data(){
    uint16_t Angle_Raw;
    AS5600_Start();
    AS5600_SendByte(AS5600_ADDRESS_W); // 发送 AS5600_ADDRESS_W
    AS5600_ReceiveAck();
    AS5600_SendByte(AS5600_ANGLE_H); // 发送 AS5600_ANGLE_H
    AS5600_ReceiveAck();

    AS5600_SCL_Clr();// Start要额外拉低一次 完成AS5600_ReceiveAck的时序， AS5600_ReceiveAck在CLK置1后就不动了而start又不会把先CLK置0，其他的AS5600_SendByte也是在完成后CLK置1的
    AS5600_Delay_us(1);
    AS5600_Start(); 
    AS5600_SendByte(AS5600_ADDRESS_R); // 发送 AS5600_ADDRESS_R
    AS5600_ReceiveAck();
    // AS5600_ANGLE_H
    Angle_Raw = AS5600_ReceiveByte(); // 接收 AS5600_ANGLE_H
    AS5600_SendAck_Continue();
    Angle_Raw = ( Angle_Raw << 8 ) | AS5600_ReceiveByte(); // 读取 AS5600_ANGLE_L
    AS5600_SendAck_Done();
    AS5600_Stop();
    AS5600_Data.Raw = Angle_Raw;
    AS5600_Data.Angle = (float)( Angle_Raw * (360.0f / 4096.0f) );
    AS5600_Data.Angle_Rad = (float)( Angle_Raw * (2 * M_PI / 4096.0f) ); // 转换为0-2π弧度
    
    // 多圈累计功能
    // 新增：计算当前角度与上一次角度的差值（考虑跨0点情况）
    float angle_diff = AS5600_Data.Angle_Rad - above_abs_rad;
    // 规范化到[-π, π]
    if (angle_diff > M_PI) angle_diff -= 2*M_PI;
    if (angle_diff < -M_PI) angle_diff += 2*M_PI;
    
    // 只有角度变化超过阈值时，才更新累计角度
    if (fabs(angle_diff) >= ANGLE_THRESHOLD) {
        // 检测圈数变化（正转：角度从2π附近跳到0附近，圈数+1；反转反之）
        if (AS5600_Data.Angle_Rad < above_abs_rad - M_PI) {// 正转多一圈（如350°→10°，差-340°≈-1.89π < -π）
            circle_cnt++;
        } else if (AS5600_Data.Angle_Rad > above_abs_rad + M_PI) {// 反转少一圈（如10°→350°，差+340°≈+1.89π > +π）
            circle_cnt--;
        }
        
        // 计算累计角度（多圈角度，单位：弧度）
        AS5600_Data.Angle_Rad_Total = circle_cnt * 2*M_PI + AS5600_Data.Angle_Rad;
        
        // 更新上一次角度
        above_abs_rad = AS5600_Data.Angle_Rad;
    }
    // 否则：Angle_Rad_Total保持不变，不累计微小波动
}


static float last_total_rad = 0.0f; // 上一次的累计角度
static int32_t AS5600_Now_Time_us;
static uint32_t AS5600_above_Time_us;
uint16_t AS5600_Updata_delay_ms_cnt;
void AS5600_Update_Angle_Rad_Speed(){
    // 控制更新频率 太快 浮点数太小算不出 只能1PI 2PI的变
    if (AS5600_Updata_delay_ms_cnt) return;
    AS5600_Updata_delay_ms_cnt = 1;
    AS5600_Now_Time_us = Timestamp_us_period - Timestamp_us_Count(); //  0xFFFFFFFF到0x00000000000递减的然后重置为 0xFFFFFF继续
    // 不确定时间的微分 前后的两次的时间 在准确时间的计数中断里可以稳定为1ms更新一次
    float dt = (float)(AS5600_Now_Time_us - AS5600_above_Time_us); // dt 单位：second
    // 过去(above_Time_us)在现在(Now_Time_us)前面 -> 发生溢出
    if(AS5600_above_Time_us > AS5600_Now_Time_us) {dt = (Timestamp_us_period - AS5600_Now_Time_us) + AS5600_above_Time_us;};
    dt = dt / 1000000.0f;

    // 计算角度变化量
    float angle_delta = AS5600_Data.Angle_Rad_Total - last_total_rad;

    // 容差 好坏的float 人类的十进制太逊了0.002弧度（0.104°）
    if (fabs(angle_delta) < 0.002f) {angle_delta = 0.0f;}

    // 计算角速度 (rad/s)
    AS5600_Data.Angle_Rad_Speed = angle_delta / dt;

    // 更新上一次的累计角度和时间
    last_total_rad = AS5600_Data.Angle_Rad_Total;
    AS5600_above_Time_us = AS5600_Now_Time_us;
}



void Updata_AGC_Data(){
    AS5600_Start();
    AS5600_SendByte(AS5600_ADDRESS_W); // 发送 AS5600_ADDRESS_W
    AS5600_ReceiveAck();
    AS5600_SendByte(AS5600_AGC); // 发送 AS5600_AGC
    AS5600_ReceiveAck();

    AS5600_SCL_Clr();// Start要额外拉低一次 完成AS5600_ReceiveAck的时序， AS5600_ReceiveAck在CLK置1后就不动了而start又不会把先CLK置0，其他的AS5600_SendByte也是在完成后CLK置1的
    AS5600_Delay_us(1);
    AS5600_Start(); 
    AS5600_SendByte(AS5600_ADDRESS_R); // 发送 AS5600_ADDRESS_R
    AS5600_ReceiveAck();
    // AS5600_ANGLE_H
    AS5600_Data.AGC = AS5600_ReceiveByte(); // 接收 AS5600_AGC
    AS5600_SendAck_Done();
    AS5600_Stop();
}

void _init_config(void){
    _init_config_SF_FTH(); // 滤波器延迟最小 + 开启快速滤波(超过一定角度直接更新数据)



}

void _init_config_SF_FTH(void){
    uint16_t Conf = 0;

    // 读取RAW ANGLE的值 高位11:8在 DataH, 低位7:0在DataL
    AS5600_Start();
    AS5600_SendByte(AS5600_ADDRESS_W);// 发送 AS5600_ADDRESS_W
    AS5600_ReceiveAck();
    AS5600_SendByte(AS5600_CONF_H);// 发送 AS5600_CONF_H
    AS5600_ReceiveAck();

    AS5600_SCL_Clr();// Start要额外拉低一次 完成AS5600_ReceiveAck的时序， AS5600_ReceiveAck在CLK置1后就不动了而start又不会把先CLK置0，其他的AS5600_SendByte也是在完成后CLK置1的
    AS5600_Delay_us(1);
    AS5600_Start();
    AS5600_SendByte(AS5600_ADDRESS_R);// 发送 AS5600_ADDRESS_R
    AS5600_ReceiveAck();
    // AS5600_Voltage_L
    Conf = AS5600_ReceiveByte();// 接收 AS5600_CONF_H
    AS5600_SendAck_Continue();
    Conf = (Conf << 8 ) | AS5600_ReceiveByte();// 接收 AS5600_CONF_L
    AS5600_SendAck_Done();
    AS5600_Stop();

    Conf &= ~(0b11 << 8); // 清除 SF 位
    Conf |= (0b11 << 8);  // 设置 SF = 11 延迟最低

    // 设置快速滤波阈值为10 LSB（FTH=111）
    Conf &= ~(0b001 << 10); // 清除 FTH 位
    Conf |= (0b001 << 10); // 设置 FTH = 001 超过不到0.5度立即刷新


    // 把RAW ANGEL写入 MPOS
    AS5600_Start();
    AS5600_SendByte(AS5600_ADDRESS_W); // 发送 AS5600_ADDRESS_W
    AS5600_ReceiveAck();
    AS5600_SendByte(AS5600_CONF_H);// 发送 AS5600_CONF_H
    AS5600_ReceiveAck();
    AS5600_SendByte((Conf >> 8) & 0xFF);// 发送 AS5600_CONF_H的数据
    AS5600_ReceiveAck();
    AS5600_SendByte(Conf & 0xFF);// 发送 AS5600_CONF_L的数据
    AS5600_ReceiveAck();
    AS5600_Stop();
    
}
//******************************** */
//            I2C 实现
//******************************** */

/// @brief 这个函数会在I2C上 发送一个字节 有Ack LED会亮 [AS5600_ADDRESS_W]
void AS5600_Test_ack(){
    AS5600_Start();
    AS5600_SendByte(AS5600_ADDRESS_W);
    if(AS5600_ReceiveAck()){
      Build_in_LED_Clr();
    } else  
    {
      Build_in_LED_Set();
    }
    
    AS5600_Stop();
    // HAL_Delay(100);
}

/// @brief 在SCL 置1时 如果SDA从1到0 是开始时序（读取数据时 SCL同样SCL置1 但SDA不应该变化）
/// @param  
void AS5600_Start(void){
    AS5600_SDA_Set();
    AS5600_Delay_us(1);
    AS5600_SCL_Set();
    AS5600_Delay_us(1);
    AS5600_SDA_Clr();
    AS5600_Delay_us(1); 
}


/// @brief 发送一个bit SCL置0时 放主机要发送的数据，SCL置1时 从机读取数据 从SDA上
/// @param byte 
void AS5600_SendByte(uint8_t byte){

    for (uint8_t i = 0; i < 8; i++)
    {
        
        AS5600_SCL_Clr();
        AS5600_Delay_us(1);
        if (byte & 0x80)
        {
            AS5600_SDA_Set();
        }
        else
        {
            AS5600_SDA_Clr();
        }
        AS5600_Delay_us(1);
        AS5600_SCL_Set(); // 此时从机 会读取SDA线上的电平来获取数据， 他们想两座离的很远的房子一样。
        AS5600_Delay_us(1);
        while (!AS5600_SCL_Read()); // 适应时钟延展 如果AS5600在睡觉，在交流前会把SCL置0，这个时候这个句子才有用
        AS5600_Delay_us(1);        
        byte <<= 1;
    }
    //AS5600_SCL_Clr();
    
}


/// @brief 主机接受从机确认收到字节的应答 主机的每个字节发送完成后，主机会释放SDA（SDA置1），如果从机按约定在此时拉低（SDA置0），并且主机发现有人拉低了，那么主机发送的字节就确认被收到了
/// @param  
/// @return  如果确认收到了(此时AckBit == 0)，会返回True（stdbool.h提供），由于!AckBit
bool AS5600_ReceiveAck(void){
    AS5600_SCL_Clr();
    AS5600_Delay_us(1);
    AS5600_SDA_Set();// 释放SDA
    AS5600_Delay_us(1);
    AS5600_SCL_Set();// 担心！ 万一在SCL置1时下个指令是置SDA为0 这不成Start时序了吗(。_。) 。其实不担心，下个无非是接受或发送字节的程序，他们都会在发送前将 SCL置0的，但 AS5600_SendAck_Continue()就没那么好运了
    AS5600_Delay_us(2); // 只是在示波器上好看
    while (!AS5600_SCL_Read()); // 适应时钟延展 如果AS5600在睡觉，在交流前会把SCL置0，这个时候这个句子才有用
    AS5600_Delay_us(1);
    uint8_t AckBit = AS5600_SDA_Read();
    
    return !AckBit;

}


/// @brief 接收一个Bit SCL置0时 从机放要给的数据，SCL置1时 主机读取数据在SDA上
/// @param  
/// @return 
uint8_t AS5600_ReceiveByte(void){
    uint8_t byte = 0x00;
    // 
    AS5600_SDA_Set(); // 乌鸡之谈 -->主机是开漏输出，如果此时从机的最后一个bit数据是0，不置1松开SDA的话（开漏输出不是推挽输出，只能拉低或者撒手不管（置1）），从机的数据就全是0了
    AS5600_Delay_us(1);
    for (uint8_t i = 0; i < 8; i++)
    {
        AS5600_SCL_Clr();
        AS5600_Delay_us(1);   
        AS5600_SCL_Set();
        AS5600_Delay_us(1);
        while (!AS5600_SCL_Read()); // 适应时钟延展 如果AS5600在睡觉，在交流前会把SCL置0，这个时候这个句子才有用
        AS5600_Delay_us(1);
        if(AS5600_SDA_Read() == 1){byte |= (0x80 >> i);}
    }

    return byte;

}


/// @brief 从机接受主机确认收到字节的应答，从机发送完一个字节的数据，从机会释放SDA（SDA置1），如果主机按约定在此时拉低SDA（SDA置0），并且从机发现了，拿那从机发送的字节就确认被收到啦(●'◡'●)。
void AS5600_SendAck_Continue(){
    AS5600_SCL_Clr();
    AS5600_Delay_us(1);
    AS5600_SDA_Clr();
    AS5600_Delay_us(1);
    AS5600_SCL_Set();
    AS5600_Delay_us(2); // 只是在示波器上好看
    AS5600_SCL_Clr();
    AS5600_SDA_Set(); // 先 Clr置0 再SDA松手， 不影响后面的时序

}


/// @brief 从机接受主机确认收到字节的应答，从机发送完一个字节的数据，从机会释放SDA（SDA置1），如果主机按约定在此时拉低SDA（SDA置0），并且从机发现了，拿那从机发送的字节就确认被收到啦(●'◡'●)。
void AS5600_SendAck_Done(){
    AS5600_SCL_Clr();
    AS5600_Delay_us(1);
    AS5600_SDA_Set();
    AS5600_Delay_us(1);
    AS5600_SCL_Set();
    AS5600_Delay_us(2);
}


/// @brief 在SCL 置1时 如果SDA从0到1 是停止时序（读取数据时 SCL同样SCL置1 但SDA不应该变化）
/// @param  
void AS5600_Stop(void){
    AS5600_SCL_Clr();
    AS5600_Delay_us(1);
    AS5600_SDA_Clr();
    AS5600_Delay_us(1);
    AS5600_SCL_Set();
    AS5600_Delay_us(1);
    AS5600_SDA_Set();
    AS5600_Delay_us(1);
}

