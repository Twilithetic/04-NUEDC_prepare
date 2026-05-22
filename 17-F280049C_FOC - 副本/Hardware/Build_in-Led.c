#include "Build_in-Led.h"
#include "board.h"

// ***********************************
//   方便的调试器/仿真器的SCI路由
// *********************************** 
uint8_t SCI_LOG_Delay_cnt;

// 封装NULL结尾字符串的发送函数
void Build_in_SCI_WriteString(const char *str) {
    if (str == NULL) return;
    
    uint8_t length = 0;
    while (str[length] != '\0' && length < 255) { // 防止超长字符串
        length++;
    }
    
    SCI_writeCharArray(Build_in_SCI0_BASE, (uint16_t*)str, length);
}

