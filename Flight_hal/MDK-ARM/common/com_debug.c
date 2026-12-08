#include "com_debug.h"
 
//重新定向编写一个函数 => fputc
int fputc(int ch, FILE *f) {
    // 实现串口发送字符的逻辑
    HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, 1000);
    return 0;
}
