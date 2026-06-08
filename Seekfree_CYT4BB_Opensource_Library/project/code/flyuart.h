#ifndef CODE_flyuart_H_
#define CODE_flyuart_H_
#include "zf_common_headfile.h"
#define UART_INDEX              (DEBUG_UART_INDEX   )                           // 默认 UART_0
#define UART_BAUDRATE           (DEBUG_UART_BAUDRATE)                           // 默认 115200
#define UART_TX_PIN             (DEBUG_UART_TX_PIN  )                           // 默认 UART0_TX_P00_1
#define UART_RX_PIN             (DEBUG_UART_RX_PIN  )                           // 默认 UART0_RX_P00_0
typedef struct {
    int16_t forward;    // 信标在车体前向的投影偏差
    int16_t rightward;  // 信标在车体右向的投影偏差
    uint8_t status;     // bit0: V字有效，bit1: 信标有效
} VisionData;
extern VisionData g_vision; 

void Vision_UpdateFromCamera(void);
void Vision_SendTocar(void);
void Vision_SendTest(void);

#endif