#include "lora3a22.h"
uint8   lora3a22_uart_data[LORA3A22_DATA_LEN]  = {0};               // 遥控器接收器原始数据
vuint8  lora3a22_finsh_flag = 0;                                    // 表示成功接收到一帧遥控器数据
vuint8  lora3a22_state_flag = 1;                                    // 遥控器状态(1表示正常，否则表示失控)
uint16  lora3a22_response_time = 0;
lora3a22_uart_transfer_dat_struct lora3a22_uart_transfer;
float lora_cspeed=0,lora_turnangle=0;


void lora_controlmove(void){//左max2013 右max-1980 上max1963 下max-2031
    //if(lora3a22_uart_transfer.joystick[2]>)
    lora_turnangle=(float)lora3a22_uart_transfer.joystick[0]/30;
    lora_cspeed=(float)lora3a22_uart_transfer.key[1];
//    lora_cspeed=(float)lora3a22_uart_transfer.joystick[3]/18;
tft180_show_float(0, 110, lora_cspeed,4,2);
//    pid_changetarget_pos(&angle_steer,lora_turnangle);
//    turn_angle = lora_turnangle;
}
//--------------------------------  -----------------------------------------------------------------------------------
// 函数简介     lora3a22串口回调函数
// 参数说明     void
// 返回参数     void
// 使用示例     lora3a22_uart_callback();
// 备注信息     此函数需要在串口接收中断内进行调用
//-------------------------------------------------------------------------------------------------------------------

void lora3a22_uart_callback(void )
{
  wireless_uart_callback(); 
  static uint8 length = 0 ;
    uint8  parity_bit_sum  = 0, parity_bit  = 0;

    lora3a22_uart_data[length++] = uart_read_byte(LORA3A22_UART_INDEX);

    if((1 == length) && (LORA3A22_FRAME_STAR != lora3a22_uart_data[0]))
    {
        length =  0;
    }                                                             // 起始位判断

    if(LORA3A22_DATA_LEN <= length)                               // 数据长度判断
    {
        parity_bit = lora3a22_uart_data[1];
        lora3a22_uart_data[1] = 0;
        for(int  i = 0; i < LORA3A22_DATA_LEN; i ++)
        {
            parity_bit_sum += lora3a22_uart_data[i];
        }

        if (parity_bit_sum == parity_bit)                          // 和校验判断
        {
            lora3a22_finsh_flag = 1;
            lora3a22_state_flag = 1;
            lora3a22_response_time = 0;
            lora3a22_uart_data[1]= parity_bit;

            // 将接收到的数据拷贝到结构体中
            memcpy((uint8*)&lora3a22_uart_transfer, (uint8*)lora3a22_uart_data, \
            sizeof(lora3a22_uart_data));

        }
        else
        {
            lora3a22_finsh_flag = 0;
        }
        parity_bit_sum = 0;
        length = 0;
    }

}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     lora3a22初始化函数
// 参数说明     void
// 返回参数     void
// 使用示例     lora3a22_init();
// 备注信息
//-------------------------------------------------------------------------------------------------------------------

void lora3a22_init(void)
{
    uart_init(LORA3A22_UART_INDEX, LORA3A22_UART_BAUDRATE, LORA3A22_UART_TX_PIN, LORA3A22_UART_RX_PIN);

    uart_rx_interrupt(LORA3A22_UART_INDEX, 1);
    // 设置串口中断回调函数
    set_wireless_type(WIRELESS_UART, lora3a22_uart_callback);
    
}
void pid_param_update_from_assistant(void)
{
    // 解析一次上位机下发的数据
    seekfree_assistant_data_analysis();

    // 通道0 -> Kp
    if (seekfree_assistant_parameter_update_flag[0])
    {
       lora_cspeed = seekfree_assistant_parameter[0];
tft180_show_float(0,0,lora_cspeed,3,1);
        seekfree_assistant_parameter_update_flag[0] = 0;  // 清除标志
    }

    // 通道1 -> Ki
    if (seekfree_assistant_parameter_update_flag[1])
    {
//        motor_pid.ki = seekfree_assistant_parameter[1];
        seekfree_assistant_parameter_update_flag[1] = 0;
    }

    // 通道2 -> Kd
    if (seekfree_assistant_parameter_update_flag[2])
    {
//        motor_pid.kd = seekfree_assistant_parameter[2];
        seekfree_assistant_parameter_update_flag[2] = 0;
    }
}
void send_pid_debug(void)
{
    seekfree_assistant_oscilloscope_data.data[0] = fused_roll;    // 通道0: 误差
//    seekfree_assistant_oscilloscope_data.data[1] = fused_pitch;   // 通道1: 输出
//    seekfree_assistant_oscilloscope_data.data[2] = motor_pid.kp; // 通道2: 当前Kp
    seekfree_assistant_oscilloscope_send(&seekfree_assistant_oscilloscope_data);
}
uint32 lora_key_press_time = 0;
uint8  flag_save_flash = 0; // 0:不保存, 1:待保存

void key_scanner_10ms_interrupt(void)
{
    // 1. 检测按键按下 (0为按下)
    if (0 == lora3a22_uart_transfer.key[0]) 
    {
        lora_key_press_time += 10; // 对应 10ms 周期
        
        // 2. 模拟短按逻辑：达到消抖时间(如50ms)且还没触发过保存
        if (lora_key_press_time == 50) 
        {
            flag_save_flash = 1; // 仅置标志位，不直接写 Flash
        }
    }
    else 
    {
        // 按键松开，计时清零
        lora_key_press_time = 0;
    }
}


