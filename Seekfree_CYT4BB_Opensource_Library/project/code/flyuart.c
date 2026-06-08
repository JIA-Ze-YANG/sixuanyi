/* ================================================================
 *  flyuart.h 中需要声明的外部变量（如果还没有）
 * ================================================================
 *  extern TShape g_tshape;
 *  extern float  beacon_x, beacon_y;
 *  extern int    another_beacon_found;
 * ================================================================ */

#include "flyuart.h"

/* ================================================================
 *  VisionData 结构体
 *
 *  聚合摄像头输出，供发送函数填充
 * ================================================================ */


VisionData g_vision;        /* 全局视觉数据结构体                       */
static float s_fwd_smooth = 0.0f;
static float s_rgt_smooth = 0.0f;
static uint8_t s_vision_init = 0;
/* ================================================================
 *  Vision_UpdateFromCamera
 *
 *  每帧在 Camera_Process() 之后调用，
 *  将摄像头全局变量同步到 g_vision 结构体。
 * ================================================================ */
void Vision_UpdateFromCamera(void)
{
    uint8_t arrow_ok  = (uint8_t)g_target.valid;
    uint8_t beacon_ok = (uint8_t)g_beacon_target.valid;
    g_vision.status = (arrow_ok ? 0x01 : 0x00) | (beacon_ok ? 0x02 : 0x00);

    if (arrow_ok && beacon_ok) {

        /* ① 全部用平滑值：信标绝对坐标 - V字平滑质心 */
        float dx = beacon_smooth_x - target_x;
        float dy = beacon_smooth_y - target_y;

        /* ② 坐标轴用平滑方向，不再用每帧原始 PCA 输出 */
        float fwd_x =  s_smooth_dir_x;
        float fwd_y =  s_smooth_dir_y;
        float rgt_x =  fwd_y;
        float rgt_y = -fwd_x;

        float raw_fwd = dx * fwd_x + dy * fwd_y;
        float raw_rgt = dx * rgt_x + dy * rgt_y;

        /* ③ 对输出再加一层低通，彻底抑制残余抖动 */
        if (!s_vision_init) {
            s_fwd_smooth  = raw_fwd;
            s_rgt_smooth  = raw_rgt;
            s_vision_init = 1;
        } else {
            s_fwd_smooth = 0.6f * s_fwd_smooth + 0.4f * raw_fwd;
            s_rgt_smooth = 0.6f * s_rgt_smooth + 0.4f * raw_rgt;
        }

        g_vision.forward   = (int16_t)s_fwd_smooth;
        g_vision.rightward = (int16_t)s_rgt_smooth;

    } else {
        /* 目标丢失：缓慢衰减到 0，而不是直接清零跳变 */
        s_fwd_smooth  *= 0.8f;
        s_rgt_smooth  *= 0.8f;
        g_vision.forward   = (int16_t)s_fwd_smooth;
        g_vision.rightward = (int16_t)s_rgt_smooth;

        if (!arrow_ok) s_vision_init = 0;  // V字丢失才重置，信标短暂丢失保持
    }
}
/* ================================================================
 *  Vision_SendTocar
 *
 *  协议帧（13字节）：
 *  [0~1]   头      0xAA 0x55
 *  [2~3]   vx      车头向量X × 100，int16，大端
 *  [4~5]   vy      车头向量Y × 100，int16，大端
 *  [6~7]   beacon_dx  信标偏差X，int16，大端
 *  [8~9]   beacon_dy  信标偏差Y，int16，大端
 *  [10]    status  bit0=车体有效，bit1=信标有效
 *  [11]    校验和  sum(byte[2..10]) & 0xFF
 *  [12]    尾      0x5A
 *
 *  发送前请先调用 Vision_UpdateFromCamera() 刷新 g_vision。
 * ================================================================ */
void Vision_SendTocar(void)
{
    uint8_t buf[9];

    buf[0] = 0xAA;
    buf[1] = 0x55;

    buf[2] = (uint8_t)((g_vision.forward   >> 8) & 0xFF);
    buf[3] = (uint8_t)( g_vision.forward         & 0xFF);

    buf[4] = (uint8_t)((g_vision.rightward >> 8) & 0xFF);
    buf[5] = (uint8_t)( g_vision.rightward       & 0xFF);

    buf[6] = g_vision.status; // 已修复：原代码误写为 g_vision.valid

    uint16_t sum = 0;
    for (int i = 2; i <= 6; i++) {
        sum += buf[i];
    }
    buf[7] = (uint8_t)(sum & 0xFF);

    buf[8] = 0x5A;

    uart_write_buffer(UART_INDEX, buf, 9);
}

/* ================================================================
 *  Vision_SendTest —— 不变，保留原逻辑
 * ================================================================ */
