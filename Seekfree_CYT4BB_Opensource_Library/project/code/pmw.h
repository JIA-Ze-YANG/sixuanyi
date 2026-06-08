//#ifndef _PMW_H
//#define _PMW_H
//#include "zf_common_headfile.h"
//// PMW3901 光流比例系数（像素计数 → m/s）
//// 原理: v(m/s) = count * height(m) * KFLOW / dt
//// 此值需要实际飞行校准，典型范围 0.0012 ~ 0.0025
//#define OPFLOW_KFLOW        0.0015f
// 
//// 光流有效性阈值（单次采样最大允许像素数，超出视为异常）
//#define OPFLOW_MAX_COUNT    200
// 
//// 光流速度一阶低通系数（0~1，越小越平滑，延迟越大）
//#define OPFLOW_LPF_ALPHA    0.3f
// 
//// 光流积分位置限幅（mm），防止积分发散
//#define OPFLOW_POS_LIMIT    3000.0f
// 
//// ==================== 数据结构 ====================
// 
//typedef struct {
//    // --- 原始数据 ---
//    int16_t raw_x;          // PMW3901 原始 deltaX（像素计数）
//    int16_t raw_y;          // PMW3901 原始 deltaY（像素计数）
// 
//    // --- 旋转补偿后的速度（机体系，m/s）---
//    float vx_body;          // 机体X轴速度（正方向：机头向前）
//    float vy_body;          // 机体Y轴速度（正方向：机体向右）
// 
//    // --- 低通滤波后速度 ---
//    float vx_filt;
//    float vy_filt;
// 
//    // --- 位置积分（mm，相对起飞点）---
//    float pos_x;
//    float pos_y;
// 
//    // --- 状态标志 ---
//    uint8_t valid;          // 1=本次数据有效，0=无效（超量程 / TOF无效）
//} OpFlow_t;
// 
//extern OpFlow_t opflow;
//void opflow_init(void);
//void opflow_update(float height_mm, float dt);
//void opflow_reset_position(void);
//
//
//
//
//#endif