#ifndef CAMERA_H
#define CAMERA_H

#include "zf_common_headfile.h" // 包含硬件及底层库头文件

/* ================================================================
 *  图像尺寸
 * ================================================================ */
#define IMG_W   188
#define IMG_H   120

/* ================================================================
 *  目标极简识别参数
 * ================================================================ */
#define MIN_BLOB_PIX        10      // 连通域最小像素数（低于此当作噪点）
#define ARROW_MIN_PIX       20      // 作为合法箭头目标的最小像素数
#define BEACON_MIN_PIX      20      // 信标灯最小面积
#define BEACON_MAX_PIX      2500    // 信标灯最大面积
#define BEACON_MERGE_DIST   40
/* ================================================================
 *  角度环路死区消抖参数
 * ================================================================ */
#define ANGLE_DEADZONE_DEG  3.0f    // 小于 3 度的角度波动将被直接过滤，防止舵机抖动

/* ================================================================
 *  目标识别结果结构体
 * ================================================================ */
// 1. V字引导箭头
typedef struct {
    float cx, cy;
    float tip_x, tip_y;
    float p[3][2];  // 记录三个顶点，用于绘图分析
    float dir_x, dir_y;
    float angle_deg;
    int   valid;
    float    confidence;
} ArrowTarget;

// 2. 信标灯
typedef struct {
    float cx, cy;
    uint32_t pixel_count;
    int valid;
} BeaconTarget;
typedef struct {
    float x_error;
    float y_error;
} SharedCameraData;
/* ================================================================
 *  输出全局变量 (供外层循迹、PID等控制逻辑调用)
 * ================================================================ */

extern float target_x;       // 平滑后的目标质心 X (V字)
extern float target_y;       // 平滑后的目标质心 Y (V字)
extern float x_error;        // 质心偏离画面中心的 X 轴误差
extern float y_error;        // 质心偏离画面中心的 Y 轴误差
extern float turn_angle;     // 平滑并死区处理后的车头航向角
extern float beacon_x_error ;
extern float beacon_y_error ;
extern ArrowTarget  g_target;        // V字识别数据包
extern BeaconTarget g_beacon_target; // 信标灯识别数据包
extern float s_smooth_dir_x;     // 平滑后的 V字前向 X（原来是 static）
extern float s_smooth_dir_y;     // 平滑后的 V字前向 Y
extern float beacon_smooth_x;  // 平滑后的信标绝对坐标 X
extern float beacon_smooth_y;  // 平滑后的信标绝对坐标 Y
/* ================================================================
 *  函数声明
 * ================================================================ */
void Camera_Process(void);

#endif /* CAMERA_H */