#ifndef _TOF_H
#define _TOF_H
#include "zf_common_headfile.h"
#define MEDIAN_SIZE 3
#define DT 0.01f                  // 假设控制周期为10ms
#define TOF_LPF_ALPHA 0.6f        // 高度低通滤波系数
#define TOF_ACCEL_LPF_ALPHA 0.1f  // 加速度低通滤波系数 (通常需要比高度更小，即滤波更强)
#define GRAVITY  1.0f
#define KF_Q_POS   0.1f
#define KF_Q_VEL   0.5f
#define KF_R_TOF   800.0f   /* 单位 mm2，根据实际TOF噪声调整 */
#define ACCEL_DEADBAND      30.0f     /* 单位: mm/s2 */
#define KF_VEL_TOF_TRUST    0.1f  // 0.0~1.0，越小速度越及时但越容易漂移
typedef struct {
    float height_buf[MEDIAN_SIZE];
    int buf_idx;
    float last_h;
    float v_speed;
    float last_v_speed; // 新增：上一时刻速度
    float v_accel;      // 新增：当前加速度
    float last_accel;   // 新增：上一时刻加速度
    float kf_pos;
    float kf_vel;
} TOF_Filter_t;

extern TOF_Filter_t tf;
void altitude_kf_init(float init_height_mm);
void altitude_kf_update(float filtered_h_mm,
                         float roll_deg, float pitch_deg,
                         float dt,
                         float *out_pos, float *out_vel);
void dl1b_height_process_optimized(float roll, float pitch);









#endif