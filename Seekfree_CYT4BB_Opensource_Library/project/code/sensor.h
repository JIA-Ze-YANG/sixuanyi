#ifndef _sensor_h_
#define _sensor_h_
#include "zf_common_headfile.h"
#define X  0
#define Y  1
#define Z  2
 
/* =========================================================
 * IMU963RA 量程换算系数
 *   ACC_SPL  : 加速度计 LSB/(g)   —— ±16g 量程 → 2048 LSB/g
 *   GYRO_SPL : 陀螺仪   LSB/(°/s) —— ±2000°/s 量程 → 16.4 LSB/(°/s)
 * ========================================================= */
#define ACC_SPL    4098.0
#define GYRO_SPL   14.3
 
/* =========================================================
 * 零偏校准采样帧数
 * ========================================================= */
#define ZERO_CALC_COUNT   200
 
/* =========================================================
 * 角度 / 弧度互换
 * ========================================================= */
#define RAD_TO_ANGLE(x)   ((x) * 57.29577951)   /* rad → ° */
#define ANGLE_TO_RAD(x)   ((x) * 0.01745329252) /* °  → rad */
extern double delta_T;
 typedef struct {
    float pitch;
    float roll;
    float yaw;
} eulerAngle_info_struct;
 
/* 陀螺仪零偏 */
typedef struct {
    double Xdata;
    double Ydata;
    double Zdata;
} gyroOffset_info_struct;
 
/* 加速度计零偏 */
typedef struct {
    double Xdata;
    double Ydata;
    double Zdata;
} accOffset_info_struct;
 
/* 陀螺仪子结构 */
typedef struct {
    double   angle[3];          /* 积分角度（°）         */
    double   zero_angle[3];     /* 零漂累计 / 均值（°）  */
    double   last_angle[3];     /* 上一帧角度，用于差分   */
    double   gyro[3];           /* 补偿后角速度（rad/s）  */
    uint16_t count;             /* 零漂采样计数器         */
    bool     zero_calc_flag;    /* true = 正在校准零漂    */
} gyro_info_struct;
 
/* 加速度计子结构 */
typedef struct {
    double acc[3];              /* 低通滤波后加速度（g）  */
    double angle[3];            /* 加速度计推算角度（°）  */
} acc_info_struct;
 
/* IMU 总结构 */
typedef struct {
    gyro_info_struct gyro;
    acc_info_struct  acc;
} imu_info_struct;
 
/* 互补滤波输出缓冲 */
typedef struct {
    double angle[3];            /* 互补滤波后角度（°）    */
} complementation_info_struct;
extern double q0, q1, q2, q3;
 
extern eulerAngle_info_struct      eulerAngle;
extern gyroOffset_info_struct      gyroOffset;
extern accOffset_info_struct       accOffset;
extern imu_info_struct             imu;
extern complementation_info_struct buff_angle;
 
extern float roll, pitch, yaw;
 
extern double I_ex, I_ey, I_ez;
extern double ex,   ey,   ez;
 
extern double imu_kp;
extern double imu_ki;
extern double acc_ratio;
extern double gyro_ratio;
/* =========================================================
 * IMU963RA 原始输出
 *   由 imu963ra 驱动库填充，单位：LSB（整数原始值）
 * ========================================================= */

 
/* =========================================================
 * IMU963RA 驱动函数声明
 *   实现在 imu963ra 驱动库中（imu963ra.c / zf_device_imu963ra.c）
 * ========================================================= */

 
/* =========================================================
 * PID 角速度反馈（D 项用）
 *   由 Update_Angle() 在 Mahony 补偿后赋值，单位 °/s
 *   Roll / Pitch / Yaw 三轴分别对应 X / Y / Z
 * ========================================================= */
extern float gyro_pid_x;   /* Roll  轴角速度 (°/s) */
extern float gyro_pid_y;   /* Pitch 轴角速度 (°/s) */
extern float gyro_pid_z;   /* Yaw   轴角速度 (°/s) */
 
/* =========================================================
 * 融合后欧拉角（供 PID 控制器直接读取）
 *   由 Update_Angle() 同步写入，单位 °
 * ========================================================= */
extern float fused_pitch;  /* 俯仰角 */
extern float fused_roll;   /* 横滚角 */
extern float fused_yaw;    /* 偏航角 */
void   gyro_data_init (void);
void   gyroOffsetInit (void);
void   accOffsetInit  (void);
void   acc_get_angle  (void);
void   gyro_get_angle (void);
void   imu_data_deal  (void);
void   imu_task       (void);
void   Update_Angle   (void);
double angle_calc     (double acc_angle, double gyro);
void   leastSquares   (int n, float x[], float y[], float *slope, float *intercept);
#endif /* __SENSOR_H */