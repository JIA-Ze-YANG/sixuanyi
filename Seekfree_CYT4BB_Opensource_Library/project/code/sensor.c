#include "sensor.h"
 
double delta_T = 0.005;
 
/* =========================================================
 * IMU963RA 原始输出（由驱动库填充）
 * ========================================================= */

 
/* =========================================================
 * PID 角速度反馈（°/s），由 Update_Angle() 写入
 * ========================================================= */
float gyro_pid_x = 0.0f;
float gyro_pid_y = 0.0f;
float gyro_pid_z = 0.0f;
 
/* =========================================================
 * 融合后欧拉角（°），由 Update_Angle() 写入
 * ========================================================= */
float fused_pitch = 0.0f;
float fused_roll  = 0.0f;
float fused_yaw   = 0.0f;
 

double q0 = 1, q1 = 0, q2 = 0, q3 = 0;
 
eulerAngle_info_struct      eulerAngle  = {0};
gyroOffset_info_struct      gyroOffset  = {0};
accOffset_info_struct       accOffset   = {0};
imu_info_struct             imu         = {0};
complementation_info_struct buff_angle  = {0};
 
float roll = 0, pitch = 0, yaw = 0;
 
double I_ex = 0, I_ey = 0, I_ez = 0;
double ex   = 0, ey   = 0, ez   = 0;
 
double imu_kp     = 4.2;     /* Mahony 比例增益 */
double imu_ki     = 0.0005;  /* Mahony 积分增益 */
double acc_ratio  = 0.5;     /* 互补滤波加速度计比例 */
double gyro_ratio = 0.5;     /* 互补滤波陀螺仪比例   */
 
/* =========================================================
 * gyro_data_init —— 陀螺仪数据结构初始化
 * ========================================================= */
void gyro_data_init(void)
{
    imu.gyro.count          = 0;
    imu.gyro.zero_calc_flag = true;
}
 
/* =========================================================
 * gyroOffsetInit —— 陀螺仪零偏校准（上电静止采样）
 * ========================================================= */
void gyroOffsetInit(void)
{
    gyroOffset.Xdata = 0;
    gyroOffset.Ydata = 0;
    gyroOffset.Zdata = 0;
 
    for (uint16_t i = 0; i < ZERO_CALC_COUNT; i++) {
        imu963ra_get_gyro();
        gyroOffset.Xdata += imu963ra_gyro_x;
        gyroOffset.Ydata += imu963ra_gyro_y;
        gyroOffset.Zdata += imu963ra_gyro_z;
        system_delay_ms(2);
    }
    gyroOffset.Xdata /= ZERO_CALC_COUNT;
    gyroOffset.Ydata /= ZERO_CALC_COUNT;
    gyroOffset.Zdata /= ZERO_CALC_COUNT;
}
 
/* =========================================================
 * accOffsetInit —— 加速度计零偏校准
 * ========================================================= */
void accOffsetInit(void)
{
    accOffset.Xdata = 0;
    accOffset.Ydata = 0;
    accOffset.Zdata = 0;
 
    for (uint16_t i = 0; i < ZERO_CALC_COUNT; i++) {
        imu963ra_get_acc();
        accOffset.Xdata += imu963ra_acc_x;
        accOffset.Ydata += imu963ra_acc_y;
        accOffset.Zdata += imu963ra_acc_z;
        system_delay_ms(2);
    }
    accOffset.Xdata /= ZERO_CALC_COUNT;
    accOffset.Ydata /= ZERO_CALC_COUNT;
    accOffset.Zdata /= ZERO_CALC_COUNT;
}
 
/* =========================================================
 * acc_get_angle —— 加速度计推算静态倾角
 * ========================================================= */
void acc_get_angle(void)
{
    imu963ra_get_acc();
 
    double acc_x = imu963ra_acc_x / ACC_SPL;
    double acc_y = imu963ra_acc_y / ACC_SPL;
    double acc_z = imu963ra_acc_z / ACC_SPL;
 
    imu.acc.angle[X] =  RAD_TO_ANGLE(atan(acc_y / acc_z));
    imu.acc.angle[Y] = -RAD_TO_ANGLE(atan(acc_x / sqrt(acc_y * acc_y + acc_z * acc_z)));
}
 
/* =========================================================
 * gyro_get_angle —— 陀螺仪简单积分角度
 *
 * 前 ZERO_CALC_COUNT 帧累计漂移量，之后每帧减去均值漂移。
 * ========================================================= */
void gyro_get_angle(void)
{
    imu963ra_get_gyro();
 
    imu.gyro.angle[X] += imu963ra_gyro_x / GYRO_SPL * delta_T;
    imu.gyro.angle[Y] += imu963ra_gyro_y / GYRO_SPL * delta_T;
    imu.gyro.angle[Z] += imu963ra_gyro_z / GYRO_SPL * delta_T;
 
    if (imu.gyro.zero_calc_flag)
    {
        if (imu.gyro.count < ZERO_CALC_COUNT)
        {
            imu.gyro.zero_angle[X] += imu.gyro.angle[X] - imu.gyro.last_angle[X];
            imu.gyro.zero_angle[Y] += imu.gyro.angle[Y] - imu.gyro.last_angle[Y];
            imu.gyro.zero_angle[Z] += imu.gyro.angle[Z] - imu.gyro.last_angle[Z];
 
            imu.gyro.last_angle[X] = imu.gyro.angle[X];
            imu.gyro.last_angle[Y] = imu.gyro.angle[Y];
            imu.gyro.last_angle[Z] = imu.gyro.angle[Z];
 
            imu.gyro.count++;
        }
        else
        {
            imu.gyro.angle[X]      -= imu.gyro.zero_angle[X];
            imu.gyro.angle[Y]      -= imu.gyro.zero_angle[Y];
            imu.gyro.angle[Z]      -= imu.gyro.zero_angle[Z];
 
            imu.gyro.zero_angle[X] /= ZERO_CALC_COUNT;
            imu.gyro.zero_angle[Y] /= ZERO_CALC_COUNT;
            imu.gyro.zero_angle[Z] /= ZERO_CALC_COUNT;
 
            imu.gyro.zero_calc_flag = false;
            imu.gyro.count          = 0;
        }
    }
    else
    {
        imu.gyro.angle[X] -= imu.gyro.zero_angle[X];
        imu.gyro.angle[Y] -= imu.gyro.zero_angle[Y];
        imu.gyro.angle[Z] -= imu.gyro.zero_angle[Z];
    }
}
 
/* =========================================================
 * imu_data_deal —— 数据预处理
 *   加速度：去偏移 → 转为 g → 一阶低通
 *   陀螺仪：去偏移 → 转为 rad/s
 * ========================================================= */
void imu_data_deal(void)
{
    static const double alpha = 0.2;
 
    imu963ra_get_acc();
    imu963ra_get_gyro();
 
    imu.acc.acc[X] = (imu963ra_acc_x - accOffset.Xdata) / ACC_SPL * alpha
                   + imu.acc.acc[X] * (1.0 - alpha);
    imu.acc.acc[Y] = (imu963ra_acc_y - accOffset.Ydata) / ACC_SPL * alpha
                   + imu.acc.acc[Y] * (1.0 - alpha);
    imu.acc.acc[Z] = -(imu963ra_acc_z - accOffset.Zdata) / ACC_SPL * alpha
                   +   imu.acc.acc[Z] * (1.0 - alpha);
 
    imu.gyro.gyro[X] =  ANGLE_TO_RAD((imu963ra_gyro_x - gyroOffset.Xdata) / GYRO_SPL);
    imu.gyro.gyro[Y] =  ANGLE_TO_RAD((imu963ra_gyro_y - gyroOffset.Ydata) / GYRO_SPL);
    imu.gyro.gyro[Z] = -ANGLE_TO_RAD((imu963ra_gyro_z - gyroOffset.Zdata) / GYRO_SPL);
}
 
/* =========================================================
 * imu_task —— 主调用入口（5ms 定时器中断内调用）
 * ========================================================= */
void imu_task(void)
{
    acc_get_angle();
    gyro_get_angle();
    imu_data_deal();
    Update_Angle();
}
 
/* =========================================================
 * Update_Angle —— Mahony 互补滤波四元数姿态解算
 *
 * 【修复1】积分项只累加一次
 * 【修复2】gyro_pid 在 Mahony 补偿之后赋值，D 项阻尼更准确
 * ========================================================= */
void Update_Angle(void)
{
    double halfT = 0.5 * delta_T;
 
    double vx, vy, vz;
 
    double q0q0 = q0 * q0;
    double q0q1 = q0 * q1;
    double q0q2 = q0 * q2;
    double q1q1 = q1 * q1;
    double q1q3 = q1 * q3;
    double q2q2 = q2 * q2;
    double q2q3 = q2 * q3;
    double q3q3 = q3 * q3;
 
    /* 自由落体保护 */
    if (imu.acc.acc[X] * imu.acc.acc[Y] * imu.acc.acc[Z] == 0)
        return;
 
    /* 加速度归一化 */
    double norm = 1.0 / sqrt(imu.acc.acc[X] * imu.acc.acc[X]
                           + imu.acc.acc[Y] * imu.acc.acc[Y]
                           + imu.acc.acc[Z] * imu.acc.acc[Z]);
    double ax = imu.acc.acc[X] * norm;
    double ay = imu.acc.acc[Y] * norm;
    double az = imu.acc.acc[Z] * norm;
 
    /* 四元数推算重力方向（机体系） */
    vx = 2.0 * (q1q3 - q0q2);
    vy = 2.0 * (q0q1 + q2q3);
    vz = q0q0 - q1q1 - q2q2 + q3q3;
 
    /* 叉乘误差 */
    ex = ay * vz - az * vy;
    ey = az * vx - ax * vz;
    ez = ax * vy - ay * vx;
 
    /* 【修复1】积分项只累加一次 */
    I_ex += imu_ki * ex * delta_T;
    I_ey += imu_ki * ey * delta_T;
    I_ez += imu_ki * ez * delta_T;
 
    /* Mahony 补偿后的角速度 */
    double gx = imu.gyro.gyro[X] + imu_kp * ex + I_ex;
    double gy = imu.gyro.gyro[Y] + imu_kp * ey + I_ey;
    double gz = imu.gyro.gyro[Z] + imu_kp * ez + I_ez;
 
    /* 【修复2】补偿后再赋值给 PID 角速度反馈（D 项用） */
    gyro_pid_x = (float)(gx * 57.29578);
    gyro_pid_y = (float)(gy * 57.29578);
    gyro_pid_z = (float)(gz * 57.29578);
 
    /* 四元数积分（一阶龙格-库塔） */
    double q0_new = q0 + (-q1 * gx - q2 * gy - q3 * gz) * halfT;
    double q1_new = q1 + ( q0 * gx + q2 * gz - q3 * gy) * halfT;
    double q2_new = q2 + ( q0 * gy - q1 * gz + q3 * gx) * halfT;
    double q3_new = q3 + ( q0 * gz + q1 * gy - q2 * gx) * halfT;
 
    q0 = q0_new; q1 = q1_new; q2 = q2_new; q3 = q3_new;
 
    /* 四元数归一化 */
    norm = 1.0 / sqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3);
    q0 *= norm; q1 *= norm; q2 *= norm; q3 *= norm;
 
    /* 四元数 → 欧拉角（度） */
    float asin_input = (float)(2.0 * q0 * q2 - 2.0 * q1 * q3);
    if (asin_input >  1.0f) asin_input =  1.0f;
    if (asin_input < -1.0f) asin_input = -1.0f;
 
    pitch = (float)RAD_TO_ANGLE(atan2(2.0 * (q2q3 + q0q1),
                                      q0q0 - q1q1 - q2q2 + q3q3));
    roll  = (float)RAD_TO_ANGLE(asin(asin_input));
    yaw   = (float)RAD_TO_ANGLE(atan2(2.0 * (q1*q2 + q0*q3),
                                      q0q0 + q1q1 - q2q2 - q3q3));
 
    /* 同步写入结构体和 sensor.h 的融合角 */
    eulerAngle.pitch = pitch;
    eulerAngle.roll  = roll;
    eulerAngle.yaw   = yaw;
 
    fused_pitch = pitch;
    fused_roll  = roll;
    fused_yaw   = yaw;
}
 
/* =========================================================
 * angle_calc —— 一阶互补滤波
 *   acc_angle : 加速度计推算角度（°）
 *   gyro      : 陀螺仪角速度（°/s）
 *   return    : 互补后角度（°）
 * ========================================================= */
double angle_calc(double acc_angle, double gyro)
{
    static uint8_t first_flag = 0;
    static double  last_angle = 0;
 
    if (!first_flag) {
        first_flag = 1;
        last_angle = acc_angle;
    }
 
    double gyro_now    = gyro * gyro_ratio;
    double error_angle = (acc_angle - last_angle) * acc_ratio;
    double buff        = last_angle + (error_angle + gyro_now) * delta_T;
 
    last_angle = buff;
    return buff;
}
 
/* =========================================================
 * leastSquares —— 最小二乘线性拟合
 * ========================================================= */
void leastSquares(int n, float x[], float y[], float *slope, float *intercept)
{
    double sum_x = 0, sum_y = 0, sum_x2 = 0, sum_xy = 0;
 
    for (int i = 0; i < n; i++) {
        sum_x  += x[i];
        sum_y  += y[i];
        sum_x2 += x[i] * x[i];
        sum_xy += x[i] * y[i];
    }
 
    double denom = n * sum_x2 - sum_x * sum_x;
    if (denom != 0) {
        *slope     = (float)((n * sum_xy - sum_x * sum_y) / denom);
        *intercept = (float)((sum_y - (*slope) * sum_x) / n);
    } else {
        *slope     = 0.0f;
        *intercept = 0.0f;
    }
}