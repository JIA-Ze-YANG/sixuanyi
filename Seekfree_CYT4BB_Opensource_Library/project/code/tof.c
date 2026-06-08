#include "tof.h"
TOF_Filter_t tf = {0};
typedef struct {
    float pos;      /* 估计高度 mm      */
    float vel;      /* 估计速度 mm/s    */
    float P[2][2];  /* 误差协方差矩阵   */
} AltKF_t;
static AltKF_t kf;
void altitude_kf_init(float init_height_mm)
{
    kf.pos = init_height_mm;
    kf.vel = 0.0f;
    kf.P[0][0] = 100.0f; kf.P[0][1] = 0.0f;
    kf.P[1][0] = 0.0f;   kf.P[1][1] = 100.0f;
}
static float get_median_value(float *buf, int size) {
    float temp_list[MEDIAN_SIZE];
    memcpy(temp_list, buf, sizeof(float) * size);
    
    // 冒泡排序
    for (int i = 0; i < size - 1; i++) {
        for (int j = 0; j < size - i - 1; j++) {
            if (temp_list[j] > temp_list[j + 1]) {
                float tmp = temp_list[j];
                temp_list[j] = temp_list[j + 1];
                temp_list[j + 1] = tmp;
            }
        }
    }
    return temp_list[size / 2]; // 取中间位置的值
}
void altitude_kf_update(float filtered_h_mm,
                         float roll_deg, float pitch_deg,
                         float dt,
                         float *out_pos, float *out_vel)
{
    /* ---- Step1: 读IMU，提取垂直净加速度 ---- */
    float k_ax, k_ay, k_az;
    imu660rb_get_acc();    /* g */
    k_ax = imu660rb_acc_transition(imu660rb_acc_x);
k_ay = imu660rb_acc_transition(imu660rb_acc_y);
k_az = -imu660rb_acc_transition(imu660rb_acc_z);

    float roll  = roll_deg  * 0.0174532925f;
    float pitch = pitch_deg * 0.0174532925f;
 
    /* 机体系 → 世界系Z轴投影，去除重力，转换为 mm/s2 */
    float a_vert = k_az * cosf(roll) * cosf(pitch)
                 - k_ax * sinf(pitch)
                 + k_ay * sinf(roll) * cosf(pitch);
  /* 去除重力后得到净加速度（g → mm/s2） */
    float acc_raw = (a_vert - GRAVITY) * 1000.0f;
 
    /* 【关键修复】死区抑制：静止时 IMU 误差 < 30mg 很常见，
     * 直接归零，避免 vel 持续积分漂移。
     * 阈值约 50mg×1000 = 50 mm/s2，可根据你的 IMU 噪声调整。  */
    float acc_net;
    if (acc_raw > ACCEL_DEADBAND)
        acc_net = acc_raw - ACCEL_DEADBAND;
    else if (acc_raw < -ACCEL_DEADBAND)
        acc_net = acc_raw + ACCEL_DEADBAND;
    else
        acc_net = 0.0f;
 tft180_show_float(60,60,a_vert,5,2);
 tft180_show_float(70,70,acc_net,5,2);
    /* ---- Step2: 预测 ---- */
    float dt2 = dt * dt;
 
    float pos_pred = kf.pos + kf.vel * dt + 0.5f * acc_net * dt2;
    float vel_pred = kf.vel + acc_net * dt;
 float tof_change = fabsf(filtered_h_mm - kf.pos);
    if (acc_net == 0.0f && tof_change < 5.0f) {
        // 静止：vel 指数衰减归零，时间常数约 5 个周期（50ms）
        vel_pred = vel_pred * 0.8f;
    }
    /* P_pred = F*P*F^T + Q，F=[[1,dt],[0,1]] */
    float P00 = kf.P[0][0] + dt * (kf.P[1][0] + kf.P[0][1])
              + dt2 * kf.P[1][1] + KF_Q_POS;
    float P01 = kf.P[0][1] + dt * kf.P[1][1];
    float P10 = kf.P[1][0] + dt * kf.P[1][1];
    float P11 = kf.P[1][1] + KF_Q_VEL;
 
    /* ---- Step3: 校正（TOF filtered_h 作为观测） ---- */
    /* H=[1,0]，S=P00+R，K=P*H^T/S */
    float S  = P00 + KF_R_TOF;
    float K0 = P00 / S;   /* 位置增益 */
    float K1 = P10 / S*KF_VEL_TOF_TRUST    ;   /* 速度增益 */
 
    float innov = filtered_h_mm - pos_pred;
 
    kf.pos = pos_pred + K0 * innov;
    kf.vel = vel_pred + K1 * innov;
 
    kf.P[0][0] = (1.0f - K0) * P00;
    kf.P[0][1] = (1.0f - K0) * P01;
    kf.P[1][0] = P10 - K1 * P00;
    kf.P[1][1] = P11 - K1 * P01;
 
    /* ---- Step4: 输出 ---- */
    *out_pos = kf.pos;
    *out_vel = kf.vel;
}
void dl1b_height_process_optimized(float roll, float pitch) {
  static uint8_t initialized = 0;  
  dl1b_get_distance();
   
    if (dl1b_finsh_flag == 1) {
        dl1b_finsh_flag = 0;
        
        // 1. 基础有效性过滤
        float raw_mm = (float)dl1b_distance_mm;
       
        if (raw_mm > 1500.0f) {
            raw_mm = tf.last_h / (cosf(roll * 0.0174532925f) * cosf(pitch * 0.0174532925f)); 
        }
        
        // 2. 几何补偿 (投影到垂直方向)
        float vertical_h = raw_mm * cosf(roll * 0.0174532925f) * cosf(pitch * 0.0174532925f);
        
       if (!initialized && vertical_h > 10.0f && vertical_h < 1500.0f) {
            for (int i = 0; i < MEDIAN_SIZE; i++)
                tf.height_buf[i] = vertical_h;  // 中值滤波缓冲区填满真实值
            tf.last_h = vertical_h;             // 低通滤波初始值
            altitude_kf_init(vertical_h);       // KF 初始位置
            initialized = 1;
            return;  // 本次不更新KF，等下一帧
        }
        
        tf.height_buf[tf.buf_idx] = vertical_h;
        tf.buf_idx = (tf.buf_idx + 1) % MEDIAN_SIZE;
        float median_h = get_median_value(tf.height_buf, MEDIAN_SIZE);
        
        float filtered_h = TOF_LPF_ALPHA * median_h + (1.0f - TOF_LPF_ALPHA) * tf.last_h;
        tf.last_h = filtered_h;
        
        altitude_kf_update(filtered_h, roll, pitch, DT, &tf.kf_pos, &tf.kf_vel);
        
       
    }
}