//#include "pmw.h"
//OpFlow_t opflow = {0};
// 
//// ─────────────────────────────────────────────
//void opflow_init(void)
//{
//    opflow.raw_x    = 0;
//    opflow.raw_y    = 0;
//    opflow.vx_body  = 0.0f;
//    opflow.vy_body  = 0.0f;
//    opflow.vx_filt  = 0.0f;
//    opflow.vy_filt  = 0.0f;
//    opflow.pos_x    = 0.0f;
//    opflow.pos_y    = 0.0f;
//    opflow.valid    = 0;
//}
// 
//// ─────────────────────────────────────────────
//void opflow_reset_position(void)
//{
//    opflow.pos_x = 0.0f;
//    opflow.pos_y = 0.0f;
//}
// 
//// ─────────────────────────────────────────────
//void opflow_update(float height_mm, float dt)
//{
//    /* ── Step 1：采集 PMW3901 原始数据 ── */
//    pmw3901_get_motion();
//    opflow.raw_x = pmw3901_delta_x;
//    opflow.raw_y = pmw3901_delta_y;
// 
//    /* ── Step 2：有效性检查 ──
//     * 两个条件均满足才认为数据有效：
//     * ① 像素计数未超阈值（剧烈运动 / 离地过近会超阈值）
//     * ② 高度在合理范围（>50mm：过低光流无法工作；<2500mm：PMW3901 量程）
//     */
//    if(   (abs(opflow.raw_x) > OPFLOW_MAX_COUNT)
//       || (abs(opflow.raw_y) > OPFLOW_MAX_COUNT)
//       || (height_mm < 50.0f)
//       || (height_mm > 2500.0f) )
//    {
//        opflow.valid = 0;
//        // 速度置零，停止位置积分
//        opflow.vx_body = 0.0f;
//        opflow.vy_body = 0.0f;
//        return;
//    }
//    opflow.valid = 1;
// 
//    float height_m = height_mm * 0.001f;   // mm → m
// 
//    /* ── Step 3：旋转补偿 ──
//     *
//     * PMW3901 测量的是"视场相对地面的角速度"，其中包含两部分：
//     *   (a) 平移速度引起的视觉流  ← 我们需要的
//     *   (b) 机体旋转引起的虚假流  ← 需要减去
//     *
//     * 补偿量（单位：像素计数）：
//     *   rot_comp_x = gy_rads * height_m / OPFLOW_KFLOW / dt
//     *   rot_comp_y = gx_rads * height_m / OPFLOW_KFLOW / dt
//     *
//     * 说明：
//     *   imu660rb_gyro_transition() 将原始 ADC 转换为 °/s
//     *   再乘 0.0174533f 得到 rad/s
//     *   X轴光流对应绕Y轴旋转（pitch）；Y轴光流对应绕X轴旋转（roll）
//     *   请根据实际安装方向调整符号
//     */
//    float gx_rads = (float)imu660rb_gyro_transition(imu660rb_gyro_x - gyro_offset_x) * 0.0174533f;
//    float gy_rads = (float)imu660rb_gyro_transition(imu660rb_gyro_y - gyro_offset_y) * 0.0174533f;
// 
//    // 旋转引起的等效像素计数
//    float rot_comp_x =  gy_rads * height_m / (OPFLOW_KFLOW * dt);   // pitch 角速度补偿到 X 方向
//    float rot_comp_y = -gx_rads * height_m / (OPFLOW_KFLOW * dt);   // roll  角速度补偿到 Y 方向
// 
//    float flow_x_comp = (float)opflow.raw_x - rot_comp_x;
//    float flow_y_comp = (float)opflow.raw_y - rot_comp_y;
// 
//    /* ── Step 4：像素计数 → 机体速度（m/s）──
//     *
//     * v_body(m/s) = pixel_count * height(m) * KFLOW / dt
//     *
//     * 坐标约定（需与实际安装方向一致，必要时取反）：
//     *   vx_body → 机头方向（前）
//     *   vy_body → 机体右方向
//     */
//    float vx_raw =  flow_x_comp * height_m * OPFLOW_KFLOW / dt;
//    float vy_raw =  flow_y_comp * height_m * OPFLOW_KFLOW / dt;
// 
//    /* ── Step 5：机体速度 → 大地系速度（可选，悬停时通常无需转换）──
//     *
//     * 若需要大地系速度（如GPS融合），使用：
//     *   vx_earth =  vx_raw * cosf(fused_yaw) - vy_raw * sinf(fused_yaw)
//     *   vy_earth =  vx_raw * sinf(fused_yaw) + vy_raw * cosf(fused_yaw)
//     *
//     * 此处保留机体系（定点悬停控制足够）
//     */
// 
//    /* ── Step 6：一阶低通滤波（去振动噪声）── */
//    opflow.vx_filt = OPFLOW_LPF_ALPHA * vx_raw + (1.0f - OPFLOW_LPF_ALPHA) * opflow.vx_filt;
//    opflow.vy_filt = OPFLOW_LPF_ALPHA * vy_raw + (1.0f - OPFLOW_LPF_ALPHA) * opflow.vy_filt;
// 
//    opflow.vx_body = opflow.vx_filt;
//    opflow.vy_body = opflow.vy_filt;
// 
//    /* ── Step 7：位置积分（梯形积分，mm）── */
//    opflow.pos_x += opflow.vx_body * dt * 1000.0f;
//    opflow.pos_y += opflow.vy_body * dt * 1000.0f;
// 
//    // 限幅，防止长时间积分发散
//    if(opflow.pos_x >  OPFLOW_POS_LIMIT) opflow.pos_x =  OPFLOW_POS_LIMIT;
//    if(opflow.pos_x < -OPFLOW_POS_LIMIT) opflow.pos_x = -OPFLOW_POS_LIMIT;
//    if(opflow.pos_y >  OPFLOW_POS_LIMIT) opflow.pos_y =  OPFLOW_POS_LIMIT;
//    if(opflow.pos_y < -OPFLOW_POS_LIMIT) opflow.pos_y = -OPFLOW_POS_LIMIT;
//}