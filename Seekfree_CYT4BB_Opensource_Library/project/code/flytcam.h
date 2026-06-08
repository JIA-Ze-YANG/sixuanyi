//#ifndef _FLYTCAM_H
//#define _FLYTCAM_H
//#include "zf_common_headfile.h"
//
//#define IMG_CX  (IMG_W / 2)   /* 94 */
//#define IMG_CY  (IMG_H / 2)   /* 60 */
//#define MIN_VALID_AREA 5 
//#define MAX_TRACK_BLOBS 8 // 最多追踪画面里最大的 8 个光点
///* ── 连通域参数 ── */
//#define MAX_LABELS   100
//#define AREA_MIN     5         /* 过滤噪点：最小像素面积 */
//#define AREA_MAX     2000      /* 过滤过大噪声 */
// 
///* ── 外部变量（由你现有的camera.c提供） ── */
//
//extern uint16_t pixel_count[MAX_LABELS]; /* 各label的像素面积 */
//extern float    cxs[MAX_LABELS];         /* 各label质心X */
//extern float    cys[MAX_LABELS];         /* 各label质心Y */
//extern uint8_t  label_num;               /* 有效label总数 */
//typedef struct {
//    uint8_t car_valid;
//    uint8_t beacon_valid;
//    
//    float car_cx;       // 车身整体质心 X
//    float car_cy;       // 车身整体质心 Y
//    float car_head_cx;  // 车头亮点 X
//    float car_head_cy;  // 车头亮点 Y
//    
//    float car_yaw_vx;   // 车头朝向向量 X (用于算角度)
//    float car_yaw_vy;   // 车头朝向向量 Y
//    
//    float beacon_cx;
//    float beacon_cy;
//    int16_t beacon_dx;  // 信标相对于车身质心的 X 偏差
//    int16_t beacon_dy;  // 信标相对于车身质心的 Y 偏差
//} VisionResult_t;
//
//extern VisionResult_t g_vision;
// 
//
// 
//void Vision_Identify(void);
//
// 
//
//
//
//
//
//
//
//
//
//
//#endif