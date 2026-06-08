//#include "flytcam.h"
//VisionResult_t g_vision = {0};
// 
///* ──────────────────────────────────────────────
// *  内部：计算某个blob到画面中心的距离平方
// * ────────────────────────────────────────────── */
//static float dist2(float x1, float y1, float x2, float y2) {
//    return (x1 - x2) * (x1 - x2) + (y1 - y2) * (y1 - y2);
//}
// typedef struct { 
//    uint8_t id; 
//    float cx, cy; 
//    uint16_t area; 
//} Blob;
///* ──────────────────────────────────────────────
// *  核心函数：从连通域中区分车和信标
// *
// *  规则：
// *    1. 收集所有面积在 [AREA_MIN, AREA_MAX] 内的有效blob
// *    2. 若有效blob >= 2：离中心最近的是车，次近（最远）的是信标
// *    3. 若有效blob == 1：只能确定一个目标，按面积大小猜测
// *       （实际场景中飞机正上方车灯面积通常大于远处信标）
// * ────────────────────────────────────────────── */
//
//
//void Vision_Identify(void)
//{
//    /* 1. 先跑连通域 */
//   
// 
//    Blob blobs[20]; 
//    int blob_cnt = 0;
// 
//    /* 2. 收集所有有效光点 (只做最基础的防噪点过滤) */
//    for (uint8_t i = 1; i < 100; i++) {
//        if (pixel_count[i] < MIN_VALID_AREA || pixel_count[i] > (WIDTH * HEIGHT / 3)) continue;
//        
//        blobs[blob_cnt].id   = i;
//        blobs[blob_cnt].cx   = cxs[i];
//        blobs[blob_cnt].cy   = cys[i];
//        blobs[blob_cnt].area = pixel_count[i];
//        blob_cnt++;
//        if (blob_cnt >= 20) break;
//    }
// 
//    g_vision.car_valid    = 0;
//    g_vision.beacon_valid = 0;
// 
//    // 容错：如果遇到 4 个点融合成 3 个点的情况，至少需要 3 个点（如果加上信标就是 4 个点）
//    // 为了防止画面只有信标和车的一个灯，我们依然保留最底线的判断
//    if (blob_cnt < 2) return; 
//
//    /* 3. 按面积从大到小排序 */
//    for (int i = 0; i < blob_cnt - 1; i++) {
//        for (int j = 0; j < blob_cnt - i - 1; j++) {
//            if (blobs[j].area < blobs[j+1].area) {
//                Blob temp = blobs[j];
//                blobs[j] = blobs[j+1];
//                blobs[j+1] = temp;
//            }
//        }
//    }
//
//    /* 限制最多只处理前 MAX_TRACK_BLOBS 个光点 */
//    int N = (blob_cnt > MAX_TRACK_BLOBS) ? MAX_TRACK_BLOBS : blob_cnt;
//
//    /* ==============================================================
//       4. 核心逻辑：利用“紧凑性”寻找小车 (优先找4点，失败则找3点)
//       ============================================================== */
//    int best_idx[4] = {-1, -1, -1, -1};
//    float best_car_cx = 0, best_car_cy = 0;
//    
//    // 【阶段 A】：尝试寻找 4 个点
//    if (N >= 4) {
//        float min_variance = 9999999.0f;
//
//        for(int i = 0; i < N - 3; i++) {
//            for(int j = i + 1; j < N - 2; j++) {
//                for(int k = j + 1; k < N - 1; k++) {
//                    for(int m = k + 1; m < N; m++) {
//                        float cx = (blobs[i].cx + blobs[j].cx + blobs[k].cx + blobs[m].cx) / 4.0f;
//                        float cy = (blobs[i].cy + blobs[j].cy + blobs[k].cy + blobs[m].cy) / 4.0f;
//                        
//                        float var = dist2(blobs[i].cx, blobs[i].cy, cx, cy) +
//                                    dist2(blobs[j].cx, blobs[j].cy, cx, cy) +
//                                    dist2(blobs[k].cx, blobs[k].cy, cx, cy) +
//                                    dist2(blobs[m].cx, blobs[m].cy, cx, cy);
//                        
//                        float max_span = dist2(blobs[i].cx, blobs[i].cy, blobs[m].cx, blobs[m].cy);
//                        
//                        if(var < min_variance && max_span < 10000.0f) {
//                            min_variance = var;
//                            best_car_cx = cx;
//                            best_car_cy = cy;
//                            best_idx[0] = i; best_idx[1] = j; best_idx[2] = k; best_idx[3] = m;
//                        }
//                    }
//                }
//            }
//        }
//        
//        if (best_idx[0] != -1) {
//            g_vision.car_valid = 1;
//        }
//    }
//
//    // 【阶段 B】：如果 4 个点没找到（点融合了），或者本身总光点数就只有 3 个，则降级尝试寻找 3 个点
//    if (g_vision.car_valid == 0 && N >= 3) {
//        float min_variance = 9999999.0f;
//
//        for(int i = 0; i < N - 2; i++) {
//            for(int j = i + 1; j < N - 1; j++) {
//                for(int k = j + 1; k < N; k++) {
//                    // 计算 3 个点的几何中心
//                    float cx = (blobs[i].cx + blobs[j].cx + blobs[k].cx) / 3.0f;
//                    float cy = (blobs[i].cy + blobs[j].cy + blobs[k].cy) / 3.0f;
//                    
//                    float var = dist2(blobs[i].cx, blobs[i].cy, cx, cy) +
//                                dist2(blobs[j].cx, blobs[j].cy, cx, cy) +
//                                dist2(blobs[k].cx, blobs[k].cy, cx, cy);
//                    
//                    // 找出 3 个点中的最大跨度
//                    float span1 = dist2(blobs[i].cx, blobs[i].cy, blobs[j].cx, blobs[j].cy);
//                    float span2 = dist2(blobs[j].cx, blobs[j].cy, blobs[k].cx, blobs[k].cy);
//                    float span3 = dist2(blobs[i].cx, blobs[i].cy, blobs[k].cx, blobs[k].cy);
//                    float max_span = span1 > span2 ? span1 : span2;
//                    max_span = max_span > span3 ? max_span : span3;
//                    
//                    if(var < min_variance && max_span < 10000.0f) {
//                        min_variance = var;
//                        best_car_cx = cx;
//                        best_car_cy = cy;
//                        best_idx[0] = i; best_idx[1] = j; best_idx[2] = k; 
//                        best_idx[3] = -1; // 明确标记没有第 4 个点
//                    }
//                }
//            }
//        }
//        
//        if (best_idx[0] != -1) {
//            g_vision.car_valid = 1;
//        }
//    }
//
//    // 【共用逻辑】：确定车头与偏航角（无论找到的是 3 个点还是 4 个点）
//    if (g_vision.car_valid) {
//        g_vision.car_cx = best_car_cx;
//        g_vision.car_cy = best_car_cy;
//
//        int valid_point_count = (best_idx[3] == -1) ? 3 : 4;
//        int head_idx = best_idx[0];
//        float max_dist2 = 0;
//        
//        // 在这 3 或 4 个兄弟里，找离中心最远的那个作为车头
//        for(int x = 0; x < valid_point_count; x++) {
//            int idx = best_idx[x];
//            float d2 = dist2(blobs[idx].cx, blobs[idx].cy, best_car_cx, best_car_cy);
//            if(d2 > max_dist2) {
//                max_dist2 = d2;
//                head_idx = idx;
//            }
//        }
//        
//        g_vision.car_head_cx = blobs[head_idx].cx;
//        g_vision.car_head_cy = blobs[head_idx].cy;
//        
//        g_vision.car_yaw_vx = g_vision.car_head_cx - g_vision.car_cx;
//        g_vision.car_yaw_vy = g_vision.car_head_cy - g_vision.car_cy;
//    }
//
//
//    /* ==============================================================
//       5. 排除法找信标
//       ============================================================== */
//    int beacon_idx = -1;
//    for(int i = 0; i < N; i++) {
//        // 判断这个点是否被小车认领 (兼容 best_idx[3] 为 -1 的情况)
//        if(i == best_idx[0] || i == best_idx[1] || i == best_idx[2] || i == best_idx[3]) {
//            continue; 
//        }
//        
//        beacon_idx = i;
//        break; 
//    }
//
//    if(beacon_idx != -1) {
//        g_vision.beacon_valid = 1;
//        g_vision.beacon_cx = blobs[beacon_idx].cx;
//        g_vision.beacon_cy = blobs[beacon_idx].cy;
//    }
//
//    /* ==============================================================
//       6. 计算偏差
//       ============================================================== */
//    if (g_vision.car_valid && g_vision.beacon_valid) {
//        g_vision.beacon_dx = (int16_t)(g_vision.beacon_cx - g_vision.car_cx);
//        g_vision.beacon_dy = (int16_t)(g_vision.beacon_cy - g_vision.car_cy);
//    }
//}
