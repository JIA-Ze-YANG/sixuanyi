/*
 * camera.c  ——  飞机摄像头图像处理（双轨识别：V字控航变 + 信标灯识别）
 *
 * 核心逻辑分层：
 *   第一路合（V字）：二值化 -> BFS提取 -> 几何极值点+角度校验 -> 输出循迹偏差
 *   第二路合（信标）：区间阈值二值化 -> BFS提取光斑 -> 宽高比+填充率判圆校验 -> 输出灯坐标
 *
 * ================================================================
 *  【改动说明 v4】（基于 v3）
 *
 *  新增"信标污染压制"：
 *   当信标 blob 的质心与 V 字质心距离较近时，说明信标的亮斑已混入
 *   V 字连通域，导致 PCA 方向失真。此时主动将 V 字置信度乘以一个
 *   抑制系数 suppress：
 *     - 距离 <= BEACON_CONTAM_RADIUS(20px)  → suppress=0（完全压制）
 *     - 距离在 [20, 60)px                   → suppress 线性从 0 升到 1
 *     - 距离 >= BEACON_CONTAM_MARGIN(60px)  → suppress=1（不影响）
 *   最终 confidence = pos_conf × suppress。
 *
 *   实现细节：
 *   - RecognizeArrowShape 在第一阶段调用时，g_beacon_target 保存的是
 *     上一帧信标位置（信标移动缓慢，足够准确），无需跨阶段传参。
 *   - suppress=0 时 confidence<0.05，UpdateTargetState 会直接跳过
 *     方向更新，避免污染帧写入滤波器。
 *
 *  v3 全部保留：
 *   - 位置置信度替代形状置信度（越靠中心越高）
 *   - CENTER_FLIP_THRESH=0.7 中心区域强制翻转校正
 *   - 置信度自适应滤波权重 alpha
 *
 *  v2 全部保留：
 *   - 防方向翻转（delta 符号检测）
 *   - ANGLE_DEADZONE_DEG 死区
 *   - ARROW_STREAK_REQUIRED=3 连续帧计数
 *   - 位置平滑系数 0.35/0.65
 *   - BEACON_STREAK_REQUIRED=2 信标连续帧
 *   - BEACON_LOSE_PATIENCE=4 信标丢失容忍
 * ================================================================
 */

#include "camera.h"
#include <string.h>
#include <math.h>

/* ================================================================
 *  内部缓冲区与数据结构 (全 static 化，防爆栈)
 * ================================================================ */
static uint8_t binary_arrow[IMG_H][IMG_W];   /* 第一路：V 字高阈值 */
static uint8_t binary_beacon[IMG_H][IMG_W];  /* 第二路：信标区间阈值 */
static uint8_t  label_map[IMG_H][IMG_W];
static uint16_t bfs_q[IMG_W * IMG_H];

#define ARROW_PIX_CAP  (IMG_W * IMG_H / 2)
typedef struct { int16_t x; int16_t y; } PixPoint;
static PixPoint g_arrow_pixels[ARROW_PIX_CAP];
static int      g_arrow_pix_cnt = 0;

typedef struct {
    uint32_t pixel_count;
    float cx, cy;
    int16_t x_min, x_max, y_min, y_max;
    uint8_t max_brightness;
} Blob;

static Blob blobs[64];
static int  valid_blob_count = 0;

/* 信标平滑状态 */
static float   s_beacon_x     = 0.0f;
static float   s_beacon_y     = 0.0f;
static uint8_t s_beacon_init  = 0;

/* ================================================================
 *  输出全局状态
 * ================================================================ */
ArrowTarget  g_target;
BeaconTarget g_beacon_target;

float target_x   = IMG_W / 2.0f;
float target_y   = IMG_H / 2.0f;
float x_error    = 0.0f;
float y_error    = 0.0f;
float turn_angle = 0.0f;
float beacon_x_error = 0.0f;
float beacon_y_error = 0.0f;

/* 工具宏 */
#define SQ(x)  ((x) * (x))

/* ================================================================
 *  基础图像处理工具库
 * ================================================================ */
static void Binarize_Arrow(uint8_t value)
{
    memset(binary_arrow, 0, sizeof(binary_arrow));
    for (int i = 1; i < IMG_H - 1; i++) {
        const uint8_t *row = mt9v03x_image[i];
        for (int j = 1; j < IMG_W - 1; j++) {
            binary_arrow[i][j] = (row[j] >= value) ? 255 : 0;
        }
    }
}

static void Binarize_Beacon(uint8_t min_val, uint8_t max_val)
{
    memset(binary_beacon, 0, sizeof(binary_beacon));
    for (int i = 1; i < IMG_H - 1; i++) {
        const uint8_t *row = mt9v03x_image[i];
        for (int j = 1; j < IMG_W - 1; j++) {
            binary_beacon[i][j] =
                (row[j] >= min_val && row[j] <= max_val) ? 255 : 0;
        }
    }
}

/* ================================================================
 *  BFS 连通域提取
 * ================================================================ */
static void BlobDetect(const uint8_t src[IMG_H][IMG_W])
{
    memset(label_map, 0, sizeof(label_map));
    valid_blob_count = 0;

    const uint8_t *bin = &src[0][0];
    uint8_t       *lab = &label_map[0][0];

    for (int sy = 0; sy < IMG_H; sy++) {
        for (int sx = 0; sx < IMG_W; sx++) {
            int sidx = sy * IMG_W + sx;
            if (bin[sidx] != 255 || lab[sidx]) continue;
            if (valid_blob_count >= 64) return;

            uint8_t blob_label = (uint8_t)(valid_blob_count + 1);
            int head = 0, tail = 0;
            bfs_q[tail++] = (uint16_t)sidx;
            lab[sidx] = blob_label;

            int32_t sum_x = 0, sum_y = 0;
            uint32_t cnt = 0;
            int16_t x_min = sx, x_max = sx, y_min = sy, y_max = sy;

            while (head < tail) {
                uint16_t cidx = bfs_q[head++];
                int cx = cidx % IMG_W;
                int cy = cidx / IMG_W;
                sum_x += cx; sum_y += cy; cnt++;
                if (cx < x_min) x_min = cx; else if (cx > x_max) x_max = cx;
                if (cy < y_min) y_min = cy; else if (cy > y_max) y_max = cy;

                if (cx+1 < IMG_W) { int ni=cidx+1;     if(bin[ni]==255&&!lab[ni]){lab[ni]=blob_label;bfs_q[tail++]=(uint16_t)ni;} }
                if (cx > 0)       { int ni=cidx-1;     if(bin[ni]==255&&!lab[ni]){lab[ni]=blob_label;bfs_q[tail++]=(uint16_t)ni;} }
                if (cy+1 < IMG_H) { int ni=cidx+IMG_W; if(bin[ni]==255&&!lab[ni]){lab[ni]=blob_label;bfs_q[tail++]=(uint16_t)ni;} }
                if (cy > 0)       { int ni=cidx-IMG_W; if(bin[ni]==255&&!lab[ni]){lab[ni]=blob_label;bfs_q[tail++]=(uint16_t)ni;} }
            }

            if (cnt >= (uint32_t)MIN_BLOB_PIX) {
                Blob *b = &blobs[valid_blob_count++];
                b->cx = (float)sum_x / cnt;
                b->cy = (float)sum_y / cnt;
                b->pixel_count = cnt;
                b->x_min = x_min; b->x_max = x_max;
                b->y_min = y_min; b->y_max = y_max;

                uint8_t max_g = 0;
                for (int ty = y_min; ty <= y_max; ty++)
                    for (int tx = x_min; tx <= x_max; tx++)
                        if (label_map[ty][tx] == blob_label && mt9v03x_image[ty][tx] > max_g)
                            max_g = mt9v03x_image[ty][tx];
                b->max_brightness = max_g;
            } else {
                for (int q = 0; q < tail; q++) lab[bfs_q[q]] = 0;
            }
        }
    }
}

/* ================================================================
 *  目标识别核心模块
 * ================================================================ */

/* --- V 字箭头识别 --- */
#define ARROW_MERGE_DIST   2
#define EDGE_MARGIN        30

/*
 * 【v4】信标污染压制参数：
 *   信标质心与V字质心的像素距离在此范围内时，按比例降低V字置信度。
 *   BEACON_CONTAM_RADIUS : 距离 <= 此值 → 完全压制（suppress=0）
 *   BEACON_CONTAM_MARGIN : 距离 >= 此值 → 不压制（suppress=1）
 *   两值之间线性插值。
 *
 *   建议值参考：若摄像头分辨率 188×120，信标灯直径约 10~15px，
 *   则 RADIUS=20（约1.5倍灯径）、MARGIN=60（约4倍灯径）较合适。
 *   可根据实际图像调整。
 */
#define BEACON_CONTAM_RADIUS   0.0f   /* 0px：suppress 从距离=0 就开始线性升 */
#define BEACON_CONTAM_MARGIN  20.0f   /* 20px：超出此距离 suppress=1，完全不压制 */

static ArrowTarget RecognizeArrowShape(void)
{
    ArrowTarget r;
    memset(&r, 0, sizeof(r));

    /* ── ① 找最大连通域 ── */
    int      main_idx = -1;
    uint32_t max_pix  = 0;
    for (int i = 0; i < valid_blob_count; i++) {
        if (blobs[i].pixel_count > max_pix) {
            max_pix  = blobs[i].pixel_count;
            main_idx = i;
        }
    }
    if (main_idx < 0 || max_pix < ARROW_MIN_PIX) return r;

    /* ── ② 采集像素：主块 + 距主块质心 <= MERGE_DIST 的小块 ── */
    const Blob *mb = &blobs[main_idx];

    g_arrow_pix_cnt = 0;
    for (int i = 0; i < valid_blob_count; i++) {
        float dx = blobs[i].cx - mb->cx;
        float dy = blobs[i].cy - mb->cy;
        if (i != main_idx &&
            dx * dx + dy * dy > (float)(ARROW_MERGE_DIST * ARROW_MERGE_DIST))
            continue;

        uint8_t    lbl = (uint8_t)(i + 1);
        const Blob *b  = &blobs[i];
        for (int y = b->y_min; y <= b->y_max && g_arrow_pix_cnt < ARROW_PIX_CAP; y++) {
            for (int x = b->x_min; x <= b->x_max && g_arrow_pix_cnt < ARROW_PIX_CAP; x++) {
                if (label_map[y][x] == lbl) {
                    g_arrow_pixels[g_arrow_pix_cnt].x = x;
                    g_arrow_pixels[g_arrow_pix_cnt].y = y;
                    g_arrow_pix_cnt++;
                }
            }
        }
    }
    if (g_arrow_pix_cnt < 20) return r;

    /* ── ③ 质心 ── */
    float cx = 0.0f, cy = 0.0f;
    for (int i = 0; i < g_arrow_pix_cnt; i++) {
        cx += g_arrow_pixels[i].x;
        cy += g_arrow_pixels[i].y;
    }
    cx /= g_arrow_pix_cnt;
    cy /= g_arrow_pix_cnt;
    r.cx = cx;
    r.cy = cy;

    /* ── ④ PCA 求两个主方向 e2（主轴）、e1（次轴） ── */
    float mxx = 0.0f, myy = 0.0f, mxy = 0.0f;
    for (int i = 0; i < g_arrow_pix_cnt; i++) {
        float dx = g_arrow_pixels[i].x - cx;
        float dy = g_arrow_pixels[i].y - cy;
        mxx += dx * dx;
        myy += dy * dy;
        mxy += dx * dy;
    }
    mxx /= g_arrow_pix_cnt;
    myy /= g_arrow_pix_cnt;
    mxy /= g_arrow_pix_cnt;

    float diff = mxx - myy;
    float disc = sqrtf(diff * diff + 4.0f * mxy * mxy);
    float lam1 = (mxx + myy + disc) * 0.5f;

    float e2x, e2y;
    if (fabsf(mxy) > 1e-6f) {
        e2x = lam1 - myy;
        e2y = mxy;
    } else {
        e2x = (mxx >= myy) ? 1.0f : 0.0f;
        e2y = (mxx >= myy) ? 0.0f : 1.0f;
    }
    float e2n = sqrtf(e2x * e2x + e2y * e2y);
    if (e2n < 1e-6f) return r;
    e2x /= e2n;
    e2y /= e2n;

    float e1x = -e2y, e1y = e2x;

    /* ── ⑤ 两轴均试，选宽度不对称更强的那组 ── */
    float best_ratio    = 0.0f;
    float best_tip_sign = 1.0f;
    float best_ax = e2x, best_ay = e2y;

    for (int trial = 0; trial < 2; trial++) {
        float sx = (trial == 0) ? e2x : e1x;
        float sy = (trial == 0) ? e2y : e1y;
        float mx = (trial == 0) ? e1x : e2x;
        float my = (trial == 0) ? e1y : e2y;

        float pos_min =  1e9f, pos_max = -1e9f;
        float neg_min =  1e9f, neg_max = -1e9f;
        int   pos_cnt = 0,     neg_cnt = 0;

        for (int i = 0; i < g_arrow_pix_cnt; i++) {
            float dx = g_arrow_pixels[i].x - cx;
            float dy = g_arrow_pixels[i].y - cy;
            float ps = dx * sx + dy * sy;
            float pm = dx * mx + dy * my;

            if (ps >= 0.0f) {
                if (pm < pos_min) pos_min = pm;
                if (pm > pos_max) pos_max = pm;
                pos_cnt++;
            } else {
                if (pm < neg_min) neg_min = pm;
                if (pm > neg_max) neg_max = pm;
                neg_cnt++;
            }
        }
        if (pos_cnt < 1 || neg_cnt < 1) continue;

        float wp = pos_max - pos_min;
        float wn = neg_max - neg_min;
        float w_wide   = (wp > wn) ? wp : wn;
        float w_narrow = (wp > wn) ? wn : wp;
        if (w_narrow < 0.5f) continue;

        float ratio = w_wide / w_narrow;
        if (ratio > best_ratio) {
            best_ratio    = ratio;
            best_tip_sign = (wn < wp) ? -1.0f : 1.0f;
            best_ax = sx;
            best_ay = sy;
        }
    }

    if (best_ratio < 1.0f) return r;

    /* ── ⑥ 输出方向与尖端坐标 ── */
    r.dir_x = best_ax * best_tip_sign;
    r.dir_y = best_ay * best_tip_sign;

    /* 【v3】位置置信度：质心离图像中心越近越高，[0,1] */
    float dist_x    = fabsf(cx - IMG_W / 2.0f) / (IMG_W / 2.0f);
    float dist_y    = fabsf(cy - IMG_H / 2.0f) / (IMG_H / 2.0f);
    float dist_norm = sqrtf(dist_x * dist_x + dist_y * dist_y) / 1.4142f;
    float pos_conf  = 1.0f - dist_norm;

    /*
     * 【v4】信标污染压制：
     *   使用上一帧的 g_beacon_target（信标移动缓慢，上帧位置足够准确）。
     *   计算信标质心与 V 字质心的像素距离，距离越近说明信标亮斑越可能
     *   已并入 V 字连通域，导致 PCA 方向失真，因此按比例压低置信度。
     *
     *   suppress 取值：
     *     dist <= BEACON_CONTAM_RADIUS → 0.0（完全压制，此帧方向不更新）
     *     dist in (RADIUS, MARGIN)     → 线性从 0 升到 1
     *     dist >= BEACON_CONTAM_MARGIN → 1.0（不压制）
     */
    float suppress = 1.0f;
    if (g_beacon_target.valid) {
        float bdx   = cx - g_beacon_target.cx;
        float bdy   = cy - g_beacon_target.cy;
        float bdist = sqrtf(bdx * bdx + bdy * bdy);

        if (bdist <= BEACON_CONTAM_RADIUS) {
            suppress = 0.0f;
        } else if (bdist < BEACON_CONTAM_MARGIN) {
            suppress = (bdist - BEACON_CONTAM_RADIUS)
                     / (BEACON_CONTAM_MARGIN - BEACON_CONTAM_RADIUS);
        }
        /* bdist >= BEACON_CONTAM_MARGIN：suppress 保持 1.0 */
    }

    r.confidence = pos_conf * suppress;   /* 最终置信度 = 位置置信度 × 抑制系数 */

    r.angle_deg = atan2f(r.dir_y, r.dir_x) * 180.0f / 3.14159265f;

    float max_proj = -1e9f;
    r.tip_x = (int16_t)cx;
    r.tip_y = (int16_t)cy;
    for (int i = 0; i < g_arrow_pix_cnt; i++) {
        float dx = g_arrow_pixels[i].x - cx;
        float dy = g_arrow_pixels[i].y - cy;
        float  p = dx * r.dir_x + dy * r.dir_y;
        if (p > max_proj) {
            max_proj = p;
            r.tip_x  = g_arrow_pixels[i].x;
            r.tip_y  = g_arrow_pixels[i].y;
        }
    }

    r.valid = 1;
    return r;
}

/* --- 信标灯识别 --- */
static BeaconTarget RecognizeBeaconShape(void)
{
    BeaconTarget bcn;
    memset(&bcn, 0, sizeof(bcn));

#define PI_F  3.14159265f

    int ex_valid = 0;
    float ex_x_min = 0, ex_x_max = 0, ex_y_min = 0, ex_y_max = 0;

    if (g_target.valid) {
        float px_min = g_target.cx - 5.0f;
        float px_max = g_target.cx + 5.0f;
        float py_min = g_target.cy - 5.0f;
        float py_max = g_target.cy + 5.0f;
        ex_x_min = px_min;
        ex_x_max = px_max;
        ex_y_min = py_min;
        ex_y_max = py_max;
        ex_valid = 1;
    }

    int   best_idx   = -1;
    float best_score = -1e9f;

    for (int i = 0; i < valid_blob_count; i++) {
        Blob *b = &blobs[i];

        if (ex_valid) {
            if (b->cx >= ex_x_min && b->cx <= ex_x_max &&
                b->cy >= ex_y_min && b->cy <= ex_y_max) continue;
        }

        float bw = (float)(b->x_max - b->x_min + 1);
        float bh = (float)(b->y_max - b->y_min + 1);
        if (bw < 2.0f || bh < 2.0f) continue;

        if (b->pixel_count < 10 || b->pixel_count > 500) continue;

        float aspect = (bw > bh) ? (bw / bh) : (bh / bw);
        if (aspect > 2.5f) continue;

        float fill_box = (float)b->pixel_count / (bw * bh);
        if (fill_box < 0.30f || fill_box > 1.0f) continue;

        float cx_off = fabsf((b->cx - b->x_min) / bw - 0.5f);
        float cy_off = fabsf((b->cy - b->y_min) / bh - 0.5f);
        if (cx_off > 0.25f || cy_off > 0.25f) continue;

        float score_aspect = 1.0f - (aspect - 1.0f) * 0.5f;
        float score_center = 1.0f - (cx_off + cy_off) * 2.0f;
        float score_fill   = (fill_box - 0.30f) / 0.70f;

        float score = score_aspect * 0.3f +
                      score_fill   * 0.4f +
                      score_center * 0.3f;

        if (score > best_score) {
            best_score = score;
            best_idx   = i;
        }
    }

    if (best_idx >= 0) {
        bcn.cx          = blobs[best_idx].cx;
        bcn.cy          = blobs[best_idx].cy;
        bcn.pixel_count = blobs[best_idx].pixel_count;
        bcn.valid       = 1;
    }
    return bcn;
}

/* ================================================================
 *  状态平滑与误差计算
 * ================================================================ */

/* ── V字方向平滑 ── */
float s_smooth_dir_x  = 0.0f;
float s_smooth_dir_y  = 0.0f;
float beacon_smooth_x = IMG_W / 2.0f;
float beacon_smooth_y = IMG_H / 2.0f;

static float s_init_sum_x = 0.0f;
static float s_init_sum_y = 0.0f;
static int   s_init_count = 0;

/* 置信度自适应滤波系数 */
#define ARROW_FILTER_ALPHA_MIN   0.05f   /* 边缘/污染（置信度≈0）时的滤波权重 */
#define ARROW_FILTER_ALPHA_MAX   0.30f   /* 中心/干净（置信度≈1）时的滤波权重 */

/*
 * 中心翻转强制校正阈值（v3）：
 *   confidence > CENTER_FLIP_THRESH 且检测到 >90° 跳变时，
 *   直接把 turn_angle 拉到 new_angle，跳过低通。
 *   注意：被信标污染时 confidence 已被压低，不会触发此逻辑，安全。
 */
#define CENTER_FLIP_THRESH       0.7f

static int s_arrow_valid_streak = 0;
#define ARROW_STREAK_REQUIRED    3
#define INIT_FRAMES              8

static void UpdateTargetState(const ArrowTarget *t)
{
    /*
     * 无效帧判断：
     *   - t->valid == 0：BFS/形状识别失败
     *   - t->confidence < 0.05f：位置太边缘，或被信标严重污染（suppress≈0）
     */
    if (!t->valid || t->confidence < 0.05f) {
        s_arrow_valid_streak = 0;
        return;
    }

    s_arrow_valid_streak++;

    /* 质心低通（位置平滑） */
    target_x = 0.35f * t->cx + 0.65f * target_x;
    target_y = 0.35f * t->cy + 0.65f * target_y;
    x_error  = target_x - (IMG_W / 2.0f);
    y_error  = target_y - (IMG_H / 2.0f);

    /* 连续帧不足时，仅更新位置，不更新方向 */
    if (s_arrow_valid_streak < ARROW_STREAK_REQUIRED) return;

    /* ── 在角度域操作，完全绕开方向向量的符号歧义 ── */
    float new_angle = t->angle_deg;

    /* 初始化阶段：积累 INIT_FRAMES 帧后取向量均值作为起始方向 */
    float norm = sqrtf(s_smooth_dir_x * s_smooth_dir_x +
                       s_smooth_dir_y * s_smooth_dir_y);
    if (norm < 0.1f) {
        s_init_sum_x += cosf(new_angle * 3.14159265f / 180.0f);
        s_init_sum_y += sinf(new_angle * 3.14159265f / 180.0f);
        s_init_count++;
        if (s_init_count >= INIT_FRAMES) {
            float in = sqrtf(s_init_sum_x * s_init_sum_x +
                             s_init_sum_y * s_init_sum_y);
            if (in > 0.1f) {
                s_smooth_dir_x = s_init_sum_x / in;
                s_smooth_dir_y = s_init_sum_y / in;
                turn_angle = atan2f(s_smooth_dir_y, s_smooth_dir_x)
                             * 180.0f / 3.14159265f;
                s_init_sum_x = s_init_sum_y = 0.0f;
                s_init_count = 0;
            } else {
                s_init_sum_x = s_init_sum_y = 0.0f;
                s_init_count = 0;
            }
        }
        return;
    }

    /* ── 防翻转预处理：把 new_angle 拉到与 turn_angle 同侧 ── */
    float delta = new_angle - turn_angle;
    if (delta >  180.0f) delta -= 360.0f;
    if (delta < -180.0f) delta += 360.0f;

    /*
     * 【v3】中心区域强制翻转校正：
     *   confidence > CENTER_FLIP_THRESH（质心靠近中心，且未被信标污染）
     *   且 |delta| > 90°（PCA 符号翻转），直接拉正，跳过低通。
     *
     *   当信标靠近时 suppress 拉低了 confidence，不会满足此条件，
     *   因此不会在信标污染状态下误触发强制拉正。
     */
    if (t->confidence > CENTER_FLIP_THRESH && fabsf(delta) > 90.0f) {
        turn_angle     = new_angle;
        s_smooth_dir_x = cosf(turn_angle * 3.14159265f / 180.0f);
        s_smooth_dir_y = sinf(turn_angle * 3.14159265f / 180.0f);
        return;
    }

    /* 非中心区域的普通防翻转：把 new_angle 拉到同侧后走死区+低通 */
    if (fabsf(delta) > 90.0f) {
        new_angle += (delta > 0.0f) ? -180.0f : 180.0f;
    }

    /* 重新计算拉正后的 delta */
    delta = new_angle - turn_angle;
    if (delta >  180.0f) delta -= 360.0f;
    if (delta < -180.0f) delta += 360.0f;

    /* 死区：小于阈值的微小抖动不进滤波器 */
    if (fabsf(delta) < ANGLE_DEADZONE_DEG) return;

    /*
     * 置信度自适应权重（v3+v4 共同作用）：
     *   t->confidence = pos_conf × suppress，已同时编码了位置信息和污染信息。
     *   中心且干净 → 接近 1.0 → alpha_max（快速响应）
     *   边缘或污染 → 接近 0.0 → alpha_min（几乎冻结）
     */
    float conf_norm = t->confidence;
    if (conf_norm < 0.0f) conf_norm = 0.0f;
    if (conf_norm > 1.0f) conf_norm = 1.0f;

    float alpha = ARROW_FILTER_ALPHA_MIN
                + conf_norm * (ARROW_FILTER_ALPHA_MAX - ARROW_FILTER_ALPHA_MIN);

    /* 低通滤波在角度域，避免向量符号问题 */
    turn_angle = turn_angle + alpha * delta;
    if (turn_angle >  180.0f) turn_angle -= 360.0f;
    if (turn_angle < -180.0f) turn_angle += 360.0f;

    /* 同步更新平滑方向向量 */
    s_smooth_dir_x = cosf(turn_angle * 3.14159265f / 180.0f);
    s_smooth_dir_y = sinf(turn_angle * 3.14159265f / 180.0f);
}

/* ── 信标平滑 ── */

/* 连续帧计数：连续 N 帧检测到才初始化，防噪点单帧误触 */
static int s_beacon_valid_streak = 0;
#define BEACON_STREAK_REQUIRED  2

/* 丢失容忍：连续丢失超过 N 帧才真正清零，防一帧丢失导致闪烁 */
static int s_beacon_lose_count = 0;
#define BEACON_LOSE_PATIENCE    4

static BeaconTarget RecognizeBeaconShape(void)
{
    BeaconTarget bcn;
    memset(&bcn, 0, sizeof(bcn));

    int   best_idx  = -1;
    float best_dist = 1e9f;

    /* V字质心（若无效则用画面中心兜底） */
    float arrow_cx = g_target.valid ? g_target.cx : (IMG_W / 2.0f);
    float arrow_cy = g_target.valid ? g_target.cy : (IMG_H / 2.0f);

    for (int i = 0; i < valid_blob_count; i++) {
        Blob *b = &blobs[i];

        /* ── 形状门槛：不满足直接丢弃，不参与排名 ── */
        float bw = (float)(b->x_max - b->x_min + 1);
        float bh = (float)(b->y_max - b->y_min + 1);
        if (bw < 2.0f || bh < 2.0f) continue;

        if (b->pixel_count < 10 || b->pixel_count > 500) continue;

        float aspect = (bw > bh) ? (bw / bh) : (bh / bw);
        if (aspect > 2.5f) continue;

        float fill_box = (float)b->pixel_count / (bw * bh);
        if (fill_box < 0.30f || fill_box > 1.0f) continue;

        float cx_off = fabsf((b->cx - b->x_min) / bw - 0.5f);
        float cy_off = fabsf((b->cy - b->y_min) / bh - 0.5f);
        if (cx_off > 0.25f || cy_off > 0.25f) continue;

        /* ── 唯一排序标准：到 V 字质心的距离 ── */
        float dx   = b->cx - arrow_cx;
        float dy   = b->cy - arrow_cy;
        float dist = dx * dx + dy * dy;   /* 不开根号，比较大小等价 */

        if (dist < best_dist) {
            best_dist = dist;
            best_idx  = i;
        }
    }

    if (best_idx >= 0) {
        bcn.cx          = blobs[best_idx].cx;
        bcn.cy          = blobs[best_idx].cy;
        bcn.pixel_count = blobs[best_idx].pixel_count;
        bcn.valid       = 1;
    }
    return bcn;
}

/* ================================================================
 *  TFT 调试可视化
 * ================================================================ */
#define DISPLAY_SCALE  0.5f

static void Safe_TFT_DrawLine(int x1, int y1, int x2, int y2, uint16_t color)
{
    if (x1 < 0) x1 = 0; if (x1 >= IMG_W) x1 = IMG_W - 1;
    if (x2 < 0) x2 = 0; if (x2 >= IMG_W) x2 = IMG_W - 1;
    if (y1 < 0) y1 = 0; if (y1 >= IMG_H) y1 = IMG_H - 1;
    if (y2 < 0) y2 = 0; if (y2 >= IMG_H) y2 = IMG_H - 1;

    tft180_draw_line((uint16_t)x1, (uint16_t)y1, (uint16_t)x2, (uint16_t)y2, color);
}

static void DrawVisualization(void)
{
    if (!g_target.valid) return;

    int sx = (int)(g_target.cx  * DISPLAY_SCALE);
    int sy = (int)(g_target.cy  * DISPLAY_SCALE);
    int ex = (int)((g_target.cx + s_smooth_dir_x * 30.0f) * DISPLAY_SCALE);
    int ey = (int)((g_target.cy + s_smooth_dir_y * 30.0f) * DISPLAY_SCALE);
    Safe_TFT_DrawLine(sx, sy, ex, ey, RGB565_GREEN);

    if (g_beacon_target.valid) {
#define BCN_HALF  4
        int bx = (int)(g_beacon_target.cx * DISPLAY_SCALE);
        int by = (int)(g_beacon_target.cy * DISPLAY_SCALE);
        Safe_TFT_DrawLine(bx - BCN_HALF, by - BCN_HALF, bx + BCN_HALF, by - BCN_HALF, RGB565_BLUE);
        Safe_TFT_DrawLine(bx + BCN_HALF, by - BCN_HALF, bx + BCN_HALF, by + BCN_HALF, RGB565_BLUE);
        Safe_TFT_DrawLine(bx + BCN_HALF, by + BCN_HALF, bx - BCN_HALF, by + BCN_HALF, RGB565_BLUE);
        Safe_TFT_DrawLine(bx - BCN_HALF, by + BCN_HALF, bx - BCN_HALF, by - BCN_HALF, RGB565_BLUE);
    }
}

/* ================================================================
 *  主入口：分层流水线
 * ================================================================ */
void Camera_Process(void)
{
    /* ==========================================
     * 第一阶段：寻找 V 字箭头 (循迹)
     * 注意：RecognizeArrowShape 内部会读取上一帧的 g_beacon_target
     * 来计算信标污染压制系数，流水线顺序不可颠倒。
     * ========================================== */
    Binarize_Arrow(190);
    BlobDetect(binary_arrow);
    g_target = RecognizeArrowShape();
    UpdateTargetState(&g_target);

    tft180_show_int(0,   64, beacon_smooth_x,          5);
    tft180_show_int(0,   80, beacon_smooth_y,          5);
    tft180_show_int(0,   96, (int)g_vision.forward,    5);
    tft180_show_int(0,  112, (int)g_vision.rightward,  5);
    tft180_show_int(70,  64, (int)turn_angle,          5);
    tft180_show_int(70,  80, (int)g_target.angle_deg,  5);
    tft180_show_float(70, 96, g_target.confidence,     5, 2);

    /* ==========================================
     * 第二阶段：寻找信标灯
     * ========================================== */
    Binarize_Beacon(10, 150);
    BlobDetect(binary_beacon);
    g_beacon_target = RecognizeBeaconShape();
    UpdateBeaconState(&g_beacon_target);

    tft180_show_gray_image(0, 0, binary_arrow[0], IMG_W, IMG_H,
                           IMG_W / 2, IMG_H / 2, 0);

    /* 调试可视化 */
    DrawVisualization();
}