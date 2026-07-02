#include "zf_common_headfile.h"
#include "zf_device_ips114.h"
#include "zf_device_mt9v03x_double.h"
#include "car_motor.h"  // 【驱动接入】：使用你最新版的标准底盘驱动接口

#pragma section all "cpu0_dsram"

// ========================= 摄像头基础宏定义 =========================
#define USE_CAMERA_1        1
#if USE_CAMERA_1
    #define CAM_INIT_TYPE        mt9v03x_1
    #define CAM_FINISH_FLAG      mt9v03x_finish_flag_1
#else
    #define CAM_INIT_TYPE        mt9v03x_2
    #define CAM_FINISH_FLAG      mt9v03x_finish_flag_2
#endif

#define CAMERA_SET_EXPOSURE_ENABLE       1
#define CAMERA_EXPOSURE_TIME             180

// ========================= 【你的视觉核心】降采样与图像参数 =========================
#define IMAGE_H     60   // 压缩图像高度
#define IMAGE_W     94   // 压缩图像宽度
#define WHITE       255
#define BLACK       0

#define turn_Threshold 40    // 撕裂跳变阈值
#define MIN_TURN_ROW   15    // 拐点无效行
#define EDGE_MARGIN    2     // 边界容差（抗抖）
#define CONFIRM_CNT    3     // 贴边确认次数
#define SEARCH_RANGE   10    // 搜索窗口

struct LEFT_EDGE_1 { int16 row; int16 col; uint8 flag; };
struct RIGHT_EDGE_1 { int16 row; int16 col; uint8 flag; };

struct LEFT_EDGE_1  L_track[140];
struct RIGHT_EDGE_1 R_track[140];

// ========================= 【你的地图核心】17步终极路径 =========================
typedef enum {
    STRAIGHT_ROAD, LEFT_CURVE, RIGHT_CURVE, T_JUNCTION, CROSS, LEFT_ROAD, RIGHT_ROAD, DEAD_END
} IntersectionType;

typedef enum {
    PATH_GO_STRAIGHT = 0,
    PATH_STRAIGHT_SHORT,
    PATH_TURN_LEFT,
    PATH_TURN_RIGHT
} PathCmd;

// 【完全保留】你的 17 步长地图！
static PathCmd path_table[] = {
    PATH_TURN_RIGHT, PATH_TURN_RIGHT, PATH_TURN_LEFT,  PATH_TURN_LEFT,
    PATH_TURN_RIGHT, PATH_TURN_RIGHT, PATH_GO_STRAIGHT, PATH_TURN_LEFT,
    PATH_STRAIGHT_SHORT, PATH_TURN_LEFT,  PATH_TURN_LEFT,  PATH_GO_STRAIGHT,
    PATH_TURN_LEFT,  PATH_GO_STRAIGHT,PATH_TURN_RIGHT, PATH_TURN_RIGHT,
    PATH_STRAIGHT_SHORT
};
#define PATH_LEN    ((uint16)(sizeof(path_table) / sizeof(path_table[0])))

static uint16 path_index = 0;

int road_L = 0, road_N = 0, road_R = 0, road_S = 0;
int turning_row = -1;
int turning_col = 0;
int turning_save = -1;
int hightest = 0;

int Weith[100] = {0};
int R_dx[100] = {0};
int L_dx[100] = {0};

int8_t center_line[IMAGE_H];
float current_error = 0.0f;
uint16 track_valid_rows = 0;

// 【解决闪烁与内存溢出】：大数组放入全局内存区
#pragma section all restore
uint8_t Image_use_zip[IMAGE_H][IMAGE_W];
uint8_t bin_image[IMAGE_H][IMAGE_W];
#pragma section all "cpu0_dsram"

uint8_t image_thereshold;

// 【完全保留】：你的前瞻误差权重数组
const uint8 Weigth[60] = {
    0,0,0,0,0,0,0,0,0,0,       // 50-59
    0,0,0,0,0,0,1,1,2,2,       // 40-49
    3,3,4,4,5,5,6,6,7,7,       // 30-39
    8,8,9,9,10,10,10,10,9,9,   // 20-29
    8,8,7,7,6,6,5,5,4,4,       // 10-19
    3,3,2,2,1,1,0,0,0,0        // 0-9
};

// ========================= 【你的新驱动核心】RunState 状态机 =========================
extern float euler_angle_yaw;
static float turn_start_yaw = 0.0f; // 陀螺仪闭环起点
#define TARGET_TURN_ANGLE 75.0f     // 陀螺仪转弯切出角度

typedef enum {
    STATE_WAIT_START = 0,
    STATE_TRACE,
    STATE_APPROACH_CORNER,
    STATE_TURNING,
    STATE_EXIT_CORNER,
    STATE_FINISH
} RunState;

static RunState run_state = STATE_WAIT_START;
static uint16 state_frame = 0;

// 状态机调参宏定义
#define AUTO_START_ENABLE                 (1)
#define APPROACH_MIN_FRAME                (5)
#define APPROACH_FORCE_TURN_FRAME         (14)
#define TURN_MAX_FRAME                    (60) // 陀螺仪转弯超时兜底
#define STRAIGHT_FRAME                    (18)
#define STRAIGHT_SHORT_FRAME              (10)
#define EXIT_CORNER_FRAME                 (14)

static void run_state_enter(RunState new_state) {
    run_state = new_state;
    state_frame = 0;
    if(new_state == STATE_FINISH) car_motor_stop();
}

static uint16 current_action_frame(void) {
    if(path_index >= PATH_LEN) return 0;
    switch(path_table[path_index]) {
        case PATH_GO_STRAIGHT: return STRAIGHT_FRAME;
        case PATH_STRAIGHT_SHORT: return STRAIGHT_SHORT_FRAME;
        default: return STRAIGHT_FRAME;
    }
}

// 工具函数
static int16 abs_int16(int16 value) { return value < 0 ? -value : value; }
static uint16 clamp_u16(uint16 value, uint16 min_value, uint16 max_value) { if(value < min_value) return min_value; if(value > max_value) return max_value; return value; }


// ========================= 核心视觉算法管线 (原封不动保留) =========================

// 1. 降采样压缩
void compressimage(void) {
    int i, j, row, line;
    const float div_h = (float)MT9V03X_1_H / IMAGE_H, div_w = (float)MT9V03X_1_W / IMAGE_W;
    for (i = 0; i < IMAGE_H; i++) {
        row = i * div_h + 0.5;
        for (j = 0; j < IMAGE_W; j++) {
            line = j * div_w + 0.5;
            Image_use_zip[i][j] = mt9v03x_image_1[row][line];
        }
    }
}

// 2. 动态阈值大津法
uint8 otsuThreshold(uint8 *image, uint16 col, uint16 row) {
    uint16 Image_Width = col, Image_Height = row; int X; uint16 Y; uint8* data = image;
    int HistGram[256] = {0}; uint32 Amount = 0, PixelBack = 0, PixelIntegralBack = 0, PixelIntegral = 0; int32 PixelIntegralFore = 0, PixelFore = 0;
    double OmegaBack=0, OmegaFore=0, MicroBack=0, MicroFore=0, SigmaB=-1, Sigma=0; uint8 MinValue=0, MaxValue=0, Threshold = 0;
    for (Y = 0; Y <Image_Height; Y++) for (X = 0; X < Image_Width; X++) HistGram[(int)data[Y*Image_Width + X]]++;
    for (MinValue = 0; MinValue < 255 && HistGram[MinValue] == 0; MinValue++) ;
    for (MaxValue = 255; MaxValue > MinValue && HistGram[MaxValue] == 0; MaxValue--) ;
    if (MaxValue == MinValue) return MaxValue; if (MinValue + 1 == MaxValue) return MinValue;
    for (Y = MinValue; Y <= MaxValue; Y++) Amount += HistGram[Y];
    for (Y = MinValue; Y <= MaxValue; Y++) PixelIntegral += HistGram[Y] * Y;
    for (Y = MinValue; Y < MaxValue; Y++) {
          PixelBack = PixelBack + HistGram[Y]; PixelFore = Amount - PixelBack; OmegaBack = (double)PixelBack / Amount; OmegaFore = (double)PixelFore / Amount;
          PixelIntegralBack += HistGram[Y] * Y; PixelIntegralFore = PixelIntegral - PixelIntegralBack; MicroBack = (double)PixelIntegralBack / PixelBack; MicroFore = (double)PixelIntegralFore / PixelFore;
          Sigma = OmegaBack * OmegaFore * (MicroBack - MicroFore) * (MicroBack - MicroFore); if (Sigma > SigmaB) { SigmaB = Sigma; Threshold = (uint8)Y; }
    }
    if (Threshold < 140) Threshold = 140;
    return Threshold;
}

// 3. 动态二值化补偿
void turn_to_bin(void) {
    uint8 i, j, thre;
    image_thereshold = otsuThreshold(Image_use_zip[0], IMAGE_W, IMAGE_H);
    for (i = 0; i < IMAGE_H; i++) {
        int row_thereshold = 0, bottom = 0;
        if(i <= 20) row_thereshold = 30;
        if(i >= 40) bottom = ((i-40) >> 1) * 1;
        for (j = 0; j < IMAGE_W; j++) {
            int col_thereshold = 0;
            if(j < 5 || j > 85) col_thereshold = 0;
            thre = image_thereshold + col_thereshold + row_thereshold + bottom;
            if (Image_use_zip[i][j] > thre) bin_image[i][j] = WHITE; else bin_image[i][j] = BLACK;
        }
    }
}

// 4. 形态学八邻域滤波
void image_filter(uint8(*img)[IMAGE_W]) {
    uint16 i, j; uint32 num = 0;
    for (i = 1; i < IMAGE_H - 1; i++) {
        for (j = 1; j < IMAGE_W - 1; j++) {
            num = img[i - 1][j - 1] + img[i - 1][j] + img[i - 1][j + 1] + img[i][j - 1] + img[i][j + 1] + img[i + 1][j - 1] + img[i + 1][j] + img[i + 1][j + 1];
            if (num >= 255 * 5 && img[i][j] == 0) img[i][j] = 255;
            if (num <= 255 * 2 && img[i][j] == 255) img[i][j] = 0;
        }
    }
}

// 5. 动态防丢线寻边 (带 frozen 防抖)
void track_line(uint8 *image) {
    int i, j, last_L_col = -1, last_R_col = -1, last_good_L = -1, last_good_R = -1;
    static int frozen_L = -1, frozen_R = -1; int consecutive_miss = 0; track_valid_rows = 0;
    for (i = IMAGE_H - 1; i >= 0; i--) {
        int L_found = 0, R_found = 0;
        if (last_L_col == -1) {
            for (j = 0; j < IMAGE_W - 1; j++) { if (bin_image[i][j] == BLACK && bin_image[i][j + 1] == WHITE) { L_track[i].row = i; L_track[i].col = j; last_L_col = j; L_found = 1; last_good_L = j; break; } }
        } else {
            int start = last_L_col - SEARCH_RANGE, end = last_L_col + SEARCH_RANGE;
            if (start < 0) start = 0; if (end > IMAGE_W - 2) end = IMAGE_W - 2;
            for (j = start; j <= end; j++) { if (bin_image[i][j] == BLACK && bin_image[i][j + 1] == WHITE) { L_track[i].row = i; L_track[i].col = j; last_L_col = j; L_found = 1; last_good_L = j; break; } }
        }
        if (last_R_col == -1) {
            for (j = IMAGE_W - 1; j >= 0; j--) { if (bin_image[i][j - 1] == WHITE && bin_image[i][j] == BLACK) { R_track[i].row = i; R_track[i].col = j; last_R_col = j; R_found = 1; last_good_R = j; break; } }
        } else {
            int start = last_R_col - SEARCH_RANGE, end = last_R_col + SEARCH_RANGE;
            if (start < 1) start = 1; if (end > IMAGE_W - 1) end = IMAGE_W - 1;
            for (j = end; j >= start; j--) { if (bin_image[i][j - 1] == WHITE && bin_image[i][j] == BLACK) { R_track[i].row = i; R_track[i].col = j; last_R_col = j; R_found = 1; last_good_R = j; break; } }
        }
        if(L_found && R_found) track_valid_rows++;

        if (!L_found) {
            if (!R_found) {
                if (consecutive_miss == 0 && i < IMAGE_H - 1) { if (last_good_L >= 0) frozen_L = last_good_L; if (last_good_R >= 0) frozen_R = last_good_R; }
                if (last_good_L >= 0) { L_track[i].col = last_good_L; L_track[i].row = i; last_L_col = last_good_L; } else { L_track[i].col = 0; last_L_col = -1; }
                if (last_good_R >= 0) { R_track[i].col = last_good_R; R_track[i].row = i; last_R_col = last_good_R; } else { R_track[i].col = IMAGE_W - 1; last_R_col = -1; }
                consecutive_miss++;
            } else { L_track[i].col = 0; last_L_col = -1; consecutive_miss = 0; }
        } else if (!R_found) { R_track[i].col = IMAGE_W - 1; last_R_col = -1; consecutive_miss = 0; } else { consecutive_miss = 0; }
    }
}

// ========================= 修复后的撕裂检测法 =========================
void get_turning_point(void) {
    int i, r_found = 0, r_start = -1, r_confirm = 0, l_found = 0, l_start = -1, l_confirm = 0;
    turning_row = -1; center = 0;

    // 【关键修复 1】：94宽度的画面，跳变12个像素就已经能绝对确认是路口撕裂了
    int16 turn_Threshold = 12;

    for(i = IMAGE_H - 1; i > 0; i--) {
        Weith[i] = R_track[i].col - L_track[i].col;
        R_dx[i] = R_track[i].col - R_track[i-1].col;
        L_dx[i] = L_track[i].col - L_track[i-1].col;

        // 【关键修复 2】：降低抗噪滤除级别，防止真实的小跳变被吃掉
        if(abs(R_dx[i]) < 3) R_dx[i] = 0;
        if(abs(L_dx[i]) < 3) L_dx[i] = 0;

        static int wide_line_cnt = 0;
        // 【关键修复 3】：大白块兜底宽度。94的屏幕，宽度达到70就算是超级大路口了
        if(abs(Weith[i]) >= 70) {
            wide_line_cnt++;
            if(wide_line_cnt >= 3) {
                if(i < MIN_TURN_ROW) continue;
                turning_row = i; turning_col = IMAGE_W/2; break;
            }
        } else { wide_line_cnt = 0; }

        if(!r_found && abs(R_dx[i]) >= turn_Threshold) { r_found = 1; r_start = i; }
        if(r_found) {
            // 确认贴边（EDGE_MARGIN 依然是 2，即 94-2=92，非常合理）
            if(R_track[i].col >= IMAGE_W - EDGE_MARGIN) r_confirm++; else r_confirm = 0;
            if(r_confirm >= CONFIRM_CNT) {
                int row = r_start + 1;
                if(row < MIN_TURN_ROW) { r_found = 0; r_confirm = 0; continue; }
                center = 2; turning_row = row; turning_col = R_track[row].col; break;
            }
        }
        if(!l_found && abs(L_dx[i]) >= turn_Threshold) { l_found = 1; l_start = i; }
        if(l_found) {
            if(L_track[i].col <= EDGE_MARGIN) l_confirm++; else l_confirm = 0;
            if(l_confirm >= CONFIRM_CNT) {
                int row = l_start + 1;
                if(row < MIN_TURN_ROW) { l_found = 0; l_confirm = 0; continue; }
                center = 1; turning_row = row; turning_col = L_track[row].col; break;
            }
        }
    }
}

// ========================= 修复后的方框拓扑 =========================
// 【关键修复 4】：针对 94x60 的小图，51x33 的框太大了，容易扫到屏幕外面去
#define box_h 25
#define box_w 41
void Pathfinding(uint8 *image) {
    if (turning_row < 0 || turning_row >= IMAGE_H || turning_col < 0 || turning_col >= IMAGE_W) return;
    road_L = road_N = road_R = road_S = 0;
    int bw_L = 0, wb_L = 0, bw_N = 0, wb_N = 0, bw_R = 0, wb_R = 0, bw_S = 0, wb_S = 0; int i, j;
    int half_w = (box_w - 1) >> 1, half_h = (box_h - 1) >> 1;
    int left   = turning_col - half_w, right  = turning_col + half_w;
    int top    = turning_row - half_h, bottom = turning_row + half_h;

    if (left < 0) { right += -left; left = 0; }
    if (right >= IMAGE_W) { left -= (right - IMAGE_W + 1); right = IMAGE_W - 1; }
    if (top < 0) { bottom += -top; top = 0; }
    if (bottom >= IMAGE_H) { top -= (bottom - IMAGE_H + 1); bottom = IMAGE_H - 1; }

    for (i = bottom; i > top; i--) { j = left; uint8 cur = bin_image[i][j], prev = bin_image[i - 1][j]; if (cur == BLACK && prev == WHITE) bw_L++; else if (cur == WHITE && prev == BLACK) wb_L++; if (bw_L > 1 || wb_L > 1) { road_L = 0; break; } }
    if (bw_L == 1 && wb_L == 1) road_L = 2;
    for (j = left; j < right; j++) { i = top; uint8 cur = bin_image[i][j], next = bin_image[i][j + 1]; if (cur == BLACK && next == WHITE) bw_N++; else if (cur == WHITE && next == BLACK) wb_N++; if (bw_N > 1 || wb_N > 1) { road_N = 0; break; } }
    if (bw_N == 1 && wb_N == 1) road_N = 2;
    for (i = top; i < bottom; i++) { j = right; uint8 cur = bin_image[i][j], next = bin_image[i + 1][j]; if (cur == BLACK && next == WHITE) bw_R++; else if (cur == WHITE && next == BLACK) wb_R++; if (bw_R > 1 || wb_R > 1) { road_R = 0; break; } }
    if (bw_R == 1 && wb_R == 1) road_R = 2;
    for (j = right; j > left; j--) { i = bottom; uint8 cur = bin_image[i][j], prev = bin_image[i][j - 1]; if (cur == BLACK && prev == WHITE) bw_S++; else if (cur == WHITE && prev == BLACK) wb_S++; if (bw_S > 1 || wb_S > 1) { road_S = 0; break; } }
    if (bw_S == 1 && wb_S == 1) road_S = 2;
}

IntersectionType judge_intersection(int road_L, int road_N, int road_R, int road_S) {
    int left = (road_L == 2) ? 1 : 0, top = (road_N == 2) ? 1 : 0, right = (road_R == 2) ? 1 : 0, after = (road_S == 2) ? 1 : 0;
    if (left && !top && !right) return LEFT_CURVE;
    if (right && !top && !left) return RIGHT_CURVE;
    if (top && !left && !right && after) return STRAIGHT_ROAD;
    if (after && !left && !top && !right) return STRAIGHT_ROAD;
    if (left && top && !right) return LEFT_ROAD;
    if (right && top && !left) return RIGHT_ROAD;
    if (left && right && after && !top) return T_JUNCTION;
    if (left && top && right && after) return CROSS;
    return STRAIGHT_ROAD;
}

// 8. 抛物线完美引流过弯
uint8 find_line_bottom(uint8 col, uint8 (*bin)[IMAGE_W]) {
    uint8 track_bottom = 0;
    if (bin[IMAGE_H - 1][col] == WHITE && bin[IMAGE_H- 2][col] == WHITE) return IMAGE_H - 1;
    for (uint8 row = IMAGE_H - 1; row >= 2; row--) { if (bin[row][col] == BLACK && bin[row - 1][col] == WHITE && bin[row - 2][col] == WHITE) { track_bottom = row; break; } }
    return track_bottom;
}

#define IMAGE_CENTER   47
#define offset 10
void turn_R(void) {
    int i, scan_col = 75, exit_x = 78;
    if(turning_row >= 0) turning_save = turning_row; else turning_save = find_line_bottom(IMAGE_W - 2, bin_image);
    for(i = IMAGE_H - 3; i >= 5; i--) { if(bin_image[i][scan_col] == 0 && bin_image[i-1][scan_col] == 255 && bin_image[i-2][scan_col] == 255) { exit_x = scan_col; break; } }
    for(i = hightest; i < IMAGE_H - 1; i++) {
        if(turning_save >= i) center_line[i] = IMAGE_CENTER + (exit_x - IMAGE_CENTER) * (turning_save - i + offset) / (turning_save - hightest + 1 + offset);
        else center_line[i] = (L_track[i].col + R_track[i].col) >> 1;
        center_line[i] = clamp_u16(center_line[i], 0, IMAGE_W - 1);
    }
}

void turn_L(void) {
    int i, scan_col = 18, exit_x = 15;
    if(turning_row >= 0) turning_save = turning_row; else turning_save = find_line_bottom(0, bin_image);
    for(i = IMAGE_H - 3; i >= 5; i--) { if(bin_image[i][scan_col] == 0 && bin_image[i-1][scan_col] == 255 && bin_image[i-2][scan_col] == 255) { exit_x = scan_col; break; } }
    for(i = hightest; i < IMAGE_H - 1; i++) {
        if(turning_save >= i) center_line[i] = IMAGE_CENTER - (IMAGE_CENTER - exit_x) * (turning_save - i + offset) / (turning_save - hightest + 1 + offset);
        else center_line[i] = (L_track[i].col + R_track[i].col) >> 1;
        center_line[i] = clamp_u16(center_line[i], 0, IMAGE_W - 1);
    }
}

// 9. 前瞻误差输出
void erro_out(void) {
    float sum_error = 0, weight_sum = 0;
    for(int y = IMAGE_H - 1; y >= hightest; y--) {
        sum_error += (47 - center_line[y]) * Weigth[y]; weight_sum += Weigth[y];
    }
    if(weight_sum != 0) current_error = sum_error / weight_sum; else current_error = 0;
}


// ========================= 【融合心脏】RunState 状态更新 =========================

static void run_state_update(void) {
    uint16 finish_frame;
    state_frame++;

    switch(run_state) {
        case STATE_WAIT_START:
#if AUTO_START_ENABLE
            if(state_frame > 20) { path_index = 0; run_state_enter(STATE_TRACE); }
#else
            car_motor_stop();
#endif
            break;

        case STATE_TRACE:
            if(path_index >= PATH_LEN) { run_state_enter(STATE_FINISH); break; }

            // 【融合】：只要撕裂雷达发现了有效路口，切入逼近状态
            if(turning_row >= 0) {
                run_state_enter(STATE_APPROACH_CORNER);
            }
            break;

        case STATE_APPROACH_CORNER:
            // 【融合】：强制直走数帧防早转，或者盲区触发时，瞬间记录陀螺仪角度！
            if(state_frame >= APPROACH_MIN_FRAME) {
                if(turning_row == -1 || state_frame >= APPROACH_FORCE_TURN_FRAME) {
                    turning_save = turning_row;
                    turn_start_yaw = euler_angle_yaw; // 锁死物理偏航角
                    run_state_enter(STATE_TURNING);
                }
            }
            break;

        case STATE_TURNING:
            if(path_index >= PATH_LEN) { run_state_enter(STATE_FINISH); break; }

            // 【融合】：陀螺仪无缝接管抛物线转弯
            if(path_table[path_index] == PATH_TURN_LEFT || path_table[path_index] == PATH_TURN_RIGHT) {
                float delta_yaw = euler_angle_yaw - turn_start_yaw;
                if(delta_yaw > 180.0f) delta_yaw -= 360.0f;
                if(delta_yaw < -180.0f) delta_yaw += 360.0f;

                // 物理角度转够，或者时间兜底
                if(fabs(delta_yaw) >= TARGET_TURN_ANGLE || state_frame >= TURN_MAX_FRAME) {
                    run_state_enter(STATE_EXIT_CORNER);
                    turning_save = -1;
                }
            } else {
                finish_frame = current_action_frame();
                if(finish_frame == 0 || state_frame >= finish_frame) {
                    run_state_enter(STATE_EXIT_CORNER);
                    turning_save = -1;
                }
            }
            break;

        case STATE_EXIT_CORNER:
            if(state_frame >= EXIT_CORNER_FRAME) {
                path_index++;
                if(path_index >= PATH_LEN) run_state_enter(STATE_FINISH);
                else run_state_enter(STATE_TRACE);
            }
            break;

        case STATE_FINISH:
            car_motor_stop();
            break;
    }
}

// 【驱动大脑】：将你的视觉误差发送到原厂电机接口
static void run_state_control_motor(void) {
    int i;
    // 1. 生成虚拟引导线
    if(run_state == STATE_TURNING) {
        if(path_table[path_index] == PATH_TURN_LEFT) turn_L();
        else if(path_table[path_index] == PATH_TURN_RIGHT) turn_R();
        else { for (i = hightest; i < IMAGE_H - 1; i++) center_line[i] = (L_track[i].col + R_track[i].col) >> 1; }
    } else {
        for (i = hightest; i < IMAGE_H - 1; i++) center_line[i] = (L_track[i].col + R_track[i].col) >> 1;
    }

    // 2. 算误差
    erro_out();

    // 3. 将你的误差完美送入驱动底盘
    switch(run_state) {
        case STATE_WAIT_START: case STATE_FINISH:
            car_motor_stop(); break;

        case STATE_TRACE: case STATE_APPROACH_CORNER:
            // 正常沿线、逼近路口时，利用 car_motor 底层的驱动接口
            car_motor_control_by_error(current_error, track_valid_rows, 1); break;

        case STATE_TURNING:
            if(path_table[path_index] == PATH_TURN_LEFT || path_table[path_index] == PATH_TURN_RIGHT) {
                // 转弯时，就算丢线也强行按抛物线误差打方向！
                car_motor_control_by_error(current_error, 100, 1);
            } else {
                car_motor_control_by_error(current_error, track_valid_rows, 1);
            }
            break;

        case STATE_EXIT_CORNER:
            if(track_valid_rows > 5) car_motor_control_by_error(current_error, track_valid_rows, 1);
            else car_motor_exit_corner_slow();
            break;
    }
}


// ========================= 主函数 =========================
int core0_main(void)
{
    clock_init();
    debug_init();

    // 【100% 原生驱动】：调用你在 car_motor.c 里写好的初始化
    car_motor_init();
    car_motor_stop();

    ips114_init(); ips114_clear(); ips114_show_string(0, 0, "MAZE RUNNER");

    if(mt9v03x_double_init(CAM_INIT_TYPE) != 0) {
        ips114_clear(); ips114_show_string(0, 0, "CAM INIT ERR");
        while(TRUE) { car_motor_stop(); }
    }
#if CAMERA_SET_EXPOSURE_ENABLE
    mt9v03x_set_exposure_time_sccb(CAM_INIT_TYPE, CAMERA_EXPOSURE_TIME);
#endif

    ips114_clear(); ips114_show_string(0, 0, "CAM OK"); ips114_show_string(0, 16, "MOTOR OK");
    system_delay_ms(500);

    IfxCpu_enableInterrupts(); cpu_wait_event_ready();
    run_state_enter(STATE_WAIT_START);

    while(TRUE)
    {
        if(CAM_FINISH_FLAG)
        {
            CAM_FINISH_FLAG = 0;

            // ===== 【你引以为傲的视觉提取管线】 =====
            compressimage();
            turn_to_bin();
            image_filter(bin_image);
            track_line(bin_image[0]);
            get_turning_point();
            if((turning_row >= 0) && (run_state == STATE_TRACE)) {
               Pathfinding(bin_image[0]);
            }

            // ===== 【你最新设计的状态机大脑】 =====
            run_state_update();

            // ===== 【指令送入你的原生车轮驱动】 =====
            run_state_control_motor();
            car_motor_update_speed();

            // 屏幕显示 (显示 94x60 降采样后的清晰二值化图像)
            ips114_show_gray_image(0, 48, (const uint8 *)bin_image, IMAGE_W, IMAGE_H, 114, 72, 0);

            ips114_show_string(0, 0, "S:"); ips114_show_int(20, 0, (int32)run_state, 2);
            ips114_show_string(55, 0, "P:"); ips114_show_int(75, 0, (int32)path_index, 2);
            ips114_show_string(110, 0, "F:"); ips114_show_int(130, 0, (int32)state_frame, 3);
            ips114_show_string(0, 16, "E:"); ips114_show_float(20, 16, current_error, 2, 1);
            ips114_show_string(80, 16, "TR:"); ips114_show_int(110, 16, turning_row, 3);

            ips114_show_string(0, 32, "SY:"); ips114_show_float(30, 32, turn_start_yaw, 3, 2);
            ips114_show_string(80, 32, "CY:"); ips114_show_float(110, 32, euler_angle_yaw, 3, 2);
        }
        system_delay_ms(10);
    }
}

#pragma section all restore
