#include "car_image.h"
#include "zf_common_headfile.h"
#include "zf_device_ips114.h"
#include "zf_device_mt9v03x_double.h"

// ================================================================
// Camera select
// ================================================================
#define USE_CAMERA_1                        1

#if USE_CAMERA_1
    #define CAM_INIT_TYPE                    mt9v03x_1
    #define CAM_IMAGE                        mt9v03x_image_1
    #define CAM_FINISH_FLAG                  mt9v03x_finish_flag_1
    #define CAM_W                            MT9V03X_1_W
    #define CAM_H                            MT9V03X_1_H
#else
    #define CAM_INIT_TYPE                    mt9v03x_2
    #define CAM_IMAGE                        mt9v03x_image_2
    #define CAM_FINISH_FLAG                  mt9v03x_finish_flag_2
    #define CAM_W                            MT9V03X_2_W
    #define CAM_H                            MT9V03X_2_H
#endif

// ================================================================
// Camera exposure
// ================================================================
#define CAMERA_SET_EXPOSURE_ENABLE           1
#define CAMERA_EXPOSURE_TIME                 300

// ================================================================
// Image regions
// ================================================================
#define FAR_Y_START                          (CAM_H / 4)
#define FAR_Y_END                            (CAM_H / 2)

#define MID_Y_START                          (CAM_H / 2)
#define MID_Y_END                            (CAM_H * 3 / 4)

#define NEAR_Y_START                         (CAM_H * 3 / 4)
#define NEAR_Y_END                           (CAM_H)

#define CONTROL_Y_START                      (CAM_H * 2 / 3)
#define CONTROL_MIN_CENTER_COUNT             3

#define ROI_X_START                          (CAM_W / 12)
#define ROI_X_END                            (CAM_W - CAM_W / 12)

// ================================================================
// Binary threshold parameters
// Far line is thin because of perspective, so do not raise far threshold too much.
// ================================================================
#define THRESHOLD_BIAS_FAR                   10
#define THRESHOLD_BIAS_MID                   10
#define THRESHOLD_BIAS_NEAR                  8

#define THRESHOLD_MIN                        35
#define THRESHOLD_MAX                        235

#define ROW_DYNAMIC_BIAS                     10

// ================================================================
// Thin white guide line extraction parameters
// For 188x120 and 2cm line, LINE_WIDTH_MAX should be larger than old 94x60 value.
// ================================================================
#define LINE_WIDTH_MIN                       1
#define LINE_WIDTH_MAX                       55

#define ROW_WHITE_MAX_PERCENT                55
#define ROW_WHITE_MIN_PERCENT                1

#define CENTER_JUMP_LIMIT                    36
#define LOST_ROW_LIMIT                       8

// ================================================================
// Old corner / wide-row parameters. Kept as auxiliary evidence.
// ================================================================
#define CORNER_DETECT_Y_START                (CAM_H * 5 / 12)
#define CORNER_NEAR_Y_START                  (CAM_H * 3 / 4)

#define CORNER_WIDE_WHITE_MIN_PERCENT        10
#define CORNER_WIDE_WHITE_MAX_PERCENT        90
#define CORNER_WIDE_CONFIRM_ROWS             2
#define CORNER_NEAR_CONFIRM_ROWS             1

#define CORNER_STABLE_FRAME                  1
#define CORNER_NEAR_STABLE_FRAME             1

#define CORNER_CENTER_JUMP_TRIGGER           (CAM_W / 8)
#define CORNER_CENTER_JUMP_CONFIRM_ROWS      2

#define GRAY_COMPARE_VALUE                   20
#define GRAY_COMPARE_GAP                     5

// ================================================================
// New cross-line band scan parameters
// Used to detect transverse white lines that are too thin for old wide-row logic.
// ================================================================
#define CROSS_SCAN_Y_START                   (CAM_H / 3)
#define CROSS_SCAN_Y_END                     (CAM_H * 5 / 6)
#define CROSS_WHITE_MIN_PERCENT              8
#define CROSS_ROW_CONFIRM_MIN                2
#define CROSS_SEGMENT_MIN                    8

// ================================================================
// Node box parameters
// The box center follows cross_line_row when a cross line is detected.
// ================================================================
#define NODE_BOX_CENTER_Y_DEFAULT            (CAM_H * 2 / 3)
#define NODE_BOX_HALF_W                      (CAM_W / 4)
#define NODE_BOX_HALF_H                      (CAM_H / 6)
#define NODE_WHITE_RUN_MIN                   1
#define NODE_WHITE_RUN_MAX                   80

// Right branch compensation. This helps right-only corner detection.
#define RIGHT_BRANCH_X_START                 (CAM_W * 2 / 3)
#define RIGHT_BRANCH_Y_START                 (CAM_H / 3)
#define RIGHT_BRANCH_Y_END                   (CAM_H * 5 / 6)
#define RIGHT_BRANCH_MIN_COUNT               ((uint16)((uint32)CAM_W * (uint32)CAM_H / 900u))


// ================================================================
// Edge-jump and transition-box parameters borrowed from crazyV6.0 idea
// ================================================================
#define EDGE_SEARCH_RANGE                    (CAM_W / 8)
#define EDGE_DX_IGNORE                       4
#define EDGE_TURN_DX_THRESHOLD              (CAM_W / 10)
#define EDGE_TURN_SCAN_Y_START              (CAM_H / 4)
#define EDGE_TURN_SCAN_Y_END                (CAM_H * 11 / 12)
#define EDGE_TURN_MIN_ROW                   (CAM_H / 5)
#define EDGE_WIDE_WIDTH_MIN                 (CAM_W / 3)
#define EDGE_WIDE_CONFIRM_ROWS              2

#define BOX_TRANSITION_MAX                  6
#define BOX_TRANSITION_MIN_PAIR             1

#define TURN_DIR_NONE                       0
#define TURN_DIR_LEFT                       1
#define TURN_DIR_RIGHT                      2
#define TURN_DIR_CROSS                      3

// ================================================================
// Display parameters
// ================================================================
#define CAM_SHOW_X                           0
#define CAM_SHOW_Y                           48
#define CAM_SHOW_W                           114
#define CAM_SHOW_H                           72

#define IPS114_W_MAX                         240
#define IPS114_H_MAX                         135

#define COLOR_LEFT_LINE                      0xF800
#define COLOR_RIGHT_LINE                     0x001F
#define COLOR_CENTER_LINE                    0x07E0
#define COLOR_CORNER_POINT                   0xFFE0
#define COLOR_NODE_BOX                       0xFFE0

// ================================================================
// Module variables
// ================================================================
static uint8  threshold_far = 0;
static uint8  threshold_mid = 0;
static uint8  threshold_near = 0;

static uint16 track_valid_rows = 0;
static uint16 exposure_rows = 0;
static uint16 lost_rows = 0;

static uint16 otsu_hist[256];

// Gray backup. CAM_IMAGE will be overwritten by binary image.
static uint8 gray_image[CAM_H][CAM_W];

// Per-row track buffers.
static int16 track_left[CAM_H];
static int16 track_right[CAM_H];
static int16 track_center[CAM_H];
static int16 track_width[CAM_H];
static uint8 track_row_valid[CAM_H];
static uint16 row_white_count_buf[CAM_H];

static int16 line_center_near = 0;
static int16 line_error = 0;
static int16 last_line_error = 0;
static uint8 line_control_valid = 0;

static uint8 corner_detected = 0;
static uint8 corner_near = 0;
static int16 corner_row = -1;
static uint16 corner_wide_rows = 0;

static uint8 corner_frame_cnt = 0;
static uint8 corner_near_frame_cnt = 0;

static uint8 cross_line_detected = 0;
static int16 cross_line_row = -1;
static uint8 right_branch_detected = 0;

static ImageNodeInfo g_node_info;


static int16 edge_left[CAM_H];
static int16 edge_right[CAM_H];
static int16 edge_center[CAM_H];
static int16 edge_width[CAM_H];
static uint8 edge_row_valid[CAM_H];

static uint8 turn_point_detected = 0;
static int16 turn_point_row = -1;
static int16 turn_point_col = -1;
static uint8 turn_direction_hint = TURN_DIR_NONE;

// ================================================================
// Basic tools
// ================================================================
static int16 abs_int16(int16 value)
{
    if(value < 0)
    {
        return -value;
    }
    return value;
}

static uint16 clamp_u16(uint16 value, uint16 min_value, uint16 max_value)
{
    if(value < min_value)
    {
        value = min_value;
    }
    if(value > max_value)
    {
        value = max_value;
    }
    return value;
}

static uint16 cam_to_lcd_x(int16 cam_x)
{
    if(cam_x < 0)
    {
        cam_x = 0;
    }
    if(cam_x >= CAM_W)
    {
        cam_x = CAM_W - 1;
    }
    return (uint16)(CAM_SHOW_X + ((uint32)cam_x * CAM_SHOW_W) / CAM_W);
}

static uint16 cam_to_lcd_y(int16 cam_y)
{
    if(cam_y < 0)
    {
        cam_y = 0;
    }
    if(cam_y >= CAM_H)
    {
        cam_y = CAM_H - 1;
    }
    return (uint16)(CAM_SHOW_Y + ((uint32)cam_y * CAM_SHOW_H) / CAM_H);
}

static void draw_big_point(uint16 x, uint16 y, uint16 color)
{
    if(x < IPS114_W_MAX && y < IPS114_H_MAX)
    {
        ips114_draw_point(x, y, color);
    }
    if((x + 1) < IPS114_W_MAX && y < IPS114_H_MAX)
    {
        ips114_draw_point(x + 1, y, color);
    }
    if(x < IPS114_W_MAX && (y + 1) < IPS114_H_MAX)
    {
        ips114_draw_point(x, y + 1, color);
    }
}

static uint8 gray_compare_num(uint8 bright, uint8 dark, int16 compare_value)
{
    int16 diff;
    int16 sum;
    int16 value;

    sum = (int16)bright + (int16)dark;
    if(sum <= 0)
    {
        return 0;
    }

    diff = (int16)bright - (int16)dark;
    value = (int16)((diff << 7) / sum);

    if(value > compare_value)
    {
        return 1;
    }
    return 0;
}

static void clear_track_buffers(void)
{
    uint16 y;
    for(y = 0; y < CAM_H; y++)
    {
        track_left[y] = -1;
        track_right[y] = -1;
        track_center[y] = -1;
        track_width[y] = 0;
        track_row_valid[y] = 0;
        row_white_count_buf[y] = 0;
    }
}

static void clear_edge_buffers(void)
{
    uint16 y;

    for(y = 0; y < CAM_H; y++)
    {
        edge_left[y] = -1;
        edge_right[y] = -1;
        edge_center[y] = -1;
        edge_width[y] = 0;
        edge_row_valid[y] = 0;
    }
}

static void copy_gray_image(void)
{
    uint16 x;
    uint16 y;
    for(y = 0; y < CAM_H; y++)
    {
        for(x = 0; x < CAM_W; x++)
        {
            gray_image[y][x] = CAM_IMAGE[y][x];
        }
    }
}

// ================================================================
// Camera interface
// ================================================================
uint8 car_image_init(void)
{
    uint8 camera_init_state;

    camera_init_state = mt9v03x_double_init(CAM_INIT_TYPE);
    if(camera_init_state == 0)
    {
#if CAMERA_SET_EXPOSURE_ENABLE
        mt9v03x_set_exposure_time_sccb(CAM_INIT_TYPE, CAMERA_EXPOSURE_TIME);
#endif
    }
    return camera_init_state;
}

uint8 car_image_is_frame_ready(void)
{
    if(CAM_FINISH_FLAG)
    {
        return 1;
    }
    return 0;
}

void car_image_clear_finish_flag(void)
{
    CAM_FINISH_FLAG = 0;
}

// ================================================================
// Otsu threshold in region
// ================================================================
static uint8 get_otsu_threshold_region(uint16 y_start, uint16 y_end, uint16 x_start, uint16 x_end)
{
    uint16 i;
    uint16 x;
    uint16 y;
    uint8 gray;

    uint32 total;
    uint32 sum_all;
    uint32 sum_back;
    uint32 weight_back;
    uint32 weight_fore;

    float mean_back;
    float mean_fore;
    float diff;
    float variance;
    float max_variance;

    uint8 threshold;

    if(y_end > CAM_H)
    {
        y_end = CAM_H;
    }
    if(x_end > CAM_W)
    {
        x_end = CAM_W;
    }
    if(y_start >= y_end || x_start >= x_end)
    {
        return 100;
    }

    total = (uint32)(y_end - y_start) * (x_end - x_start);

    for(i = 0; i < 256; i++)
    {
        otsu_hist[i] = 0;
    }

    for(y = y_start; y < y_end; y++)
    {
        for(x = x_start; x < x_end; x++)
        {
            gray = gray_image[y][x];
            otsu_hist[gray]++;
        }
    }

    sum_all = 0;
    for(i = 0; i < 256; i++)
    {
        sum_all += (uint32)i * otsu_hist[i];
    }

    sum_back = 0;
    weight_back = 0;
    max_variance = 0.0f;
    threshold = 0;

    for(i = 0; i < 256; i++)
    {
        weight_back += otsu_hist[i];
        if(weight_back == 0)
        {
            continue;
        }

        weight_fore = total - weight_back;
        if(weight_fore == 0)
        {
            break;
        }

        sum_back += (uint32)i * otsu_hist[i];
        mean_back = (float)sum_back / (float)weight_back;
        mean_fore = (float)(sum_all - sum_back) / (float)weight_fore;

        diff = mean_back - mean_fore;
        variance = (float)weight_back * (float)weight_fore * diff * diff;

        if(variance > max_variance)
        {
            max_variance = variance;
            threshold = (uint8)i;
        }
    }
    return threshold;
}

static uint16 get_base_threshold_by_y(uint16 y)
{
    uint16 threshold;

    if(y >= NEAR_Y_START)
    {
        threshold = threshold_near + THRESHOLD_BIAS_NEAR;
    }
    else if(y >= MID_Y_START)
    {
        threshold = threshold_mid + THRESHOLD_BIAS_MID;
    }
    else
    {
        threshold = threshold_far + THRESHOLD_BIAS_FAR;
    }

    threshold = clamp_u16(threshold, THRESHOLD_MIN, THRESHOLD_MAX);
    return threshold;
}

// ================================================================
// Binary process
// ================================================================
static void image_binary_process_three_region(void)
{
    uint16 x;
    uint16 y;
    uint32 row_sum;
    uint16 row_mean;
    uint16 base_threshold;
    uint16 dynamic_threshold;
    uint16 final_threshold;
    uint8 gray;

    for(y = 0; y < CAM_H; y++)
    {
        if(y < FAR_Y_START)
        {
            for(x = 0; x < CAM_W; x++)
            {
                CAM_IMAGE[y][x] = 0;
            }
            continue;
        }

        row_sum = 0;
        for(x = ROI_X_START; x < ROI_X_END; x++)
        {
            row_sum += gray_image[y][x];
        }
        row_mean = (uint16)(row_sum / (ROI_X_END - ROI_X_START));

        base_threshold = get_base_threshold_by_y(y);
        dynamic_threshold = row_mean + ROW_DYNAMIC_BIAS;

        if(dynamic_threshold > base_threshold)
        {
            final_threshold = dynamic_threshold;
        }
        else
        {
            final_threshold = base_threshold;
        }

        final_threshold = clamp_u16(final_threshold, THRESHOLD_MIN, THRESHOLD_MAX);

        for(x = 0; x < CAM_W; x++)
        {
            if(x < ROI_X_START || x >= ROI_X_END)
            {
                CAM_IMAGE[y][x] = 0;
                continue;
            }

            gray = gray_image[y][x];
            if(gray > final_threshold)
            {
                CAM_IMAGE[y][x] = 255;
            }
            else
            {
                CAM_IMAGE[y][x] = 0;
            }
        }
    }
}

static void image_draw_black_frame(void)
{
    uint16 x;
    uint16 y;

    for(y = 0; y < CAM_H; y++)
    {
        CAM_IMAGE[y][0] = 0;
        CAM_IMAGE[y][1] = 0;
        CAM_IMAGE[y][CAM_W - 2] = 0;
        CAM_IMAGE[y][CAM_W - 1] = 0;
    }

    for(x = 0; x < CAM_W; x++)
    {
        CAM_IMAGE[0][x] = 0;
        CAM_IMAGE[1][x] = 0;
        CAM_IMAGE[CAM_H - 2][x] = 0;
        CAM_IMAGE[CAM_H - 1][x] = 0;
    }
}

// ================================================================
// Gray compare auxiliary function
// ================================================================
static uint8 gray_find_near_edges_by_compare(uint16 row)
{
    int16 x;
    int16 mid;
    uint8 left_found;
    uint8 right_found;

    if(row >= CAM_H)
    {
        return 0;
    }

    mid = CAM_W / 2;
    left_found = 0;
    right_found = 0;

    for(x = mid; x > (ROI_X_START + GRAY_COMPARE_GAP); x--)
    {
        if(gray_compare_num(gray_image[row][x + GRAY_COMPARE_GAP], gray_image[row][x], GRAY_COMPARE_VALUE))
        {
            left_found = 1;
            break;
        }
    }

    for(x = mid; x < (ROI_X_END - GRAY_COMPARE_GAP); x++)
    {
        if(gray_compare_num(gray_image[row][x - GRAY_COMPARE_GAP], gray_image[row][x], GRAY_COMPARE_VALUE))
        {
            right_found = 1;
            break;
        }
    }

    if(left_found && right_found)
    {
        return 1;
    }
    return 0;
}

// ================================================================
// Thin white line extraction
// ================================================================
static void extract_and_draw_white_line_three_region(void)
{
    int16 x;
    int16 y;
    int16 run_start;
    int16 run_len;
    int16 best_left;
    int16 best_right;
    int16 best_center;
    int16 temp_left;
    int16 temp_right;
    int16 temp_center;
    int16 temp_len;
    int16 last_center;
    int16 center_diff;
    int16 best_score;
    int16 score;
    uint16 white_count;
    uint16 white_max_count;
    uint16 white_min_count;
    uint16 lcd_x;
    uint16 lcd_y;
    int32 center_sum;
    uint16 center_count;

    track_valid_rows = 0;
    exposure_rows = 0;
    lost_rows = 0;
    line_center_near = CAM_W / 2;
    line_error = 0;
    line_control_valid = 0;

    center_sum = 0;
    center_count = 0;
    last_center = -1;

    white_max_count = (uint16)((uint32)(ROI_X_END - ROI_X_START) * ROW_WHITE_MAX_PERCENT / 100);
    white_min_count = (uint16)((uint32)(ROI_X_END - ROI_X_START) * ROW_WHITE_MIN_PERCENT / 100);

    clear_track_buffers();

    for(y = CAM_H - 1; y >= FAR_Y_START; y--)
    {
        white_count = 0;
        for(x = ROI_X_START; x < ROI_X_END; x++)
        {
            if(CAM_IMAGE[y][x] == 255)
            {
                white_count++;
            }
        }
        row_white_count_buf[y] = white_count;

        if(white_count > white_max_count)
        {
            exposure_rows++;
            lost_rows++;
            continue;
        }
        if(white_count < white_min_count)
        {
            lost_rows++;
            continue;
        }

        run_start = -1;
        run_len = 0;
        best_left = -1;
        best_right = -1;
        best_center = -1;
        best_score = 32767;

        for(x = ROI_X_START; x < ROI_X_END; x++)
        {
            if(CAM_IMAGE[y][x] == 255)
            {
                if(run_start < 0)
                {
                    run_start = x;
                    run_len = 1;
                }
                else
                {
                    run_len++;
                }
            }
            else
            {
                if(run_start >= 0)
                {
                    temp_left = run_start;
                    temp_right = x - 1;
                    temp_len = run_len;
                    temp_center = (temp_left + temp_right) / 2;

                    if(temp_len >= LINE_WIDTH_MIN && temp_len <= LINE_WIDTH_MAX)
                    {
                        if(last_center < 0 || lost_rows >= LOST_ROW_LIMIT)
                        {
                            score = -temp_len;
                        }
                        else
                        {
                            center_diff = abs_int16(temp_center - last_center);
                            score = center_diff * 5 - temp_len;
                        }

                        if(score < best_score)
                        {
                            best_score = score;
                            best_left = temp_left;
                            best_right = temp_right;
                            best_center = temp_center;
                        }
                    }
                    run_start = -1;
                    run_len = 0;
                }
            }
        }

        if(run_start >= 0)
        {
            temp_left = run_start;
            temp_right = ROI_X_END - 1;
            temp_len = run_len;
            temp_center = (temp_left + temp_right) / 2;

            if(temp_len >= LINE_WIDTH_MIN && temp_len <= LINE_WIDTH_MAX)
            {
                if(last_center < 0 || lost_rows >= LOST_ROW_LIMIT)
                {
                    score = -temp_len;
                }
                else
                {
                    center_diff = abs_int16(temp_center - last_center);
                    score = center_diff * 5 - temp_len;
                }

                if(score < best_score)
                {
                    best_score = score;
                    best_left = temp_left;
                    best_right = temp_right;
                    best_center = temp_center;
                }
            }
        }

        if(best_left >= 0 && best_right >= 0 && best_center >= 0)
        {
            if(last_center >= 0 && lost_rows < LOST_ROW_LIMIT)
            {
                if(abs_int16(best_center - last_center) > CENTER_JUMP_LIMIT)
                {
                    lost_rows++;
                    continue;
                }
            }

            last_center = best_center;
            lost_rows = 0;
            track_valid_rows++;

            track_left[y] = best_left;
            track_right[y] = best_right;
            track_center[y] = best_center;
            track_width[y] = best_right - best_left + 1;
            track_row_valid[y] = 1;

            if(y >= CONTROL_Y_START)
            {
                center_sum += best_center;
                center_count++;
            }

            lcd_y = cam_to_lcd_y(y);
            lcd_x = cam_to_lcd_x(best_left);
            draw_big_point(lcd_x, lcd_y, COLOR_LEFT_LINE);
            lcd_x = cam_to_lcd_x(best_right);
            draw_big_point(lcd_x, lcd_y, COLOR_RIGHT_LINE);
            lcd_x = cam_to_lcd_x(best_center);
            draw_big_point(lcd_x, lcd_y, COLOR_CENTER_LINE);
        }
        else
        {
            lost_rows++;
        }
    }

    if(center_count >= CONTROL_MIN_CENTER_COUNT)
    {
        line_center_near = (int16)(center_sum / center_count);
        line_error = line_center_near - (CAM_W / 2);
        last_line_error = line_error;
        line_control_valid = 1;
    }
    else
    {
        line_center_near = CAM_W / 2;
        line_error = 0;
        last_line_error = 0;
        line_control_valid = 0;
    }
}

// ================================================================
// New cross-line band detection
// ================================================================
static uint8 row_has_horizontal_white_line(int16 y)
{
    int16 x;
    int16 run_len;
    int16 max_run;
    uint16 white_count;
    uint16 roi_w;
    uint16 white_min_count;

    if(y < 0 || y >= CAM_H)
    {
        return 0;
    }

    roi_w = ROI_X_END - ROI_X_START;
    white_min_count = (uint16)((uint32)roi_w * CROSS_WHITE_MIN_PERCENT / 100u);

    white_count = 0;
    run_len = 0;
    max_run = 0;

    for(x = ROI_X_START; x < ROI_X_END; x++)
    {
        if(CAM_IMAGE[y][x] == 255)
        {
            white_count++;
            run_len++;
            if(run_len > max_run)
            {
                max_run = run_len;
            }
        }
        else
        {
            run_len = 0;
        }
    }

    if(white_count >= white_min_count && max_run >= CROSS_SEGMENT_MIN)
    {
        return 1;
    }
    return 0;
}

static uint8 detect_cross_line_band(int16 *cross_y)
{
    int16 y;
    uint8 confirm_rows;

    confirm_rows = 0;
    *cross_y = -1;

    for(y = CROSS_SCAN_Y_END; y >= CROSS_SCAN_Y_START; y--)
    {
        if(row_has_horizontal_white_line(y))
        {
            confirm_rows++;
            *cross_y = y;
            if(confirm_rows >= CROSS_ROW_CONFIRM_MIN)
            {
                return 1;
            }
        }
        else
        {
            if(confirm_rows > 0)
            {
                confirm_rows--;
            }
        }
    }
    return 0;
}

// ================================================================
// Edge tracking and turn point detection
// This is the main borrowed idea: detect BLACK-WHITE and WHITE-BLACK transitions,
// then use boundary jumps to locate turn / node candidates.
// ================================================================
static uint8 find_left_edge_in_row(int16 y, int16 x_start, int16 x_end, int16 *edge_x)
{
    int16 x;

    if(y < 0 || y >= CAM_H)
    {
        return 0;
    }
    if(x_start < ROI_X_START)
    {
        x_start = ROI_X_START;
    }
    if(x_end > ROI_X_END - 2)
    {
        x_end = ROI_X_END - 2;
    }
    if(x_start > x_end)
    {
        return 0;
    }

    for(x = x_start; x <= x_end; x++)
    {
        if(CAM_IMAGE[y][x] == 0 && CAM_IMAGE[y][x + 1] == 255)
        {
            *edge_x = x;
            return 1;
        }
    }
    return 0;
}

static uint8 find_right_edge_in_row(int16 y, int16 x_start, int16 x_end, int16 *edge_x)
{
    int16 x;

    if(y < 0 || y >= CAM_H)
    {
        return 0;
    }
    if(x_start < ROI_X_START + 1)
    {
        x_start = ROI_X_START + 1;
    }
    if(x_end > ROI_X_END - 1)
    {
        x_end = ROI_X_END - 1;
    }
    if(x_start > x_end)
    {
        return 0;
    }

    for(x = x_end; x >= x_start; x--)
    {
        if(CAM_IMAGE[y][x - 1] == 255 && CAM_IMAGE[y][x] == 0)
        {
            *edge_x = x;
            return 1;
        }
    }
    return 0;
}

static void edge_track_from_binary(void)
{
    int16 y;
    int16 left_x;
    int16 right_x;
    int16 last_left;
    int16 last_right;
    uint8 left_found;
    uint8 right_found;
    int16 start;
    int16 end;

    clear_edge_buffers();

    last_left = -1;
    last_right = -1;

    for(y = CAM_H - 2; y >= FAR_Y_START; y--)
    {
        left_found = 0;
        right_found = 0;
        left_x = -1;
        right_x = -1;

        if(last_left < 0)
        {
            left_found = find_left_edge_in_row(y, ROI_X_START, ROI_X_END - 2, &left_x);
        }
        else
        {
            start = last_left - EDGE_SEARCH_RANGE;
            end = last_left + EDGE_SEARCH_RANGE;
            left_found = find_left_edge_in_row(y, start, end, &left_x);
            if(left_found == 0)
            {
                left_found = find_left_edge_in_row(y, ROI_X_START, ROI_X_END - 2, &left_x);
            }
        }

        if(last_right < 0)
        {
            right_found = find_right_edge_in_row(y, ROI_X_START + 1, ROI_X_END - 1, &right_x);
        }
        else
        {
            start = last_right - EDGE_SEARCH_RANGE;
            end = last_right + EDGE_SEARCH_RANGE;
            right_found = find_right_edge_in_row(y, start, end, &right_x);
            if(right_found == 0)
            {
                right_found = find_right_edge_in_row(y, ROI_X_START + 1, ROI_X_END - 1, &right_x);
            }
        }

        if(left_found && right_found && right_x > left_x)
        {
            edge_left[y] = left_x;
            edge_right[y] = right_x;
            edge_center[y] = (left_x + right_x) / 2;
            edge_width[y] = right_x - left_x + 1;
            edge_row_valid[y] = 1;
            last_left = left_x;
            last_right = right_x;
        }
    }
}

static uint8 detect_turn_point_by_edge_jump(void)
{
    int16 y;
    int16 dx_left;
    int16 dx_right;
    int16 width;
    uint8 wide_cnt;

    turn_point_detected = 0;
    turn_point_row = -1;
    turn_point_col = -1;
    turn_direction_hint = TURN_DIR_NONE;

    wide_cnt = 0;

    for(y = EDGE_TURN_SCAN_Y_END; y > EDGE_TURN_SCAN_Y_START; y--)
    {
        if(edge_row_valid[y] == 0 || edge_row_valid[y - 1] == 0)
        {
            wide_cnt = 0;
            continue;
        }

        width = edge_width[y];
        dx_left = edge_left[y] - edge_left[y - 1];
        dx_right = edge_right[y] - edge_right[y - 1];

        if(abs_int16(dx_left) < EDGE_DX_IGNORE)
        {
            dx_left = 0;
        }
        if(abs_int16(dx_right) < EDGE_DX_IGNORE)
        {
            dx_right = 0;
        }

        if(width >= EDGE_WIDE_WIDTH_MIN)
        {
            if(wide_cnt < 250)
            {
                wide_cnt++;
            }
        }
        else
        {
            wide_cnt = 0;
        }

        if(wide_cnt >= EDGE_WIDE_CONFIRM_ROWS && y >= EDGE_TURN_MIN_ROW)
        {
            turn_point_detected = 1;
            turn_point_row = y;
            turn_point_col = edge_center[y];
            turn_direction_hint = TURN_DIR_CROSS;
            return 1;
        }

        if(abs_int16(dx_right) >= EDGE_TURN_DX_THRESHOLD && y >= EDGE_TURN_MIN_ROW)
        {
            turn_point_detected = 1;
            turn_point_row = y;
            turn_point_col = edge_right[y];
            turn_direction_hint = TURN_DIR_RIGHT;
            return 1;
        }

        if(abs_int16(dx_left) >= EDGE_TURN_DX_THRESHOLD && y >= EDGE_TURN_MIN_ROW)
        {
            turn_point_detected = 1;
            turn_point_row = y;
            turn_point_col = edge_left[y];
            turn_direction_hint = TURN_DIR_LEFT;
            return 1;
        }
    }

    return 0;
}

static void clamp_box_to_image(int16 *left, int16 *right, int16 *top, int16 *bottom)
{
    if(*left < ROI_X_START)
    {
        *right += (ROI_X_START - *left);
        *left = ROI_X_START;
    }
    if(*right >= ROI_X_END)
    {
        *left -= (*right - ROI_X_END + 1);
        *right = ROI_X_END - 1;
    }
    if(*left < ROI_X_START)
    {
        *left = ROI_X_START;
    }
    if(*right >= ROI_X_END)
    {
        *right = ROI_X_END - 1;
    }

    if(*top < FAR_Y_START)
    {
        *bottom += (FAR_Y_START - *top);
        *top = FAR_Y_START;
    }
    if(*bottom >= CAM_H)
    {
        *top -= (*bottom - CAM_H + 1);
        *bottom = CAM_H - 1;
    }
    if(*top < FAR_Y_START)
    {
        *top = FAR_Y_START;
    }
    if(*bottom >= CAM_H)
    {
        *bottom = CAM_H - 1;
    }
}

static uint8 road_exist_on_horizontal_edge(int16 y, int16 x_start, int16 x_end)
{
    int16 x;
    uint8 bw_cnt;
    uint8 wb_cnt;
    uint8 trans_cnt;
    uint8 cur;
    uint8 next;

    if(y < 0 || y >= CAM_H)
    {
        return 0;
    }
    if(x_start < ROI_X_START)
    {
        x_start = ROI_X_START;
    }
    if(x_end >= ROI_X_END)
    {
        x_end = ROI_X_END - 1;
    }
    if(x_start >= x_end)
    {
        return 0;
    }

    bw_cnt = 0;
    wb_cnt = 0;
    trans_cnt = 0;

    for(x = x_start; x < x_end; x++)
    {
        cur = CAM_IMAGE[y][x];
        next = CAM_IMAGE[y][x + 1];

        if(cur == 0 && next == 255)
        {
            bw_cnt++;
            trans_cnt++;
        }
        else if(cur == 255 && next == 0)
        {
            wb_cnt++;
            trans_cnt++;
        }
    }

    if(bw_cnt >= BOX_TRANSITION_MIN_PAIR && wb_cnt >= BOX_TRANSITION_MIN_PAIR && trans_cnt <= BOX_TRANSITION_MAX)
    {
        return 1;
    }
    return 0;
}

static uint8 road_exist_on_vertical_edge(int16 x, int16 y_start, int16 y_end)
{
    int16 y;
    uint8 bw_cnt;
    uint8 wb_cnt;
    uint8 trans_cnt;
    uint8 cur;
    uint8 next;

    if(x < 0 || x >= CAM_W)
    {
        return 0;
    }
    if(y_start < FAR_Y_START)
    {
        y_start = FAR_Y_START;
    }
    if(y_end >= CAM_H)
    {
        y_end = CAM_H - 1;
    }
    if(y_start >= y_end)
    {
        return 0;
    }

    bw_cnt = 0;
    wb_cnt = 0;
    trans_cnt = 0;

    for(y = y_start; y < y_end; y++)
    {
        cur = CAM_IMAGE[y][x];
        next = CAM_IMAGE[y + 1][x];

        if(cur == 0 && next == 255)
        {
            bw_cnt++;
            trans_cnt++;
        }
        else if(cur == 255 && next == 0)
        {
            wb_cnt++;
            trans_cnt++;
        }
    }

    if(bw_cnt >= BOX_TRANSITION_MIN_PAIR && wb_cnt >= BOX_TRANSITION_MIN_PAIR && trans_cnt <= BOX_TRANSITION_MAX)
    {
        return 1;
    }
    return 0;
}

// ================================================================
// Node box scan
// ================================================================
static uint8 scan_white_segment_on_row(int16 y, int16 x_start, int16 x_end)
{
    int16 x;
    int16 run_len;

    if(y < 0 || y >= CAM_H)
    {
        return 0;
    }

    if(x_start < 0)
    {
        x_start = 0;
    }
    if(x_end >= CAM_W)
    {
        x_end = CAM_W - 1;
    }
    if(x_start > x_end)
    {
        return 0;
    }

    run_len = 0;
    for(x = x_start; x <= x_end; x++)
    {
        if(CAM_IMAGE[y][x] == 255)
        {
            run_len++;
            if(run_len >= NODE_WHITE_RUN_MIN && run_len <= NODE_WHITE_RUN_MAX)
            {
                return 1;
            }
        }
        else
        {
            run_len = 0;
        }
    }
    return 0;
}

static uint8 scan_white_segment_on_col(int16 x, int16 y_start, int16 y_end)
{
    int16 y;
    int16 run_len;

    if(x < 0 || x >= CAM_W)
    {
        return 0;
    }

    if(y_start < 0)
    {
        y_start = 0;
    }
    if(y_end >= CAM_H)
    {
        y_end = CAM_H - 1;
    }
    if(y_start > y_end)
    {
        return 0;
    }

    run_len = 0;
    for(y = y_start; y <= y_end; y++)
    {
        if(CAM_IMAGE[y][x] == 255)
        {
            run_len++;
            if(run_len >= NODE_WHITE_RUN_MIN && run_len <= NODE_WHITE_RUN_MAX)
            {
                return 1;
            }
        }
        else
        {
            run_len = 0;
        }
    }
    return 0;
}

static uint8 detect_right_branch_region(void)
{
    int16 x;
    int16 y;
    uint16 white_count;

    white_count = 0;

    for(y = RIGHT_BRANCH_Y_START; y < RIGHT_BRANCH_Y_END; y++)
    {
        for(x = RIGHT_BRANCH_X_START; x < ROI_X_END; x++)
        {
            if(CAM_IMAGE[y][x] == 255)
            {
                white_count++;
            }
        }
    }

    if(white_count >= RIGHT_BRANCH_MIN_COUNT)
    {
        return 1;
    }
    return 0;
}

static void node_info_clear(void)
{
    g_node_info.left = 0;
    g_node_info.front = 0;
    g_node_info.right = 0;
    g_node_info.back = 0;
    g_node_info.road_count = 0;
    g_node_info.corner_x = CAM_W / 2;
    g_node_info.corner_y = NODE_BOX_CENTER_Y_DEFAULT;
    g_node_info.type = IMAGE_ROAD_NONE;
}

static void detect_node_by_box(void)
{
    int16 center_x;
    int16 center_y;
    int16 left_x;
    int16 right_x;
    int16 top_y;
    int16 bottom_y;
    uint8 road_left;
    uint8 road_front;
    uint8 road_right;
    uint8 road_back;
    uint8 road_count;

    if(turn_point_detected)
    {
        center_x = turn_point_col;
        center_y = turn_point_row;
    }
    else if(cross_line_detected && cross_line_row >= 0)
    {
        center_x = line_center_near;
        center_y = cross_line_row;
    }
    else if(corner_row >= 0)
    {
        center_x = line_center_near;
        center_y = corner_row;
    }
    else
    {
        center_x = line_center_near;
        center_y = NODE_BOX_CENTER_Y_DEFAULT;
    }

    if(center_x < ROI_X_START || center_x >= ROI_X_END)
    {
        center_x = CAM_W / 2;
    }

    left_x = center_x - NODE_BOX_HALF_W;
    right_x = center_x + NODE_BOX_HALF_W;
    top_y = center_y - NODE_BOX_HALF_H;
    bottom_y = center_y + NODE_BOX_HALF_H;

    clamp_box_to_image(&left_x, &right_x, &top_y, &bottom_y);

    road_left = road_exist_on_vertical_edge(left_x, top_y, bottom_y);
    road_right = road_exist_on_vertical_edge(right_x, top_y, bottom_y);
    road_front = road_exist_on_horizontal_edge(top_y, left_x, right_x);
    road_back = road_exist_on_horizontal_edge(bottom_y, left_x, right_x);

    /* Transition-box is strict. Keep the old white-segment check as a weak backup. */
    if(road_left == 0)
    {
        road_left = scan_white_segment_on_col(left_x, top_y, bottom_y);
    }
    if(road_right == 0)
    {
        road_right = scan_white_segment_on_col(right_x, top_y, bottom_y);
    }
    if(road_front == 0)
    {
        road_front = scan_white_segment_on_row(top_y, left_x, right_x);
    }
    if(road_back == 0)
    {
        road_back = scan_white_segment_on_row(bottom_y, left_x, right_x);
    }

    if(right_branch_detected)
    {
        road_right = 1;
    }

    if(turn_point_detected && turn_direction_hint == TURN_DIR_LEFT)
    {
        road_left = 1;
        road_back = 1;
    }
    else if(turn_point_detected && turn_direction_hint == TURN_DIR_RIGHT)
    {
        road_right = 1;
        road_back = 1;
    }
    else if(turn_point_detected && turn_direction_hint == TURN_DIR_CROSS)
    {
        road_back = 1;
        road_front = 1;
    }

    road_count = road_left + road_front + road_right + road_back;

    g_node_info.left = road_left;
    g_node_info.front = road_front;
    g_node_info.right = road_right;
    g_node_info.back = road_back;
    g_node_info.road_count = road_count;
    g_node_info.corner_x = center_x;
    g_node_info.corner_y = center_y;

    if(road_count >= 3)
    {
        g_node_info.type = IMAGE_ROAD_NODE;
    }
    else if(road_back && road_left && !road_right)
    {
        g_node_info.type = IMAGE_ROAD_LEFT_CORNER;
    }
    else if(road_back && road_right && !road_left)
    {
        g_node_info.type = IMAGE_ROAD_RIGHT_CORNER;
    }
    else if(road_back && road_front && !road_left && !road_right)
    {
        g_node_info.type = IMAGE_ROAD_STRAIGHT;
    }
    else if(right_branch_detected || (turn_point_detected && turn_direction_hint == TURN_DIR_RIGHT))
    {
        g_node_info.type = IMAGE_ROAD_RIGHT_CORNER;
    }
    else if(turn_point_detected && turn_direction_hint == TURN_DIR_LEFT)
    {
        g_node_info.type = IMAGE_ROAD_LEFT_CORNER;
    }
    else
    {
        g_node_info.type = IMAGE_ROAD_NONE;
    }
}

// ================================================================
// Corner / cross-line detection
// ================================================================
static void detect_corner_from_image(void)
{
    int16 y;
    uint16 wide_min_count;
    uint16 wide_max_count;
    uint16 wide_rows;
    uint16 near_wide_rows;
    uint16 jump_rows;
    int16 nearest_corner_row;
    uint8 raw_corner;
    uint8 raw_corner_near;
    uint8 near_gray_edge_ok;
    int16 cross_y;
    uint8 cross_detected;

    wide_min_count = (uint16)((uint32)(ROI_X_END - ROI_X_START) * CORNER_WIDE_WHITE_MIN_PERCENT / 100u);
    wide_max_count = (uint16)((uint32)(ROI_X_END - ROI_X_START) * CORNER_WIDE_WHITE_MAX_PERCENT / 100u);

    wide_rows = 0;
    near_wide_rows = 0;
    jump_rows = 0;
    nearest_corner_row = -1;

    for(y = CORNER_DETECT_Y_START; y < CAM_H; y++)
    {
        if(row_white_count_buf[y] >= wide_min_count && row_white_count_buf[y] <= wide_max_count)
        {
            wide_rows++;
            nearest_corner_row = y;
            if(y >= CORNER_NEAR_Y_START)
            {
                near_wide_rows++;
            }
        }
    }

    for(y = CORNER_DETECT_Y_START + 1; y < CAM_H; y++)
    {
        if(track_row_valid[y] && track_row_valid[y - 1])
        {
            if(abs_int16(track_center[y] - track_center[y - 1]) >= CORNER_CENTER_JUMP_TRIGGER)
            {
                jump_rows++;
                if(nearest_corner_row < y)
                {
                    nearest_corner_row = y;
                }
            }
        }
    }

    cross_detected = detect_cross_line_band(&cross_y);
    cross_line_detected = cross_detected;
    cross_line_row = cross_y;

    corner_wide_rows = wide_rows;

    raw_corner = 0;
    raw_corner_near = 0;

    if(wide_rows >= CORNER_WIDE_CONFIRM_ROWS)
    {
        raw_corner = 1;
    }
    if(jump_rows >= CORNER_CENTER_JUMP_CONFIRM_ROWS)
    {
        raw_corner = 1;
    }
    if(cross_detected)
    {
        raw_corner = 1;
        nearest_corner_row = cross_y;
    }
    if(right_branch_detected)
    {
        raw_corner = 1;
        if(nearest_corner_row < NODE_BOX_CENTER_Y_DEFAULT)
        {
            nearest_corner_row = NODE_BOX_CENTER_Y_DEFAULT;
        }
    }
    if(turn_point_detected)
    {
        raw_corner = 1;
        nearest_corner_row = turn_point_row;
    }

    if(near_wide_rows >= CORNER_NEAR_CONFIRM_ROWS)
    {
        raw_corner_near = 1;
    }
    if(cross_detected && cross_y >= CORNER_NEAR_Y_START)
    {
        raw_corner_near = 1;
    }
    if(nearest_corner_row >= CORNER_NEAR_Y_START)
    {
        raw_corner_near = 1;
    }
    if(turn_point_detected && turn_point_row >= CORNER_NEAR_Y_START)
    {
        raw_corner_near = 1;
    }

    near_gray_edge_ok = gray_find_near_edges_by_compare((uint16)(CAM_H - 4));
    (void)near_gray_edge_ok;

    if(raw_corner)
    {
        if(corner_frame_cnt < 250)
        {
            corner_frame_cnt++;
        }
    }
    else
    {
        corner_frame_cnt = 0;
    }

    if(raw_corner_near)
    {
        if(corner_near_frame_cnt < 250)
        {
            corner_near_frame_cnt++;
        }
    }
    else
    {
        corner_near_frame_cnt = 0;
    }

    if(corner_frame_cnt >= CORNER_STABLE_FRAME)
    {
        corner_detected = 1;
        corner_row = nearest_corner_row;
    }
    else
    {
        corner_detected = 0;
        corner_row = -1;
    }

    if(corner_near_frame_cnt >= CORNER_NEAR_STABLE_FRAME)
    {
        corner_near = 1;
    }
    else
    {
        corner_near = 0;
    }

    if(corner_detected && corner_row >= 0)
    {
        draw_big_point(cam_to_lcd_x(CAM_W / 2), cam_to_lcd_y(corner_row), COLOR_CORNER_POINT);
    }
}

// ================================================================
// Debug display
// ================================================================
static void draw_node_debug(void)
{
    ips114_show_string(118, 48, "L:");
    ips114_show_int(136, 48, (int32)g_node_info.left, 1);
    ips114_show_string(158, 48, "F:");
    ips114_show_int(176, 48, (int32)g_node_info.front, 1);

    ips114_show_string(118, 64, "R:");
    ips114_show_int(136, 64, (int32)g_node_info.right, 1);
    ips114_show_string(158, 64, "B:");
    ips114_show_int(176, 64, (int32)g_node_info.back, 1);

    ips114_show_string(118, 80, "N:");
    ips114_show_int(136, 80, (int32)g_node_info.road_count, 1);
    ips114_show_string(158, 80, "T:");
    ips114_show_int(176, 80, (int32)g_node_info.type, 1);

    ips114_show_string(118, 96, "C:");
    ips114_show_int(136, 96, (int32)cross_line_detected, 1);
    ips114_show_string(158, 96, "Y:");
    ips114_show_int(176, 96, (int32)cross_line_row, 3);

    ips114_show_string(118, 112, "RB:");
    ips114_show_int(146, 112, (int32)right_branch_detected, 1);
    ips114_show_string(166, 112, "D:");
    ips114_show_int(184, 112, (int32)turn_direction_hint, 1);
}

// ================================================================
// Main image process
// ================================================================
void car_image_process(void)
{
    copy_gray_image();

    threshold_far = get_otsu_threshold_region(FAR_Y_START, FAR_Y_END, ROI_X_START, ROI_X_END);
    threshold_mid = get_otsu_threshold_region(MID_Y_START, MID_Y_END, ROI_X_START, ROI_X_END);
    threshold_near = get_otsu_threshold_region(NEAR_Y_START, NEAR_Y_END, ROI_X_START, ROI_X_END);

    image_binary_process_three_region();
    image_draw_black_frame();

    ips114_show_gray_image(
        CAM_SHOW_X,
        CAM_SHOW_Y,
        (const uint8 *)CAM_IMAGE,
        CAM_W,
        CAM_H,
        CAM_SHOW_W,
        CAM_SHOW_H,
        0
    );

    node_info_clear();
    extract_and_draw_white_line_three_region();
    edge_track_from_binary();
    detect_turn_point_by_edge_jump();
    right_branch_detected = detect_right_branch_region();
    detect_corner_from_image();
    detect_node_by_box();
    draw_node_debug();
}

// ================================================================
// Getters
// ================================================================
int16 car_image_get_error(void)
{
    return line_error;
}

int16 car_image_get_center(void)
{
    return line_center_near;
}

uint16 car_image_get_valid_rows(void)
{
    return track_valid_rows;
}

uint16 car_image_get_exposure_rows(void)
{
    return exposure_rows;
}

uint16 car_image_get_lost_rows(void)
{
    return lost_rows;
}

uint8 car_image_is_valid(void)
{
    return line_control_valid;
}

uint8 car_image_is_corner_detected(void)
{
    return corner_detected;
}

uint8 car_image_is_corner_near(void)
{
    return corner_near;
}

int16 car_image_get_corner_row(void)
{
    return corner_row;
}

uint16 car_image_get_corner_wide_rows(void)
{
    return corner_wide_rows;
}

void car_image_reset_corner_status(void)
{
    corner_detected = 0;
    corner_near = 0;
    corner_row = -1;
    corner_wide_rows = 0;
    corner_frame_cnt = 0;
    corner_near_frame_cnt = 0;
    cross_line_detected = 0;
    cross_line_row = -1;
    right_branch_detected = 0;
    turn_point_detected = 0;
    turn_point_row = -1;
    turn_point_col = -1;
    turn_direction_hint = TURN_DIR_NONE;
    car_image_reset_node_status();
}

void car_image_reset_node_status(void)
{
    node_info_clear();
}

ImageNodeInfo car_image_get_node_info(void)
{
    return g_node_info;
}

ImageRoadType car_image_get_road_type(void)
{
    return g_node_info.type;
}

uint8 car_image_is_node_detected(void)
{
    if(g_node_info.type == IMAGE_ROAD_NODE)
    {
        return 1;
    }
    return 0;
}

uint8 car_image_is_left_corner_detected(void)
{
    if(g_node_info.type == IMAGE_ROAD_LEFT_CORNER)
    {
        return 1;
    }
    return 0;
}

uint8 car_image_is_right_corner_detected(void)
{
    if(g_node_info.type == IMAGE_ROAD_RIGHT_CORNER)
    {
        return 1;
    }
    return 0;
}

uint8 car_image_is_cross_line_detected(void)
{
    return cross_line_detected;
}

int16 car_image_get_cross_line_row(void)
{
    return cross_line_row;
}

uint8 car_image_is_right_branch_detected(void)
{
    return right_branch_detected;
}


uint8 car_image_is_turn_point_detected(void)
{
    return turn_point_detected;
}

int16 car_image_get_turn_point_row(void)
{
    return turn_point_row;
}

int16 car_image_get_turn_point_col(void)
{
    return turn_point_col;
}

uint8 car_image_get_turn_direction_hint(void)
{
    return turn_direction_hint;
}

uint8 car_image_get_road_left(void)
{
    return g_node_info.left;
}

uint8 car_image_get_road_front(void)
{
    return g_node_info.front;
}

uint8 car_image_get_road_right(void)
{
    return g_node_info.right;
}

uint8 car_image_get_road_back(void)
{
    return g_node_info.back;
}

uint8 car_image_get_threshold_far(void)
{
    return threshold_far;
}

uint8 car_image_get_threshold_mid(void)
{
    return threshold_mid;
}

uint8 car_image_get_threshold_near(void)
{
    return threshold_near;
}

int16 car_image_get_track_left(uint16 row)
{
    if(row >= CAM_H)
    {
        return -1;
    }
    if(track_row_valid[row] == 0)
    {
        return -1;
    }
    return track_left[row];
}

int16 car_image_get_track_right(uint16 row)
{
    if(row >= CAM_H)
    {
        return -1;
    }
    if(track_row_valid[row] == 0)
    {
        return -1;
    }
    return track_right[row];
}

int16 car_image_get_track_center(uint16 row)
{
    if(row >= CAM_H)
    {
        return -1;
    }
    if(track_row_valid[row] == 0)
    {
        return -1;
    }
    return track_center[row];
}

uint8 car_image_is_track_row_valid(uint16 row)
{
    if(row >= CAM_H)
    {
        return 0;
    }
    return track_row_valid[row];
}
