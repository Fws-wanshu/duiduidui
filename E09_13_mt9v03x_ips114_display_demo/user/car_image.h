#ifndef _CAR_IMAGE_H_
#define _CAR_IMAGE_H_

#include "zf_common_headfile.h"

// Camera and frame interface
uint8 car_image_init(void);
uint8 car_image_is_frame_ready(void);
void car_image_clear_finish_flag(void);

// Main image process entry
void car_image_process(void);

// Basic line tracking output
int16 car_image_get_error(void);
int16 car_image_get_center(void);
uint16 car_image_get_valid_rows(void);
uint16 car_image_get_exposure_rows(void);
uint16 car_image_get_lost_rows(void);
uint8 car_image_is_valid(void);

// Corner / cross-line output
uint8 car_image_is_corner_detected(void);
uint8 car_image_is_corner_near(void);
int16 car_image_get_corner_row(void);
uint16 car_image_get_corner_wide_rows(void);

// New road type output for node detection
typedef enum
{
    IMAGE_ROAD_NONE = 0,
    IMAGE_ROAD_STRAIGHT,
    IMAGE_ROAD_LEFT_CORNER,
    IMAGE_ROAD_RIGHT_CORNER,
    IMAGE_ROAD_NODE
} ImageRoadType;

typedef struct
{
    uint8 left;
    uint8 front;
    uint8 right;
    uint8 back;
    uint8 road_count;
    int16 corner_x;
    int16 corner_y;
    ImageRoadType type;
} ImageNodeInfo;

ImageNodeInfo car_image_get_node_info(void);
ImageRoadType car_image_get_road_type(void);
uint8 car_image_is_node_detected(void);
uint8 car_image_is_left_corner_detected(void);
uint8 car_image_is_right_corner_detected(void);
void car_image_reset_node_status(void);

// Reset all corner and node status counters
void car_image_reset_corner_status(void);

// Threshold debug output
uint8 car_image_get_threshold_far(void);
uint8 car_image_get_threshold_mid(void);
uint8 car_image_get_threshold_near(void);

// Single-row track debug interface. Invalid row returns -1.
int16 car_image_get_track_left(uint16 row);
int16 car_image_get_track_right(uint16 row);
int16 car_image_get_track_center(uint16 row);
uint8 car_image_is_track_row_valid(uint16 row);

// Extra debug output
uint8 car_image_is_cross_line_detected(void);
int16 car_image_get_cross_line_row(void);
uint8 car_image_is_right_branch_detected(void);

// Edge-jump / transition-box debug output
uint8 car_image_is_turn_point_detected(void);
int16 car_image_get_turn_point_row(void);
int16 car_image_get_turn_point_col(void);
uint8 car_image_get_turn_direction_hint(void);

uint8 car_image_get_road_left(void);
uint8 car_image_get_road_front(void);
uint8 car_image_get_road_right(void);
uint8 car_image_get_road_back(void);

#endif
