#ifndef _CAR_MOTOR_H_
#define _CAR_MOTOR_H_

#include "zf_common_headfile.h"

/*
 * Motor module convention:
 *   logical duty < 0 means forward
 *   logical duty > 0 means backward
 *
 * Current verified raw forward duty:
 *   left raw  = -800
 *   right raw =  750
 *
 * Therefore car_motor_set_logic() maps:
 *   left_raw  =  left_logic
 *   right_raw = -right_logic
 */

void car_motor_init(void);
void car_motor_update_speed(void);

int16 car_motor_get_left_speed(void);
int16 car_motor_get_right_speed(void);

void car_motor_set_logic(int16 left_logic, int16 right_logic);

void car_motor_stop(void);
void car_motor_keep_forward_slow(void);
void car_motor_exit_corner_slow(void);
void car_motor_forward_base(void);

void car_motor_turn_left(void);
void car_motor_turn_right(void);

void car_motor_rotate_left(void);
void car_motor_rotate_right(void);

void car_motor_control_by_error(int16 error, uint16 valid_rows, uint8 line_valid);
void car_motor_reset_control(void);

#endif
