#include "zf_common_headfile.h"
#include "car_motor.h"
#include "small_driver_uart_control.h"


// ================================================================
//                         Motor parameters
// ================================================================
//
// Verified hardware result:
//   raw left  duty = -800  -> left wheel forward
//   raw right duty =  750  -> right wheel forward
//
// Module logic convention:
//   left_logic  < 0 -> left wheel forward
//   right_logic < 0 -> right wheel forward
//
// Therefore:
//   left_raw  =  left_logic
//   right_raw = -right_logic
//
// Base logical forward:
//   left_logic  = -800 -> raw -800
//   right_logic = -750 -> raw  750
// ================================================================

#define MOTOR_ENABLE                         (1)

// ========================= base tracing speed =========================
#define LEFT_BASE_DUTY_DEFAULT               (-800)
#define RIGHT_BASE_DUTY_DEFAULT              (-750)

// Since forward is negative in logical layer:
//   FAST_LIMIT is more negative.
//   SLOW_LIMIT is closer to zero.
#define MOTOR_FORWARD_FAST_LIMIT             (-1600)
#define MOTOR_FORWARD_SLOW_LIMIT             (-200)

// ========================= image control parameters =========================
#define KP_NUM                               (5)
#define KP_DEN                               (10)

#define MAX_CORRECTION                       (260)
#define ERROR_DEAD_ZONE                      (2)
#define CORRECTION_STEP_LIMIT                (45)

// If steering direction is reversed, change this between 1 and -1.
#define STEER_DIR                            (1)

// ========================= line lost behavior =========================
#define LOST_STOP_ENABLE                     (0)
#define MOTOR_MIN_VALID_ROWS_TO_RUN          (5)

// ========================= low speed / exit speed =========================
#define LEFT_SLOW_FORWARD_DUTY               (-520)
#define RIGHT_SLOW_FORWARD_DUTY              (-490)

#define LEFT_EXIT_FORWARD_DUTY               (-500)
#define RIGHT_EXIT_FORWARD_DUTY              (-470)

// ========================= turn speed =========================
//
// Forward differential turn:
//   left turn:  left wheel slower, right wheel faster
//   right turn: left wheel faster, right wheel slower
//
#define TURN_INNER_FORWARD_DUTY              (-260)
#define TURN_OUTER_FORWARD_DUTY              (-780)

// In-place rotation logical duty.
#define ROTATE_DUTY                          (520)

extern void small_driver_uart_poll(void);
extern void small_driver_get_speed(void);
// ================================================================
//                         Internal variables
// ================================================================

static int16 g_last_correction = 0;


// ================================================================
//                         Internal helpers
// ================================================================

static int16 motor_limit_int16(int16 value, int16 min_value, int16 max_value)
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

static int16 motor_abs_int16(int16 value)
{
    if(value < 0)
    {
        return -value;
    }

    return value;
}

static int16 motor_limit_step_int16(int16 target, int16 last, int16 step)
{
    int16 diff;

    diff = target - last;

    if(diff > step)
    {
        target = last + step;
    }
    else if(diff < -step)
    {
        target = last - step;
    }

    return target;
}


// ================================================================
//                         Init and speed feedback
// ================================================================

void car_motor_init(void)
{
    small_driver_uart_init();
    car_motor_reset_control();
    car_motor_stop();
}

void car_motor_update_speed(void)
{
    /*
     * Send speed request and parse any received bytes.
     * If UART2 RX interrupt is not configured in isr.c yet,
     * this polling call still lets speed feedback update.
     */
    small_driver_get_speed();
    small_driver_uart_poll();
}

int16 car_motor_get_left_speed(void)
{
    small_driver_uart_poll();
    return motor_value.receive_left_speed_data;
}

int16 car_motor_get_right_speed(void)
{
    small_driver_uart_poll();
    return motor_value.receive_right_speed_data;
}


// ================================================================
//                         Control reset
// ================================================================

void car_motor_reset_control(void)
{
    g_last_correction = 0;
}


// ================================================================
//                         Logic-to-raw mapping
// ================================================================

void car_motor_set_logic(int16 left_logic, int16 right_logic)
{
    int16 left_raw;
    int16 right_raw;

    left_raw  = left_logic;
    right_raw = -right_logic;

#if MOTOR_ENABLE
    small_driver_set_duty(left_raw, right_raw);
#else
    small_driver_set_duty(0, 0);
#endif
}


// ================================================================
//                         Basic actions
// ================================================================

void car_motor_stop(void)
{
    car_motor_reset_control();
    car_motor_set_logic(0, 0);
}

void car_motor_keep_forward_slow(void)
{
    car_motor_set_logic(LEFT_SLOW_FORWARD_DUTY, RIGHT_SLOW_FORWARD_DUTY);
}

void car_motor_exit_corner_slow(void)
{
    car_motor_set_logic(LEFT_EXIT_FORWARD_DUTY, RIGHT_EXIT_FORWARD_DUTY);
}

void car_motor_forward_base(void)
{
    car_motor_set_logic(LEFT_BASE_DUTY_DEFAULT, RIGHT_BASE_DUTY_DEFAULT);
}


// ================================================================
//                         Turning actions
// ================================================================

void car_motor_turn_left(void)
{
    car_motor_reset_control();

    // left wheel slower, right wheel faster
    car_motor_set_logic(TURN_INNER_FORWARD_DUTY, TURN_OUTER_FORWARD_DUTY);
}

void car_motor_turn_right(void)
{
    car_motor_reset_control();

    // left wheel faster, right wheel slower
    car_motor_set_logic(TURN_OUTER_FORWARD_DUTY, TURN_INNER_FORWARD_DUTY);
}

void car_motor_rotate_left(void)
{
    car_motor_reset_control();

    // left backward, right forward
    car_motor_set_logic(ROTATE_DUTY, -ROTATE_DUTY);
}

void car_motor_rotate_right(void)
{
    car_motor_reset_control();

    // left forward, right backward
    car_motor_set_logic(-ROTATE_DUTY, ROTATE_DUTY);
}


// ================================================================
//                         Image tracing control
// ================================================================
//
// error > 0 means target line is on the right side.
// With STEER_DIR = 1:
//   error > 0 -> left wheel faster, right wheel slower -> turn right.
// ================================================================

void car_motor_control_by_error(int16 error, uint16 valid_rows, uint8 line_valid)
{
    int16 correction;
    int16 left_duty;
    int16 right_duty;

    if((valid_rows < MOTOR_MIN_VALID_ROWS_TO_RUN) || (line_valid == 0))
    {
        car_motor_reset_control();

#if LOST_STOP_ENABLE
        car_motor_stop();
#else
        car_motor_keep_forward_slow();
#endif
        return;
    }

    if(motor_abs_int16(error) <= ERROR_DEAD_ZONE)
    {
        error = 0;
    }

    correction = (int16)(error * KP_NUM / KP_DEN);
    correction = (int16)(correction * STEER_DIR);

    correction = motor_limit_int16(
        correction,
        -MAX_CORRECTION,
        MAX_CORRECTION
    );

    correction = motor_limit_step_int16(
        correction,
        g_last_correction,
        CORRECTION_STEP_LIMIT
    );

    g_last_correction = correction;

    left_duty  = LEFT_BASE_DUTY_DEFAULT - correction;
    right_duty = RIGHT_BASE_DUTY_DEFAULT + correction;

    left_duty = motor_limit_int16(
        left_duty,
        MOTOR_FORWARD_FAST_LIMIT,
        MOTOR_FORWARD_SLOW_LIMIT
    );

    right_duty = motor_limit_int16(
        right_duty,
        MOTOR_FORWARD_FAST_LIMIT,
        MOTOR_FORWARD_SLOW_LIMIT
    );

    car_motor_set_logic(left_duty, right_duty);
}
