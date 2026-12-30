#ifndef DEBUG_H
#define DEBUG_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ==========================================================================
 * 1. DEFAULT WHEEL & HALL CALIBRATION CONSTANTS
 * Adjust these defines (or edit the volatile globals live in Live Expressions)
 * to match your physical wheel and BLDC Hall pole-pair / gearbox count:
 * - Standard 15-pole-pair 3-phase Hall hub motor: 15 * 6 = 90 counts/rev
 * - Standard 165 mm (6.5") wheel circumference: pi * 165.0 ~= 518.3628 mm
 * ========================================================================== */
#define ENCODER_DEFAULT_COUNTS_PER_REV          90.0f
#define ENCODER_DEFAULT_WHEEL_DIAMETER_MM       165.0f
#define ENCODER_DEFAULT_WHEEL_CIRCUMFERENCE_MM  (3.14159265f * ENCODER_DEFAULT_WHEEL_DIAMETER_MM)
#define ROBOT_DEFAULT_WHEEL_SEPARATION_M        0.375f

/* Control & velocity sampling period (50 Hz) and zero-speed timeout (500 ms for smooth slow crawl). */
#define ENCODER_TELEMETRY_PERIOD_MS             20U
#define ENCODER_ZERO_SPEED_TIMEOUT_MS           500U

/* ==========================================================================
 * 2. MOTOR CONTROL MODES (selectable live via g_motor_control_mode)
 * ========================================================================== */
#define MOTOR_MODE_PS2_OPEN_LOOP                0U  /* PS2 L1 + Joystick -> direct PWM % */
#define MOTOR_MODE_PS2_PID                      1U  /* PS2 L1 + Joystick -> 2-wheel PID (max = g_pid_target_speed_m_s) */
#define MOTOR_MODE_PS2_FIXED_SPEED              2U  /* PS2 L1 held -> both wheels fixed at g_pid_target_speed_m_s (0.65 m/s) */
#define MOTOR_MODE_AUTO_FIXED_SPEED             3U  /* Autonomous test -> both wheels fixed at g_pid_target_speed_m_s without PS2 */

/* Signed wheel position counts; use count deltas for signed PID speed feedback. */
extern volatile int32_t g_encoder_left_count;
extern volatile int32_t g_encoder_right_count;
/* Absolute valid transitions since boot; convert to distance after calibration. */
extern volatile uint32_t g_encoder_left_path_count;
extern volatile uint32_t g_encoder_right_path_count;
extern volatile uint32_t g_encoder_left_bad_transitions;
extern volatile uint32_t g_encoder_right_bad_transitions;
extern volatile uint32_t g_encoder_left_capture_count;
extern volatile uint32_t g_encoder_right_capture_count;
extern volatile uint32_t g_encoder_left_period_ticks;
extern volatile uint32_t g_encoder_right_period_ticks;
/* Per-phase left-wheel Hall diagnostics for Live Expressions. */
extern volatile uint8_t g_encoder_left_hall_state;
extern volatile uint8_t g_encoder_left_hall_a_state;
extern volatile uint8_t g_encoder_left_hall_b_state;
extern volatile uint8_t g_encoder_left_hall_c_state;
extern volatile uint32_t g_encoder_left_hall_a_rising_edges;
extern volatile uint32_t g_encoder_left_hall_a_falling_edges;
extern volatile uint32_t g_encoder_left_hall_b_rising_edges;
extern volatile uint32_t g_encoder_left_hall_b_falling_edges;
extern volatile uint32_t g_encoder_left_hall_c_rising_edges;
extern volatile uint32_t g_encoder_left_hall_c_falling_edges;
/* Per-phase right-wheel Hall diagnostics for Live Expressions. */
extern volatile uint8_t g_encoder_right_hall_state;
extern volatile uint8_t g_encoder_right_hall_a_state;
extern volatile uint8_t g_encoder_right_hall_b_state;
extern volatile uint8_t g_encoder_right_hall_c_state;
extern volatile uint32_t g_encoder_right_hall_a_rising_edges;
extern volatile uint32_t g_encoder_right_hall_a_falling_edges;
extern volatile uint32_t g_encoder_right_hall_b_rising_edges;
extern volatile uint32_t g_encoder_right_hall_b_falling_edges;
extern volatile uint32_t g_encoder_right_hall_c_rising_edges;
extern volatile uint32_t g_encoder_right_hall_c_falling_edges;
extern volatile uint32_t g_encoder_sample_time_ms;
extern volatile uint32_t g_encoder_sample_dt_ms;
extern volatile int32_t g_encoder_left_delta_counts;
extern volatile int32_t g_encoder_right_delta_counts;
extern volatile int32_t g_encoder_left_speed_cps;
extern volatile int32_t g_encoder_right_speed_cps;
extern volatile int32_t g_encoder_lr_speed_error_cps;
/* Calibration inputs; pre-loaded with defaults and adjustable in Live Expressions. */
extern volatile float g_encoder_left_counts_per_revolution;
extern volatile float g_encoder_right_counts_per_revolution;
extern volatile float g_encoder_left_wheel_circumference_mm;
extern volatile float g_encoder_right_wheel_circumference_mm;
extern volatile float g_encoder_speed_lpf_alpha;
/* Derived rotational and linear measurements. */
extern volatile float g_encoder_left_rpm;
extern volatile float g_encoder_right_rpm;
extern volatile float g_encoder_left_raw_speed_m_s;
extern volatile float g_encoder_right_raw_speed_m_s;
extern volatile float g_encoder_left_speed_mm_s;
extern volatile float g_encoder_right_speed_mm_s;
extern volatile float g_encoder_left_speed_m_s;
extern volatile float g_encoder_right_speed_m_s;
extern volatile float g_robot_linear_speed_m_s;
extern volatile float g_robot_angular_speed_rad_s;
extern volatile float g_robot_wheel_separation_m;
extern volatile float g_robot_odom_x_m;
extern volatile float g_robot_odom_y_m;
extern volatile float g_robot_odom_yaw_rad;
extern volatile float g_encoder_left_distance_mm;
extern volatile float g_encoder_right_distance_mm;

typedef struct
{
    double x_m;
    double y_m;
    double yaw_rad;
    float vx_m_s;
    float vyaw_rad_s;
} Robot_Odometry_t;
extern volatile uint8_t g_encoder_tim3_start_status;
extern volatile uint8_t g_encoder_tim4_start_status;

/* Two-wheel PID & velocity control telemetry (Live Expressions). */
extern volatile uint8_t g_motor_control_mode;
extern volatile float g_pid_target_speed_m_s;
extern volatile float g_pid_kp_left;
extern volatile float g_pid_ki_left;
extern volatile float g_pid_kd_left;
extern volatile float g_pid_kf_left;
extern volatile float g_pid_kp_right;
extern volatile float g_pid_ki_right;
extern volatile float g_pid_kd_right;
extern volatile float g_pid_kf_right;
extern volatile float g_pid_deadband_left;
extern volatile float g_pid_deadband_right;
extern volatile float g_pid_stiction_boost_percent;
extern volatile float g_pid_pwm_slew_up_per_step;
extern volatile float g_pid_ramp_up_time_s;
extern volatile float g_pid_ramp_down_time_s;

/* 3rd PID Loop: Master-Slave Synchronization (Left = Master -> Right = Slave) */
extern volatile float g_pid_ms_kp;
extern volatile float g_pid_ms_ki;
extern volatile float g_pid_ms_kd;
extern volatile float g_pid_sync_kp_pos;
extern volatile float g_pid_ms_error_m_s;
extern volatile float g_pid_ms_integral;
extern volatile float g_pid_ms_output_percent;
extern volatile float g_pid_sync_pos_error_m;
extern volatile uint32_t g_tim1_left_ccr;
extern volatile uint32_t g_tim1_right_ccr;
extern volatile float g_pid_left_setpoint_m_s;
extern volatile float g_pid_right_setpoint_m_s;
extern volatile float g_pid_left_ramped_setpoint_m_s;
extern volatile float g_pid_right_ramped_setpoint_m_s;
extern volatile float g_pid_left_error_m_s;
extern volatile float g_pid_right_error_m_s;
extern volatile float g_pid_left_integral;
extern volatile float g_pid_right_integral;
extern volatile float g_pid_left_output_percent;
extern volatile float g_pid_right_output_percent;

void Encoder_Init(void);
void Encoder_UpdateTelemetry(void);
void Robot_Odometry_Reset(void);
void Robot_Odometry_GetSnapshot(Robot_Odometry_t *out);

#ifdef __cplusplus
}
#endif

#endif /* DEBUG_H */
