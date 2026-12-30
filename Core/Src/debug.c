#include "debug.h"

#include "tim.h"

#include <math.h>
#include <stdint.h>

/*
 * The three Hall signals form six valid states per electrical revolution.
 * This order gives positive counts; set either invert define to 1 if a wheel
 * counts negative while the robot is commanded to move forward.
 */
#define ENCODER_LEFT_DIRECTION_INVERT   0U
#define ENCODER_RIGHT_DIRECTION_INVERT  1U

/* TIM3 and TIM4 run at 108 MHz / (1079 + 1) = 100,000 Hz (10 us per tick). */
#define ENCODER_HALL_TIMER_HZ           100000.0f
#define ENCODER_TIMER_WRAP_GUARD_MS     600U
#define ENCODER_TICKS_PER_MS            100U
/* Minimum physically plausible period per Hall step: 150 ticks = 1.5 ms (~3.84 m/s max). */
#define ENCODER_MIN_STEP_PERIOD_TICKS   150U
#define ENCODER_MAX_VALID_SPEED_M_S     3.5f

volatile int32_t g_encoder_left_count = 0;
volatile int32_t g_encoder_right_count = 0;
volatile uint32_t g_encoder_left_path_count = 0U;
volatile uint32_t g_encoder_right_path_count = 0U;
volatile uint32_t g_encoder_left_bad_transitions = 0U;
volatile uint32_t g_encoder_right_bad_transitions = 0U;
volatile uint32_t g_encoder_left_capture_count = 0U;
volatile uint32_t g_encoder_right_capture_count = 0U;
volatile uint32_t g_encoder_left_period_ticks = 0U;
volatile uint32_t g_encoder_right_period_ticks = 0U;
volatile uint8_t g_encoder_left_hall_state = 0U;
volatile uint8_t g_encoder_left_hall_a_state = 0U;
volatile uint8_t g_encoder_left_hall_b_state = 0U;
volatile uint8_t g_encoder_left_hall_c_state = 0U;
volatile uint32_t g_encoder_left_hall_a_rising_edges = 0U;
volatile uint32_t g_encoder_left_hall_a_falling_edges = 0U;
volatile uint32_t g_encoder_left_hall_b_rising_edges = 0U;
volatile uint32_t g_encoder_left_hall_b_falling_edges = 0U;
volatile uint32_t g_encoder_left_hall_c_rising_edges = 0U;
volatile uint32_t g_encoder_left_hall_c_falling_edges = 0U;
volatile uint8_t g_encoder_right_hall_state = 0U;
volatile uint8_t g_encoder_right_hall_a_state = 0U;
volatile uint8_t g_encoder_right_hall_b_state = 0U;
volatile uint8_t g_encoder_right_hall_c_state = 0U;
volatile uint32_t g_encoder_right_hall_a_rising_edges = 0U;
volatile uint32_t g_encoder_right_hall_a_falling_edges = 0U;
volatile uint32_t g_encoder_right_hall_b_rising_edges = 0U;
volatile uint32_t g_encoder_right_hall_b_falling_edges = 0U;
volatile uint32_t g_encoder_right_hall_c_rising_edges = 0U;
volatile uint32_t g_encoder_right_hall_c_falling_edges = 0U;
volatile uint32_t g_encoder_sample_time_ms = 0U;
volatile uint32_t g_encoder_sample_dt_ms = 0U;
volatile int32_t g_encoder_left_delta_counts = 0;
volatile int32_t g_encoder_right_delta_counts = 0;
volatile int32_t g_encoder_left_speed_cps = 0;
volatile int32_t g_encoder_right_speed_cps = 0;
volatile int32_t g_encoder_lr_speed_error_cps = 0;
volatile float g_encoder_left_counts_per_revolution = ENCODER_DEFAULT_COUNTS_PER_REV;
volatile float g_encoder_right_counts_per_revolution = ENCODER_DEFAULT_COUNTS_PER_REV;
volatile float g_encoder_left_wheel_circumference_mm = ENCODER_DEFAULT_WHEEL_CIRCUMFERENCE_MM;
volatile float g_encoder_right_wheel_circumference_mm = ENCODER_DEFAULT_WHEEL_CIRCUMFERENCE_MM;
volatile float g_encoder_speed_lpf_alpha = 0.18f;
volatile float g_encoder_left_rpm = 0.0f;
volatile float g_encoder_right_rpm = 0.0f;
volatile float g_encoder_left_raw_speed_m_s = 0.0f;
volatile float g_encoder_right_raw_speed_m_s = 0.0f;
volatile float g_encoder_left_speed_mm_s = 0.0f;
volatile float g_encoder_right_speed_mm_s = 0.0f;
volatile float g_encoder_left_speed_m_s = 0.0f;
volatile float g_encoder_right_speed_m_s = 0.0f;
volatile float g_robot_linear_speed_m_s = 0.0f;
volatile float g_robot_angular_speed_rad_s = 0.0f;
volatile float g_robot_wheel_separation_m = ROBOT_DEFAULT_WHEEL_SEPARATION_M;
volatile float g_robot_odom_x_m = 0.0f;
volatile float g_robot_odom_y_m = 0.0f;
volatile float g_robot_odom_yaw_rad = 0.0f;
volatile float g_encoder_left_distance_mm = 0.0f;
volatile float g_encoder_right_distance_mm = 0.0f;
volatile uint8_t g_encoder_tim3_start_status = 0U;
volatile uint8_t g_encoder_tim4_start_status = 0U;

static double s_odom_x_m = 0.0;
static double s_odom_y_m = 0.0;
static double s_odom_yaw_rad = 0.0;
static float s_odom_vx_m_s = 0.0f;
static float s_odom_vyaw_rad_s = 0.0f;

static uint8_t s_encoder_left_previous_state = 0U;
static uint8_t s_encoder_right_previous_state = 0U;
static uint32_t s_last_telemetry_tick = 0U;
static int32_t s_last_left_encoder_count = 0;
static int32_t s_last_right_encoder_count = 0;

/* Per-wheel M/T hybrid timing state updated in ISR and consumed atomically. */
static uint32_t s_left_last_raw_capture_ms = 0U;
static uint32_t s_left_last_valid_edge_ms = 0U;
static uint32_t s_left_pending_ticks = 0U;
static uint32_t s_left_window_ticks_sum = 0U;
static uint32_t s_left_window_step_count = 0U;
static int8_t s_left_last_step_sign = 0;
static uint8_t s_left_consecutive_valid_steps = 0U;
static float s_left_filtered_speed_m_s = 0.0f;

static uint32_t s_right_last_raw_capture_ms = 0U;
static uint32_t s_right_last_valid_edge_ms = 0U;
static uint32_t s_right_pending_ticks = 0U;
static uint32_t s_right_window_ticks_sum = 0U;
static uint32_t s_right_window_step_count = 0U;
static int8_t s_right_last_step_sign = 0;
static uint8_t s_right_consecutive_valid_steps = 0U;
static float s_right_filtered_speed_m_s = 0.0f;

static uint8_t Encoder_ReadLeftHallState(void)
{
    uint8_t state = 0U;

    if (HAL_GPIO_ReadPin(GPIOA, TIM3_CH1_HALL_LEFT_A_Pin) == GPIO_PIN_SET)
    {
        state |= 0x01U;
    }
    if (HAL_GPIO_ReadPin(GPIOC, TIM3_CH2_HALL_LEFT_B_Pin) == GPIO_PIN_SET)
    {
        state |= 0x02U;
    }
    if (HAL_GPIO_ReadPin(GPIOB, TIM3_CH3_HALL_LEFT_C_Pin) == GPIO_PIN_SET)
    {
        state |= 0x04U;
    }

    return state;
}

static uint8_t Encoder_ReadRightHallState(void)
{
    uint8_t state = 0U;

    if (HAL_GPIO_ReadPin(GPIOD, TIM4_CH1_HALL_RIGHT_A_Pin) == GPIO_PIN_SET)
    {
        state |= 0x01U;
    }
    if (HAL_GPIO_ReadPin(GPIOD, TIM4_CH2_HALL_RIGHT_B_Pin) == GPIO_PIN_SET)
    {
        state |= 0x02U;
    }
    if (HAL_GPIO_ReadPin(GPIOD, TIM4_CH3_HALL_RIGHT_C_Pin) == GPIO_PIN_SET)
    {
        state |= 0x04U;
    }

    return state;
}

static int8_t Encoder_HallStateIndex(uint8_t state)
{
    /* Typical 3-phase Hall sequence: 001, 101, 100, 110, 010, 011. */
    switch (state)
    {
        case 0x01U: return 0;
        case 0x05U: return 1;
        case 0x04U: return 2;
        case 0x06U: return 3;
        case 0x02U: return 4;
        case 0x03U: return 5;
        default:    return -1;
    }
}

static int8_t Encoder_HallStep(uint8_t previous_state, uint8_t current_state)
{
    int8_t previous_index = Encoder_HallStateIndex(previous_state);
    int8_t current_index = Encoder_HallStateIndex(current_state);
    int8_t diff;

    if ((previous_index < 0) || (current_index < 0))
    {
        return 0;
    }
    diff = (int8_t)((current_index - previous_index + 6) % 6);
    if (diff == 1)
    {
        return 1;
    }
    if (diff == 5)
    {
        return -1;
    }
    /* Recover 2-step transitions (+120 / -120 deg) if one intermediate edge was missed. */
    if (diff == 2)
    {
        return 2;
    }
    if (diff == 4)
    {
        return -2;
    }

    return 0;
}

static uint32_t Encoder_SaturatingAddU32(uint32_t a, uint32_t b)
{
    if (a > (UINT32_MAX - b))
    {
        return UINT32_MAX;
    }
    return a + b;
}

static int32_t Encoder_RoundFloatToI32(float value)
{
    if (value >= (float)INT32_MAX)
    {
        return INT32_MAX;
    }
    if (value <= (float)INT32_MIN)
    {
        return INT32_MIN;
    }
    return (int32_t)((value >= 0.0f) ? (value + 0.5f) : (value - 0.5f));
}

static double Robot_WrapAngleRad(double angle_rad)
{
    const double pi = 3.14159265358979323846;
    const double two_pi = 6.28318530717958647692;

    while (angle_rad > pi)
    {
        angle_rad -= two_pi;
    }
    while (angle_rad < -pi)
    {
        angle_rad += two_pi;
    }
    return angle_rad;
}

void Robot_Odometry_Reset(void)
{
    __disable_irq();
    s_odom_x_m = 0.0;
    s_odom_y_m = 0.0;
    s_odom_yaw_rad = 0.0;
    s_odom_vx_m_s = 0.0f;
    s_odom_vyaw_rad_s = 0.0f;
    g_robot_odom_x_m = 0.0f;
    g_robot_odom_y_m = 0.0f;
    g_robot_odom_yaw_rad = 0.0f;
    g_robot_angular_speed_rad_s = 0.0f;
    __enable_irq();
}

void Robot_Odometry_GetSnapshot(Robot_Odometry_t *out)
{
    if (out == NULL)
    {
        return;
    }

    __disable_irq();
    out->x_m = s_odom_x_m;
    out->y_m = s_odom_y_m;
    out->yaw_rad = s_odom_yaw_rad;
    out->vx_m_s = s_odom_vx_m_s;
    out->vyaw_rad_s = s_odom_vyaw_rad_s;
    __enable_irq();
}

void Encoder_Init(void)
{
    uint32_t now = HAL_GetTick();

    if (g_encoder_left_counts_per_revolution <= 0.0f)
    {
        g_encoder_left_counts_per_revolution = ENCODER_DEFAULT_COUNTS_PER_REV;
    }
    if (g_encoder_right_counts_per_revolution <= 0.0f)
    {
        g_encoder_right_counts_per_revolution = ENCODER_DEFAULT_COUNTS_PER_REV;
    }
    if (g_encoder_left_wheel_circumference_mm <= 0.0f)
    {
        g_encoder_left_wheel_circumference_mm = ENCODER_DEFAULT_WHEEL_CIRCUMFERENCE_MM;
    }
    if (g_encoder_right_wheel_circumference_mm <= 0.0f)
    {
        g_encoder_right_wheel_circumference_mm = ENCODER_DEFAULT_WHEEL_CIRCUMFERENCE_MM;
    }
    if (g_robot_wheel_separation_m <= 0.05f)
    {
        g_robot_wheel_separation_m = ROBOT_DEFAULT_WHEEL_SEPARATION_M;
    }
    Robot_Odometry_Reset();

    g_encoder_left_count = 0;
    g_encoder_right_count = 0;
    g_encoder_left_path_count = 0U;
    g_encoder_right_path_count = 0U;
    g_encoder_left_bad_transitions = 0U;
    g_encoder_right_bad_transitions = 0U;
    g_encoder_left_capture_count = 0U;
    g_encoder_right_capture_count = 0U;
    g_encoder_left_period_ticks = 0U;
    g_encoder_right_period_ticks = 0U;
    g_encoder_left_hall_a_rising_edges = 0U;
    g_encoder_left_hall_a_falling_edges = 0U;
    g_encoder_left_hall_b_rising_edges = 0U;
    g_encoder_left_hall_b_falling_edges = 0U;
    g_encoder_left_hall_c_rising_edges = 0U;
    g_encoder_left_hall_c_falling_edges = 0U;
    g_encoder_right_hall_a_rising_edges = 0U;
    g_encoder_right_hall_a_falling_edges = 0U;
    g_encoder_right_hall_b_rising_edges = 0U;
    g_encoder_right_hall_b_falling_edges = 0U;
    g_encoder_right_hall_c_rising_edges = 0U;
    g_encoder_right_hall_c_falling_edges = 0U;
    g_encoder_sample_time_ms = now;
    g_encoder_sample_dt_ms = 0U;
    g_encoder_left_delta_counts = 0;
    g_encoder_right_delta_counts = 0;
    g_encoder_left_speed_cps = 0;
    g_encoder_right_speed_cps = 0;
    g_encoder_lr_speed_error_cps = 0;
    g_encoder_left_rpm = 0.0f;
    g_encoder_right_rpm = 0.0f;
    g_encoder_left_raw_speed_m_s = 0.0f;
    g_encoder_right_raw_speed_m_s = 0.0f;
    g_encoder_left_speed_mm_s = 0.0f;
    g_encoder_right_speed_mm_s = 0.0f;
    g_encoder_left_speed_m_s = 0.0f;
    g_encoder_right_speed_m_s = 0.0f;
    g_robot_linear_speed_m_s = 0.0f;
    g_encoder_left_distance_mm = 0.0f;
    g_encoder_right_distance_mm = 0.0f;

    s_left_last_raw_capture_ms = now;
    s_left_last_valid_edge_ms = now - ENCODER_ZERO_SPEED_TIMEOUT_MS;
    s_left_pending_ticks = 0U;
    s_left_window_ticks_sum = 0U;
    s_left_window_step_count = 0U;
    s_left_last_step_sign = 0;
    s_left_consecutive_valid_steps = 0U;
    s_left_filtered_speed_m_s = 0.0f;

    s_right_last_raw_capture_ms = now;
    s_right_last_valid_edge_ms = now - ENCODER_ZERO_SPEED_TIMEOUT_MS;
    s_right_pending_ticks = 0U;
    s_right_window_ticks_sum = 0U;
    s_right_window_step_count = 0U;
    s_right_last_step_sign = 0;
    s_right_consecutive_valid_steps = 0U;
    s_right_filtered_speed_m_s = 0.0f;

    s_encoder_left_previous_state = Encoder_ReadLeftHallState();
    s_encoder_right_previous_state = Encoder_ReadRightHallState();
    g_encoder_left_hall_state = s_encoder_left_previous_state;
    g_encoder_left_hall_a_state = (s_encoder_left_previous_state & 0x01U) ? 1U : 0U;
    g_encoder_left_hall_b_state = (s_encoder_left_previous_state & 0x02U) ? 1U : 0U;
    g_encoder_left_hall_c_state = (s_encoder_left_previous_state & 0x04U) ? 1U : 0U;
    g_encoder_right_hall_state = s_encoder_right_previous_state;
    g_encoder_right_hall_a_state = (s_encoder_right_previous_state & 0x01U) ? 1U : 0U;
    g_encoder_right_hall_b_state = (s_encoder_right_previous_state & 0x02U) ? 1U : 0U;
    g_encoder_right_hall_c_state = (s_encoder_right_previous_state & 0x04U) ? 1U : 0U;

    s_last_left_encoder_count = 0;
    s_last_right_encoder_count = 0;
    s_last_telemetry_tick = now;

    g_encoder_tim3_start_status =
        (HAL_TIMEx_HallSensor_Start_IT(&htim3) == HAL_OK) ? 1U : 0U;
    g_encoder_tim4_start_status =
        (HAL_TIMEx_HallSensor_Start_IT(&htim4) == HAL_OK) ? 1U : 0U;
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    uint8_t current_state;
    int8_t step;
    uint32_t capture_ticks;
    uint32_t now_ms;

    if ((htim == NULL) || (htim->Channel != HAL_TIM_ACTIVE_CHANNEL_1))
    {
        return;
    }

    capture_ticks = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
    now_ms = HAL_GetTick();

    if (htim->Instance == TIM3)
    {
        uint8_t changed_phases;
        uint32_t raw_dt_ms = (uint32_t)(now_ms - s_left_last_raw_capture_ms);
        uint32_t edge_ticks = (raw_dt_ms > ENCODER_TIMER_WRAP_GUARD_MS)
                            ? (raw_dt_ms * ENCODER_TICKS_PER_MS)
                            : capture_ticks;

        s_left_last_raw_capture_ms = now_ms;
        s_left_pending_ticks = Encoder_SaturatingAddU32(s_left_pending_ticks, edge_ticks);

        g_encoder_left_capture_count++;
        current_state = Encoder_ReadLeftHallState();
        g_encoder_left_hall_state = current_state;
        g_encoder_left_hall_a_state = (current_state & 0x01U) ? 1U : 0U;
        g_encoder_left_hall_b_state = (current_state & 0x02U) ? 1U : 0U;
        g_encoder_left_hall_c_state = (current_state & 0x04U) ? 1U : 0U;
        if (current_state != s_encoder_left_previous_state)
        {
            if (Encoder_HallStateIndex(current_state) < 0)
            {
                /* Ignore transient 000/111 EMI glitch without corrupting previous Hall state
                 * or resetting running period accumulation. */
                g_encoder_left_bad_transitions++;
                return;
            }
            changed_phases = current_state ^ s_encoder_left_previous_state;
            if ((changed_phases & 0x01U) != 0U)
            {
                if ((current_state & 0x01U) != 0U)
                {
                    g_encoder_left_hall_a_rising_edges++;
                }
                else
                {
                    g_encoder_left_hall_a_falling_edges++;
                }
            }
            if ((changed_phases & 0x02U) != 0U)
            {
                if ((current_state & 0x02U) != 0U)
                {
                    g_encoder_left_hall_b_rising_edges++;
                }
                else
                {
                    g_encoder_left_hall_b_falling_edges++;
                }
            }
            if ((changed_phases & 0x04U) != 0U)
            {
                if ((current_state & 0x04U) != 0U)
                {
                    g_encoder_left_hall_c_rising_edges++;
                }
                else
                {
                    g_encoder_left_hall_c_falling_edges++;
                }
            }

            step = Encoder_HallStep(s_encoder_left_previous_state, current_state);
            if (step != 0)
            {
                int8_t signed_step = (ENCODER_LEFT_DIRECTION_INVERT != 0U)
                                   ? (int8_t)(-step) : step;
                int8_t step_sign = (signed_step > 0) ? 1 : -1;
                uint32_t step_mag = (signed_step > 0)
                                  ? (uint32_t)signed_step
                                  : (uint32_t)(-signed_step);
                uint32_t valid_dt_ms = (uint32_t)(now_ms - s_left_last_valid_edge_ms);

                s_left_last_valid_edge_ms = now_ms;
                g_encoder_left_count += signed_step;
                g_encoder_left_path_count += step_mag;

                if ((valid_dt_ms < ENCODER_ZERO_SPEED_TIMEOUT_MS) &&
                    (step_sign == s_left_last_step_sign) &&
                    (s_left_pending_ticks > 0U))
                {
                    uint32_t guarded_ticks = s_left_pending_ticks;
                    uint32_t min_ticks = ENCODER_MIN_STEP_PERIOD_TICKS * step_mag;

                    if (guarded_ticks < min_ticks)
                    {
                        guarded_ticks = min_ticks;
                    }
                    if (s_left_consecutive_valid_steps < 250U)
                    {
                        s_left_consecutive_valid_steps++;
                    }
                    /* Guard against 1-pole magnet-snap twitch (<60 ms) right out of standstill. */
                    if ((s_left_consecutive_valid_steps < 2U) && (guarded_ticks < (6000U * step_mag)))
                    {
                        guarded_ticks = 6000U * step_mag;
                    }
                    g_encoder_left_period_ticks = guarded_ticks / step_mag;
                    s_left_window_ticks_sum =
                        Encoder_SaturatingAddU32(s_left_window_ticks_sum,
                                                 guarded_ticks);
                    s_left_window_step_count += step_mag;
                }
                else
                {
                    /* First pulse from standstill or reversal: seed tentative 120 ms period
                     * (12000 ticks) so slow-speed estimate does not drop to 0 before pulse 2. */
                    s_left_consecutive_valid_steps = 0U;
                    g_encoder_left_period_ticks = 12000U;
                    s_left_window_ticks_sum = 0U;
                    s_left_window_step_count = 0U;
                }
                s_left_last_step_sign = step_sign;
                s_left_pending_ticks = 0U;
            }
            else
            {
                g_encoder_left_bad_transitions++;
                s_left_consecutive_valid_steps = 0U;
                s_left_pending_ticks = 0U;
                s_left_window_ticks_sum = 0U;
                s_left_window_step_count = 0U;
            }
            s_encoder_left_previous_state = current_state;
        }
    }
    else if (htim->Instance == TIM4)
    {
        uint8_t changed_phases;
        uint32_t raw_dt_ms = (uint32_t)(now_ms - s_right_last_raw_capture_ms);
        uint32_t edge_ticks = (raw_dt_ms > ENCODER_TIMER_WRAP_GUARD_MS)
                            ? (raw_dt_ms * ENCODER_TICKS_PER_MS)
                            : capture_ticks;

        s_right_last_raw_capture_ms = now_ms;
        s_right_pending_ticks = Encoder_SaturatingAddU32(s_right_pending_ticks, edge_ticks);

        g_encoder_right_capture_count++;
        current_state = Encoder_ReadRightHallState();
        g_encoder_right_hall_state = current_state;
        g_encoder_right_hall_a_state = (current_state & 0x01U) ? 1U : 0U;
        g_encoder_right_hall_b_state = (current_state & 0x02U) ? 1U : 0U;
        g_encoder_right_hall_c_state = (current_state & 0x04U) ? 1U : 0U;
        if (current_state != s_encoder_right_previous_state)
        {
            if (Encoder_HallStateIndex(current_state) < 0)
            {
                /* Ignore transient 000/111 EMI glitch without corrupting previous Hall state
                 * or resetting running period accumulation. */
                g_encoder_right_bad_transitions++;
                return;
            }
            changed_phases = current_state ^ s_encoder_right_previous_state;
            if ((changed_phases & 0x01U) != 0U)
            {
                if ((current_state & 0x01U) != 0U)
                {
                    g_encoder_right_hall_a_rising_edges++;
                }
                else
                {
                    g_encoder_right_hall_a_falling_edges++;
                }
            }
            if ((changed_phases & 0x02U) != 0U)
            {
                if ((current_state & 0x02U) != 0U)
                {
                    g_encoder_right_hall_b_rising_edges++;
                }
                else
                {
                    g_encoder_right_hall_b_falling_edges++;
                }
            }
            if ((changed_phases & 0x04U) != 0U)
            {
                if ((current_state & 0x04U) != 0U)
                {
                    g_encoder_right_hall_c_rising_edges++;
                }
                else
                {
                    g_encoder_right_hall_c_falling_edges++;
                }
            }

            step = Encoder_HallStep(s_encoder_right_previous_state, current_state);
            if (step != 0)
            {
                int8_t signed_step = (ENCODER_RIGHT_DIRECTION_INVERT != 0U)
                                   ? (int8_t)(-step) : step;
                int8_t step_sign = (signed_step > 0) ? 1 : -1;
                uint32_t step_mag = (signed_step > 0)
                                  ? (uint32_t)signed_step
                                  : (uint32_t)(-signed_step);
                uint32_t valid_dt_ms = (uint32_t)(now_ms - s_right_last_valid_edge_ms);

                s_right_last_valid_edge_ms = now_ms;
                g_encoder_right_count += signed_step;
                g_encoder_right_path_count += step_mag;

                if ((valid_dt_ms < ENCODER_ZERO_SPEED_TIMEOUT_MS) &&
                    (step_sign == s_right_last_step_sign) &&
                    (s_right_pending_ticks > 0U))
                {
                    uint32_t guarded_ticks = s_right_pending_ticks;
                    uint32_t min_ticks = ENCODER_MIN_STEP_PERIOD_TICKS * step_mag;

                    if (guarded_ticks < min_ticks)
                    {
                        guarded_ticks = min_ticks;
                    }
                    if (s_right_consecutive_valid_steps < 250U)
                    {
                        s_right_consecutive_valid_steps++;
                    }
                    /* Guard against 1-pole magnet-snap twitch (<60 ms) right out of standstill. */
                    if ((s_right_consecutive_valid_steps < 2U) && (guarded_ticks < (6000U * step_mag)))
                    {
                        guarded_ticks = 6000U * step_mag;
                    }
                    g_encoder_right_period_ticks = guarded_ticks / step_mag;
                    s_right_window_ticks_sum =
                        Encoder_SaturatingAddU32(s_right_window_ticks_sum,
                                                 guarded_ticks);
                    s_right_window_step_count += step_mag;
                }
                else
                {
                    /* First pulse from standstill or reversal: seed tentative 120 ms period
                     * (12000 ticks) so slow-speed estimate does not drop to 0 before pulse 2. */
                    s_right_consecutive_valid_steps = 0U;
                    g_encoder_right_period_ticks = 12000U;
                    s_right_window_ticks_sum = 0U;
                    s_right_window_step_count = 0U;
                }
                s_right_last_step_sign = step_sign;
                s_right_pending_ticks = 0U;
            }
            else
            {
                g_encoder_right_bad_transitions++;
                s_right_consecutive_valid_steps = 0U;
                s_right_pending_ticks = 0U;
                s_right_window_ticks_sum = 0U;
                s_right_window_step_count = 0U;
            }
            s_encoder_right_previous_state = current_state;
        }
    }
}

static float Encoder_EstimateCps(int32_t delta_counts,
                                 uint32_t elapsed_ms,
                                 uint32_t window_ticks_sum,
                                 uint32_t window_step_count,
                                 uint32_t last_period_ticks,
                                 int8_t last_step_sign,
                                 uint32_t idle_ms,
                                 uint32_t pending_plus_timer_ticks)
{
    uint32_t abs_delta;

    if (elapsed_ms == 0U)
    {
        return 0.0f;
    }

    if (delta_counts != 0)
    {
        abs_delta = (delta_counts < 0)
                  ? (uint32_t)(-delta_counts)
                  : (uint32_t)delta_counts;

        /* Exact M/T frequency estimate using 10-us hardware timer period sum. */
        if ((window_step_count == abs_delta) && (window_ticks_sum > 0U))
        {
            return ((float)delta_counts * ENCODER_HALL_TIMER_HZ) /
                   (float)window_ticks_sum;
        }

        /* First single pulse from standstill: use seeded 120 ms window (~8.3 cps)
         * to prevent both a 1-pulse spike and a drop to 0 before the 2nd edge arrives. */
        if ((abs_delta == 1U) && (window_step_count == 0U) && (elapsed_ms < 120U))
        {
            return ((float)delta_counts * 1000.0f) / 120.0f;
        }

        return ((float)delta_counts * 1000.0f) / (float)elapsed_ms;
    }

    /* No Hall edge in this window: check standstill timeout or decay smoothly. */
    if ((idle_ms >= ENCODER_ZERO_SPEED_TIMEOUT_MS) ||
        (last_step_sign == 0) ||
        (last_period_ticks == 0U))
    {
        return 0.0f;
    }

    {
        uint32_t elapsed_since_edge = (idle_ms < ENCODER_TIMER_WRAP_GUARD_MS)
                                    ? pending_plus_timer_ticks
                                    : (idle_ms * ENCODER_TICKS_PER_MS);
        uint32_t effective_period = (elapsed_since_edge > last_period_ticks)
                                  ? elapsed_since_edge
                                  : last_period_ticks;

        if (effective_period == 0U)
        {
            return 0.0f;
        }
        return (float)last_step_sign *
               (ENCODER_HALL_TIMER_HZ / (float)effective_period);
    }
}

void Encoder_UpdateTelemetry(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t elapsed_ms;
    int32_t left_encoder_count;
    int32_t right_encoder_count;
    uint32_t left_path_count;
    uint32_t right_path_count;
    uint32_t left_ticks_sum;
    uint32_t left_step_count;
    uint32_t left_period_ticks;
    uint32_t left_valid_ms;
    uint32_t left_elapsed_ticks;
    int8_t left_step_sign;
    uint32_t right_ticks_sum;
    uint32_t right_step_count;
    uint32_t right_period_ticks;
    uint32_t right_valid_ms;
    uint32_t right_elapsed_ticks;
    int8_t right_step_sign;
    int32_t left_delta;
    int32_t right_delta;
    uint32_t left_idle_ms;
    uint32_t right_idle_ms;
    float left_cps_f;
    float right_cps_f;
    float alpha;

    elapsed_ms = (uint32_t)(now - s_last_telemetry_tick);
    if (elapsed_ms < ENCODER_TELEMETRY_PERIOD_MS)
    {
        return;
    }

    /* Atomic snapshot of ISR-updated counters and M/T accumulators. */
    __disable_irq();
    left_encoder_count = g_encoder_left_count;
    left_path_count = g_encoder_left_path_count;
    left_ticks_sum = s_left_window_ticks_sum;
    left_step_count = s_left_window_step_count;
    s_left_window_ticks_sum = 0U;
    s_left_window_step_count = 0U;
    left_period_ticks = g_encoder_left_period_ticks;
    left_valid_ms = s_left_last_valid_edge_ms;
    left_step_sign = s_left_last_step_sign;
    left_elapsed_ticks = Encoder_SaturatingAddU32(s_left_pending_ticks,
                                                  __HAL_TIM_GET_COUNTER(&htim3));

    right_encoder_count = g_encoder_right_count;
    right_path_count = g_encoder_right_path_count;
    right_ticks_sum = s_right_window_ticks_sum;
    right_step_count = s_right_window_step_count;
    s_right_window_ticks_sum = 0U;
    s_right_window_step_count = 0U;
    right_period_ticks = g_encoder_right_period_ticks;
    right_valid_ms = s_right_last_valid_edge_ms;
    right_step_sign = s_right_last_step_sign;
    right_elapsed_ticks = Encoder_SaturatingAddU32(s_right_pending_ticks,
                                                   __HAL_TIM_GET_COUNTER(&htim4));
    __enable_irq();

    left_delta = left_encoder_count - s_last_left_encoder_count;
    right_delta = right_encoder_count - s_last_right_encoder_count;
    left_idle_ms = (uint32_t)(now - left_valid_ms);
    right_idle_ms = (uint32_t)(now - right_valid_ms);

    if ((left_delta == 0) && (left_idle_ms >= ENCODER_ZERO_SPEED_TIMEOUT_MS))
    {
        g_encoder_left_period_ticks = 0U;
        left_period_ticks = 0U;
    }
    if ((right_delta == 0) && (right_idle_ms >= ENCODER_ZERO_SPEED_TIMEOUT_MS))
    {
        g_encoder_right_period_ticks = 0U;
        right_period_ticks = 0U;
    }

    left_cps_f = Encoder_EstimateCps(left_delta,
                                     elapsed_ms,
                                     left_ticks_sum,
                                     left_step_count,
                                     left_period_ticks,
                                     left_step_sign,
                                     left_idle_ms,
                                     left_elapsed_ticks);
    right_cps_f = Encoder_EstimateCps(right_delta,
                                      elapsed_ms,
                                      right_ticks_sum,
                                      right_step_count,
                                      right_period_ticks,
                                      right_step_sign,
                                      right_idle_ms,
                                      right_elapsed_ticks);

    g_encoder_sample_time_ms = now;
    g_encoder_sample_dt_ms = elapsed_ms;
    g_encoder_left_delta_counts = left_delta;
    g_encoder_right_delta_counts = right_delta;
    g_encoder_left_speed_cps = Encoder_RoundFloatToI32(left_cps_f);
    g_encoder_right_speed_cps = Encoder_RoundFloatToI32(right_cps_f);
    g_encoder_lr_speed_error_cps = g_encoder_left_speed_cps - g_encoder_right_speed_cps;

    alpha = g_encoder_speed_lpf_alpha;
    if (alpha < 0.05f)
    {
        alpha = 0.05f;
    }
    else if (alpha > 1.0f)
    {
        alpha = 1.0f;
    }

    if (g_encoder_left_counts_per_revolution > 0.0f)
    {
        g_encoder_left_rpm =
            (left_cps_f * 60.0f) / g_encoder_left_counts_per_revolution;
        if (g_encoder_left_wheel_circumference_mm > 0.0f)
        {
            float raw_mm_s =
                (left_cps_f * g_encoder_left_wheel_circumference_mm) /
                g_encoder_left_counts_per_revolution;
            float raw_m_s = raw_mm_s * 0.001f;

            if (raw_m_s > ENCODER_MAX_VALID_SPEED_M_S)
            {
                raw_m_s = ENCODER_MAX_VALID_SPEED_M_S;
            }
            else if (raw_m_s < -ENCODER_MAX_VALID_SPEED_M_S)
            {
                raw_m_s = -ENCODER_MAX_VALID_SPEED_M_S;
            }

            g_encoder_left_raw_speed_m_s = raw_m_s;
            if ((left_cps_f == 0.0f) && (left_idle_ms >= ENCODER_ZERO_SPEED_TIMEOUT_MS))
            {
                s_left_filtered_speed_m_s = 0.0f;
            }
            else
            {
                s_left_filtered_speed_m_s += alpha * (raw_m_s - s_left_filtered_speed_m_s);
            }
            g_encoder_left_speed_m_s = s_left_filtered_speed_m_s;
            g_encoder_left_speed_mm_s = s_left_filtered_speed_m_s * 1000.0f;
            g_encoder_left_distance_mm =
                ((float)left_path_count * g_encoder_left_wheel_circumference_mm) /
                g_encoder_left_counts_per_revolution;
        }
        else
        {
            s_left_filtered_speed_m_s = 0.0f;
            g_encoder_left_raw_speed_m_s = 0.0f;
            g_encoder_left_speed_mm_s = 0.0f;
            g_encoder_left_speed_m_s = 0.0f;
            g_encoder_left_distance_mm = 0.0f;
        }
    }
    else
    {
        s_left_filtered_speed_m_s = 0.0f;
        g_encoder_left_rpm = 0.0f;
        g_encoder_left_raw_speed_m_s = 0.0f;
        g_encoder_left_speed_mm_s = 0.0f;
        g_encoder_left_speed_m_s = 0.0f;
        g_encoder_left_distance_mm = 0.0f;
    }

    if (g_encoder_right_counts_per_revolution > 0.0f)
    {
        g_encoder_right_rpm =
            (right_cps_f * 60.0f) / g_encoder_right_counts_per_revolution;
        if (g_encoder_right_wheel_circumference_mm > 0.0f)
        {
            float raw_mm_s =
                (right_cps_f * g_encoder_right_wheel_circumference_mm) /
                g_encoder_right_counts_per_revolution;
            float raw_m_s = raw_mm_s * 0.001f;

            if (raw_m_s > ENCODER_MAX_VALID_SPEED_M_S)
            {
                raw_m_s = ENCODER_MAX_VALID_SPEED_M_S;
            }
            else if (raw_m_s < -ENCODER_MAX_VALID_SPEED_M_S)
            {
                raw_m_s = -ENCODER_MAX_VALID_SPEED_M_S;
            }

            g_encoder_right_raw_speed_m_s = raw_m_s;
            if ((right_cps_f == 0.0f) && (right_idle_ms >= ENCODER_ZERO_SPEED_TIMEOUT_MS))
            {
                s_right_filtered_speed_m_s = 0.0f;
            }
            else
            {
                s_right_filtered_speed_m_s += alpha * (raw_m_s - s_right_filtered_speed_m_s);
            }
            g_encoder_right_speed_m_s = s_right_filtered_speed_m_s;
            g_encoder_right_speed_mm_s = s_right_filtered_speed_m_s * 1000.0f;
            g_encoder_right_distance_mm =
                ((float)right_path_count * g_encoder_right_wheel_circumference_mm) /
                g_encoder_right_counts_per_revolution;
        }
        else
        {
            s_right_filtered_speed_m_s = 0.0f;
            g_encoder_right_raw_speed_m_s = 0.0f;
            g_encoder_right_speed_mm_s = 0.0f;
            g_encoder_right_speed_m_s = 0.0f;
            g_encoder_right_distance_mm = 0.0f;
        }
    }
    else
    {
        s_right_filtered_speed_m_s = 0.0f;
        g_encoder_right_rpm = 0.0f;
        g_encoder_right_raw_speed_m_s = 0.0f;
        g_encoder_right_speed_mm_s = 0.0f;
        g_encoder_right_speed_m_s = 0.0f;
        g_encoder_right_distance_mm = 0.0f;
    }

    g_robot_linear_speed_m_s =
        0.5f * (g_encoder_left_speed_m_s + g_encoder_right_speed_m_s);

    /* Differential-drive midpoint (RK2) odometry integration (ROS REP-103: +yaw = CCW left) */
    {
        double wheel_sep = (g_robot_wheel_separation_m > 0.05f)
                         ? (double)g_robot_wheel_separation_m
                         : (double)ROBOT_DEFAULT_WHEEL_SEPARATION_M;
        double d_left_m = 0.0;
        double d_right_m = 0.0;
        double d_center;
        double d_theta;
        double theta_mid;
        double next_x;
        double next_y;
        double next_yaw;
        float vx = g_robot_linear_speed_m_s;
        float vyaw = (g_encoder_right_speed_m_s - g_encoder_left_speed_m_s) / (float)wheel_sep;

        if ((g_encoder_left_counts_per_revolution > 0.0f) &&
            (g_encoder_left_wheel_circumference_mm > 0.0f))
        {
            d_left_m = ((double)left_delta * (double)g_encoder_left_wheel_circumference_mm) /
                       (1000.0 * (double)g_encoder_left_counts_per_revolution);
        }
        if ((g_encoder_right_counts_per_revolution > 0.0f) &&
            (g_encoder_right_wheel_circumference_mm > 0.0f))
        {
            d_right_m = ((double)right_delta * (double)g_encoder_right_wheel_circumference_mm) /
                        (1000.0 * (double)g_encoder_right_counts_per_revolution);
        }

        d_center = 0.5 * (d_right_m + d_left_m);
        d_theta = (d_right_m - d_left_m) / wheel_sep;
        theta_mid = s_odom_yaw_rad + (0.5 * d_theta);
        next_x = s_odom_x_m + (d_center * cos(theta_mid));
        next_y = s_odom_y_m + (d_center * sin(theta_mid));
        next_yaw = Robot_WrapAngleRad(s_odom_yaw_rad + d_theta);

        __disable_irq();
        s_odom_x_m = next_x;
        s_odom_y_m = next_y;
        s_odom_yaw_rad = next_yaw;
        s_odom_vx_m_s = vx;
        s_odom_vyaw_rad_s = vyaw;
        g_robot_odom_x_m = (float)next_x;
        g_robot_odom_y_m = (float)next_y;
        g_robot_odom_yaw_rad = (float)next_yaw;
        g_robot_angular_speed_rad_s = vyaw;
        __enable_irq();
    }

    s_last_left_encoder_count = left_encoder_count;
    s_last_right_encoder_count = right_encoder_count;
    s_last_telemetry_tick = now;
}
