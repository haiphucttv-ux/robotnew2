/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * PS2 Controller Task & Two-Wheel Velocity PID Control Task for STM32F767ZI
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "debug.h"
#include "tim.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <stdint.h>
#include "robot_microros.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
    float ramped_setpoint_m_s;
    float ramp_span_speed_m_s;
    float integral;
    float prev_measurement_m_s;
    float d_filtered;
    float last_output_percent;
    uint8_t initialized;
} WheelPID_State_t;

typedef struct
{
    float integral;
    float prev_error_m_s;
    float d_filtered;
    float last_output_percent;
    uint8_t active;
} MasterSlavePID_State_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define PS2_TASK_PERIOD_MS                 10U
#define MOTOR_CONTROL_PERIOD_MS            20U
#define PS2_AXIS_CENTER                   128U
#define PS2_VALID_FRAMES_TO_CONNECT         3U
#define PS2_RECONFIGURE_AFTER_INVALID     100U
#define PS2_DPAD_UP_MASK                 0x01U
#define PS2_DPAD_RIGHT_MASK              0x02U
#define PS2_DPAD_DOWN_MASK               0x04U
#define PS2_DPAD_LEFT_MASK               0x08U
#define PS2_DPAD_ALL_MASK                0x0FU
#define PS2_DPAD_SPEED_SCALE             0.50f

/* Keep both open-loop and PID motor PWM within the 50% safety limit. */
#define MOTOR_PWM_MAX_PERCENT              50U
#define PID_PWM_MAX_PERCENT                50U
#define MOTOR_TURN_MAX_PERCENT             30U
#define MOTOR_DIAGONAL_MIN_PERCENT         15U
#define MOTOR_DIAGONAL_MAX_PERCENT         30U
#define MOTOR_RAMP_STEP_PERCENT             1
#define MOTOR_RAMP_STEP_INTERVAL_MS        20U

/* Joystick calibration & direction polarities:
 * Unified positive = FORWARD across joystick, setpoint, PID PWM, and encoders:
 * - Left wheel forward  (encoder +): PF15 = HIGH (dir_invert = 0)
 * - Right wheel forward (encoder +): PF14 = LOW  (dir_invert = 1)
 * - PS2 stick UP (ly = 0)   -> +1.0 (forward)   (JOYSTICK_Y_INVERT = 1)
 * - PS2 stick RIGHT (lx=255)-> +1.0 (turn right)(JOYSTICK_X_INVERT = 0)
 */
#define JOYSTICK_DEADZONE_COUNTS           13
#define JOYSTICK_STRAIGHT_X_GUARD_NORM     0.16f
#define JOYSTICK_INPLACE_Y_GUARD_NORM      0.22f
#define JOYSTICK_FULLSCALE_COUNTS         118
#define JOYSTICK_X_INVERT                   0U
#define JOYSTICK_Y_INVERT                   1U
#define MOTOR_LEFT_DIR_INVERT               0U
#define MOTOR_RIGHT_DIR_INVERT              1U
#define MOTOR_FORWARD_LEVEL                GPIO_PIN_SET

/* Velocity PID defaults: target = 1.00 m/s, 1.0s linear ramp-up and ramp-down */
#define MOTOR_DEFAULT_TARGET_SPEED_M_S      1.00f
#define MOTOR_MAX_ALLOWED_SPEED_M_S         2.00f
#define MOTOR_MIN_TURN_SPEED_M_S            0.24f
#define MOTOR_MAX_TURN_SPEED_M_S            0.50f
#define MOTOR_MIN_DIAGONAL_SPEED_M_S        0.24f
#define MOTOR_MIN_CREEP_SPEED_M_S           0.08f
#define MOTOR_MIN_INNER_TURN_SPEED_M_S      0.07f
#define MOTOR_DEFAULT_RAMP_UP_TIME_S        2.00f
#define MOTOR_DEFAULT_RAMP_DOWN_TIME_S      1.00f
#define MOTOR_MIN_RAMP_SPAN_M_S             0.20f
#define MOTOR_STOP_SETPOINT_EPS_M_S         0.004f
#define MOTOR_STOP_MEASURED_EPS_M_S         0.040f
#define MOTOR_REVERSE_SAFE_SPEED_M_S        0.050f

#define PID_DEFAULT_KP_LEFT                26.0f
#define PID_DEFAULT_KI_LEFT                45.0f
#define PID_DEFAULT_KP_RIGHT               28.0f
#define PID_DEFAULT_KI_RIGHT               50.0f
#define PID_DEFAULT_KD                      0.30f
#define PID_DEFAULT_KF                     23.75f
#define PID_DEFAULT_KF_RIGHT               22.50f
#define PID_DEFAULT_DEADBAND_LEFT_PWM      11.00f
#define PID_DEFAULT_DEADBAND_RIGHT_PWM     10.50f
#define PID_DEFAULT_STICTION_BOOST_PWM      2.00f
#define PID_TURN_EXTRA_DEADBAND_PWM         6.00f
#define PID_TURN_STICTION_BOOST_PWM         5.00f
#define PID_TURN_KP_MULTIPLIER              1.35f
#define PID_TURN_KI_MULTIPLIER              1.60f
#define PID_TURN_PWM_SLEW_UP_PER_STEP       1.00f
#define PID_MIN_SUSTAIN_DEADBAND_RATIO      0.85f
#define PID_SUSTAIN_OVERSHOOT_MARGIN_M_S    0.35f
#define PID_DEADBAND_BLEND_SPEED_M_S        0.08f
#define PID_STICTION_RELEASE_SPEED_M_S      0.08f
#define PID_STALL_DETECT_SPEED_M_S          0.03f
#define PID_LOW_SPEED_BOOST_THRESHOLD_M_S   0.30f
#define PID_LOW_SPEED_KP_EXTRA_GAIN         0.20f
#define PID_LOW_SPEED_KI_EXTRA_GAIN         0.30f
#define PID_STALL_KI_MULTIPLIER             1.25f
#define PID_PWM_MAX_SLEW_UP_PER_STEP        1.35f
#define PID_PWM_RIGHT_SLEW_UP_PER_STEP      1.35f
#define PID_PWM_CRUISE_SLEW_DOWN_PER_STEP   0.85f
#define PID_PWM_MAX_SLEW_DOWN_PER_STEP      0.90f
#define PID_DERIVATIVE_LPF_ALPHA            0.20f

/* ROS 2 /cmd_vel safety timeout & fast ramp profile (Nav2 velocity_smoother handles jerk/accel) */
#define ROS_CMD_VEL_TIMEOUT_MS              500U
#define ROS_CMD_DEFAULT_RAMP_UP_TIME_S      0.25f
#define ROS_CMD_DEFAULT_RAMP_DOWN_TIME_S    0.25f
#define ROS_CMD_PWM_SLEW_DOWN_PER_STEP      2.00f
#define ROS_CMD_PWM_SLEW_UP_PER_STEP        3.00f

/* 3rd PID Loop: Master (Left Wheel) -> Slave (Right Wheel) smooth speed & count lock */
#define PID_MS_DEFAULT_KP                  16.0f
#define PID_MS_DEFAULT_KI                  40.0f
#define PID_MS_DEFAULT_KD                   0.00f
#define PID_SYNC_DEFAULT_KP_POS            22.0f
#define PID_SYNC_MAX_POS_WINDOW_M           0.25f
#define PID_MS_MAX_TRIM_PERCENT            30.0f
#define PID_MS_DERIVATIVE_LPF_ALPHA         0.15f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
osThreadId defaultTaskHandle;

/* USER CODE BEGIN Variables */

osThreadId ps2TaskHandle;
osThreadId motorControlTaskHandle;

/* Trang thai PS2 duoc cap nhat boi PS2 Task */
volatile uint8_t g_ps2_connected = 0U;
volatile uint8_t g_ps2_lx = PS2_AXIS_CENTER;
volatile uint8_t g_ps2_ly = PS2_AXIS_CENTER;
volatile uint8_t g_ps2_l1_pressed = 0U;
volatile uint8_t g_ps2_dpad_mask = 0U;

/* Open-loop ramp state & hardware direction memory */
static int16_t s_motor_left_applied = 0;
static int16_t s_motor_right_applied = 0;
static int8_t s_motor_left_last_direction = 1;
static int8_t s_motor_right_last_direction = 1;
static uint8_t s_motor_left_applied_dir_pin = 0xFFU;
static uint8_t s_motor_right_applied_dir_pin = 0xFFU;
static uint32_t s_motor_left_last_ramp_tick = 0U;
static uint32_t s_motor_right_last_ramp_tick = 0U;

/* Legacy percentage telemetry kept for Live Expressions compatibility */
volatile int16_t g_motor_left_target = 0;
volatile int16_t g_motor_right_target = 0;
volatile int16_t g_motor_left_applied = 0;
volatile int16_t g_motor_right_applied = 0;

/* Two-wheel PID configuration & Live Expressions telemetry:
 * - Mode 1 (default): PS2 L1 + Joystick -> smooth S-curve PID up to 1.00 m/s
 * - Mode 2: PS2 L1 held -> fixed 1.00 m/s straight on both wheels
 * - Mode 3: Autonomous test -> fixed 1.00 m/s straight without PS2
 * - Mode 0: Original PS2 open-loop PWM % fallback
 */
volatile uint8_t g_motor_control_mode = MOTOR_MODE_PS2_PID;
volatile float g_pid_target_speed_m_s = MOTOR_DEFAULT_TARGET_SPEED_M_S;

volatile float g_pid_kp_left = PID_DEFAULT_KP_LEFT;
volatile float g_pid_ki_left = PID_DEFAULT_KI_LEFT;
volatile float g_pid_kd_left = PID_DEFAULT_KD;
volatile float g_pid_kf_left = PID_DEFAULT_KF;

volatile float g_pid_kp_right = PID_DEFAULT_KP_RIGHT;
volatile float g_pid_ki_right = PID_DEFAULT_KI_RIGHT;
volatile float g_pid_kd_right = PID_DEFAULT_KD;
volatile float g_pid_kf_right = PID_DEFAULT_KF_RIGHT;

/* Per-wheel driver PWM deadband (%), stiction boost (%), & 1.0s ramp times */
volatile float g_pid_deadband_left = PID_DEFAULT_DEADBAND_LEFT_PWM;
volatile float g_pid_deadband_right = PID_DEFAULT_DEADBAND_RIGHT_PWM;
volatile float g_pid_stiction_boost_percent = PID_DEFAULT_STICTION_BOOST_PWM;
volatile float g_pid_pwm_slew_up_per_step = PID_PWM_MAX_SLEW_UP_PER_STEP;
volatile float g_pid_ramp_up_time_s = MOTOR_DEFAULT_RAMP_UP_TIME_S;
volatile float g_pid_ramp_down_time_s = MOTOR_DEFAULT_RAMP_DOWN_TIME_S;

/* 3rd PID Loop: Left (Master) -> Right (Slave) speed & count lock (Live Expressions) */
volatile float g_pid_ms_kp = PID_MS_DEFAULT_KP;
volatile float g_pid_ms_ki = PID_MS_DEFAULT_KI;
volatile float g_pid_ms_kd = PID_MS_DEFAULT_KD;
volatile float g_pid_sync_kp_pos = PID_SYNC_DEFAULT_KP_POS;
volatile float g_pid_ms_error_m_s = 0.0f;
volatile float g_pid_ms_integral = 0.0f;
volatile float g_pid_ms_output_percent = 0.0f;
volatile float g_pid_sync_pos_error_m = 0.0f;
volatile uint32_t g_tim1_left_ccr = 0U;
volatile uint32_t g_tim1_right_ccr = 0U;

static MasterSlavePID_State_t s_ms_pid_state = {0};
static int8_t s_sync_direction_sign = 0;
static int32_t s_sync_left_origin_count = 0;
static int32_t s_sync_right_origin_count = 0;
static float s_sync_pos_offset_m = 0.0f;

volatile float g_pid_left_setpoint_m_s = 0.0f;
volatile float g_pid_right_setpoint_m_s = 0.0f;
volatile float g_pid_left_ramped_setpoint_m_s = 0.0f;
volatile float g_pid_right_ramped_setpoint_m_s = 0.0f;
volatile float g_pid_left_error_m_s = 0.0f;
volatile float g_pid_right_error_m_s = 0.0f;
volatile float g_pid_left_integral = 0.0f;
volatile float g_pid_right_integral = 0.0f;
volatile float g_pid_left_output_percent = 0.0f;
volatile float g_pid_right_output_percent = 0.0f;

static WheelPID_State_t s_pid_left_state = {0};
static WheelPID_State_t s_pid_right_state = {0};
static uint32_t s_last_pid_update_tick = 0U;

/* ROS 2 /cmd_vel state (protected with FreeRTOS critical section) */
volatile float g_ros_ramp_up_time_s = ROS_CMD_DEFAULT_RAMP_UP_TIME_S;
volatile float g_ros_ramp_down_time_s = ROS_CMD_DEFAULT_RAMP_DOWN_TIME_S;
volatile uint8_t g_ros_cmd_active = 0U;
volatile float g_ros_cmd_linear_x_m_s = 0.0f;
volatile float g_ros_cmd_angular_z_rad_s = 0.0f;

static float s_ros_cmd_linear_x = 0.0f;
static float s_ros_cmd_angular_z = 0.0f;
static uint32_t s_ros_cmd_last_tick_ms = 0U;
static uint8_t s_ros_cmd_valid = 0U;
static uint8_t s_last_cmd_source_ros = 0U;
/* USER CODE END Variables */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
extern void PS2_ReconfigureAnalog(void);
extern void Robot_MotorControl_Update(uint8_t ps2_connected,
                                      uint8_t lx,
                                      uint8_t ly,
                                      uint8_t l1_pressed);
extern uint8_t PS2_Init(void);

extern uint8_t PS2_ReadState(
    uint8_t *lx,
    uint8_t *ly,
    uint8_t *l1_pressed
);
extern uint8_t PS2_GetDpadMask(void);

void StartPS2Task(void const *argument);
void StartMotorControlTask(void const *argument);

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void const *argument);

extern void MX_USB_DEVICE_Init(void);
extern void MX_LWIP_Init(void);

void MX_FREERTOS_Init(void);

/* GetIdleTaskMemory prototype */
void vApplicationGetIdleTaskMemory(
    StaticTask_t **ppxIdleTaskTCBBuffer,
    StackType_t **ppxIdleTaskStackBuffer,
    uint32_t *pulIdleTaskStackSize
);

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */

static StaticTask_t xIdleTaskTCBBuffer;

static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory(
    StaticTask_t **ppxIdleTaskTCBBuffer,
    StackType_t **ppxIdleTaskStackBuffer,
    uint32_t *pulIdleTaskStackSize)
{
    *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
    *ppxIdleTaskStackBuffer = &xIdleStack[0];
    *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
}

/* USER CODE END GET_IDLE_TASK_MEMORY */

/**
  * @brief FreeRTOS initialization
  * @param None
  * @retval None
  */
void MX_FREERTOS_Init(void)
{
    /* USER CODE BEGIN Init */

    /* USER CODE END Init */

    /* USER CODE BEGIN RTOS_MUTEX */

    /* USER CODE END RTOS_MUTEX */

    /* USER CODE BEGIN RTOS_SEMAPHORES */

    /* USER CODE END RTOS_SEMAPHORES */

    /* USER CODE BEGIN RTOS_TIMERS */

    /* USER CODE END RTOS_TIMERS */

    /* USER CODE BEGIN RTOS_QUEUES */

    /* USER CODE END RTOS_QUEUES */

    /* Create the thread(s) */

    /* Default Task */
    osThreadDef(
        defaultTask,
        StartDefaultTask,
        osPriorityNormal,
        0,
        256
    );

    defaultTaskHandle = osThreadCreate(
        osThread(defaultTask),
        NULL
    );

    /* USER CODE BEGIN RTOS_THREADS */

    /* PS2 Controller Polling Task */
    osThreadDef(
        ps2Task,
        StartPS2Task,
        osPriorityNormal,
        0,
        256
    );

    ps2TaskHandle = osThreadCreate(
        osThread(ps2Task),
        NULL
    );

    /* Deterministic 50 Hz Encoder Velocity + Two-Wheel PID Control Task */
    osThreadDef(
        motorCtrlTask,
        StartMotorControlTask,
        osPriorityAboveNormal,
        0,
        512
    );

    motorControlTaskHandle = osThreadCreate(
        osThread(motorCtrlTask),
        NULL
    );

    /* USER CODE END RTOS_THREADS */
}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief Function implementing the defaultTask thread.
  * @param argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */

void StartDefaultTask(void const *argument)
{
    (void)argument;

    /* Initialize USB Device */
    MX_USB_DEVICE_Init();

    /* Initialize LWIP */
    MX_LWIP_Init();

    /* USER CODE BEGIN StartDefaultTask */
#ifdef ROBOT_MICROROS
    osThreadDef(microRosTask, Robot_MicroRosTask, osPriorityBelowNormal, 0, 4096);
    (void)osThreadCreate(osThread(microRosTask), NULL);
#endif

    for (;;)
    {
        osDelay(100U);
    }

    /* USER CODE END StartDefaultTask */
}

/* Private application code -----------------------------------------------*/
/* USER CODE BEGIN Application */
static int16_t Motor_Abs16(int16_t value)
{
    return (value < 0) ? (int16_t)(-value) : value;
}

static float Motor_ClampF(float value, float min_val, float max_val)
{
    if (value < min_val)
    {
        return min_val;
    }
    if (value > max_val)
    {
        return max_val;
    }
    return value;
}

static int16_t Motor_RoundFloatToI16(float value)
{
    if (value >= 32767.0f)
    {
        return 32767;
    }
    if (value <= -32768.0f)
    {
        return -32768;
    }
    return (int16_t)((value >= 0.0f) ? (value + 0.5f) : (value - 0.5f));
}

static int16_t Joystick_ToRange(uint8_t raw, uint8_t invert, int16_t max_percent)
{
    int16_t delta = (int16_t)raw - 128;
    int16_t deadzone = JOYSTICK_DEADZONE_COUNTS;
    int16_t scaled = 0;

    if (invert != 0U)
    {
        delta = (int16_t)(-delta);
    }
    if (delta > deadzone)
    {
        scaled = (int16_t)(((delta - deadzone) * max_percent) / (127 - deadzone));
    }
    else if (delta < -deadzone)
    {
        scaled = (int16_t)(-(((-delta - deadzone) * max_percent) / (128 - deadzone)));
    }

    if (scaled > max_percent)
    {
        scaled = max_percent;
    }
    else if (scaled < -max_percent)
    {
        scaled = (int16_t)(-max_percent);
    }
    return scaled;
}

static float Joystick_ToNormalized(uint8_t raw, uint8_t invert)
{
    int16_t delta = (int16_t)raw - 128;
    int16_t abs_delta;
    float norm;

    if (invert != 0U)
    {
        delta = (int16_t)(-delta);
    }

    abs_delta = Motor_Abs16(delta);
    if (abs_delta <= JOYSTICK_DEADZONE_COUNTS)
    {
        return 0.0f;
    }
    if (abs_delta >= JOYSTICK_FULLSCALE_COUNTS)
    {
        return (delta > 0) ? 1.0f : -1.0f;
    }

    norm = (float)(abs_delta - JOYSTICK_DEADZONE_COUNTS) /
           (float)(JOYSTICK_FULLSCALE_COUNTS - JOYSTICK_DEADZONE_COUNTS);
    return (delta > 0) ? norm : -norm;
}

static int16_t Motor_RampToward(int16_t current,
                                int16_t target,
                                uint32_t *last_ramp_tick)
{
    uint32_t now = HAL_GetTick();

    if ((uint32_t)(now - *last_ramp_tick) < MOTOR_RAMP_STEP_INTERVAL_MS)
    {
        return current;
    }
    *last_ramp_tick = now;

    if (((current > 0) && (target < 0)) ||
        ((current < 0) && (target > 0)))
    {
        target = 0;
    }
    if (current < target)
    {
        current += MOTOR_RAMP_STEP_PERCENT;
        if (current > target)
        {
            current = target;
        }
    }
    else if (current > target)
    {
        current -= MOTOR_RAMP_STEP_PERCENT;
        if (current < target)
        {
            current = target;
        }
    }
    return current;
}

static float Motor_WriteOneFloat(uint16_t dir_pin,
                                 uint8_t dir_invert,
                                 uint32_t pwm_channel,
                                 float command_percent,
                                 float max_duty_limit_percent,
                                 int8_t *last_direction,
                                 uint8_t *applied_dir_pin,
                                 volatile uint32_t *out_ccr_debug)
{
    uint8_t forward_requested;
    GPIO_PinState reverse_level;
    GPIO_PinState dir_level;
    float duty_percent = fabsf(command_percent);
    uint32_t period_counts = __HAL_TIM_GET_AUTORELOAD(&htim1) + 1U;
    uint32_t max_compare = (uint32_t)(((float)period_counts * max_duty_limit_percent * 0.01f) + 0.5f);
    uint32_t compare_counts;

    /* Keep the last DIR state at zero PWM; zero is not a direction command. */
    if (command_percent > 0.01f)
    {
        *last_direction = 1;
    }
    else if (command_percent < -0.01f)
    {
        *last_direction = -1;
    }
    forward_requested = (*last_direction > 0) ? 1U : 0U;

    if (dir_invert != 0U)
    {
        forward_requested ^= 1U;
    }
    reverse_level = (MOTOR_FORWARD_LEVEL == GPIO_PIN_SET)
                  ? GPIO_PIN_RESET : GPIO_PIN_SET;
    dir_level = (forward_requested != 0U)
              ? MOTOR_FORWARD_LEVEL : reverse_level;

    /* ZS-X11H protection: force CCR = 0 before toggling DIR and hold 0% PWM for
     * one 20 ms control cycle whenever DIR actually changes state. */
    if (*applied_dir_pin != (uint8_t)dir_level)
    {
        __HAL_TIM_SET_COMPARE(&htim1, pwm_channel, 0U);
        HAL_GPIO_WritePin(GPIOF, dir_pin, dir_level);
        *applied_dir_pin = (uint8_t)dir_level;
        *out_ccr_debug = 0U;
        return 0.0f;
    }

    HAL_GPIO_WritePin(GPIOF, dir_pin, dir_level);

    if (duty_percent > max_duty_limit_percent)
    {
        duty_percent = max_duty_limit_percent;
    }

    compare_counts = (uint32_t)(((float)period_counts * duty_percent * 0.01f) + 0.5f);
    if (compare_counts > max_compare)
    {
        compare_counts = max_compare;
    }

    __HAL_TIM_SET_COMPARE(&htim1, pwm_channel, compare_counts);
    *out_ccr_debug = compare_counts;
    return (command_percent >= 0.0f) ? duty_percent : -duty_percent;
}

static void Motor_WriteOutputsFloat(float left_percent, float right_percent)
{
    float max_limit = (g_motor_control_mode == MOTOR_MODE_PS2_OPEN_LOOP)
                    ? (float)MOTOR_PWM_MAX_PERCENT
                    : (float)PID_PWM_MAX_PERCENT;
    float left_actual = Motor_WriteOneFloat(GPIO_LEFT_WHEEL_DIR_Pin,
                                            MOTOR_LEFT_DIR_INVERT,
                                            TIM_CHANNEL_1,
                                            left_percent,
                                            max_limit,
                                            &s_motor_left_last_direction,
                                            &s_motor_left_applied_dir_pin,
                                            &g_tim1_left_ccr);
    float right_actual = Motor_WriteOneFloat(GPIO_RIGHT_WHEEL_DIR_Pin,
                                             MOTOR_RIGHT_DIR_INVERT,
                                             TIM_CHANNEL_4,
                                             right_percent,
                                             max_limit,
                                             &s_motor_right_last_direction,
                                             &s_motor_right_applied_dir_pin,
                                             &g_tim1_right_ccr);

    g_pid_left_output_percent = left_actual;
    g_pid_right_output_percent = right_actual;
    g_motor_left_applied = Motor_RoundFloatToI16(left_actual);
    g_motor_right_applied = Motor_RoundFloatToI16(right_actual);
}

static void WheelPID_Reset(WheelPID_State_t *pid, float current_speed_m_s)
{
    pid->ramped_setpoint_m_s = 0.0f;
    pid->ramp_span_speed_m_s = MOTOR_MIN_RAMP_SPAN_M_S;
    pid->integral = 0.0f;
    pid->prev_measurement_m_s = current_speed_m_s;
    pid->d_filtered = 0.0f;
    pid->last_output_percent = 0.0f;
    pid->initialized = 1U;
}

static void MasterSlavePID_Reset(MasterSlavePID_State_t *ms)
{
    ms->integral = 0.0f;
    ms->prev_error_m_s = 0.0f;
    ms->d_filtered = 0.0f;
    ms->last_output_percent = 0.0f;
    ms->active = 0U;
    s_sync_direction_sign = 0;
    g_pid_ms_error_m_s = 0.0f;
    g_pid_ms_integral = 0.0f;
    g_pid_ms_output_percent = 0.0f;
    g_pid_sync_pos_error_m = 0.0f;
}

static float WheelPID_RampSetpoint(WheelPID_State_t *pid,
                                   float target_sp,
                                   float measured_speed_m_s,
                                   float ramp_up_time_s,
                                   float ramp_down_time_s,
                                   float dt_s)
{
    float current_sp = pid->ramped_setpoint_m_s;
    float effective_target = target_sp;
    float abs_current = fabsf(current_sp);
    float abs_target;
    float max_step;

    /* Force smooth pass through 0.0 m/s before reversing wheel direction. */
    if (((current_sp > 0.0f) && (target_sp < 0.0f)) ||
        ((current_sp < 0.0f) && (target_sp > 0.0f)))
    {
        effective_target = 0.0f;
    }
    abs_target = fabsf(effective_target);

    /* Hold at 0.0 m/s until wheel physically slows down before energizing opposite DIR. */
    if ((current_sp == 0.0f) && (effective_target != 0.0f))
    {
        if (((effective_target > 0.0f) && (measured_speed_m_s < -MOTOR_REVERSE_SAFE_SPEED_M_S)) ||
            ((effective_target < 0.0f) && (measured_speed_m_s > MOTOR_REVERSE_SAFE_SPEED_M_S)))
        {
            pid->integral = 0.0f;
            return 0.0f;
        }
    }

    if (abs_target < abs_current)
    {
        /* Smooth linear ramp-down from cruising speed to 0 (no abrupt stop). */
        float ramp_down_s = Motor_ClampF(ramp_down_time_s, 0.10f, 5.00f);
        float span = (pid->ramp_span_speed_m_s > MOTOR_MIN_RAMP_SPAN_M_S)
                   ? pid->ramp_span_speed_m_s
                   : MOTOR_MIN_RAMP_SPAN_M_S;
        max_step = (span / ramp_down_s) * dt_s;
    }
    else
    {
        /* Smooth linear ramp-up from 0 to target speed (no abrupt lunge). */
        float ramp_up_s = Motor_ClampF(ramp_up_time_s, 0.10f, 5.00f);
        float span = (abs_target > MOTOR_MIN_RAMP_SPAN_M_S)
                   ? abs_target
                   : MOTOR_MIN_RAMP_SPAN_M_S;
        pid->ramp_span_speed_m_s = span;
        max_step = (span / ramp_up_s) * dt_s;
    }

    if (current_sp < effective_target)
    {
        current_sp += max_step;
        if (current_sp > effective_target)
        {
            current_sp = effective_target;
        }
    }
    else if (current_sp > effective_target)
    {
        current_sp -= max_step;
        if (current_sp < effective_target)
        {
            current_sp = effective_target;
        }
    }

    if ((effective_target == 0.0f) && (fabsf(current_sp) < 0.004f))
    {
        current_sp = 0.0f;
    }
    else if (fabsf(current_sp) < 0.0005f)
    {
        current_sp = 0.0f;
    }
    return current_sp;
}

static float WheelPID_Update(WheelPID_State_t *pid,
                             float target_m_s,
                             float measured_m_s,
                             float kp,
                             float ki,
                             float kd,
                             float kf,
                             float deadband_pwm,
                             float stiction_boost_pwm,
                             float extra_pwm_trim_percent,
                             float slew_up_override,
                             float slew_down_override,
                             float ramp_up_time_s,
                             float ramp_down_time_s,
                             float cpr,
                             float circumference_mm,
                             float dt_s,
                             volatile float *out_ramped_sp,
                             volatile float *out_error,
                             volatile float *out_integral)
{
    float ramped_sp;
    float abs_sp;
    float abs_meas;
    float sp_sign;
    float startup_blend;
    float low_speed_ratio;
    float effective_kp;
    float effective_ki;
    float stiction_term = 0.0f;
    float error;
    float ff_term;
    float p_term;
    float raw_deriv;
    float d_term;
    float candidate_integral;
    float unsat_output;
    float out_min;
    float out_max;
    float output;
    float max_pwm = (float)PID_PWM_MAX_PERCENT;

    /* Safety guard: if calibration constants are invalid, never drive open-loop runaway. */
    if ((cpr <= 0.0f) || (circumference_mm <= 0.0f) || (dt_s <= 0.0f))
    {
        WheelPID_Reset(pid, measured_m_s);
        *out_ramped_sp = 0.0f;
        *out_error = 0.0f;
        *out_integral = 0.0f;
        return 0.0f;
    }

    if (pid->initialized == 0U)
    {
        WheelPID_Reset(pid, measured_m_s);
    }

    kp = (kp < 0.0f) ? 0.0f : kp;
    ki = (ki < 0.0f) ? 0.0f : ki;
    kd = (kd < 0.0f) ? 0.0f : kd;
    kf = (kf < 0.0f) ? 0.0f : kf;
    deadband_pwm = Motor_ClampF(deadband_pwm, 0.0f, 28.0f);

    ramped_sp = WheelPID_RampSetpoint(pid,
                                      target_m_s,
                                      measured_m_s,
                                      ramp_up_time_s,
                                      ramp_down_time_s,
                                      dt_s);
    pid->ramped_setpoint_m_s = ramped_sp;
    *out_ramped_sp = ramped_sp;

    /* Clean zero cut-off only AFTER the ramp-down reaches 0.0 m/s. */
    if ((fabsf(target_m_s) < MOTOR_STOP_SETPOINT_EPS_M_S) &&
        (fabsf(ramped_sp) < MOTOR_STOP_SETPOINT_EPS_M_S))
    {
        float stop_slew_down = Motor_ClampF(slew_down_override, 0.20f, 10.0f);
        pid->integral = 0.0f;
        pid->d_filtered = 0.0f;
        pid->prev_measurement_m_s = measured_m_s;
        *out_error = -measured_m_s;
        *out_integral = 0.0f;

        if (fabsf(pid->last_output_percent) <= stop_slew_down)
        {
            pid->last_output_percent = 0.0f;
        }
        else if (pid->last_output_percent > 0.0f)
        {
            pid->last_output_percent -= stop_slew_down;
        }
        else
        {
            pid->last_output_percent += stop_slew_down;
        }
        return pid->last_output_percent;
    }

    abs_sp = fabsf(ramped_sp);
    abs_meas = fabsf(measured_m_s);
    sp_sign = (ramped_sp >= 0.0f) ? 1.0f : -1.0f;

    /* Gentle low-speed torque stiffness boost. */
    low_speed_ratio = 1.0f - Motor_ClampF(abs_sp / PID_LOW_SPEED_BOOST_THRESHOLD_M_S,
                                          0.0f,
                                          1.0f);
    effective_kp = kp * (1.0f + (PID_LOW_SPEED_KP_EXTRA_GAIN * low_speed_ratio));
    effective_ki = ki * (1.0f + (PID_LOW_SPEED_KI_EXTRA_GAIN * low_speed_ratio));

    /* Smoothly blend deadband over [0..0.08 m/s] during both 1s ramps. */
    startup_blend = Motor_ClampF(abs_sp / PID_DEADBAND_BLEND_SPEED_M_S, 0.0f, 1.0f);
    if (abs_meas < PID_STICTION_RELEASE_SPEED_M_S)
    {
        float stiction_max = Motor_ClampF(stiction_boost_pwm, 0.0f, 12.0f);
        float fade = 1.0f - (abs_meas / PID_STICTION_RELEASE_SPEED_M_S);
        stiction_term = stiction_max * fade * startup_blend;
    }
    if ((abs_sp >= 0.05f) && (abs_meas < PID_STALL_DETECT_SPEED_M_S))
    {
        effective_ki *= PID_STALL_KI_MULTIPLIER;
    }

    error = ramped_sp - measured_m_s;
    *out_error = error;

    ff_term = sp_sign * ((deadband_pwm * startup_blend) + stiction_term + (kf * abs_sp));
    p_term = effective_kp * error;

    /* Derivative on measurement (no derivative kick on setpoint changes). */
    raw_deriv = -(measured_m_s - pid->prev_measurement_m_s) / dt_s;
    pid->prev_measurement_m_s = measured_m_s;
    pid->d_filtered += PID_DERIVATIVE_LPF_ALPHA * (raw_deriv - pid->d_filtered);
    d_term = kd * pid->d_filtered;

    /* Keep sustain floor proportional to startup_blend so 2s ramp-down glides smoothly to 0%. */
    {
        float sustain_floor = deadband_pwm * PID_MIN_SUSTAIN_DEADBAND_RATIO * startup_blend;

        if (ramped_sp > 0.001f)
        {
            out_min = (measured_m_s < (ramped_sp + PID_SUSTAIN_OVERSHOOT_MARGIN_M_S))
                    ? sustain_floor : 0.0f;
            out_max = max_pwm;
        }
        else if (ramped_sp < -0.001f)
        {
            out_min = -max_pwm;
            out_max = (measured_m_s > (ramped_sp - PID_SUSTAIN_OVERSHOOT_MARGIN_M_S))
                    ? -sustain_floor : 0.0f;
        }
        else
        {
            out_min = 0.0f;
            out_max = 0.0f;
        }
    }

    /* Continuous PWM slew envelope. Apply actuator floors to the requested output,
     * then apply the slew limit so startup/turn torque floors cannot cause a jump. */
    {
        float slew_up = Motor_ClampF(slew_up_override, 0.20f, 10.0f);
        float slew_down = (fabsf(target_m_s) >= 0.01f)
                        ? fmaxf(PID_PWM_CRUISE_SLEW_DOWN_PER_STEP,
                                Motor_ClampF(slew_down_override, 0.20f, 10.0f) * 0.5f)
                        : Motor_ClampF(slew_down_override, 0.20f, 10.0f);
        float slew_min;
        float slew_max;
        float desired_output;

        if (ramped_sp >= 0.0f)
        {
            float base_prev = (pid->last_output_percent > 0.0f) ? pid->last_output_percent : 0.0f;
            slew_max = fminf(base_prev + slew_up, out_max);
            slew_min = fmaxf(base_prev - slew_down, 0.0f);
        }
        else
        {
            float base_prev = (pid->last_output_percent < 0.0f) ? pid->last_output_percent : 0.0f;
            slew_min = fmaxf(base_prev - slew_up, out_min);
            slew_max = fminf(base_prev + slew_down, 0.0f);
        }

        /* At a direction change, collapse an inverted slew interval to zero output. */
        if (slew_min > slew_max)
        {
            slew_min = 0.0f;
            slew_max = 0.0f;
        }

        candidate_integral = Motor_ClampF(pid->integral + (effective_ki * error * dt_s),
                                          -max_pwm,
                                          max_pwm);
        unsat_output = ff_term + p_term + candidate_integral + d_term + extra_pwm_trim_percent;

        /* Anti-windup against actuator bounds [out_min, out_max]. */
        if ((!(((unsat_output > out_max) && (error > 0.0f)) ||
               ((unsat_output < out_min) && (error < 0.0f)))) ||
            ((pid->integral > 0.0f) && (error < 0.0f)) ||
            ((pid->integral < 0.0f) && (error > 0.0f)))
        {
            pid->integral = candidate_integral;
        }
        *out_integral = pid->integral;

        desired_output = Motor_ClampF(ff_term + p_term + pid->integral + d_term + extra_pwm_trim_percent,
                                      out_min,
                                      out_max);
        output = Motor_ClampF(desired_output, slew_min, slew_max);
        pid->last_output_percent = output;
    }
    return output;
}

static void Motor_OpenLoopStopRamp(void)
{
    g_motor_left_target = 0;
    g_motor_right_target = 0;

    s_motor_left_applied = Motor_RampToward(s_motor_left_applied,
                                            0,
                                            &s_motor_left_last_ramp_tick);
    s_motor_right_applied = Motor_RampToward(s_motor_right_applied,
                                             0,
                                             &s_motor_right_last_ramp_tick);
    Motor_WriteOutputsFloat((float)s_motor_left_applied,
                            (float)s_motor_right_applied);
}

static void Robot_MotorControl_OpenLoopUpdate(uint8_t ps2_connected,
                                              uint8_t lx,
                                              uint8_t ly,
                                              uint8_t l1_pressed)
{
    int16_t linear;
    int16_t steering;
    int16_t left_target;
    int16_t right_target;
    int16_t outer_speed;
    int16_t inner_speed;
    int16_t turn_reduction;

    if ((ps2_connected == 0U) || (l1_pressed == 0U))
    {
        Motor_OpenLoopStopRamp();
        return;
    }

    {
        uint8_t dpad = (uint8_t)(g_ps2_dpad_mask & PS2_DPAD_ALL_MASK);

        if (dpad != 0U)
        {
            int16_t dpad_linear_pwm = (int16_t)(MOTOR_PWM_MAX_PERCENT / 2U);
            int16_t dpad_turn_pwm = (int16_t)(MOTOR_TURN_MAX_PERCENT / 2U);

            switch (dpad)
            {
                case PS2_DPAD_UP_MASK:
                    left_target = dpad_linear_pwm;
                    right_target = dpad_linear_pwm;
                    break;
                case PS2_DPAD_DOWN_MASK:
                    left_target = (int16_t)(-dpad_linear_pwm);
                    right_target = (int16_t)(-dpad_linear_pwm);
                    break;
                case PS2_DPAD_RIGHT_MASK:
                    left_target = dpad_turn_pwm;
                    right_target = (int16_t)(-dpad_turn_pwm);
                    break;
                case PS2_DPAD_LEFT_MASK:
                    left_target = (int16_t)(-dpad_turn_pwm);
                    right_target = dpad_turn_pwm;
                    break;
                default:
                    /* Multiple D-pad buttons pressed simultaneously -> safe stop */
                    left_target = 0;
                    right_target = 0;
                    break;
            }

            g_motor_left_target = left_target;
            g_motor_right_target = right_target;
            s_motor_left_applied = Motor_RampToward(s_motor_left_applied,
                                                    left_target,
                                                    &s_motor_left_last_ramp_tick);
            s_motor_right_applied = Motor_RampToward(s_motor_right_applied,
                                                     right_target,
                                                     &s_motor_right_last_ramp_tick);
            Motor_WriteOutputsFloat((float)s_motor_left_applied,
                                    (float)s_motor_right_applied);
            return;
        }
    }

    linear = Joystick_ToRange(ly,
                              JOYSTICK_Y_INVERT,
                              (int16_t)MOTOR_PWM_MAX_PERCENT);
    steering = Joystick_ToRange(lx,
                                JOYSTICK_X_INVERT,
                                (int16_t)MOTOR_TURN_MAX_PERCENT);

    if ((linear != 0) && (steering != 0))
    {
        int16_t linear_magnitude = Motor_Abs16(linear);
        int16_t steering_magnitude = Motor_Abs16(steering);

        outer_speed = (int16_t)MOTOR_DIAGONAL_MIN_PERCENT +
            (int16_t)(((linear_magnitude *
                        (MOTOR_DIAGONAL_MAX_PERCENT - MOTOR_DIAGONAL_MIN_PERCENT)) +
                       (MOTOR_PWM_MAX_PERCENT - 1U)) / MOTOR_PWM_MAX_PERCENT);
        turn_reduction = (int16_t)(((steering_magnitude *
                                     (MOTOR_DIAGONAL_MAX_PERCENT - MOTOR_DIAGONAL_MIN_PERCENT)) +
                                    (MOTOR_TURN_MAX_PERCENT - 1U)) / MOTOR_TURN_MAX_PERCENT);
        inner_speed = outer_speed - turn_reduction;
        if (inner_speed < (int16_t)MOTOR_DIAGONAL_MIN_PERCENT)
        {
            inner_speed = (int16_t)MOTOR_DIAGONAL_MIN_PERCENT;
        }

        if (linear > 0)
        {
            if (steering > 0)
            {
                left_target = outer_speed;
                right_target = inner_speed;
            }
            else
            {
                left_target = inner_speed;
                right_target = outer_speed;
            }
        }
        else
        {
            if (steering > 0)
            {
                left_target = (int16_t)(-outer_speed);
                right_target = (int16_t)(-inner_speed);
            }
            else
            {
                left_target = (int16_t)(-inner_speed);
                right_target = (int16_t)(-outer_speed);
            }
        }
    }
    else
    {
        left_target = linear + steering;
        right_target = linear - steering;
    }

    if (left_target > (int16_t)MOTOR_PWM_MAX_PERCENT)
    {
        left_target = (int16_t)MOTOR_PWM_MAX_PERCENT;
    }
    else if (left_target < -(int16_t)MOTOR_PWM_MAX_PERCENT)
    {
        left_target = -(int16_t)MOTOR_PWM_MAX_PERCENT;
    }
    if (right_target > (int16_t)MOTOR_PWM_MAX_PERCENT)
    {
        right_target = (int16_t)MOTOR_PWM_MAX_PERCENT;
    }
    else if (right_target < -(int16_t)MOTOR_PWM_MAX_PERCENT)
    {
        right_target = -(int16_t)MOTOR_PWM_MAX_PERCENT;
    }

    g_motor_left_target = left_target;
    g_motor_right_target = right_target;
    s_motor_left_applied = Motor_RampToward(s_motor_left_applied,
                                            left_target,
                                            &s_motor_left_last_ramp_tick);
    s_motor_right_applied = Motor_RampToward(s_motor_right_applied,
                                             right_target,
                                             &s_motor_right_last_ramp_tick);
    Motor_WriteOutputsFloat((float)s_motor_left_applied,
                            (float)s_motor_right_applied);
}

static float Motor_ScaleStickToSpeed(float norm, float min_speed, float max_speed)
{
    float abs_norm = fabsf(norm);
    float curved;
    float mag;

    if (abs_norm <= 0.0f)
    {
        return 0.0f;
    }
    if (max_speed <= min_speed)
    {
        return (norm > 0.0f) ? max_speed : -max_speed;
    }
    /* Gentle exponential joystick curve for fine slow-speed control */
    curved = (0.45f * abs_norm) + (0.55f * abs_norm * abs_norm);
    mag = min_speed + (curved * (max_speed - min_speed));
    return (norm > 0.0f) ? mag : -mag;
}

static void Robot_ComputeVelocitySetpoints(uint8_t mode,
                                           uint8_t ps2_connected,
                                           uint8_t lx,
                                           uint8_t ly,
                                           uint8_t l1_pressed,
                                           float *out_left_m_s,
                                           float *out_right_m_s)
{
    float target_max = Motor_ClampF(g_pid_target_speed_m_s,
                                    0.0f,
                                    MOTOR_MAX_ALLOWED_SPEED_M_S);
    float creep_min = (target_max < MOTOR_MIN_CREEP_SPEED_M_S)
                    ? target_max
                    : MOTOR_MIN_CREEP_SPEED_M_S;

    if (mode == MOTOR_MODE_AUTO_FIXED_SPEED)
    {
        *out_left_m_s = target_max;
        *out_right_m_s = target_max;
        return;
    }

    if ((ps2_connected == 0U) || (l1_pressed == 0U))
    {
        *out_left_m_s = 0.0f;
        *out_right_m_s = 0.0f;
        return;
    }

    if (mode == MOTOR_MODE_PS2_FIXED_SPEED)
    {
        *out_left_m_s = target_max;
        *out_right_m_s = target_max;
        return;
    }

    /* Left D-pad override (requires L1 held): 4 cardinal directions at 1/2 joystick speed.
     * Pressing 2+ D-pad buttons simultaneously commands a safe stop (0 m/s). */
    {
        uint8_t dpad = (uint8_t)(g_ps2_dpad_mask & PS2_DPAD_ALL_MASK);

        if (dpad != 0U)
        {
            float dpad_linear = target_max * PS2_DPAD_SPEED_SCALE;
            float turn_max = 0.55f * target_max;
            float dpad_turn;

            if (turn_max > MOTOR_MAX_TURN_SPEED_M_S)
            {
                turn_max = MOTOR_MAX_TURN_SPEED_M_S;
            }
            dpad_turn = turn_max * PS2_DPAD_SPEED_SCALE;

            switch (dpad)
            {
                case PS2_DPAD_UP_MASK:
                    *out_left_m_s = dpad_linear;
                    *out_right_m_s = dpad_linear;
                    break;
                case PS2_DPAD_DOWN_MASK:
                    *out_left_m_s = -dpad_linear;
                    *out_right_m_s = -dpad_linear;
                    break;
                case PS2_DPAD_RIGHT_MASK:
                    *out_left_m_s = dpad_turn;
                    *out_right_m_s = -dpad_turn;
                    break;
                case PS2_DPAD_LEFT_MASK:
                    *out_left_m_s = -dpad_turn;
                    *out_right_m_s = dpad_turn;
                    break;
                default:
                    *out_left_m_s = 0.0f;
                    *out_right_m_s = 0.0f;
                    break;
            }
            return;
        }
    }

    /* MOTOR_MODE_PS2_PID: map joystick above creep threshold up to target_max (0.5 m/s)
     * so 6-step Hall BLDC wheels always operate with smooth torque at slow stick inputs. */
    {
        float norm_y = Joystick_ToNormalized(ly, JOYSTICK_Y_INVERT);
        float norm_x = Joystick_ToNormalized(lx, JOYSTICK_X_INVERT);

        /* Axis guards:
         * 1. Pushing straight forward/back ignores slight thumb tilt on LX.
         * 2. Pushing left/right to rotate in place ignores slight thumb tilt on LY
         *    (prevents accidental 0.08 m/s diagonal collapse when turning in place). */
        if ((fabsf(norm_y) > 0.25f) && (fabsf(norm_x) < JOYSTICK_STRAIGHT_X_GUARD_NORM))
        {
            norm_x = 0.0f;
        }
        else if ((fabsf(norm_x) > 0.25f) && (fabsf(norm_y) < JOYSTICK_INPLACE_Y_GUARD_NORM))
        {
            norm_y = 0.0f;
        }

        if ((norm_y != 0.0f) && (norm_x != 0.0f))
        {
            float diag_min = (target_max < MOTOR_MIN_DIAGONAL_SPEED_M_S)
                           ? target_max
                           : MOTOR_MIN_DIAGONAL_SPEED_M_S;
            float stick_mag = Motor_ClampF(sqrtf((norm_y * norm_y) + (norm_x * norm_x)),
                                           0.0f,
                                           1.0f);
            float outer_sp = fabsf(Motor_ScaleStickToSpeed(stick_mag, diag_min, target_max));
            float inner_sp = outer_sp * (1.0f - (0.65f * fabsf(norm_x)));
            float inner_floor = (outer_sp < MOTOR_MIN_INNER_TURN_SPEED_M_S)
                              ? outer_sp
                              : MOTOR_MIN_INNER_TURN_SPEED_M_S;

            if (inner_sp < inner_floor)
            {
                inner_sp = inner_floor;
            }

            if (norm_y > 0.0f)
            {
                if (norm_x > 0.0f) /* Forward-right */
                {
                    *out_left_m_s = outer_sp;
                    *out_right_m_s = inner_sp;
                }
                else /* Forward-left */
                {
                    *out_left_m_s = inner_sp;
                    *out_right_m_s = outer_sp;
                }
            }
            else
            {
                if (norm_x > 0.0f) /* Reverse-right */
                {
                    *out_left_m_s = -outer_sp;
                    *out_right_m_s = -inner_sp;
                }
                else /* Reverse-left */
                {
                    *out_left_m_s = -inner_sp;
                    *out_right_m_s = -outer_sp;
                }
            }
        }
        else if (norm_y != 0.0f)
        {
            /* Straight forward / reverse from +/-0.08 m/s up to +/-1.00 m/s. */
            float linear_sp = Motor_ScaleStickToSpeed(norm_y, creep_min, target_max);
            *out_left_m_s = linear_sp;
            *out_right_m_s = linear_sp;
        }
        else if (norm_x != 0.0f)
        {
            /* Strong in-place rotation (+/-0.24 m/s up to +/-0.50 m/s) to overcome caster friction. */
            float turn_max = 0.55f * target_max;
            float turn_min;
            float turn_sp;

            if (turn_max > MOTOR_MAX_TURN_SPEED_M_S)
            {
                turn_max = MOTOR_MAX_TURN_SPEED_M_S;
            }
            if (turn_max < MOTOR_MIN_TURN_SPEED_M_S)
            {
                turn_max = (target_max < MOTOR_MIN_TURN_SPEED_M_S)
                         ? target_max
                         : MOTOR_MIN_TURN_SPEED_M_S;
            }
            turn_min = (turn_max < MOTOR_MIN_TURN_SPEED_M_S)
                     ? turn_max
                     : MOTOR_MIN_TURN_SPEED_M_S;
            turn_sp = Motor_ScaleStickToSpeed(norm_x, turn_min, turn_max);
            *out_left_m_s = turn_sp;
            *out_right_m_s = -turn_sp;
        }
        else
        {
            *out_left_m_s = 0.0f;
            *out_right_m_s = 0.0f;
        }
    }
}

/**
  * @brief 3rd PID Loop: Master-Slave Synchronization (Left Wheel = Master -> Right Wheel = Slave)
  *        Leaves Left Wheel completely undisturbed while computing PWM % trim for Right Wheel
  *        so Right Wheel strictly follows Left Wheel's speed and cumulative encoder distance.
  */
static float MasterSlavePID_Update(MasterSlavePID_State_t *ms,
                                   float base_left_sp_m_s,
                                   float base_right_sp_m_s,
                                   float left_ramped_sp_m_s,
                                   float dt_s)
{
    uint8_t is_turning = (fabsf(base_left_sp_m_s - base_right_sp_m_s) >= 0.005f);
    uint8_t straight_moving =
        (!is_turning) &&
        ((fabsf(base_left_sp_m_s) >= 0.01f) || (fabsf(left_ramped_sp_m_s) >= 0.01f));
    float ref_dir_sp = (fabsf(left_ramped_sp_m_s) >= 0.01f)
                     ? left_ramped_sp_m_s
                     : base_left_sp_m_s;
    int8_t dir_sign = (ref_dir_sp >= 0.0f) ? 1 : -1;

    if ((straight_moving == 0U) ||
        (dt_s <= 0.0f) ||
        (g_encoder_left_counts_per_revolution <= 0.0f) ||
        (g_encoder_right_counts_per_revolution <= 0.0f) ||
        (g_encoder_left_wheel_circumference_mm <= 0.0f) ||
        (g_encoder_right_wheel_circumference_mm <= 0.0f))
    {
        MasterSlavePID_Reset(ms);
        return 0.0f;
    }

    if ((ms->active == 0U) || (s_sync_direction_sign != dir_sign))
    {
        ms->active = 1U;
        ms->integral = 0.0f;
        ms->prev_error_m_s = 0.0f;
        ms->d_filtered = 0.0f;
        ms->last_output_percent = 0.0f;
        s_sync_direction_sign = dir_sign;
        s_sync_left_origin_count = g_encoder_left_count;
        s_sync_right_origin_count = g_encoder_right_count;
        s_sync_pos_offset_m = 0.0f;
    }

    {
        float d_left_m =
            ((float)(g_encoder_left_count - s_sync_left_origin_count) *
             g_encoder_left_wheel_circumference_mm) /
            (1000.0f * g_encoder_left_counts_per_revolution);
        float d_right_m =
            ((float)(g_encoder_right_count - s_sync_right_origin_count) *
             g_encoder_right_wheel_circumference_mm) /
            (1000.0f * g_encoder_right_counts_per_revolution);
        float raw_diff_m = d_left_m - d_right_m;
        float pos_err_m;
        float speed_err_m_s;
        float raw_deriv;
        float kp = (g_pid_ms_kp < 0.0f) ? 0.0f : g_pid_ms_kp;
        float ki = (g_pid_ms_ki < 0.0f) ? 0.0f : g_pid_ms_ki;
        float kd = (g_pid_ms_kd < 0.0f) ? 0.0f : g_pid_ms_kd;
        float kpos = (g_pid_sync_kp_pos < 0.0f) ? 0.0f : g_pid_sync_kp_pos;
        float p_term;
        float pos_term;
        float d_term;
        float right_prev_pwm = s_pid_right_state.last_output_percent;
        uint8_t right_sat_high = (right_prev_pwm >= ((float)PID_PWM_MAX_PERCENT - 0.5f));
        uint8_t right_sat_low = (right_prev_pwm <= (-(float)PID_PWM_MAX_PERCENT + 0.5f));
        float trim_out;

        /* Sliding position window prevents excessive stored catch-up if a wheel was blocked. */
        if ((raw_diff_m - s_sync_pos_offset_m) > PID_SYNC_MAX_POS_WINDOW_M)
        {
            s_sync_pos_offset_m = raw_diff_m - PID_SYNC_MAX_POS_WINDOW_M;
        }
        else if ((raw_diff_m - s_sync_pos_offset_m) < -PID_SYNC_MAX_POS_WINDOW_M)
        {
            s_sync_pos_offset_m = raw_diff_m + PID_SYNC_MAX_POS_WINDOW_M;
        }
        pos_err_m = raw_diff_m - s_sync_pos_offset_m;

        /* Master (Left) minus Slave (Right) speed error */
        speed_err_m_s = g_encoder_left_speed_m_s - g_encoder_right_speed_m_s;

        p_term = kp * speed_err_m_s;
        pos_term = kpos * pos_err_m;

        raw_deriv = (speed_err_m_s - ms->prev_error_m_s) / dt_s;
        ms->prev_error_m_s = speed_err_m_s;
        ms->d_filtered += PID_MS_DERIVATIVE_LPF_ALPHA * (raw_deriv - ms->d_filtered);
        d_term = kd * ms->d_filtered;

        if (!((right_sat_high && (speed_err_m_s > 0.0f)) ||
              (right_sat_low && (speed_err_m_s < 0.0f))))
        {
            ms->integral = Motor_ClampF(ms->integral + (ki * speed_err_m_s * dt_s),
                                        -PID_MS_MAX_TRIM_PERCENT,
                                        PID_MS_MAX_TRIM_PERCENT);
        }

        trim_out = Motor_ClampF(p_term + ms->integral + pos_term + d_term,
                                -PID_MS_MAX_TRIM_PERCENT,
                                PID_MS_MAX_TRIM_PERCENT);

        ms->last_output_percent = trim_out;
        g_pid_ms_error_m_s = speed_err_m_s;
        g_pid_ms_integral = ms->integral;
        g_pid_ms_output_percent = trim_out;
        g_pid_sync_pos_error_m = pos_err_m;
        return trim_out;
    }
}

void Robot_RosCmdVel_Set(float linear_x_m_s, float angular_z_rad_s)
{
    if (!isfinite(linear_x_m_s) || !isfinite(angular_z_rad_s))
    {
        return;
    }

    linear_x_m_s = Motor_ClampF(linear_x_m_s,
                                -MOTOR_MAX_ALLOWED_SPEED_M_S,
                                MOTOR_MAX_ALLOWED_SPEED_M_S);
    angular_z_rad_s = Motor_ClampF(angular_z_rad_s, -6.0f, 6.0f);

    taskENTER_CRITICAL();
    s_ros_cmd_linear_x = linear_x_m_s;
    s_ros_cmd_angular_z = angular_z_rad_s;
    s_ros_cmd_last_tick_ms = HAL_GetTick();
    s_ros_cmd_valid = 1U;
    g_ros_cmd_linear_x_m_s = linear_x_m_s;
    g_ros_cmd_angular_z_rad_s = angular_z_rad_s;
    taskEXIT_CRITICAL();
}

void Robot_RosCmdVel_Clear(void)
{
    taskENTER_CRITICAL();
    s_ros_cmd_linear_x = 0.0f;
    s_ros_cmd_angular_z = 0.0f;
    s_ros_cmd_valid = 0U;
    g_ros_cmd_linear_x_m_s = 0.0f;
    g_ros_cmd_angular_z_rad_s = 0.0f;
    g_ros_cmd_active = 0U;
    taskEXIT_CRITICAL();
}

void Robot_MotorControl_Update(uint8_t ps2_connected,
                               uint8_t lx,
                               uint8_t ly,
                               uint8_t l1_pressed)
{
    uint32_t now = HAL_GetTick();
    uint32_t dt_ms = (uint32_t)(now - s_last_pid_update_tick);
    uint8_t mode = g_motor_control_mode;
    float dt_s;
    float left_sp_m_s = 0.0f;
    float right_sp_m_s = 0.0f;
    float slave_sync_trim_percent = 0.0f;
    float left_slew_up;
    float right_slew_up;
    float slew_down_eff = PID_PWM_MAX_SLEW_DOWN_PER_STEP;
    float ramp_up_eff = g_pid_ramp_up_time_s;
    float ramp_down_eff = g_pid_ramp_down_time_s;
    uint8_t use_ros_ramp = 0U;
    float left_pwm_percent;
    float right_pwm_percent;

    /* Pre-scheduler boot initialization call: force immediate safe stop. */
    if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED)
    {
        s_last_pid_update_tick = now;
        s_motor_left_applied = 0;
        s_motor_right_applied = 0;
        g_motor_left_target = 0;
        g_motor_right_target = 0;
        g_pid_left_setpoint_m_s = 0.0f;
        g_pid_right_setpoint_m_s = 0.0f;
        g_ros_cmd_active = 0U;
        s_last_cmd_source_ros = 0U;
        WheelPID_Reset(&s_pid_left_state, 0.0f);
        WheelPID_Reset(&s_pid_right_state, 0.0f);
        MasterSlavePID_Reset(&s_ms_pid_state);
        Motor_WriteOutputsFloat(0.0f, 0.0f);
        return;
    }

    s_last_pid_update_tick = now;

    if (mode == MOTOR_MODE_PS2_OPEN_LOOP)
    {
        g_ros_cmd_active = 0U;
        s_last_cmd_source_ros = 0U;
        WheelPID_Reset(&s_pid_left_state, g_encoder_left_speed_m_s);
        WheelPID_Reset(&s_pid_right_state, g_encoder_right_speed_m_s);
        MasterSlavePID_Reset(&s_ms_pid_state);
        g_pid_left_setpoint_m_s = 0.0f;
        g_pid_right_setpoint_m_s = 0.0f;
        g_pid_left_ramped_setpoint_m_s = 0.0f;
        g_pid_right_ramped_setpoint_m_s = 0.0f;
        g_pid_left_error_m_s = 0.0f;
        g_pid_right_error_m_s = 0.0f;
        g_pid_left_integral = 0.0f;
        g_pid_right_integral = 0.0f;
        Robot_MotorControl_OpenLoopUpdate(ps2_connected, lx, ly, l1_pressed);
        return;
    }

    if ((dt_ms == 0U) || (dt_ms > 200U))
    {
        dt_s = (float)MOTOR_CONTROL_PERIOD_MS * 0.001f;
    }
    else
    {
        dt_s = (float)dt_ms * 0.001f;
    }

    /* Priority:
     * 1. PS2 connected + L1 held -> immediate manual override (keeps 2.0s/1.0s PS2 ramp).
     * 2. Otherwise, in MOTOR_MODE_PS2_PID, accept fresh /cmd_vel (<= 500 ms) with fast ROS ramp.
     * 3. Other modes (PS2_FIXED_SPEED, AUTO_FIXED_SPEED) keep existing behavior. */
    if ((mode == MOTOR_MODE_PS2_PID) && !((ps2_connected != 0U) && (l1_pressed != 0U)))
    {
        float ros_v = 0.0f;
        float ros_w = 0.0f;
        uint8_t ros_fresh = 0U;

        taskENTER_CRITICAL();
        if ((s_ros_cmd_valid != 0U) &&
            ((uint32_t)(now - s_ros_cmd_last_tick_ms) <= ROS_CMD_VEL_TIMEOUT_MS))
        {
            ros_v = s_ros_cmd_linear_x;
            ros_w = s_ros_cmd_angular_z;
            ros_fresh = 1U;
        }
        taskEXIT_CRITICAL();

        if (ros_fresh != 0U)
        {
            float target_max = Motor_ClampF(g_pid_target_speed_m_s,
                                            0.0f,
                                            MOTOR_MAX_ALLOWED_SPEED_M_S);
            float wheel_sep = (g_robot_wheel_separation_m > 0.05f)
                            ? g_robot_wheel_separation_m
                            : ROBOT_DEFAULT_WHEEL_SEPARATION_M;
            float max_abs;

            /* ROS REP-103 differential drive inverse kinematics (+angular.z = CCW left) */
            left_sp_m_s = ros_v - (0.5f * ros_w * wheel_sep);
            right_sp_m_s = ros_v + (0.5f * ros_w * wheel_sep);

            /* Preserve turn curvature if either wheel exceeds target_max */
            max_abs = fmaxf(fabsf(left_sp_m_s), fabsf(right_sp_m_s));
            if ((max_abs > target_max) && (max_abs > 1e-6f))
            {
                float scale = target_max / max_abs;
                left_sp_m_s *= scale;
                right_sp_m_s *= scale;
            }

            g_ros_cmd_active = 1U;
            s_last_cmd_source_ros = 1U;
            use_ros_ramp = 1U;
        }
        else
        {
            left_sp_m_s = 0.0f;
            right_sp_m_s = 0.0f;
            g_ros_cmd_active = 0U;
            if (s_last_cmd_source_ros != 0U)
            {
                use_ros_ramp = 1U;
                if ((fabsf(s_pid_left_state.ramped_setpoint_m_s) < MOTOR_STOP_SETPOINT_EPS_M_S) &&
                    (fabsf(s_pid_right_state.ramped_setpoint_m_s) < MOTOR_STOP_SETPOINT_EPS_M_S) &&
                    (fabsf(s_pid_left_state.last_output_percent) < 0.1f) &&
                    (fabsf(s_pid_right_state.last_output_percent) < 0.1f))
                {
                    s_last_cmd_source_ros = 0U;
                }
            }
        }
    }
    else
    {
        g_ros_cmd_active = 0U;
        s_last_cmd_source_ros = 0U;
        Robot_ComputeVelocitySetpoints(mode,
                                       ps2_connected,
                                       lx,
                                       ly,
                                       l1_pressed,
                                       &left_sp_m_s,
                                       &right_sp_m_s);
    }

    g_pid_left_setpoint_m_s = left_sp_m_s;
    g_pid_right_setpoint_m_s = right_sp_m_s;

    {
        uint8_t is_inplace_turn = ((left_sp_m_s * right_sp_m_s) < -0.0001f) ? 1U : 0U;
        float kp_left_eff = g_pid_kp_left;
        float ki_left_eff = g_pid_ki_left;
        float kp_right_eff = g_pid_kp_right;
        float ki_right_eff = g_pid_ki_right;
        float db_left_eff = g_pid_deadband_left;
        float db_right_eff = g_pid_deadband_right;
        float stiction_eff = g_pid_stiction_boost_percent;

        left_slew_up = Motor_ClampF(g_pid_pwm_slew_up_per_step, 0.20f, 10.0f);
        right_slew_up = PID_PWM_RIGHT_SLEW_UP_PER_STEP;

        if (use_ros_ramp != 0U)
        {
            ramp_up_eff = g_ros_ramp_up_time_s;
            ramp_down_eff = g_ros_ramp_down_time_s;
            slew_down_eff = ROS_CMD_PWM_SLEW_DOWN_PER_STEP;
            left_slew_up = fmaxf(left_slew_up, ROS_CMD_PWM_SLEW_UP_PER_STEP);
            right_slew_up = fmaxf(right_slew_up, ROS_CMD_PWM_SLEW_UP_PER_STEP);
        }

        if (is_inplace_turn != 0U)
        {
            kp_left_eff *= PID_TURN_KP_MULTIPLIER;
            ki_left_eff *= PID_TURN_KI_MULTIPLIER;
            kp_right_eff *= PID_TURN_KP_MULTIPLIER;
            ki_right_eff *= PID_TURN_KI_MULTIPLIER;
            db_left_eff += PID_TURN_EXTRA_DEADBAND_PWM;
            db_right_eff += PID_TURN_EXTRA_DEADBAND_PWM;
            stiction_eff += PID_TURN_STICTION_BOOST_PWM;
            if (use_ros_ramp == 0U)
            {
                left_slew_up = PID_TURN_PWM_SLEW_UP_PER_STEP;
                right_slew_up = PID_TURN_PWM_SLEW_UP_PER_STEP;
            }
        }

        /* 1. Master Wheel (Left): linear ramp-up / ramp-down velocity PID */
        left_pwm_percent = WheelPID_Update(&s_pid_left_state,
                                           left_sp_m_s,
                                           g_encoder_left_speed_m_s,
                                           kp_left_eff,
                                           ki_left_eff,
                                           g_pid_kd_left,
                                           g_pid_kf_left,
                                           db_left_eff,
                                           stiction_eff,
                                           0.0f,
                                           left_slew_up,
                                           slew_down_eff,
                                           ramp_up_eff,
                                           ramp_down_eff,
                                           g_encoder_left_counts_per_revolution,
                                           g_encoder_left_wheel_circumference_mm,
                                           dt_s,
                                           &g_pid_left_ramped_setpoint_m_s,
                                           &g_pid_left_error_m_s,
                                           &g_pid_left_integral);

        /* 2. 3rd PID Loop (Left = Master -> Right = Slave): forces Right wheel to match Left */
        slave_sync_trim_percent = MasterSlavePID_Update(&s_ms_pid_state,
                                                        left_sp_m_s,
                                                        right_sp_m_s,
                                                        g_pid_left_ramped_setpoint_m_s,
                                                        dt_s);

        /* Symmetric speed-magnitude coupling during in-place turn so both wheels pivot evenly */
        if (is_inplace_turn != 0U)
        {
            float right_turn_sign = (right_sp_m_s >= 0.0f) ? 1.0f : -1.0f;
            float turn_mag_err =
                fabsf(g_encoder_left_speed_m_s) - fabsf(g_encoder_right_speed_m_s);

            slave_sync_trim_percent =
                Motor_ClampF(right_turn_sign * 14.0f * turn_mag_err, -20.0f, 20.0f);
        }

        /* 3. Slave Wheel (Right): linear ramp base PID + Master-Slave PID PWM trim */
        right_pwm_percent = WheelPID_Update(&s_pid_right_state,
                                            right_sp_m_s,
                                            g_encoder_right_speed_m_s,
                                            kp_right_eff,
                                            ki_right_eff,
                                            g_pid_kd_right,
                                            g_pid_kf_right,
                                            db_right_eff,
                                            stiction_eff,
                                            slave_sync_trim_percent,
                                            right_slew_up,
                                            slew_down_eff,
                                            ramp_up_eff,
                                            ramp_down_eff,
                                            g_encoder_right_counts_per_revolution,
                                            g_encoder_right_wheel_circumference_mm,
                                            dt_s,
                                            &g_pid_right_ramped_setpoint_m_s,
                                            &g_pid_right_error_m_s,
                                            &g_pid_right_integral);
    }

    /* Keep open-loop ramp state synchronized for bumpless mode transitions. */
    s_motor_left_applied = Motor_RoundFloatToI16(left_pwm_percent);
    s_motor_right_applied = Motor_RoundFloatToI16(right_pwm_percent);
    if (g_pid_target_speed_m_s > 0.01f)
    {
        g_motor_left_target = Motor_RoundFloatToI16(
            (left_sp_m_s / g_pid_target_speed_m_s) * (float)MOTOR_PWM_MAX_PERCENT);
        g_motor_right_target = Motor_RoundFloatToI16(
            (right_sp_m_s / g_pid_target_speed_m_s) * (float)MOTOR_PWM_MAX_PERCENT);
    }
    else
    {
        g_motor_left_target = 0;
        g_motor_right_target = 0;
    }

    Motor_WriteOutputsFloat(left_pwm_percent, right_pwm_percent);
}

/**
  * @brief Deterministic 50 Hz (20 ms) Encoder Velocity & Two-Wheel PID Task
  */
void StartMotorControlTask(void const *argument)
{
    (void)argument;

    s_last_pid_update_tick = HAL_GetTick();

    for (;;)
    {
        uint32_t loop_start = HAL_GetTick();
        uint32_t elapsed;

        /* 1. Compute fresh M/T linear velocity feedback (m/s) for both wheels */
        Encoder_UpdateTelemetry();

        /* 2. Run two-wheel PID velocity controller using latest PS2 state */
        Robot_MotorControl_Update(g_ps2_connected,
                                  g_ps2_lx,
                                  g_ps2_ly,
                                  g_ps2_l1_pressed);

        elapsed = (uint32_t)(HAL_GetTick() - loop_start);
        osDelay((elapsed < MOTOR_CONTROL_PERIOD_MS)
                ? (MOTOR_CONTROL_PERIOD_MS - elapsed)
                : 1U);
    }
}

/**
  * @brief PS2 Controller Task
  *
  * Nhiem vu:
  * - Khoi tao PS2
  * - Doc joystick trai X/Y
  * - Doc nut L1
  * - Cap nhat trang thai ket noi
  *
  * Chu ky doc: 10 ms
  */
void StartPS2Task(void const *argument)
{
    uint8_t lx = PS2_AXIS_CENTER;
    uint8_t ly = PS2_AXIS_CENTER;
    uint8_t l1 = 0U;

    uint8_t valid_frames = 0U;
    uint16_t invalid_frames = 0U;

    (void)argument;

    /* ==========================================
     * 1. INITIALIZE PS2
     * ========================================== */

    for (;;)
    {
        if (PS2_Init() != 0U)
        {
            break;
        }

        g_ps2_connected = 0U;
        g_ps2_lx = PS2_AXIS_CENTER;
        g_ps2_ly = PS2_AXIS_CENTER;
        g_ps2_l1_pressed = 0U;
        g_ps2_dpad_mask = 0U;

        osDelay(500U);
    }

    /* ==========================================
     * 2. READ PS2 CONTINUOUSLY
     * ========================================== */

    for (;;)
    {
        if (PS2_ReadState(&lx, &ly, &l1) != 0U)
        {
            /* Valid frame */
            invalid_frames = 0U;

            if (valid_frames < PS2_VALID_FRAMES_TO_CONNECT)
            {
                valid_frames++;
            }

            if (valid_frames >= PS2_VALID_FRAMES_TO_CONNECT)
            {
                g_ps2_connected = 1U;
                g_ps2_lx = lx;
                g_ps2_ly = ly;
                g_ps2_l1_pressed = l1;
                g_ps2_dpad_mask = PS2_GetDpadMask();
            }
            else
            {
                /* Wait for 3 consecutive valid frames */
                g_ps2_connected = 0U;
                g_ps2_lx = PS2_AXIS_CENTER;
                g_ps2_ly = PS2_AXIS_CENTER;
                g_ps2_l1_pressed = 0U;
                g_ps2_dpad_mask = 0U;
            }
        }
        else
        {
            /* Invalid frame: clear connected state so motor task stops safely */
            valid_frames = 0U;

            g_ps2_connected = 0U;
            g_ps2_lx = PS2_AXIS_CENTER;
            g_ps2_ly = PS2_AXIS_CENTER;
            g_ps2_l1_pressed = 0U;
            g_ps2_dpad_mask = 0U;

            if (invalid_frames < PS2_RECONFIGURE_AFTER_INVALID)
            {
                invalid_frames++;
            }

            /* Reconfigure after 1 second of continuous errors */
            if (invalid_frames >= PS2_RECONFIGURE_AFTER_INVALID)
            {
                PS2_ReconfigureAnalog();
                invalid_frames = 0U;
            }
        }

        osDelay(PS2_TASK_PERIOD_MS);
    }
}

/* USER CODE END Application */
