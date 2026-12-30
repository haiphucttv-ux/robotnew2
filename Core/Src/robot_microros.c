#include "robot_microros.h"

volatile uint8_t g_microros_connected = 0U;
volatile uint8_t g_microros_time_synced = 0U;
volatile uint32_t g_microros_odom_pub_count = 0U;
volatile uint32_t g_microros_cmd_vel_rx_count = 0U;

#ifdef ROBOT_MICROROS
#include "cmsis_os.h"
#include "debug.h"
#include "lwip/sockets.h"
#include "main.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <rcl/error_handling.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rcutils/allocator.h>
#include <rmw_microros/rmw_microros.h>
#include <rmw_microros/time_sync.h>
#include <uxr/client/transport.h>

#ifndef ROBOT_MICROROS_AGENT_IP
#define ROBOT_MICROROS_AGENT_IP "192.168.4.100"
#endif

#ifndef ROBOT_MICROROS_AGENT_PORT
#define ROBOT_MICROROS_AGENT_PORT 8888
#endif

#define ODOM_PUBLISH_PERIOD_MS       20U     /* 50 Hz */
#define AGENT_PING_PERIOD_MS         2000U   /* 0.5 Hz liveness check */
#define TIME_SYNC_PERIOD_MS          10000U  /* Re-sync clock every 10 s */
#define AGENT_PING_MAX_MISSES        2U
#define EXECUTOR_SPIN_TIMEOUT_MS     5U
#define RECONNECT_RETRY_DELAY_MS     1000U

extern void *microros_allocate(size_t size, void *state);
extern void microros_deallocate(void *pointer, void *state);
extern void *microros_reallocate(void *pointer, size_t size, void *state);
extern void *microros_zero_allocate(size_t count, size_t size, void *state);

static int s_agent_socket = -1;
static int s_last_rx_timeout_ms = -1;

static nav_msgs__msg__Odometry s_odom_msg;
static geometry_msgs__msg__Twist s_cmd_vel_msg;
static char s_odom_frame_id[] = "odom";
static char s_odom_child_frame_id[] = "base_link";

static bool Udp_Close(struct uxrCustomTransport *transport)
{
    (void)transport;
    if (s_agent_socket >= 0)
    {
        lwip_close(s_agent_socket);
        s_agent_socket = -1;
    }
    s_last_rx_timeout_ms = -1;
    return true;
}

static bool Udp_Open(struct uxrCustomTransport *transport)
{
    const struct sockaddr_in agent = {
        .sin_family = AF_INET,
        .sin_port = lwip_htons(ROBOT_MICROROS_AGENT_PORT),
        .sin_addr.s_addr = ipaddr_addr((const char *)transport->args)
    };

    s_agent_socket = lwip_socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s_agent_socket < 0)
    {
        return false;
    }

    s_last_rx_timeout_ms = -1;

    if (lwip_connect(s_agent_socket, (const struct sockaddr *)&agent, sizeof(agent)) < 0)
    {
        Udp_Close(transport);
        return false;
    }
    return true;
}

static size_t Udp_Write(struct uxrCustomTransport *transport,
                        const uint8_t *buffer, size_t length, uint8_t *error)
{
    (void)transport;
    int result = lwip_send(s_agent_socket, buffer, length, 0);
    *error = (result < 0) ? 1U : 0U;
    return (result > 0) ? (size_t)result : 0U;
}

static size_t Udp_Read(struct uxrCustomTransport *transport,
                       uint8_t *buffer, size_t length, int timeout, uint8_t *error)
{
    (void)transport;
    *error = 0U;
    if (timeout <= 0)
    {
        int result = lwip_recv(s_agent_socket, buffer, length, MSG_DONTWAIT);
        return (result > 0) ? (size_t)result : 0U;
    }

    if (timeout != s_last_rx_timeout_ms)
    {
        struct timeval receive_timeout = {
            .tv_sec = timeout / 1000,
            .tv_usec = (timeout % 1000) * 1000
        };
        if (lwip_setsockopt(s_agent_socket, SOL_SOCKET, SO_RCVTIMEO,
                            &receive_timeout, sizeof(receive_timeout)) < 0)
        {
            *error = 1U;
            return 0U;
        }
        s_last_rx_timeout_ms = timeout;
    }

    int result = lwip_recv(s_agent_socket, buffer, length, 0);
    return (result > 0) ? (size_t)result : 0U;
}

static void Odom_InitStaticMessage(nav_msgs__msg__Odometry *msg)
{
    memset(msg, 0, sizeof(*msg));

    /* Static string buffers: do NOT call nav_msgs__msg__Odometry__fini on this struct. */
    msg->header.frame_id.data = s_odom_frame_id;
    msg->header.frame_id.size = sizeof(s_odom_frame_id) - 1U;
    msg->header.frame_id.capacity = sizeof(s_odom_frame_id);

    msg->child_frame_id.data = s_odom_child_frame_id;
    msg->child_frame_id.size = sizeof(s_odom_child_frame_id) - 1U;
    msg->child_frame_id.capacity = sizeof(s_odom_child_frame_id);

    /* Non-zero diagonal covariance for ekf_filter_node (fuses x, y, yaw, vx, vyaw) */
    msg->pose.covariance[0] = 0.02;    /* x */
    msg->pose.covariance[7] = 0.02;    /* y */
    msg->pose.covariance[14] = 1.0e6;  /* z (unused in 2D) */
    msg->pose.covariance[21] = 1.0e6;  /* roll (unused in 2D) */
    msg->pose.covariance[28] = 1.0e6;  /* pitch (unused in 2D) */
    msg->pose.covariance[35] = 0.05;   /* yaw */

    msg->twist.covariance[0] = 0.02;   /* vx */
    msg->twist.covariance[7] = 1.0e6;  /* vy (unused in diff-drive) */
    msg->twist.covariance[14] = 1.0e6; /* vz */
    msg->twist.covariance[21] = 1.0e6; /* vroll */
    msg->twist.covariance[28] = 1.0e6; /* vpitch */
    msg->twist.covariance[35] = 0.05;  /* vyaw */

    msg->pose.pose.orientation.w = 1.0;
}

static void Odom_FillAndStamp(nav_msgs__msg__Odometry *msg, const Robot_Odometry_t *snap)
{
    int64_t time_ns;
    double half_yaw;

    if (rmw_uros_epoch_synchronized())
    {
        time_ns = rmw_uros_epoch_nanos();
        g_microros_time_synced = 1U;
    }
    else
    {
        time_ns = (int64_t)HAL_GetTick() * 1000000LL;
        g_microros_time_synced = 0U;
    }

    msg->header.stamp.sec = (int32_t)(time_ns / 1000000000LL);
    msg->header.stamp.nanosec = (uint32_t)(time_ns % 1000000000LL);

    msg->pose.pose.position.x = snap->x_m;
    msg->pose.pose.position.y = snap->y_m;
    msg->pose.pose.position.z = 0.0;

    half_yaw = 0.5 * snap->yaw_rad;
    msg->pose.pose.orientation.x = 0.0;
    msg->pose.pose.orientation.y = 0.0;
    msg->pose.pose.orientation.z = sin(half_yaw);
    msg->pose.pose.orientation.w = cos(half_yaw);

    msg->twist.twist.linear.x = (double)snap->vx_m_s;
    msg->twist.twist.linear.y = 0.0;
    msg->twist.twist.linear.z = 0.0;
    msg->twist.twist.angular.x = 0.0;
    msg->twist.twist.angular.y = 0.0;
    msg->twist.twist.angular.z = (double)snap->vyaw_rad_s;
}

static void CmdVel_Callback(const void *msg_in)
{
    const geometry_msgs__msg__Twist *msg = (const geometry_msgs__msg__Twist *)msg_in;
    if (msg == NULL)
    {
        return;
    }

    if (isfinite(msg->linear.x) && isfinite(msg->angular.z))
    {
        Robot_RosCmdVel_Set((float)msg->linear.x, (float)msg->angular.z);
        ++g_microros_cmd_vel_rx_count;
    }
}

static void Run_MicroRosSession(void)
{
    rcl_allocator_t allocator = rcl_get_default_allocator();
    rclc_support_t support = {0};
    rcl_node_t node = rcl_get_zero_initialized_node();
    rcl_publisher_t odom_pub = rcl_get_zero_initialized_publisher();
    rcl_subscription_t cmd_vel_sub = rcl_get_zero_initialized_subscription();
    rclc_executor_t executor = rclc_executor_get_zero_initialized_executor();

    bool node_inited = false;
    bool pub_inited = false;
    bool sub_inited = false;
    bool exec_inited = false;

    if (rclc_support_init(&support, 0, NULL, &allocator) != RCL_RET_OK)
    {
        Udp_Close(NULL);
        return;
    }

    /* Initial clock synchronization with Ubuntu Agent (best-effort up to 3 tries) */
    g_microros_time_synced = 0U;
    for (uint8_t i = 0U; i < 3U; ++i)
    {
        if (rmw_uros_sync_session(1000) == RMW_RET_OK)
        {
            g_microros_time_synced = rmw_uros_epoch_synchronized() ? 1U : 0U;
            if (g_microros_time_synced != 0U)
            {
                break;
            }
        }
    }

    if (rclc_node_init_default(&node, "stm32_odom_node", "", &support) == RCL_RET_OK)
    {
        node_inited = true;

        if (rclc_publisher_init_best_effort(
                &odom_pub,
                &node,
                ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
                "/odomfromSTM32") == RCL_RET_OK)
        {
            pub_inited = true;
        }

        if (rclc_subscription_init_best_effort(
                &cmd_vel_sub,
                &node,
                ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
                "/cmd_vel") == RCL_RET_OK)
        {
            sub_inited = true;
        }

        if (pub_inited && sub_inited &&
            (rclc_executor_init(&executor, &support.context, 1U, &allocator) == RCL_RET_OK) &&
            (rclc_executor_add_subscription(
                &executor, &cmd_vel_sub, &s_cmd_vel_msg,
                &CmdVel_Callback, ON_NEW_DATA) == RCL_RET_OK))
        {
            exec_inited = true;
            g_microros_connected = 1U;

            uint32_t last_odom_tick = HAL_GetTick();
            uint32_t last_ping_tick = last_odom_tick;
            uint32_t last_sync_tick = last_odom_tick;
            uint8_t ping_misses = 0U;

            for (;;)
            {
                uint32_t now = HAL_GetTick();

                (void)rclc_executor_spin_some(&executor, RCL_MS_TO_NS(EXECUTOR_SPIN_TIMEOUT_MS));

                now = HAL_GetTick();
                if ((uint32_t)(now - last_odom_tick) >= ODOM_PUBLISH_PERIOD_MS)
                {
                    Robot_Odometry_t snap;
                    last_odom_tick = now;
                    Robot_Odometry_GetSnapshot(&snap);
                    Odom_FillAndStamp(&s_odom_msg, &snap);

                    if (rcl_publish(&odom_pub, &s_odom_msg, NULL) != RCL_RET_OK)
                    {
                        break;
                    }
                    ++g_microros_odom_pub_count;
                }

                if ((uint32_t)(now - last_ping_tick) >= AGENT_PING_PERIOD_MS)
                {
                    last_ping_tick = now;
                    if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK)
                    {
                        ping_misses = 0U;
                    }
                    else
                    {
                        ++ping_misses;
                        if (ping_misses >= AGENT_PING_MAX_MISSES)
                        {
                            break;
                        }
                    }
                }

                if ((uint32_t)(now - last_sync_tick) >= TIME_SYNC_PERIOD_MS)
                {
                    last_sync_tick = now;
                    (void)rmw_uros_sync_session(100);
                    g_microros_time_synced = rmw_uros_epoch_synchronized() ? 1U : 0U;
                }

                osDelay(2U);
            }
        }
    }

    /* Fail-safe stop immediately on session loss / teardown */
    Robot_RosCmdVel_Clear();
    g_microros_connected = 0U;
    g_microros_time_synced = 0U;

    rmw_uros_set_context_entity_destroy_session_timeout(
        rcl_context_get_rmw_context(&support.context), 0);

    if (exec_inited)
    {
        (void)rclc_executor_fini(&executor);
    }
    if (sub_inited)
    {
        rcl_ret_t rc = rcl_subscription_fini(&cmd_vel_sub, &node);
        (void)rc;
    }
    if (pub_inited)
    {
        rcl_ret_t rc = rcl_publisher_fini(&odom_pub, &node);
        (void)rc;
    }
    if (node_inited)
    {
        rcl_ret_t rc = rcl_node_fini(&node);
        (void)rc;
    }
    (void)rclc_support_fini(&support);
    Udp_Close(NULL);
}

void Robot_MicroRosTask(void const *argument)
{
    (void)argument;
    static char agent_ip[] = ROBOT_MICROROS_AGENT_IP;

    Odom_InitStaticMessage(&s_odom_msg);
    memset(&s_cmd_vel_msg, 0, sizeof(s_cmd_vel_msg));

    rcutils_allocator_t allocator = rcutils_get_zero_initialized_allocator();
    allocator.allocate = microros_allocate;
    allocator.deallocate = microros_deallocate;
    allocator.reallocate = microros_reallocate;
    allocator.zero_allocate = microros_zero_allocate;

    if (!rcutils_set_default_allocator(&allocator) ||
        rmw_uros_set_custom_transport(false, agent_ip,
            Udp_Open, Udp_Close, Udp_Write, Udp_Read) != RMW_RET_OK)
    {
        (void)osThreadTerminate(osThreadGetId());
        return;
    }

    for (;;)
    {
        if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK)
        {
            Run_MicroRosSession();
        }
        else
        {
            Robot_RosCmdVel_Clear();
            g_microros_connected = 0U;
            g_microros_time_synced = 0U;
        }

        rcl_reset_error();
        osDelay(RECONNECT_RETRY_DELAY_MS);
    }
}
#endif
