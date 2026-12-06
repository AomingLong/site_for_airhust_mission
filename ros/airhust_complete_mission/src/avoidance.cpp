// ============================================================================
//  避障节点（5 关 · 对接队里的状态机）
//
//  职责：
//    - 不负责起飞（状态机做 arm / OFFBOARD / 爬升）
//    - 不负责降落（视觉组负责）
//    - 只做一件事：/mission_phase 变成 2（AVOID）之后，
//      安全穿过柱子区，然后发一次 /avoid_done
//
//  依赖说明：
//    本文件是自包含的，不依赖老教程的 template.h。
//    需要的只有 ROS / mavros_msgs / nav_msgs / tf / PCL（由 avoidance.h 引入）。
//
//  坐标系：
//    /cloud_registered      是 Gazebo 世界系（ENU）
//    /mavros/local_position 是 mavros 本体系（原点在起飞点）
//    5 关起飞点在 world (-9.5, -4)，所以两者相差 (+9.5, +4)，
//    用参数 frame_offset_x / frame_offset_y 传入，不要写死。
// ============================================================================

#include <ros/ros.h>

#include <nav_msgs/Odometry.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/State.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Empty.h>
#include <std_msgs/Int32.h>
#include <tf/transform_datatypes.h>

#include <iomanip>
#include <iostream>
#include <locale>

using namespace std;

// ---------------------------------------------------------------------------
//  基础量（原来由 template.h 提供，这里自己定义，避免多余依赖）
// ---------------------------------------------------------------------------
mavros_msgs::State          current_state;
mavros_msgs::PositionTarget setpoint_raw;

nav_msgs::Odometry local_pos;
double             yaw = 0.0;
tf::Quaternion     quat;

void state_cb(const mavros_msgs::State::ConstPtr& msg)
{
    current_state = *msg;
}

void local_pos_cb(const nav_msgs::Odometry::ConstPtr& msg)
{
    local_pos = *msg;
    tf::quaternionMsgToTF(msg->pose.pose.orientation, quat);
    double roll, pitch;
    tf::Matrix3x3(quat).getRPY(roll, pitch, yaw);
}

// ---------------------------------------------------------------------------
//  规划器（必须在 local_pos / yaw 之后引入）
// ---------------------------------------------------------------------------
#include <avoidance.h>

// ---------------------------------------------------------------------------
//  与状态机对接
// ---------------------------------------------------------------------------
int       g_phase     = -1;      // 当前阶段（-1 = 还没收到）
bool      g_done_sent = false;   // 是否已发过完成信号
ros::Time g_enter_avoid;         // 进入避障阶段的时刻

void phase_cb(const std_msgs::Int32::ConstPtr& msg)
{
    g_phase = msg->data;
}

// ---------------------------------------------------------------------------
//  可调参数
// ---------------------------------------------------------------------------
float target_x      = 7.5f;
float target_y      = 0.0f;
float finish_x      = 6.9f;      // mavros 系 x 超过这个值算"穿过去了"
float avoid_timeout = 60.0f;     // 超过这么久还没过去，强制上报

void print_param()
{
    cout << "================ 避障节点 ================" << endl;
    cout << "target        : (" << target_x << ", " << target_y << ")" << endl;
    cout << "finish_x      : " << finish_x << "  (mavros 系)" << endl;
    cout << "vel_sp_max    : " << vel_sp_max << " m/s" << endl;
    cout << "blind_forward : " << blind_forward_speed << " m/s" << endl;
    cout << "inflation_r   : " << inflation_radius << " m" << endl;
    cout << "self_filter_r : " << self_filter_radius << " m" << endl;
    cout << "frame_offset  : (" << frame_offset_x << ", " << frame_offset_y << ")" << endl;
    cout << "==========================================" << endl;
}

void print_status()
{
    static ros::Time last(0);
    if ((ros::Time::now() - last).toSec() < 1.0) return;
    last = ros::Time::now();

    cout << "[STATUS] phase=" << g_phase
         << "  pos(" << fixed << setprecision(2)
         << local_pos.pose.pose.position.x << ", "
         << local_pos.pose.pose.position.y << ", "
         << local_pos.pose.pose.position.z << ")"
         << "  dmin=" << distance_c << "m"
         << "  pts=" << points_used
         << "  path=" << path_cells
         << "  cmd=(" << vel_sp_ENU[0] << ", " << vel_sp_ENU[1] << ")" << endl;
}

// ---------------------------------------------------------------------------
int main(int argc, char **argv)
{
    setlocale(LC_ALL, "");

    ros::init(argc, argv, "avoidance");
    ros::NodeHandle nh;

    // ---------------- 订阅 ----------------
    ros::Subscriber state_sub =
        nh.subscribe<mavros_msgs::State>("mavros/state", 10, state_cb);
    ros::Subscriber local_pos_sub =
        nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 10, local_pos_cb);
    ros::Subscriber cloud_sub =
        nh.subscribe<sensor_msgs::PointCloud2>("/cloud_registered", 1, cloud_cb);
    ros::Subscriber phase_sub =
        nh.subscribe<std_msgs::Int32>("/mission_phase", 1, phase_cb);

    // ---------------- 发布 ----------------
    ros::Publisher setpoint_pub =
        nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 100);
    ros::Publisher done_pub =
        nh.advertise<std_msgs::Empty>("/avoid_done", 1, true);

    ros::Rate rate(20.0);

    // ---------------- 参数 ----------------
    nh.param<float>("target_x",      target_x,      7.5f);
    nh.param<float>("target_y",      target_y,      0.0f);
    nh.param<float>("finish_x",      finish_x,      6.9f);
    nh.param<float>("avoid_timeout", avoid_timeout, 60.0f);

    nh.param<float>("vel_sp_max",             vel_sp_max,             0.50f);
    nh.param<float>("blind_forward_speed",   blind_forward_speed,    0.35f);
    nh.param<float>("inflation_radius",       inflation_radius,       0.25f);
    nh.param<float>("self_filter_radius",     self_filter_radius,     0.30f);
    nh.param<float>("comfort_dist",           comfort_dist,           0.55f);
    nh.param<float>("lookahead_dist",         lookahead_dist,         0.45f);
    nh.param<float>("replan_period",          replan_period,          0.20f);
    nh.param<float>("z_below",                z_below,                0.90f);
    nh.param<float>("z_above",                z_above,                1.50f);
    nh.param<float>("max_obstacle_range",     max_obstacle_range,     8.0f);
    nh.param<float>("watchdog_cloud_timeout", watchdog_cloud_timeout, 0.60f);
    nh.param<float>("watchdog_min_dist",      watchdog_min_dist,      0.30f);
    nh.param<float>("frame_offset_x",         frame_offset_x,         9.5f);
    nh.param<float>("frame_offset_y",         frame_offset_y,         4.0f);

    print_param();
    ROS_INFO("等待状态机切到避障阶段 (phase==2)...");

    // ---------------- 等状态机把我们切到避障 ----------------
    while (ros::ok() && g_phase != 2)
    {
        print_status();
        ros::spinOnce();
        rate.sleep();
    }
    if (!ros::ok()) return 0;

    ROS_INFO("进入避障阶段，开始飞行");
    g_enter_avoid = ros::Time::now();

    // 进来时的高度，全程保持（不自己控高，跟着状态机走）
    const float hold_z = local_pos.pose.pose.position.z;

    // ---------------- 避障主循环 ----------------
    while (ros::ok())
    {
        // 阶段被切走了，说明别人接手了，立刻停手
        if (g_phase != 2)
        {
            ROS_WARN("阶段已切到 %d，避障节点停止发指令", g_phase);
            break;
        }

        avoidance_plan(target_x, target_y);

        // 水平用速度控制，高度用位置控制（避障规划器算的是速度）。
        // MAVLink POSITION_TARGET_TYPEMASK 位定义（置 1 = 忽略该字段）：
        //   bit0 IGNORE_PX=1, bit1 IGNORE_PY=2, bit2 IGNORE_PZ=4,
        //   bit3 IGNORE_VX=8, bit4 IGNORE_VY=16, bit5 IGNORE_VZ=32,
        //   bit9 FORCE=512, bit10 IGNORE_YAW=1024, bit11 IGNORE_YAW_RATE=2048
        // 必须：忽略位置 x/y（置 1/2），保留速度 x/y（不置 8/16），
        //       保留高度位置 z（不置 4），忽略速度 z（置 32）。
        // 用符号名写，避免再把位号记错。
        setpoint_raw.type_mask =
            mavros_msgs::PositionTarget::IGNORE_PX |
            mavros_msgs::PositionTarget::IGNORE_PY |
            mavros_msgs::PositionTarget::IGNORE_VZ |
            mavros_msgs::PositionTarget::IGNORE_AFX |
            mavros_msgs::PositionTarget::IGNORE_AFY |
            mavros_msgs::PositionTarget::IGNORE_AFZ |
            mavros_msgs::PositionTarget::IGNORE_YAW |
            mavros_msgs::PositionTarget::IGNORE_YAW_RATE;
        setpoint_raw.coordinate_frame = 1;
        setpoint_raw.position.x = local_pos.pose.pose.position.x;
        setpoint_raw.position.y = local_pos.pose.pose.position.y;
        setpoint_raw.position.z = hold_z;
        setpoint_raw.velocity.x = vel_sp_ENU[0];
        setpoint_raw.velocity.y = vel_sp_ENU[1];
        setpoint_raw.velocity.z = 0.0f;
        setpoint_pub.publish(setpoint_raw);

        // ---------------- 完成判定 ----------------
        const bool crossed = (local_pos.pose.pose.position.x > finish_x);
        const bool timeout = (ros::Time::now() - g_enter_avoid).toSec() > avoid_timeout;

        if ((crossed || timeout) && !g_done_sent)
        {
            g_done_sent = true;
            if (timeout)
                ROS_WARN("避障超时 (%.1fs)，强制上报完成", avoid_timeout);
            else
                ROS_INFO("已穿过柱子区 (x=%.2f > %.2f)", local_pos.pose.pose.position.x, finish_x);

            done_pub.publish(std_msgs::Empty());
            ROS_INFO("已发送 /avoid_done");

            // 关键：不能立刻退出。消息还在 TCP 缓冲里，进程一关就丢了。
            // 这里多转 1 秒，让消息真正送达。
            const ros::Time t0 = ros::Time::now();
            while (ros::ok() && (ros::Time::now() - t0).toSec() < 1.0)
            {
                ros::spinOnce();
                rate.sleep();
            }
            break;
        }

        print_status();
        ros::spinOnce();
        rate.sleep();
    }

    ROS_INFO("避障节点退出");
    return 0;
}
