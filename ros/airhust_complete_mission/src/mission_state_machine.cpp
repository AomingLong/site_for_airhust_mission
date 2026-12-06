#include <cmath>
#include <ros/ros.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <nav_msgs/Odometry.h>
#include <tf/transform_datatypes.h>
#include <std_msgs/Empty.h>
#include <std_msgs/Int32.h>
#include <clocale>
#include <iostream>

#define ALTITUDE 1.2f

//飞控状态
mavros_msgs::PositionTarget setpoint_raw;

mavros_msgs::State current_state;
void state_cb(const mavros_msgs::State::ConstPtr &msg)
{
  current_state = *msg;
}

//里程计
tf::Quaternion quat;
nav_msgs::Odometry local_pos;
double roll, pitch, yaw;
float init_position_x_take_off = 0;
float init_position_y_take_off = 0;
float init_position_z_take_off = 0;
float init_yaw_take_off = 0;
bool flag_init_position = false;

// 起飞原点
void local_pos_cb(const nav_msgs::Odometry::ConstPtr &msg)
{
  local_pos = *msg;
  tf::quaternionMsgToTF(local_pos.pose.pose.orientation, quat);
  tf::Matrix3x3(quat).getRPY(roll, pitch, yaw);
  if (flag_init_position == false && (local_pos.pose.pose.position.z != 0))
  {
    init_position_x_take_off = local_pos.pose.pose.position.x;
    init_position_y_take_off = local_pos.pose.pose.position.y;
    init_position_z_take_off = local_pos.pose.pose.position.z;
    init_yaw_take_off = yaw;
    flag_init_position = true;
  }
}

//起飞初始位置为平移原点的位置目标
float mission_pos_cruise_last_position_x = 0;
float mission_pos_cruise_last_position_y = 0;
bool mission_pos_cruise_flag = false;
bool mission_pos_cruise(float x, float y, float z, float target_yaw, float error_max)
{
  if (mission_pos_cruise_flag == false)
  {
    mission_pos_cruise_last_position_x = local_pos.pose.pose.position.x;
    mission_pos_cruise_last_position_y = local_pos.pose.pose.position.y;
    mission_pos_cruise_flag = true;
  }
  setpoint_raw.type_mask = /*1 + 2 + 4 */ +8 + 16 + 32 + 64 + 128 + 256 + 512 /*+ 1024 */ + 2048;
  setpoint_raw.coordinate_frame = 1;
  setpoint_raw.position.x = x + init_position_x_take_off;
  setpoint_raw.position.y = y + init_position_y_take_off;
  setpoint_raw.position.z = z + init_position_z_take_off;
  setpoint_raw.yaw = target_yaw;
  ROS_INFO("now (%.2f,%.2f,%.2f,%.2f) to ( %.2f, %.2f, %.2f, %.2f), init_pose(%.2f, %.2f, %.2f, %.2f)",
      local_pos.pose.pose.position.x, local_pos.pose.pose.position.y,
      local_pos.pose.pose.position.z, yaw * 180.0 / M_PI,
      x, y, z, target_yaw * 180.0 / M_PI,
      init_position_x_take_off, init_position_y_take_off,
      init_position_z_take_off, init_yaw_take_off * 180.0 / M_PI);
  if (fabs(local_pos.pose.pose.position.x - x - init_position_x_take_off) < error_max &&
      fabs(local_pos.pose.pose.position.y - y - init_position_y_take_off) < error_max &&
      fabs(local_pos.pose.pose.position.z - z - init_position_z_take_off) < error_max &&
      fabs(yaw - target_yaw) < 0.1)
  {
    ROS_INFO("到达目标点，巡航点任务完成");
    mission_pos_cruise_flag = false;
    return true;
  }
  return false;
}

//悬停
bool hover_started = false;
ros::Time hover_last_time;
float hover_x = 0;
float hover_y = 0;
float hover_z = 0;
float hover_yaw = 0;
bool hover(float time_duration)
{
  if (!hover_started)
  {
    hover_last_time = ros::Time::now();
    hover_started = true;
    hover_x = local_pos.pose.pose.position.x;
    hover_y = local_pos.pose.pose.position.y;
    hover_z = local_pos.pose.pose.position.z;
    hover_yaw = yaw;
  }
  ros::Duration elapsed = ros::Time::now() - hover_last_time;
  setpoint_raw.type_mask = /*1 + 2 + 4 */ +8 + 16 + 32 + 64 + 128 + 256 + 512 /*+ 1024 */ + 2048;
  setpoint_raw.coordinate_frame = 1;
  setpoint_raw.position.x = hover_x;
  setpoint_raw.position.y = hover_y;
  setpoint_raw.position.z = hover_z;
  setpoint_raw.yaw = hover_yaw;
  ROS_INFO("Hovering at (%.2f, %.2f, %.2f) for %.2f seconds",
           hover_x, hover_y, hover_z, elapsed.toSec());
  if (elapsed.toSec() >= time_duration) {
    hover_started = false;
    return true;
  }
  return false;
}

//阶段枚举
enum Phase{START = 0,TAKEOFF,AVOID,GATE_DOOR,GATE_RING,VISION,DONE} phase = START;

void avoidDone_callBack(const std_msgs::Empty::ConstPtr& msg){
  if(phase == AVOID){
    //任务书 4.3：穿门/穿环二选一即可得 60 分，二者是并列关系。
    //本方案只做穿环（环在起飞线正前方，避障后直飞可达），跳过穿门。
    //穿门+穿环需走跳关通道回到过渡区，属加分项，本方案不做。
    phase = GATE_RING;
  }
}

//三个完成回调
void gateDone_callBack(const std_msgs::Empty::ConstPtr& msg){
  if(phase == GATE_DOOR){
    phase = GATE_RING;
  }
  else if(phase == GATE_RING){
    phase = VISION;
  }
}

void visionDone_callBack(const std_msgs::Empty::ConstPtr& msg){
  if(phase == VISION){
    phase = DONE;
  }
}

float err_max = 0.2f;

// setpoint 保活：避障/穿环/视觉任一阶段节点停发超过 0.4s 时，
// 状态机补发一帧悬停点，防止 PX4 因收不到 OFFBOARD 指令触发
// "invalid setpoints / Failsafe: stop and wait"。
ros::Time last_setpoint_time(0);
void setpoint_echo_cb(const mavros_msgs::PositionTarget::ConstPtr& msg)
{
  (void)msg;
  last_setpoint_time = ros::Time::now();
}

int main(int argc, char **argv)
{
  setlocale(LC_ALL, "");

  ros::init(argc, argv, "mission_state_machine");
  ros::NodeHandle nh;

  ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("mavros/state", 10, state_cb);
  ros::Subscriber local_pos_sub = nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 10, local_pos_cb);

  ros::Publisher setpoint_pub = nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 100);

  //新增接线，固定写法
  ros::Publisher phase_pub = nh.advertise<std_msgs::Int32>("/mission_phase", 1, true);//latch
  ros::Subscriber avoid_done = nh.subscribe<std_msgs::Empty>("/avoid_done", 1, avoidDone_callBack);
  ros::Subscriber gate_done = nh.subscribe<std_msgs::Empty>("/gate_done", 1, gateDone_callBack);
  ros::Subscriber vision_done = nh.subscribe<std_msgs::Empty>("/vision_done", 1, visionDone_callBack);

  // 监听所有节点发出的 setpoint，用于保活兜底
  ros::Subscriber setpoint_echo =
      nh.subscribe<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 50, setpoint_echo_cb);

  ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
  ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");

  ros::Rate rate(20);                          //飞控心跳20Hz

  //参数开关
  ros::NodeHandle pnh("~");
  bool need_confirm = false;
  pnh.param<bool>("need_confirm",need_confirm,false);
  if(need_confirm){
    std::cout << "press 1 to go , else to quit." << std::endl;
    int choice = 0;
    std::cin >> choice;
    if(choice != 1){
      return 0;
    }
  }
  
  //起飞准备段
  while (ros::ok() && !current_state.connected)
  {
    ros::spinOnce();
    rate.sleep();
  }

  mavros_msgs::SetMode offb_set_mode;
  offb_set_mode.request.custom_mode = "OFFBOARD";
  mavros_msgs::CommandBool arm_cmd;
  arm_cmd.request.value = true;
  ros::Time last_request = ros::Time::now();
  ros::Time hover_arrive_time;
  bool hover_arrived = false;

  while (ros::ok())
  {
    if (current_state.mode != "OFFBOARD" && (ros::Time::now() - last_request > ros::Duration(3.0)))
    {
      if (set_mode_client.call(offb_set_mode) && offb_set_mode.response.mode_sent)
        ROS_INFO("Offboard enabled");
      last_request = ros::Time::now();
    }
    else
    {
      if (!current_state.armed && (ros::Time::now() - last_request > ros::Duration(3.0)))
      {
        if (arming_client.call(arm_cmd) && arm_cmd.response.success)
          ROS_INFO("Vehicle armed");
        last_request = ros::Time::now();
      }
    }

    //到达起飞高度后悬停3秒
    const float takeoff_target_z = ALTITUDE + init_position_z_take_off;
    if (fabs(local_pos.pose.pose.position.z - takeoff_target_z) < 0.2)
    {
      if(!hover_arrived){
        hover_arrived = true;
        hover_arrive_time = ros::Time::now();
        ROS_INFO("Reached the takeoff altitude,now hovering for 3 seconds.");
      }
      if(ros::Time::now() - hover_arrive_time > ros::Duration(3.0)){
        phase = AVOID;
        last_request = ros::Time::now();
        break;
      }
    }
    else{
      hover_arrived = false;//跌出高度带重新计时
    }

    mission_pos_cruise(0, 0, ALTITUDE, 0, err_max);

    //广播:处于起飞阶段
    std_msgs::Int32 takeoff_msg;
    takeoff_msg.data = static_cast<int>(TAKEOFF);
    phase_pub.publish(takeoff_msg);

    setpoint_pub.publish(setpoint_raw);   //照抄:每轮必须发,否则 OFFBOARD 被踢
    ros::spinOnce();
    rate.sleep();
  }
  
  //主循环
  while(ros::ok()){
    //广播:当前阶段
    std_msgs::Int32 msg;
    msg.data = static_cast<int>(phase);
    phase_pub.publish(msg);
    
    if(phase == DONE){
      ROS_INFO("Mission Complete!");
      break;
    }

    ros::spinOnce();

    // 阶段节点正常时每 20Hz 发 setpoint；这里只在超时后补一帧保活悬停点。
    if ((ros::Time::now() - last_setpoint_time).toSec() > 0.4)
    {
      mavros_msgs::PositionTarget sp;
      sp.header.stamp = ros::Time::now();
      sp.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
      sp.type_mask =
          mavros_msgs::PositionTarget::IGNORE_VX |
          mavros_msgs::PositionTarget::IGNORE_VY |
          mavros_msgs::PositionTarget::IGNORE_VZ |
          mavros_msgs::PositionTarget::IGNORE_AFX |
          mavros_msgs::PositionTarget::IGNORE_AFY |
          mavros_msgs::PositionTarget::IGNORE_AFZ |
          mavros_msgs::PositionTarget::IGNORE_YAW_RATE;
      sp.position.x = local_pos.pose.pose.position.x;
      sp.position.y = local_pos.pose.pose.position.y;
      sp.position.z = local_pos.pose.pose.position.z;
      sp.yaw = 0.0;
      setpoint_pub.publish(sp);
      last_setpoint_time = ros::Time::now();
      ROS_WARN_THROTTLE(2.0, "未收到阶段节点 setpoint，状态机发送保活悬停点");
    }

    rate.sleep();
  }
  
  return 0;
}
