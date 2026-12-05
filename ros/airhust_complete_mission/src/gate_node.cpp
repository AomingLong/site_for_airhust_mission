#include "gate_node.h"

int main(int argc, char** argv)
{
  //初始化节点
  ros::init(argc, argv, "gate_node");
  ros::NodeHandle nh;          //话题用
  ros::NodeHandle pnh("~");    //读参数用

  //初始化发布器
  setpoint_pub  = nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 100);
  gate_done_pub = nh.advertise<std_msgs::Empty>("/gate_done", 1, true);  // latch 防止状态机漏收

  //初始化订阅器（话题名和其他节点保持一致）
  ros::Subscriber phase_sub = nh.subscribe<std_msgs::Int32>("/mission_phase", 1, phaseCb);
  ros::Subscriber cloud_sub = nh.subscribe<sensor_msgs::PointCloud2>("/cloud_registered", 1, cloudCb);
  ros::Subscriber odom_sub  = nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 10, odomCb);

  //读参数（覆盖 .h 里的默认值）
  pnh.param<float>("home_x", g_home_x, -9.5f);
  pnh.param<float>("home_y", g_home_y, -4.0f);
  //从gate.yaml读穿门穿环参数
  pnh.param<float>("door_y_min", door_y_min, -3.1f);
  pnh.param<float>("door_y_max", door_y_max,  0.1f);
  pnh.param<float>("ring_x_min", ring_x_min, -1.0f);
  pnh.param<float>("ring_x_max", ring_x_max,  1.5f);
  pnh.param<float>("ring_y_min", ring_y_min, -5.3f);
  pnh.param<float>("ring_y_max", ring_y_max, -3.7f);

  //内部状态变量
  int  door_idx       = 0;      // 当前穿第几扇门：0=门1, 1=门2
  bool door_done_sent = false;  // GATE_DOOR 的 /gate_done 只发一次
  bool ring_done_sent = false;  // GATE_RING 的 /gate_done 只发一次

  ros::Rate rate(20.0);

  //主循环
  while (ros::ok())
  {
    ros::spinOnce();   //回调,更新g_phase/g_cloud/g_odom

    bool my_turn = (g_phase == 3 && !door_done_sent) ||
                   (g_phase == 4 && !ring_done_sent);
    bool sent = false;   //本轮是否已经发过setpoint

    if (my_turn && g_have_cloud && g_have_odom)
    {
      //GATE_DOOR
      if (g_phase == 3)
      {
        //场景里近门 x∈[-1,0]、远门 x=2.0，飞机朝 +x 飞先遇近门。
        //door_idx==0 必须先飞近门，否则会直接飞过近门撞墙。
        if (door_idx == 0)  //门1 = 近门 x∈[-1,0]
        { 
          door_x_min = -1.5f; door_x_max = 0.5f; 
        }
        else  //门2 = 远门 x=2.0
        {
          door_x_min =  1.5f; door_x_max = 2.5f;
        }

        float cx = 0, cy = 0;
        if (detectDoor(cx, cy))
        {
          //目标点要落在门"后面"一点(cx+0.8)，否则飞到门中心就悬停，
          //永远越不过下面 cx+0.3 的穿过判定线。
          flyTo(cx + 0.8f, cy, 1.2f);
          sent = true;

          // 穿过判定：g_odom 是 local，cx 是 world，比较前要减 home
          float cur_x = g_odom.pose.pose.position.x;
          if (cur_x > (cx - g_home_x) + 0.3f)
          {
            door_idx++;
            ROS_INFO("穿过门 %d，切换下一扇", door_idx);
            if (door_idx >= 2)
            {
              gate_done_pub.publish(std_msgs::Empty());
              door_done_sent = true;
              ROS_INFO("GATE_DOOR 完成");
            }
          }
        }
        else
        {
          //没检测到门时不能悬停：飞近了点云里门墙点才够。
          //保持当前 y/z，只朝 +x 推进一点点，让 detectDoor 下一轮能接管。
          float cur_x = g_odom.pose.pose.position.x;
          float cur_y = g_odom.pose.pose.position.y;
          float cur_z = g_odom.pose.pose.position.z;
          flyTo(cur_x + g_home_x + 0.3f, cur_y + g_home_y, cur_z);
          sent = true;
        }
      }

      //GATE_RING
      else if (g_phase == 4)
      {
        float cx = 0, cy = 0, cz = 0;
        if (detectRing(cx, cy, cz))
        {
          //同样飞到环后方一点，才能越过 cx+0.3 判定线
          flyTo(cx + 0.8f, cy, cz);
          sent = true;

          float cur_x = g_odom.pose.pose.position.x;
          if (cur_x > (cx - g_home_x) + 0.3f)
          {
            gate_done_pub.publish(std_msgs::Empty());
            ring_done_sent = true;
            ROS_INFO("GATE_RING 完成");
          }
        }
        else
        {
          //检测失败时绝不能保持当前 y 闷头 +x 推进：
          //避障结束时 y 常被挤到 -3 附近（门墙那条带），直推会撞门墙。
          //改为强制把 y 拉回环带中心，x 推进到环口，飞近了点云够了 detectRing 会接管。
          float cur_x_world = g_odom.pose.pose.position.x + g_home_x;
          float ring_cy = (ring_y_min + ring_y_max) * 0.5f;   // -4.5，环带中心
          float target_x;
          if (cur_x_world < ring_x_min)
            target_x = ring_x_min + 0.3f;   // 还没进 ROI：推进到环口
          else
            target_x = cur_x_world + 0.3f;  // 已进 ROI：继续往前找环
          flyTo(target_x, ring_cy, 1.2f);   // 关键：y 强制回到环带
          sent = true;
        }
      }

      // 我的阶段内若本轮没检测到目标，发悬停 setpoint 保活，防止飞控失联
      if (!sent)
      {
        float x = g_odom.pose.pose.position.x;
        float y = g_odom.pose.pose.position.y;
        float z = g_odom.pose.pose.position.z;
        flyTo(x + g_home_x, y + g_home_y, z);   // local 转回 world 再交给 flyTo
      }
    }

    rate.sleep();
  }
  return 0;
}
