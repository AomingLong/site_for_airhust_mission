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
  ros::Subscriber ring_sub  = nh.subscribe<geometry_msgs::Point>("/mission/ring_pos", 1, ringPosCb);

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
  bool ring_aligned   = false;  // 环真值模式下：是否已在环前对准 y/z
  ros::Time ring_enter_time;    // 进入 GATE_RING 的时刻
  bool ring_enter_set = false;

  ros::Rate rate(20.0);

  //主循环
  while (ros::ok())
  {
    ros::spinOnce();   //回调,更新g_phase/g_cloud/g_odom

    if (g_phase == 4 && !ring_enter_set)
    {
      ring_enter_time = ros::Time::now();
      ring_enter_set = true;
    }
    else if (g_phase != 4)
    {
      ring_enter_set = false;
    }

    bool my_turn = (g_phase == 3 && !door_done_sent) ||
                   (g_phase == 4 && !ring_done_sent);
    bool sent = false;   //本轮是否已经发过setpoint

    //注意：真值穿环模式不需要点云，不能用 g_have_cloud 当总开关，
    //否则点云一断（Livox 插件未加载）整个节点被跳过、飞机悬停不动。
    //点云检测只在门阶段/兜底分支内部才需要，那里各自判断。
    if (my_turn && g_have_odom)
    {
      //GATE_DOOR（门检测依赖点云，无点云时跳过本分支）
      if (g_phase == 3 && g_have_cloud)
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
        //首选：摆放脚本发的环真值坐标，确定性穿环，不依赖点云检测。
        //环是薄片框，Livox 常常只扫到一条边，包围盒中心算出来正好落在框上，
        //导致飞向环边撞住 / 绕开 / 判定线永远到不了 → phase 卡死在 4。
        if (g_have_ring)
        {
          float cur_x = g_odom.pose.pose.position.x;               // local
          float cur_y = g_odom.pose.pose.position.y;               // local
          float cur_z = g_odom.pose.pose.position.z;
          float ring_x_local = g_ring_x - g_home_x;                // 环心 local x
          float ring_y_local = g_ring_y - g_home_y;                // 环心 local y

          if (!ring_aligned)
          {
            //第一步：先把 y/z 对准环口（环内径 y≈1m、z≈0.75m），x 停在环前 0.8m。
            //避免从侧面斜穿时蹭到环框。
            float pre_x = ring_x_local - 0.8f;
            flyTo(g_ring_x - 0.8f, g_ring_y, g_ring_z);
            sent = true;
            if (fabs(cur_y - ring_y_local) < 0.15f &&
                fabs(cur_z - g_ring_z) < 0.15f &&
                fabs(cur_x - pre_x) < 0.2f)
            {
              ring_aligned = true;
              ROS_INFO("环口已对准，开始直线穿环 (环心 world %.2f,%.2f)", g_ring_x, g_ring_y);
            }
          }
          else
          {
            //第二步：沿直线穿过环心到环后 1.0m，越过判定线。
            flyTo(g_ring_x + 1.0f, g_ring_y, g_ring_z);
            sent = true;
            if (cur_x > ring_x_local + 0.3f)
            {
              gate_done_pub.publish(std_msgs::Empty());
              ring_done_sent = true;
              ROS_INFO("GATE_RING 完成");
            }
          }
        }
        else if (g_have_cloud)
        {
          //兜底：真值话题没收到、且有点云时，退回点云检测（原逻辑）。
          float cx = 0, cy = 0, cz = 0;
          if (detectRing(cx, cy, cz))
          {
            flyTo(cx + 0.8f, cy, cz);
            sent = true;
            float cur_x = g_odom.pose.pose.position.x;
            if (cur_x > (cx - g_home_x) + 0.3f)
            {
              gate_done_pub.publish(std_msgs::Empty());
              ring_done_sent = true;
              ROS_INFO("GATE_RING 完成（点云检测）");
            }
          }
          else
          {
            float cur_x_world = g_odom.pose.pose.position.x + g_home_x;
            float ring_cy = (ring_y_min + ring_y_max) * 0.5f;
            // 固定出口点，不能用 cur_x_world + 0.3 一直追，否则永远差 0.3m 到不了。
            float pass_x = ring_x_max + 1.0f;
            flyTo(pass_x, ring_cy, 1.2f);
            sent = true;
            if (cur_x_world > ring_x_max + 0.7f)
            {
              gate_done_pub.publish(std_msgs::Empty());
              ring_done_sent = true;
              ROS_INFO("GATE_RING 完成（点云兜底盲穿）");
            }
          }
        }
        else
        {
          // 环真值和点云都没有时不能停在 phase=4 死等。
          // 场景环带在 y∈[-5.3,-3.7]，中心线 y=-4.5 是安全通道；
          // 等 3s 确认 latch 真值确实没来后，沿中心线穿过并推进阶段。
          if ((ros::Time::now() - ring_enter_time).toSec() > 3.0)
          {
            float cur_x_world = g_odom.pose.pose.position.x + g_home_x;
            flyTo(2.5f, -4.5f, 1.2f);
            sent = true;
            ROS_WARN_THROTTLE(2.0, "环真值/点云均缺失，按场景中心线盲穿");
            if (cur_x_world > 2.2f)
            {
              gate_done_pub.publish(std_msgs::Empty());
              ring_done_sent = true;
              ROS_INFO("GATE_RING 完成（无传感兜底）");
            }
          }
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
