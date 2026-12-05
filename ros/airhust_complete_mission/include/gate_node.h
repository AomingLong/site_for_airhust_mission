#pragma once
//gate_door and gate_ring node
//phase == 3 => gate_door,phase == 4 => gate_ring,each send /gate_done once

#include<ros/ros.h>
#include<std_msgs/Int32.h>  //  /mission_phase
#include<std_msgs/Empty.h>  //  /gate_done
#include <sensor_msgs/PointCloud2.h>
#include <mavros_msgs/PositionTarget.h>
#include <nav_msgs/Odometry.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <cmath>
#include <vector>

ros::Publisher  setpoint_pub;
ros::Publisher  gate_done_pub;

//state
int g_phase = 0;  //current phase
bool g_have_cloud = false;  //received pointclouds or not
bool g_have_odom = false;   //received odometry or not

//数据缓存
pcl::PointCloud<pcl::PointXYZ>::Ptr g_cloud(new pcl::PointCloud<pcl::PointXYZ>);
nav_msgs::Odometry g_odom;   //current odometry

//可调参数（从 yaml 读，给默认值）
//add prefix(gate_) to differ from avoidance
float gate_voxel_leaf = 0.05f;     // 体素滤波粒度
float gate_err_max    = 0.20f;     // 到达判定阈值
float gate_debug      = 0.0f;      // 调试开关
float gate_fly_speed  = 0.4f;      // 飞行速度

//callback
void phaseCb(const std_msgs::Int32::ConstPtr& msg) {
  g_phase = msg->data;
}

void cloudCb(const sensor_msgs::PointCloud2::ConstPtr& msg) {
  pcl::fromROSMsg(*msg, *g_cloud);
  g_have_cloud = true;
}

void odomCb(const nav_msgs::Odometry::ConstPtr& msg) {
  g_odom = *msg;
  g_have_odom = true;
}

//detection
bool detectDoor(float& cx, float& cy)
{
  //点云无效就退出
  if (!g_cloud || g_cloud->empty()){
    return false; 
  }

  pcl::PassThrough<pcl::PointXYZ> pass;//创建一个"按字段裁剪"的滤波器
  pass.setInputCloud(g_cloud);//全局点云
  pass.setFilterFieldName("z");//按z轴过滤
  pass.setFilterLimits(0.9, 1.5);//只保留 z 在 0.9~1.5 米的点（环所在的高度）
  pcl::PointCloud<pcl::PointXYZ>::Ptr c1(new pcl::PointCloud<pcl::PointXYZ>);//空云接结果
  pass.filter(*c1);//过滤，结果存进c1

  pass.setInputCloud(c1);
  pass.setFilterFieldName("x");
  pass.setFilterLimits(ring_x_min, ring_x_max);//只留x在环的x范围内的点
  pcl::PointCloud<pcl::PointXYZ>::Ptr c2(new pcl::PointCloud<pcl::PointXYZ>);
  pass.filter(*c2);

  pass.setInputCloud(c2);
  pass.setFilterFieldName("y");
  pass.setFilterLimits(ring_y_min, ring_y_max);
  pcl::PointCloud<pcl::PointXYZ>::Ptr roi(new pcl::PointCloud<pcl::PointXYZ>);//空云接结果(最终区域)
  pass.filter(*roi);

   pcl::VoxelGrid<pcl::PointXYZ> voxel;//体素网格降采样器
  voxel.setInputCloud(roi);
  voxel.setLeafSize(0.05, 0.05, 0.05);
  pcl::PointCloud<pcl::PointXYZ>::Ptr down(new pcl::PointCloud<pcl::PointXYZ>);
  voxel.filter(*down);

  pcl::KdTreeFLANN<pcl::PointXYZ>::Ptr tree(new pcl::KdTreeFLANN<pcl::PointXYZ>); //建Kd树
  tree->setInputCloud(down);//降采样后的点喂给树
  std::vector<pcl::PointIndices> clusters;// 容器装聚类结果（每簇是点的编号列表）
  
  pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec; //欧氏聚类
  ec.setClusterTolerance(0.15);
  ec.setMinClusterSize(20);
  ec.setMaxClusterSize(10000);
  ec.setSearchMethod(tree);
  ec.setInputCloud(down);
  ec.extract(clusters);//聚类结果存进clusters

  std::vector<Eigen::Vector3f> poles;//容器装门杆中心
  for (auto& c : clusters) {  //遍历每个簇
    pcl::PointCloud<pcl::PointXYZ>::Ptr cl(new pcl::PointCloud<pcl::PointXYZ>); // 建空云装这一簇的点
    pcl::extractIndices<pcl::PointXYZ> ex;        //创建"按索引提取"工具
    ex.setInputCloud(down);                       //从down里提
    ex.setIndices(boost::make_shared<std::vector<int>>(c.indices)); //提取这一簇的点的编号
    ex.filter(*cl);//执行，这簇的点存进cl
    pcl::PointXYZ mn, mx;                         // 声明包围盒的两个角
    pcl::getMinMax3D(*cl, min, max);
    float dx = max.x - min.x, dy = max.y - min.y, dz = max.z - min.z; //簇在三个方向的尺寸
    if (dz > 0.8 && dx < 0.3 && dy < 0.3) {  //判断:高&细=>竖直门杆
      poles.push_back(Eigen::Vector3f((mn.x+mx.x)/2, (mn.y+mx.y)/2, 0)); //杆中心
    }
  }

  if (poles.size() < 2) return false;             //不到两根杆(构不成一个门),退出
  float best = 1e9; int a = 0, b = 1;             //best记录最短距离,a&b记录是哪两根杆
  for (size_t i = 0; i < poles.size(); ++i)       //外层循环：第一根杆
    for (size_t j = i+1; j < poles.size(); ++j) { //内层循环：第二根杆（j 从 i+1 开始避免重复配对）
      float d = (poles[i] - poles[j]).norm();     //算这两根杆之间的距离
      if (d < best && d > 0.5) {                  //比当前最短还短，且距离大于 0.5m（排除碎簇）
        best = d; a = i; b = j;                   //更新最短距离和对应的两根杆
      }
    }
  cx = (poles[a].x() + poles[b].x()) * 0.5;       //门中心x
  cy = (poles[a].y() + poles[b].y()) * 0.5;       //门中心y
  return true;
}

bool detectRing(float& cx,float& cy,float& cz){
  if (!g_cloud || g_cloud->empty()){    //点云指针为空或是空云，直接失败退出
    return false;
  }

  pcl::PassThrough<pcl::PointXYZ> pass;//创建一个"按字段裁剪"的滤波器
  pass.setInputCloud(g_cloud);//全局点云
  pass.setFilterFieldName("z");//按z轴过滤
  pass.setFilterLimits(0.9, 1.5);//只保留 z 在 0.9~1.5 米的点（环所在的高度）
  pcl::PointCloud<pcl::PointXYZ>::Ptr c1(new pcl::PointCloud<pcl::PointXYZ>);//空云接结果
  pass.filter(*c1);//过滤，结果存进c1

  pass.setInputCloud(c1);
  pass.setFilterFieldName("x");
  pass.setFilterLimits(ring_x_min, ring_x_max);//只留x在环的x范围内的点
  pcl::PointCloud<pcl::PointXYZ>::Ptr c2(new pcl::PointCloud<pcl::PointXYZ>);
  pass.filter(*c2);

  pass.setInputCloud(c2);
  pass.setFilterFieldName("y");
  pass.setFilterLimits(ring_y_min, ring_y_max);
  pcl::PointCloud<pcl::PointXYZ>::Ptr roi(new pcl::PointCloud<pcl::PointXYZ>);//空云接结果(最终区域)
  pass.filter(*roi);

  if (roi->size() < 50) return false;//剩下不到 50 个点，认为没找到环

  pcl::VoxelGrid<pcl::PointXYZ> voxel;//体素网格降采样器
  voxel.setInputCloud(roi);
  voxel.setLeafSize(0.05, 0.05, 0.05);
  pcl::PointCloud<pcl::PointXYZ>::Ptr down(new pcl::PointCloud<pcl::PointXYZ>);
  voxel.filter(*down);

  pcl::PointXYZ min, max;//装最小/最大坐标
  pcl::getMinMax3D(*down, min, max);
  //环心坐标
  cx = (min.x + max.x) * 0.5;
  cy = (min.y + max.y) * 0.5;
  cz = (min.z + max.z) * 0.5;
  return true;
}

//flight
void flyTo(float x,float y,float z){
  mavros_msgs::PositionTarget sp;//空的位置控制消息,变量名sp
  sp.header.stamp = ros::Time::now();//打上当前时间戳，飞控靠它判断指令新不新
  sp.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;//声明坐标是 local
  // 设置忽略字段开关
  sp.type_mask = 
      mavros_msgs::PositionTarget::IGNORE_VX |
      mavros_msgs::PositionTarget::IGNORE_VY |
      mavros_msgs::PositionTarget::IGNORE_VZ |
      mavros_msgs::PositionTarget::IGNORE_AFX |
      mavros_msgs::PositionTarget::IGNORE_AFY |
      mavros_msgs::PositionTarget::IGNORE_AFZ |
      mavros_msgs::PositionTarget::IGNORE_YAW_RATE;
  sp.position.x = x - g_home_x;//目标x
  sp.position.y = y - g_home_y;//目标y
  sp.position.z = z;//目标z
  sp.yaw = 0.0; //机头朝+x
  setpoint_pub.publish(sp);//把这一帧指令发到/mavros/setpoint_raw/local
}
