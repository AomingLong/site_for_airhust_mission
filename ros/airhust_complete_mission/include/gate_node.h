#pragma once
//gate_door and gate_ring node
//phase == 3 => gate_door,phase == 4 => gate_ring,each send /gate_done once

#include<ros/ros.h>
#include<std_msgs/Int32.h>  //  /mission_phase
#include<std_msgs/Empty.h>  //  /gate_done
#include <sensor_msgs/PointCloud2.h>
#include <geometry_msgs/Point.h>
#include <mavros_msgs/PositionTarget.h>
#include <nav_msgs/Odometry.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/common/common.h>
#include <boost/make_shared.hpp>
#include <cmath>
#include <vector>
#include <algorithm>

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

//环真值坐标（world 系，由 mission_spawner 发布，latch）
float g_ring_x = 0.0f, g_ring_y = -4.5f, g_ring_z = 1.2f;
bool  g_have_ring = false;
void ringPosCb(const geometry_msgs::Point::ConstPtr& msg) {
  g_ring_x = msg->x;
  g_ring_y = msg->y;
  g_ring_z = msg->z;
  g_have_ring = true;
  ROS_INFO("收到环真值坐标 (%.2f, %.2f, %.2f)", g_ring_x, g_ring_y, g_ring_z);
}

//detection
float door_x_min = -1.1f;
float door_x_max = 2.1f;
float door_y_min = -3.1f;
float door_y_max =  0.1f; 
bool detectDoor(float& cx, float& cy)
{
  //点云无效就退出
  if (!g_cloud || g_cloud->empty()){
    return false; 
  }

  pcl::PassThrough<pcl::PointXYZ> pass;//创建一个"按字段裁剪"的滤波器
  pass.setInputCloud(g_cloud);//全局点云
  pass.setFilterFieldName("z");//按z轴过滤
  pass.setFilterLimits(0.2,2.5);//只保留 z 在0.2~2.5米的点（门所在的高度）
  pcl::PointCloud<pcl::PointXYZ>::Ptr c1(new pcl::PointCloud<pcl::PointXYZ>);//空云接结果
  pass.filter(*c1);//过滤，结果存进c1

  pass.setInputCloud(c1);
  pass.setFilterFieldName("x");
  pass.setFilterLimits(door_x_min, door_x_max);//只留x在门的x范围内的点
  pcl::PointCloud<pcl::PointXYZ>::Ptr c2(new pcl::PointCloud<pcl::PointXYZ>);
  pass.filter(*c2);

  pass.setInputCloud(c2);
  pass.setFilterFieldName("y");
  pass.setFilterLimits(door_y_min, door_y_max);
  pcl::PointCloud<pcl::PointXYZ>::Ptr roi(new pcl::PointCloud<pcl::PointXYZ>);//空云接结果(最终区域)
  pass.filter(*roi);

  //空 ROI 保护：ROI 里没有点就直接失败，避免后面 KdTree 报 empty input cloud
  if (roi->empty()) return false;

  pcl::VoxelGrid<pcl::PointXYZ> voxel;//体素网格降采样器
  voxel.setInputCloud(roi);
  voxel.setLeafSize(0.05, 0.05, 0.05);
  pcl::PointCloud<pcl::PointXYZ>::Ptr down(new pcl::PointCloud<pcl::PointXYZ>);
  voxel.filter(*down);

  if (down->empty()) return false;//降采样后为空也直接失败

  pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>); //建Kd树
  tree->setInputCloud(down);//降采样后的点喂给树
  std::vector<pcl::PointIndices> clusters;// 容器装聚类结果（每簇是点的编号列表）
  
  pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec; //欧氏聚类
  ec.setClusterTolerance(0.15);
  ec.setMinClusterSize(20);
  ec.setMaxClusterSize(10000);
  ec.setSearchMethod(tree);
  ec.setInputCloud(down);
  ec.extract(clusters);//聚类结果存进clusters

  std::vector<std::pair<float, float>> walls;
  for (auto& c : clusters) {
    pcl::PointCloud<pcl::PointXYZ>::Ptr cl(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::ExtractIndices<pcl::PointXYZ> ex;
    ex.setInputCloud(down);
    ex.setIndices(boost::make_shared<std::vector<int>>(c.indices));
    ex.filter(*cl);
    pcl::PointXYZ mn, mx;
    pcl::getMinMax3D(*cl, mn, mx);
    float dx = mx.x - mn.x, dz = mx.z - mn.z;
    if (dx < 0.35 && dz > 0.8) {
      walls.push_back(std::make_pair(mn.y, mx.y));
    }
  }

  //没找到任何墙段就失败：否则下面会算出 best_gap=3.2 的假门，飞过去撞墙
  if (walls.empty()) return false;

  std::sort(walls.begin(), walls.end());
  float cursor = door_y_min;
  float best_gap = 0.0f, gap_center = 0.0f;
  for (auto& w : walls) {
    if (w.first - cursor > best_gap) {
      best_gap = w.first - cursor;
      gap_center = (cursor + w.first) * 0.5f;
    }
    if (w.second > cursor) cursor = w.second;
  }
  if (door_y_max - cursor > best_gap) {
    best_gap = door_y_max - cursor;
    gap_center = (cursor + door_y_max) * 0.5f;
  }

  if (best_gap < 0.5f) return false;   // 空隙太窄，不是通道

  cx = (door_x_min + door_x_max) * 0.5f;
  cy = gap_center;
  return true;
}

float ring_x_min = -1.0f;
float ring_x_max = 1.5f;
float ring_y_min = -5.3f;
float ring_y_max = -3.7f;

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
float g_home_x = -9.5f, g_home_y = -4.0f;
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
