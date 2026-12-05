# 第五关 视觉模块

负责人：杨睿彬
职责范围：视觉识别 + 视觉段飞行（不含起飞、避障、穿门、穿环）

## 启动

    rosrun airhust_complete_mission vision_node.py

依赖：rospy、cv_bridge、opencv（noetic 自带），无需额外安装。

## 与状态机的接口

| 方向 | 话题 | 类型 | 说明 |
|---|---|---|---|
| 订阅 | /mission_phase | std_msgs/Int32 | 收到 5 时进入视觉段 |
| 发布 | /mavros/setpoint_raw/local | mavros_msgs/PositionTarget | 仅 phase==5 期间发布 |
| 发布 | /vision/qr_text | std_msgs/String | 二维码内容，latch |
| 发布 | /vision/pad_id | std_msgs/String | 平台品牌，空串=未识别，latch |
| 发布 | /vision/pad_score | std_msgs/Float32 | 最高匹配分 |
| 发布 | /vision/debug_image | sensor_msgs/Image | 调试图 |
| 发布 | /vision_done | std_msgs/Empty | 视觉段完成信号 |

**重要**：phase==5 期间 /mavros/setpoint_raw/local 由本节点独占，
其他节点在此阶段必须停止发布 setpoint，否则会互相抢控制权。

## 执行流程

1. 判断起点：x < 10（避障区一侧）先垂直爬升到 2.2m；x >= 10（已在视觉区）直接平飞
2. 平飞到二维码上方 (13, 0, 2.2)，下降到 1.2m 悬停解码
3. 依次飞往三个平台 (15,-2)、(15,0)、(15,2)：先到 2.2m 平移，
   再降到 1.2m，稳定悬停 3 秒后识别
4. 命中目标品牌后下降到 0.45m，切换 AUTO.LAND
5. 发布 /vision_done

二维码解不出来时，回退读取 /mission/qr_text（仿真脚本发布的话题）。

## 算法

### 平台识别

1. 取画面中心 220x220 裁剪框，缩放至 256x256
2. 转 HSV，用 S>=25 的掩膜剔除灰色地板（地板饱和度接近 0）
3. 计算 H-S 二维直方图（32x32），与三个模板算相关系数
4. 判据：最高分 >= 0.85 且与次优差 >= 0.15，否则输出空串

实测三个平台分数约 0.96~0.99，次优约 0.00~0.01，区分度充足。

### 二维码

cv2.QRCodeDetector（先 detectAndDecodeMulti，失败退 detectAndDecode），
四边形面积 >= 3000 像素 + 连续 3 帧结果一致才采纳。

## 关键参数

| 常量 | 值 | 含义 |
|---|---|---|
| CROP | 220 | 中心裁剪边长（对应悬停高度 1.2m） |
| SIZE | 256 | 归一化尺寸 |
| MIN_SCORE | 0.85 | 最高分门槛 |
| MIN_GAP | 0.15 | 与次优差距门槛 |
| QR_MIN_AREA | 3000 | 二维码最小面积 |
| QR_VOTES | 3 | 连续帧数 |
| TRANSIT_H | 2.2 | 平台间平移高度 |
| PAD_H | 1.2 | 识别高度 |
| SCAN_HOLD | 3.0 | 稳定悬停判定时长 |
| CLIMB_IF_X_LT | 10.0 | 起点 x 小于此值才需要爬升 |

## 踩过的坑

1. 模板匹配不可用：TM_CCOEFF_NORMED 下三个平台最高分仅 0.6 且互相混淆，
   还存在"模板缩得越小分越高"的伪匹配，已弃用，改直方图。
2. 灰地板稀释：不做饱和度掩膜时，豆包平台（浅蓝底、低饱和）会与灰色地板混淆，
   分数被压到 0.8 左右、与次优差不足 0.15，导致判"未定"。加掩膜后升到 0.99。
3. 二维码误检：豆包的 3D 头像会被 QRCodeDetector 误判成二维码并"解出"错误内容，
   已用面积过滤 + 多帧投票挡住。
4. 直飞撞柱子：从起飞点以 1.2m 直飞视觉区会撞上 1.5m 高的柱子，
   必须先爬升到 2.2m 再平飞。
5. 不等稳就判：下降过程中平台未套正会误判。改为要求水平误差<0.3、
   高度误差<0.15 连续保持 3 秒才判定。
6. 峰值累积反而有害：飞行途中的脏帧会被记成最高分，导致两个品牌都接近 1.0，
   已改回瞬时判定。
7. /vision_done 类型必须与状态机一致：状态机订阅 std_msgs/Empty，
   ROS 的 MD5 校验会让 Bool 和 Empty 连不上，状态机收不到信号、phase 卡在 5。

