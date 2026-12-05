点云接口契约（点云组）
- 话题：/cloud_registered，类型 sensor_msgs/PointCloud2
- 坐标系：frame_id = world（实测）
- 频率：约 10 Hz（实测 9.9~10.2 Hz）
- 本节点不做任何平移；起飞点 world (-9.5, -4)，即 mavros local = world + (9.5, 4)
- 已验证：避障段实际消费该点云（pts ≈ 725~900），phase 2→3 正常推进
