# Lamplace Site for AirHUST Mission

本仓库用于存放 AirHUST 无人机任务项目的站点源码、任务资料与 ROS 代码。

## 当前状态

- [x] 仓库初始化
- [x] 目录骨架创建
- [x] 现有文件迁移（launch / 脚本 / world / 模型 / 状态机 / 任务书）
- [ ] 站点页面开发
- [ ] ROS 节点代码填充与编译（避障 / 穿门 / 视觉仍为空占位）
- [ ] 在线部署

> 虚拟机中已有的文件已按原结构上传到 `ros/airhust_complete_mission/` 下；`src/` 中避障、穿门、视觉三个 `.cpp` 仍是空占位，等队友填写。

## 目录结构

```text
.
├── README.md
├── .gitignore
├── docs/                         # 任务资料、笔记、分工表
│   └── 第五关任务书.pdf
├── assets/                       # 图片、图标等静态资源
├── site/                         # 站点源码
└── ros/
    └── airhust_complete_mission/ # ROS 包（catkin package）
        ├── CMakeLists.txt
        ├── package.xml
        ├── launch/
        │   └── mission.launch
        ├── msg/
        ├── include/
        │   └── airhust_complete_mission/
        ├── src/
        │   ├── mission_state_machine.cpp
        │   ├── avoidance.cpp
        │   ├── gate_node.cpp
        │   └── vision.cpp
        ├── scripts/
        │   ├── pillar_layouts.json
        │   ├── spawn_pillars.py
        │   └── spawn_random.py
        ├── worlds/
        │   └── mission.world
        └── models/
            └── ...               # Gazebo 模型与贴图
```

## 文件应该放在哪里

| 内容 | 位置 |
| --- | --- |
| 状态机 | `ros/airhust_complete_mission/src/mission_state_machine.cpp` |
| 避障 / 穿门 / 视觉节点 | `ros/airhust_complete_mission/src/*.cpp` |
| launch 文件 | `ros/airhust_complete_mission/launch/` |
| 自定义消息 | `ros/airhust_complete_mission/msg/` |
| 头文件 | `ros/airhust_complete_mission/include/airhust_complete_mission/` |
| Python 节点 / 布局 JSON | `ros/airhust_complete_mission/scripts/` |
| Gazebo world | `ros/airhust_complete_mission/worlds/` |
| Gazebo 模型 / 贴图 | `ros/airhust_complete_mission/models/` |
| 任务书 / 笔记 / 分工表 | `docs/` |
| 站点页面 | `site/` |

> ROS 包要求 `CMakeLists.txt` 和 `package.xml` 与 `src/` 同级。

## 本地预览站点

```bash
cd site
python3 -m http.server 8000
```

浏览器打开 `http://localhost:8000`。

## ROS 代码使用

克隆到 catkin 工作区的 `src/` 下后编译：

```bash
cd ~/catkin_ws/src
git clone https://github.com/AomingLong/Lamplace_site_for_airhust_mission.git
cd ~/catkin_ws
catkin_make
```

> 当前避障 / 穿门 / 视觉三个节点仍为空文件，`CMakeLists.txt` 也需要补全 `add_executable` 后才能编译通过。

## 贡献

推荐开功能分支开发，完成后合并到 `main`：

- `feature/state-machine`
- `feature/avoidance`
- `feature/gate`
- `feature/vision`
- `feature/site`

提交前请确认：

1. 不上传密钥、Token、虚拟机本地路径等敏感信息；
2. 图片、模型等大文件尽量压缩，或使用外链；
3. 文档中的话题名、接口定义、坐标约定与代码保持一致。

## 许可

本项目仅供学习与比赛使用。
