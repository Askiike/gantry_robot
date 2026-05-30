# Railway with Faster-RCNN 2

铁路轨道机器人仿真与控制系统 (ROS 2 + Gazebo)

## 📋 项目概述

基于ROS 2的模块化机器人仿真框架，包含：
- **小车系统** - 轨道导向的深度摄像头移动平台
- **门式机械臂** - 3轴XYZ运动控制系统
- **深度传感器** - Gazebo仿真 ↔ RealSense硬件无缝切换
- **运动控制** - ros2_control框架集成

## 🚀 快速开始（5分钟）

### 1. 安装依赖

```bash
# Ubuntu 22.04 + ROS 2 Humble
sudo apt-get install gazebo ros-humble-gazebo-plugins ros-humble-gazebo-ros2-control
```

### 2. 构建项目

```bash
cd railway_with_fasteren_2
colcon build --symlink-install
source install/setup.bash
```

### 3. 启动仿真

```bash
# 终端1：启动Gazebo
ros2 launch railway_with_fasteren_2 gazebo_modular.launch.py

# 终端2：启动RViz
ros2 launch railway_with_fasteren_2 display_robot_modular.launch.py

# 终端3：运行深度摄像头处理（可选）
ros2 run railway_with_fasteren_2 depth_camera_example.py
```

## 📦 项目结构

```
railway_with_fasteren_2/
├── urdf/                          # 机器人模型定义
│   ├── models/                    # 子系统模块
│   │   ├── mycar/mycar.urdf      # 小车（轨道+深度摄像头）
│   │   └── gantry/gantry.urdf    # 门式机械臂（3轴）
│   ├── scenes/railway_with_fasteren_2.urdf  # 主场景
│   └── worlds/                    # Gazebo世界配置
├── launch/                        # 启动文件
├── config/                        # ROS2 Control配置
├── meshes/                        # 3D模型文件
├── railway_with_fasteren_2/       # Python模块
│   ├── depth_camera_adapter.py   # 相机适配层（仿真↔硬件）
│   ├── camera_filters.py          # 深度图像过滤库
│   └── depth_camera_example.py   # 使用示例
└── rviz/                          # RViz配置
```

## 💻 核心功能

### 1. 深度摄像头集成

```python
from railway_with_fasteren_2.depth_camera_adapter import DepthCameraFactory

# 自动探测（优先RealSense > 仅仿真）
camera = DepthCameraFactory.create_auto()
depth_frame, metadata = camera.get_depth_frame()
```

**特性**：
- 无缝仿真↔硬件切换（无需改代码）
- 多层空间/时间过滤（10+种算法）
- 实时质量监测
- ROS2集成

### 2. 运动控制

小车轨道运动：
```bash
ros2 topic pub /mycar/track_motion_joint/command trajectory_msgs/JointTrajectory ...
```

门式机械臂XYZ运动：
```bash
ros2 topic pub /gantry/x_axis_joint/command trajectory_msgs/JointTrajectory ...
```

### 3. 模块化架构

添加新机制只需：
1. 创建 `urdf/models/xxx/xxx.urdf`
2. 在主场景中include并定位
3. 添加ROS2 Control配置

参考 [DEPTH_CAMERA_QUICKSTART.md](DEPTH_CAMERA_QUICKSTART.md) 了解详情。

## 📖 文档

| 文档 | 用途 |
|------|------|
| [DEPTH_CAMERA_QUICKSTART.md](DEPTH_CAMERA_QUICKSTART.md) | 5分钟快速上手 |
| [DEPTH_CAMERA_INTEGRATION_GUIDE.md](DEPTH_CAMERA_INTEGRATION_GUIDE.md) | 完整集成参考 |
| `meshes/*/README.md` | 模型文件说明 |

## 🔧 命令参考

```bash
# 查看可用话题
ros2 topic list

# 监测摄像头性能
ros2 topic hz /mycar/depth/image_raw

# 查看ROS2控制器
ros2 control list_controllers -c /controller_manager

# 发送轨道运动命令
ros2 topic pub /mycar/track_motion_controller/commands trajectory_msgs/JointTrajectoryPoint ...
```

## 📊 性能指标

| 指标 | 值 |
|------|-----|
| 深度摄像头帧率 | 30 Hz |
| 处理延迟 | ~75ms (含过滤) |
| CPU占用 | ~20-25% (单核) |
| 内存占用 | ~50-100MB |

## 🤖 仿真到硬件迁移

### 检查表

- [ ] 连接RealSense D435到USB 3.0
- [ ] 安装驱动: `sudo apt install librealsense2-dev python3-pyrealsense2`
- [ ] 运行代码（无需修改，自动切换）
- [ ] 对比仿真 vs 硬件数据

### 代码改动

**0行代码改动！** 使用自动探测：

```python
# 开发阶段（仿真）
camera = DepthCameraFactory.create_auto()

# 部署阶段（硬件连接后，代码不变）
# 系统自动切换到RealSense
```

## ⚙️ 依赖

- ROS 2 Humble
- Gazebo 11+
- Python 3.10+
- OpenCV (python3-opencv)
- NumPy

```bash
# 快速安装
sudo apt install python3-opencv python3-numpy
```

## 🐛 故障排查

| 问题 | 解决 |
|------|------|
| 话题 `/mycar/depth/image_raw` 不存在 | 确保Gazebo已启动 |
| Python导入错误 | `source install/setup.bash` |
| 相机连接失败 | 检查RealSense：`realsense-viewer` |
| 处理速度慢 | 减少过滤层数 |

详细见 [DEPTH_CAMERA_INTEGRATION_GUIDE.md](DEPTH_CAMERA_INTEGRATION_GUIDE.md) 的故障排查章节。

## 📝 License

MIT

## 📞 支持

- 查看代码注释获取详细API说明
- 参考 `*_example.py` 了解使用方式
- 检查 `config/*.yaml` 理解控制器配置

---

**现在就开始**：
```bash
ros2 launch railway_with_fasteren_2 gazebo_modular.launch.py
```
