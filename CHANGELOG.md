# Changelog

All notable changes to this project will be documented in this file.

## [0.1.0] — 2026-05-30

### Added

- **`yolo_ros_interfaces`** — 自定义 ROS2 消息包，定义 `Detection.msg` 和 `DetectionArray.msg`
- **`yolo_ros2`** — YOLO 视觉感知包
  - `yolo_detector_world.py` — 核心视觉节点：RGB+深度同步 → YOLO 检测 → 3D 投影 → TF 世界坐标变换
  - `node_core.py` — 共享框架基类（`BaseYOLONode`, `ControlMixin`, `run_node`）
  - `my_detector.py` — Timer 驱动的简化检测节点
  - `camera_publisher.py` — USB 摄像头驱动
  - `depth_subscriber.py` — 深度图调试工具
  - `best.pt` — YOLO 道钉检测模型权重（含自定义网络层，基于 ultralytics 修改）
- **`railway_with_fasteren_2`** — Gazebo 仿真与机器人控制包
  - `simulation.launch.py` — 一键启动仿真环境（Gazebo + 铁轨 + 小车 + 龙门架 + ros2_control）
  - `cart_gantry_coord_demo.py` — 小车与龙门架时间同步协同控制 demo
  - `control_example.py` — 小车 diff_drive 控制示例
  - `depth_camera_adapter.py` — 仿真 ↔ RealSense D435 适配层（工厂模式）
  - `camera_filters.py` — 深度图滤波库（双边/形态学/时序/异常值剔除）
  - `rail_cart_entity.xacro` — 完整小车 URDF 模型（4 轮 diff_drive + 龙门架 3 轴 + 深度相机 sensor）
  - `railway_track_entity.xacro` — 铁轨 URDF 模型
  - `simulation_controllers.yaml` — ros2_control 三控制器配置
- **`ultralytics/`** — 修改版 ultralytics 8.3.2 源码（含自定义网络层，用于加载 best.pt）
- CAD 参考模型（`cad/`, `gantry_rebuild/`）

### Known Issues

- `cart_gantry_coord_demo.py` 使用简单的时间同步开环控制，未使用轨迹规划算法，效果有限
- YOLO 模型 `best.pt` 需要修改版 ultralytics，直接使用官方包会报错
- `yolo_ros2` 的部分 detector variant 文件未包含（`yolo_detector_speed`, `yolo_detector_location`, `yolo_detector_depth` 等）

### Migration Notes

- 项目结构从扁平的 `new_work/` 重组为标准 ROS2 工作空间 `ros2_ws/src/`
- 工作空间构建目录（`build/`, `install/`, `log/`）已加入 `.gitignore`
- 待迁移至 Linux (Ubuntu 22.04 + ROS 2 Humble) 环境正式开始开发
