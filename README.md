# Gantry Robot ROS2 Model / 龙门架机器人 ROS2 模型

This repository contains the **URDF model, mesh files, and related resources** for a 3-axis gantry robot designed for **ROS2 Humble simulation and development**.

本仓库包含一个 **三轴龙门架机器人的 URDF 模型、mesh 文件及相关资源**，用于 **ROS2 Humble 仿真与机器人开发**。

---

# Project Overview / 项目简介

The goal of this project is to build a **simulation-ready gantry robot model** and integrate it into a full ROS2 robotics workflow.

本项目的目标是构建一个 **可用于仿真的龙门架机器人模型**，并逐步集成到完整的 ROS2 机器人开发流程中。

Planned development stages / 计划开发阶段：

URDF Model Creation（URDF 模型建立）

RViz Visualization（RViz 可视化）

Gazebo Simulation Integration（Gazebo 仿真环境导入）

ros2_control Controller Integration（ros2_control 控制器集成）

Robot Motion Planning and Control（机器人运动规划与控制）

---

# Robot Architecture / 机器人结构

The robot is a **Cartesian gantry robot (PPP configuration)** composed of three prismatic joints.

该机器人是一个 **笛卡尔龙门架机器人（PPP结构）**，由三个直线关节组成。

| Axis   | Joint Type | Direction           |
| ------ | ---------- | ------------------- |
| Y axis | Prismatic  | Rail movement       |
| Z axis | Prismatic  | Vertical movement   |
| X axis | Prismatic  | Horizontal movement |

Kinematic chain / 运动链结构：

```text
base_link
  └── y_axis_joint
        └── y_carriage
              └── z_axis_joint
                    └── z_carriage
                          └── x_axis_joint
                                └── x_carriage
```

---

# Repository Structure / 仓库结构

```text
rail_robot
│
├── cad
│   ├── gantry
│   └── rail
│
├── gantry_rebuild
│   ├── 01_modules
│   ├── 02_links
│   ├── 03_final_assembly
│   └── 04_urdf
│       └── gantry_description
│           ├── config
│           ├── launch
│           ├── meshes
│           ├── textures
│           └── urdf
│
└── scripts
    └── sw2urdf
```

---

# Folder Description / 文件夹说明

## cad/

Original SolidWorks CAD models.

原始 SolidWorks CAD 设计模型。

These files are **not required for ROS2 simulation** and are mainly used for mechanical design.

这些文件主要用于机械设计，并 **不直接用于ROS2仿真**。

---

## gantry_rebuild/

Robot reconstruction process from CAD to URDF.

从 CAD 到 URDF 的机器人重构工程。

| Folder            | Description                   |
| ----------------- | ----------------------------- |
| 01_modules        | Individual mechanical modules |
| 02_links          | Link structure preparation    |
| 03_final_assembly | Complete robot assembly       |
| 04_urdf           | Final URDF ROS2 package       |

---

## gantry_description

Located at:

```text
gantry_rebuild/04_urdf/gantry_description
```

This is the **actual ROS2 robot description package**.

这是 **真正用于 ROS2 的机器人描述包**。

Structure:

```text
gantry_description
├── config
├── launch
├── meshes
├── textures
└── urdf
```

Contents:

* Robot URDF model
* Mesh files
* Launch files
* Configuration files

---

## scripts/

Utilities and tools related to URDF generation.

与 URDF 生成相关的工具脚本。

Includes:

* SolidWorks to URDF helper tools
* Example URDF resources

---

# CAD Files / CAD模型下载

Due to GitHub file size limitations, large CAD files may not be included in this repository.

由于 GitHub 文件大小限制，部分 CAD 文件可能不会直接存储在仓库中。

Download CAD models from OneDrive:

从 OneDrive 下载 CAD 模型：

**OneDrive Link / OneDrive 下载地址**
[

https://1drv.ms/f/c/3c28f7a366113b48/IgD0npFhsFTSTL47JCOQn_N8AfvSmUbKAafBUksmfndOePk
---

# ROS2 Usage / ROS2 使用方法

Recommended environment:

推荐环境：

```text
Ubuntu 22.04
ROS2 Humble
Gazebo
```

Place the robot description package inside a ROS2 workspace:

将机器人描述包放入 ROS2 工作空间：

```text
ros2_ws/src/
    └── gantry_description
```

Build workspace:

编译工作空间：

```bash
colcon build
source install/setup.bash
```

Launch visualization:

启动可视化：

```bash
ros2 launch gantry_description display.launch.py
```

---

# Future Work / 后续计划

Planned improvements:

计划开发内容：

* Gazebo simulation

* ros2_control integration

* trajectory execution

* motion planning

* Gazebo 仿真

* ros2_control 控制器

* 轨迹执行

* 运动规划

---

# Author / 作者

This project is part of a robotics simulation and development study using ROS2.

本项目用于 ROS2 机器人仿真与开发研究。
