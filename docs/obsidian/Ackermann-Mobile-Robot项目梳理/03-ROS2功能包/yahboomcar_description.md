---
tags:
  - ROS2包
  - URDF
  - 机器人模型
---

# yahboomcar_description

机器人 URDF 模型描述包。

## 包信息

| 属性 | 值 |
|---|---|
| 路径 | `src/yahboomcar_description/` |
| 模型文件 | `urdf/r3plus.urdf` |

## 功能

- 定义机器人连杆和关节的 TF 关系
- 由 `robot_state_publisher` 节点发布 joint→link TF
- 被 Nav2 costmap 使用（footprint 定义）

## 关键尺寸

```
footprint: [[-0.12, -0.10], [-0.12, 0.10], [0.14, 0.10], [0.14, -0.10]]
轴距 (wheelbase): 0.1433m
```

## TF 关系

```
base_footprint → base_link
  ├── imu_link
  ├── laser_frame
  └── camera_link
       ├── camera_color_frame
       └── camera_depth_frame
```
