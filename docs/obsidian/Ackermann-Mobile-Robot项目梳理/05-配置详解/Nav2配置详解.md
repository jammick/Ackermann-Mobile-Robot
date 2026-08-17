---
tags:
  - 配置
  - Nav2
  - 导航
  - 阿克曼
---

# Nav2配置详解

> **历史说明。** 本页保留早期 RPP/NavFn 配置记录，当前运行参数已经升级为 SmacPlannerHybrid + MPPI Ackermann 控制器。请优先阅读 [[导航规划与避障]]，并以仓库 `src/yahboomcar_ctrl/config/nav2_params.yaml` 为唯一配置真源。

`yahboomcar_ctrl/config/nav2_params.yaml`

阿克曼专用 Nav2 配置，针对无法原地旋转的约束全面调优。

## AMCL 定位

### 阿克曼专用调优

| 参数 | 值 | 原因 |
|---|---|---|
| alpha3 | 0.8 | 直线 odom 也有累积误差 |
| alpha4 | 0.5 | 转向→位置误差（高值=信任激光>里程计） |
| max_beams | 300 | 更多信息纠正漂移 |
| max_particles | 8000 | 更大粒子数应对漂移 |
| min_particles | 1000 | 最小粒子数 |
| update_min_d | 0.02 | 低速时也更新（接近目标时 <0.1m/更新） |
| update_min_a | 0.1 | 角度更新阈值 |
| laser_likelihood_max_dist | 3.0 | 更远特征用于定位 |
| laser_max_range | 4.0 | 激光最大范围 |
| robot_model_type | DifferentialMotionModel | AMCL 仅支持差速/全向模型 |

### 初始位置

```yaml
set_initial_pose: true
initial_pose.x: 0.0
initial_pose.y: 0.0
initial_pose.yaw: 3.1415926
always_reset_initial_pose: true
```

## 控制器 (RegulatedPurePursuit)

### 阿克曼关键配置

| 参数 | 值 | 说明 |
|---|---|---|
| use_rotate_to_heading | **false** | 阿克曼不能原地旋转 |
| allow_reversing | true | 允许倒车（Dubin 路径需要） |
| desired_linear_vel | 0.15 m/s | 期望速度 |
| max_linear_vel | 0.30 m/s | 最大速度 |
| min_linear_vel | 0.05 m/s | 最小速度 |
| max_angular_vel | 0.6 rad/s | 最大角速度 |
| lookahead_dist | 0.5m | 前瞻距离 |
| min_lookahead_dist | 0.25m | 最小前瞻 |
| max_lookahead_dist | 0.8m | 最大前瞻 |
| use_velocity_scaled_lookahead | true | 速度自适应前瞻 |
| use_regulated_linear_velocity_scaling | true | 弯道减速 |
| use_cost_regulated_linear_velocity_scaling | true | 代价减速 |
| regulated_linear_scaling_min_radius | 0.5m | 减速最小半径 |
| regulated_linear_scaling_min_speed | 0.03 m/s | 减速最低速度 |
| use_interpolation | true | 路径插值 |
| use_collision_detection | false | 碰撞检测（由 costmap 处理） |
| transform_tolerance | 1.5s | TF 容差 |

### 目标检查

| 参数 | 值 | 说明 |
|---|---|---|
| xy_goal_tolerance | 0.15m | 位置容差 |
| yaw_goal_tolerance | 1.0 rad | 角度容差（阿克曼宽松） |
| stateful | **false** | 非状态式检查（防"瞬间到达"bug） |

**stateful=False 的原因**：stateful=True 时，首次目标完成后 `goal_reached_` 标志被设置且不可靠重置，导致后续导航瞬间报告"到达目标"。

## 路径规划

### 当前使用：NavFn

```yaml
NavFn:
  plugin: "nav2_navfn_planner/NavfnPlanner"
  tolerance: 0.25
  use_astar: true
  allow_unknown: true
```

### 备选：SmacPlannerHybrid (Dubin)

配置已注释，可切换。关键参数：

| 参数 | 值 | 说明 |
|---|---|---|
| motion_model_for_search | DUBIN | Dubin 路径（无倒车） |
| minimum_turning_radius | 0.25m | 最小转弯半径 |
| reverse_penalty | 2.0 | 倒车惩罚 |
| change_penalty | 0.15 | 方向变化惩罚 |
| non_straight_penalty | 1.2 | 非直线惩罚 |
| cost_penalty | 1.5 | 代价惩罚 |

## 代价地图

### 足迹

```yaml
footprint: "[[-0.12, -0.10], [-0.12, 0.10], [0.14, 0.10], [0.14, -0.10]]"
footprint_padding: 0.02
```

### 障碍物层

双激光源（2D 雷达 + 深度转激光）：

| 源          | 话题          | obstacle_max_range | raytrace_max_range |
| ---------- | ----------- | ------------------ | ------------------ |
| scan       | /scan       | 3.0m               | 3.5m               |
| depth_scan | /depth_scan | 2.5m               | 3.0m               |

### 膨胀层

| 参数 | local | global |
|---|---|---|
| cost_scaling_factor | 10.0 | 10.0 |
| inflation_radius | 0.20m | 0.15m |

## 行为服务器

阿克曼专用行为插件：

```yaml
behavior_plugins: ["drive_on_heading", "wait"]
# 无 spin, 无 backup (由 wall_escape_server 替代)
```

| 插件 | 用途 |
|---|---|
| drive_on_heading | 沿指定方向行驶（阿克曼可行） |
| wait | 等待（替代 spin） |

## 行为树

自定义阿克曼行为树：

- `navigate_to_pose_w_replanning_and_recovery_ackermann.xml`
- `navigate_through_poses_w_replanning_and_recovery_ackermann.xml`

关键差异：使用 `drive_on_heading` + `wait` + `backup`(wall_escape)，无 `spin`。

## 速度平滑器

```yaml
velocity_smoother:
  use_open_loop: true  # CLOSED_LOOP 需要好的 /odometry/filtered
```

## v6 修复记录

针对阿克曼里程计漂移的 AMCL 调优：

| 参数 | 旧值 | 新值 | 原因 |
|---|---|---|---|
| alpha4 | 0.4 | 0.5→0.8 | 转向时 odom 位置不可信 |
| max_beams | 200 | 300 | 更多信息纠正漂移 |
| max_particles | 2000 | 8000 | 更大粒子数 |
| laser_likelihood_max_dist | 2.0 | 3.0 | 更远特征用于定位 |
| update_min_d | 0.15 | 0.02 | 低速时也更新 |
| alpha3 | 0.4 | 0.8 | 直线 odom 也有累积误差 |
