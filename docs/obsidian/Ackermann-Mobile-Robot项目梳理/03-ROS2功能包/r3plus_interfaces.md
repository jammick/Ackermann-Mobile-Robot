---
tags:
  - ROS2包
  - 接口定义
---

# r3plus_interfaces

自定义 ROS2 服务定义包。

## 包信息

| 属性 | 值 |
|---|---|
| 构建类型 | ament_cmake |
| 路径 | `src/r3plus_interfaces/` |

## 服务定义

### Launch.srv

```
# 请求
string name    # 节点名称 (base/slam/navigation/follow/gesture/voice/vision)
---
# 响应
bool success
string message
```

用于旧版兼容接口 `/r3plus/launch` 和 `/r3plus/terminate`。

新版接口使用 `std_srvs/srv/Trigger`（`/start_xxx` / `/stop_xxx`），节点名编码在服务名中而非请求字段。
