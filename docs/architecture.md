# 架构约定

## 节点拓扑（初始设想）

```
                ┌──────────────────┐
   传感器 ─────▶ │ robot_perception │──┐
                └──────────────────┘  │
                ┌──────────────────┐  │   ┌──────────────────┐
   底盘 MCU ──▶ │  robot_hardware  │──┼──▶│ robot_navigation │──▶ cmd_vel
                └──────────────────┘  │   └──────────────────┘
                ┌──────────────────┐  │
   TF/URDF ────▶ │robot_description │──┘
                └──────────────────┘
```

实际连线以 `robot_bringup/launch/robot.launch.py` 为准——launch 是这个系统的唯一入口，
不要在各自包里藏私有 launch 顶层入口。

## 包职责边界

| 包 | 允许依赖 | 禁止 |
|---|---|---|
| `robot_msgs` | 仅 `std_msgs`/`geometry_msgs` | 依赖任何业务包；放逻辑 |
| `robot_utils` | Python 标准库 | 依赖 `rclpy`、`numpy`（保持 x86 可裸跑） |
| `robot_description` | `xacro`, `robot_state_publisher` | 写控制逻辑 |
| `robot_hardware` | 厂商 SDK、`libserial`、socketcan | 依赖 perception |
| `robot_control` | `ros2_control`, `robot_msgs` | 直接 open 串口（那是 hardware 的活） |
| `robot_perception` | TensorRT、`cv_bridge` | 发 `cmd_vel` |
| `robot_navigation` | Nav2、`robot_msgs` | 硬件访问 |

**硬性规则：只有 `robot_hardware` 允许直接接触设备文件（`/dev/tty*`、`/dev/can*`、`/dev/video*`）。**
这条规则是让 B/C 档代码能被 x86 mock 替换的唯一前提。

## 话题 / 服务 / 参数命名

```
/<robot_ns>/hardware/<子模块>/<量>     # 例：/robot/hardware/base/battery_voltage
/<robot_ns>/perception/<量>
/<robot_ns>/control/cmd_vel
```

- 一律相对节点命名空间，不要在代码里硬编码 `/` 开头的绝对话题名。
- 机器人名字通过 launch 参数 `namespace` 注入，多机部署直接复用同一份代码。
- 参数放 `robot_bringup/config/*.yaml`，包内不放默认 yaml（默认值写代码里，yaml 只做覆盖）。

## 坐标系

| frame | 含义 |
|---|---|
| `map` | 全局，由 SLAM/定位发布 |
| `odom` | 里程计连续帧 |
| `base_footprint` | 地面投影，Z=0 |
| `base_link` | 车体几何中心 |

`base_footprint → base_link` 用 fixed joint，位置由 URDF 决定，各处不要重复补偿。

## 接口冻结流程

1. 先改 `robot_msgs`，单独立一个 commit。
2. 同步 + 构建 `robot_msgs`。
3. 再改生产者和消费者。

接口和实现混在一个 commit 里，回滚时会很痛。
