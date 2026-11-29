# coordinate_manager 设计草案

状态：**首版骨架实现已完成。机械标定、EKF 传感器输入和实车集成仍待配置。**

本文用于冻结坐标系管理系统的边界和约定，并记录首版实现方式。默认 AGV profile
保持 `uncalibrated`，EKF profile 保持 `pending_hardware_inputs`，因此系统最多授予
L1，不会发布自动运动许可。

## 1. 核心定义

本项目采用以下定义：

- `base_link` 是 AGV 的统一车体坐标系，其原点位于顶部雷达的旋转中心。
- `base_link` 的 X 轴指向 AGV 前方，Y 轴指向 AGV 左方，Z 轴向上。
- `base_link` 的轴向定义与雷达机械轴的对应关系必须经过确认，不能只因为二者原点
  重合就默认姿态一致。
- `base_footprint` 是 `base_link` 在局部地面上的垂直投影。
- `base_footprint` 的原点位于地面投影点，其局部地面基准面满足 `Z=0`。
- `base_footprint` 与 `base_link` 在 X/Y 上对齐，并共享 AGV 的 yaw 方向。
- 长度单位为米，角度单位为弧度。

首版 TF 链为：

```text
map
 ├── agv1/odom
 │    └── agv1/base_footprint
 │         └── agv1/base_link
 │              └── agv1/imu_link
 └── agv2/odom
      └── agv2/base_footprint
           └── agv2/base_link
                └── agv2/imu_link
```

可选的独立雷达 frame 为 `agvX/lidar_link`，只有在雷达外参不是单位变换时才启用。

### 1.1 `base_footprint` 的 Z=0 基准

`base_footprint` 的 `Z=0` 指该 frame 原点所在的局部地面投影平面，不等价于
`map` 的全局 `Z=0` 平面。坡道、地面起伏或局部地面高度变化不能通过修改这个定义
来消除，应由定位、地面局部坐标系或后续三维处理解决。

`base_footprint -> base_link` 的首版固定变换形式为：

```text
xyz = [0.0, 0.0, H]
rpy = [0.0, 0.0, 0.0]
```

其中 `H` 是雷达旋转中心到局部地面投影平面的垂直距离。`H` 必须通过实车在约定负载
状态下测量或标定，不能使用仿真值或未经确认的占位值。本文不填写 `H` 的数值。

### 1.2 `lidar_link` 的首版策略

首版允许不建立 `lidar_link`，前提是：

1. 雷达测量原点和旋转中心可用 `base_link` 原点表示；
2. 雷达机械轴与 AGV 轴之间的旋转外参在允许误差内可视为单位旋转；
3. 该结论经过实车检查，而不是仅由安装意图推定。

当实际雷达轴与 `base_link` 轴不一致，或存在不能忽略的安装旋转时，必须建立独立的
`agvX/lidar_link`，并由固定 TF 描述：

```text
agvX/base_link -> agvX/lidar_link
```

此时雷达消息使用 `agvX/lidar_link` 作为 `frame_id`。消费者必须通过 TF2 查询从
`lidar_link` 到 `base_link` 的实际变换。

严禁只把 `PointCloud2.header.frame_id` 从 `lidar_link` 改写为 `base_link` 来伪造
坐标变换。修改 `frame_id` 只改变数据标签，不会旋转或平移任何点。只有在真实外参
是单位变换时，才能直接使用 `base_link` 标签。

## 2. 固定 TF、动态 TF 与单一数据源

### 2.1 固定 TF 以 URDF/Xacro 为实际依据

固定 TF 的数值来源和运行依据如下：

- `urdf/agv.urdf.xacro` 及车辆专用 xacro 是固定变换的唯一可编辑数值来源。
- `robot_state_publisher` 读取展开后的 URDF，并在 `/tf_static` 上发布固定 TF。
- 配置文件 `*.yaml` 只描述 profile 元数据、frame 命名、来源引用、检查门槛和
  标定状态，不重复保存同一套 `xyz/rpy` 外参。
- 如果未来使用独立标定文件生成固定外参，必须由 Xacro 读取该标定文件并生成 URDF；
  运行时的权威对象仍然是 `robot_state_publisher` 消费的展开 URDF。
- `coordinate_manager` 可以把运行中的固定 TF 与同一份展开 URDF 的期望值进行比较，
  但不能在 YAML 中维护第二份数值后与 URDF 互相“校准”。

这样可以避免修改 YAML 后 URDF 未变、或修改 URDF 后 YAML 未变造成的双重数据源。

### 2.2 动态 TF 不归本包发布

以下动态变换由各自的数据源发布：

- `map -> agvX/odom`：由全局定位节点发布。
- `agvX/odom -> agvX/base_footprint`：由 EKF 发布。
- `agvX/base_footprint -> agvX/base_link`：由固定 TF 发布。

`coordinate_manager` 只检查这些变换是否满足契约，不重复发布动态 TF，也不使用静态
`map -> odom` 伪造真实定位结果。

## 3. 双 AGV 坐标系命名规范

### 3.1 共享 `map`，独立车辆 frame

两台 AGV 共享同一个全局 `map`。每台 AGV 必须拥有独立的：

- `odom`
- `base_footprint`
- `base_link`
- `imu_link`
- 可选的 `lidar_link`、`camera_link`

为避免在同一个 TF 树中出现同名 frame，首版统一使用车辆前缀：

| 含义 | AGV 1 | AGV 2 |
|---|---|---|
| 全局地图 | `map` | `map` |
| 里程计 frame | `agv1/odom` | `agv2/odom` |
| 地面投影 frame | `agv1/base_footprint` | `agv2/base_footprint` |
| 车体/雷达中心 frame | `agv1/base_link` | `agv2/base_link` |
| IMU frame | `agv1/imu_link` | `agv2/imu_link` |
| 可选雷达 frame | `agv1/lidar_link` | `agv2/lidar_link` |
| 可选相机 frame | `agv1/camera_link` | `agv2/camera_link` |

frame 名称不以 `/` 开头。前缀必须显式写入 TF child/parent、消息
`header.frame_id`、`nav_msgs/Odometry.child_frame_id`、参数文件和 URDF，不使用
运行时的隐式替换。

### 3.2 ROS namespace 与 frame 的关系

ROS namespace 只影响节点、话题、服务和参数名称，不会自动修改：

- TF 消息中的 `header.frame_id`
- TF 消息中的 `child_frame_id`
- `PointCloud2`、`LaserScan`、`Imu`、`Odometry` 的 frame 字段
- `robot_localization`、Nav2、NMPC 等节点参数中的 frame 名称

建议话题命名示例：

| 内容 | AGV 1 | AGV 2 |
|---|---|---|
| 里程计话题 | `/agv1/odom` | `/agv2/odom` |
| 雷达点云 | `/agv1/points` | `/agv2/points` |
| 轮胎检测结果 | `/agv1/detection/wheels` | `/agv2/detection/wheels` |
| 共享地图 | `/map` | `/map` |

同一个 TF 系统内运行时，必须使用相同 ROS domain 和统一的 TF 数据源。若两台 AGV
使用不同 ROS domain，则不能直接共享 `map` 和同一 TF 树，这是部署层面的互斥选择。

## 4. EKF、里程计与全局定位契约

### 4.1 EKF 必须发布 `odom -> base_footprint`

首版要求 `robot_localization` 的 EKF 节点是
`agvX/odom -> agvX/base_footprint` 的唯一动态 TF 发布者。

以 AGV 1 为例，EKF 的实际参数配置必须满足：

```text
world_frame: agv1/odom
map_frame: map
odom_frame: agv1/odom
base_link_frame: agv1/base_footprint
publish_tf: true
```

上述内容是接口要求，不是文档中预设的完整 EKF 参数文件。最终必须与本项目实际采用的
`robot_localization` YAML 逐项对照，包括 frame 名称、输入话题、输入 frame、输出
frame、协方差和 `publish_tf` 设置。

如果实际参数写成 `base_link_frame: agv1/base_link`，EKF 的输出链会变成
`agv1/odom -> agv1/base_link`，与本文契约不符。此时应修改 EKF 实际配置，而不是再
启动一个静态 publisher 伪造 `odom -> base_footprint`。

### 4.2 里程计输入与 TF 输出分离

- 底层轮速里程计、IMU 和其他状态输入提供给 EKF 使用。
- 底层驱动可以发布 `/agv1/odom` 话题，但不能同时发布与其冲突的
  `agv1/odom -> agv1/base_footprint` TF。
- EKF 负责状态融合和 `odom -> base_footprint` 输出。
- `coordinate_manager` 只验证 EKF 输出结果，不实现滤波器。

### 4.3 全局定位

`map -> agvX/odom` 由 AMCL、SLAM 或其他全局定位节点发布。共享 `map` 时，两台 AGV
各自拥有自己的 `agv1/odom`、`agv2/odom` 和对应的 `map -> odom` 变换。

`map -> odom` 在纯真值仿真中可以使用固定变换，但必须明确标记为仿真定位模式，不能
作为实车默认配置。

## 5. 包负责什么

`coordinate_manager` 首版负责：

1. 保存车辆级 profile，包括 frame 命名、来源引用、检查门槛和标定状态。
2. 选择并展开对应车辆的 URDF/Xacro。
3. 启动 `robot_state_publisher`，由 URDF 发布固定 TF。
4. 启动简化的 `frame_manager`，检查 TF 可达性、时间戳、变换数值和配置一致性。
5. 汇总并发布分级系统就绪状态。
6. 为其他节点提供统一的 frame 约定和配置查询接口。

## 6. 包不负责什么

`coordinate_manager` 首版不负责：

- 发布 `map -> odom`。
- 发布 `odom -> base_footprint`。
- 实现 EKF、AMCL、SLAM 或轮速里程计。
- 通过改写 `frame_id` 伪造传感器外参。
- 在 YAML 中复制 URDF 的固定外参数值。
- 重新实现 TF2 已有的四元数、RPY、组合、求逆和点变换算法。
- 把 ROS namespace 自动转换为 frame 前缀。
- 实现轮胎检测算法或将检测结果送入控制器。

## 7. 配置模型

配置目录保留三份独立 profile：

- `vehicle_frames.yaml`：通用模板和默认约定。
- `agv1_frames.yaml`：AGV 1 的命名、来源和标定状态。
- `agv2_frames.yaml`：AGV 2 的命名、来源和标定状态。

首版不让多个 YAML 自动深度合并，避免继承规则难以排查。每份 AGV profile 可独立
加载。

正式实现时，profile 建议包含：

- profile ID、机器人 ID、序列号和配置版本。
- `frame_prefix`，例如 `agv1/` 或 `agv2/`。
- 共享 frame `map`。
- 本车 frame 名称，以及固定 TF 对应的 URDF/Xacro 来源。
- 是否启用独立 `lidar_link`，以及对应 URDF 定义的位置。
- EKF 参数文件的引用路径，不复制 EKF 参数内容。
- 传感器消息允许使用的 frame 列表。
- 固定 TF 的数值一致性容差和动态 TF 的时间容差。
- 配置版本、URDF 版本、地图版本和标定记录状态。
- 尚未标定、待确认和禁止自动运动的标记。

profile 中不得以 `xyz_m`、`rpy_rad` 等字段再保存一套与 URDF 重复的固定外参。
数值外参以 Xacro 输入和展开后的 URDF 为准。

所有未实测参数必须标记为 `uncalibrated`。现有骨架 YAML 中的 `0.0` 只是占位，不能
作为自动运动参数使用。

## 8. Launch 设计

建议入口：

```bash
ros2 launch coordinate_manager coordinate.launch.py \
  profile:=agv1_frames.yaml \
  namespace:=agv1 \
  use_sim_time:=false
```

计划参数：

| 参数 | 作用 |
|---|---|
| `profile` | 选择 `config/` 下的车辆配置 |
| `namespace` | 选择 AGV 节点和话题命名空间 |
| `use_sim_time` | 所有坐标相关节点统一时钟模式 |
| `start_robot_state_publisher` | 是否由本包启动 RSP |
| `strict_mode` | 配置或基础 TF 不完整时是否阻止自动运动 |

启动流程：

1. 定位并解析选中的车辆 profile。
2. 根据 profile 确定 frame 前缀和 URDF/Xacro 来源。
3. 展开 URDF，形成本次运行唯一的固定 TF 定义。
4. 启动 `robot_state_publisher`。
5. 启动简化版 `frame_manager`。
6. 发布 profile 版本、检查结果和分级就绪状态。

EKF、全局定位和传感器驱动仍由各自 launch 启动，`coordinate_manager` 不接管其数据
源。

## 9. C++ 模块划分

### 9.1 `frame_manager.cpp`

首版只实现以下核心检查：

1. 必需 frame 是否可达。
2. 动态变换时间戳是否新鲜、是否明显超前或回退。
3. 运行时固定 TF 是否与展开后的 URDF 数值一致。
4. frame 名称是否符合当前 profile，双车前缀是否正确。
5. 传感器消息的 `frame_id` 是否属于当前 profile 允许范围。
6. 根据检查结果发布分级就绪状态。

首版不把识别 TF 发布者的节点身份作为必须功能。节点是否使用正确 namespace、是否
由预期进程发布，由 launch、配置评审和集成测试保证；`frame_manager` 不以解析节点名
作为运行前提。

### 9.2 `transform_utils.cpp`

不再实现独立的坐标数学库，只保留 TF2 之外的薄层工具：

- 从配置字符串生成合法的 TF frame 名称。
- 校验 frame 名称是否带正确车辆前缀。
- 把 TF2 lookup 结果格式化为诊断信息。
- 比较两个四元数/平移结果是否在容差内一致。
- 调用 TF2 完成组合、求逆和点变换，不手写重复算法。

四元数构造、RPY 转换、坐标组合、求逆和点变换统一使用 `tf2`、`tf2_ros` 和
`geometry_msgs` 的既有实现。

## 10. 分级系统就绪状态

每台 AGV 独立报告自己的就绪级别；`map` 版本和共享地图状态可单独汇总。

| 级别 | 名称 | 通过条件 | 失败含义 |
|---|---|---|---|
| L0 | `CONFIG_INVALID` | profile、frame 前缀、URDF 来源和版本检查通过 | 不允许进入任何自动流程 |
| L1 | `BASE_TF_READY` | 本车 `base_footprint -> base_link` 可达，启用时传感器固定 frame 可达且数值与 URDF 一致 | 车体自身坐标关系不可信 |
| L2 | `LOCAL_STATE_ESTIMATION_READY` | EKF 的 `odom -> base_footprint` 可达，时间戳和数值检查通过，EKF 实际参数与契约一致 | 局部状态估计不可信 |
| L3 | `GLOBAL_LOCALIZATION_READY` | `map -> odom` 可达、时间戳有效，地图版本匹配 | 不能进入依赖全局地图的任务 |
| L4 | `PERCEPTION_TARGET_READY` | 点云 frame 合法且新鲜，检测目标时间戳对应 TF 可查询，轮胎结果位于本车 `base_link` | 感知结果不能安全用于运动 |
| L5 | `AUTONOMOUS_MOTION_READY` | L0-L4 全部通过，标定有效，无严格模式故障 | 禁止自动运动 |

分级规则：

- 低级别失败时，不允许直接跳级授予自动运动许可。
- 每个级别报告原因、时间戳和下一次重试状态。
- 静态 TF 只检查存在性和数值，不伪造“新鲜度”。
- 动态 TF 必须按消息时间查询，不能只用最新缓存时间判断。
- L5 是综合许可，不由单一 TF 检查直接授予。

建议未来状态话题按 AGV 分开，例如
`/agv1/coordinate_manager/status` 和 `/agv2/coordinate_manager/status`，但消息类型和
实现细节留待后续确认。

## 11. 轮胎检测输出接口

轮胎检测结果统一输出在本车 `base_link` 坐标系。以 AGV 1 为例：

```text
wheel.center  -> agv1/base_link
wheel.normal  -> agv1/base_link
wheel.radius  -> 标量，单位米
header.stamp  -> 触发该结果的点云或扫描时间
```

输出约束：

- AGV 1 的检测结果不得使用无前缀的 `base_link`。
- AGV 2 的检测结果不得复用 AGV 1 的 frame 或 map 中的轮心坐标。
- 如果输入点云使用独立 `lidar_link`，算法必须先通过 TF2 将该时刻点云变换到本车
  `base_link`，再执行检测或输出。
- 使用点云的原始时间戳查询 TF，不能直接使用处理时的最新 TF。
- 检测结果不得为了方便直接标成 `map`；需要导航目标时，由明确的上层节点在正确时间
  通过 TF2 转换。

轮胎检测输出示例字段：

```text
WheelObservation:
  header.frame_id = "agv1/base_link"
  header.stamp    = <source_sensor_stamp>
  center          = <wheel center in agv1/base_link>
  normal          = <wheel side normal in agv1/base_link>
  radius          = <radius in metres>
  confidence      = <algorithm confidence>
```

## 12. 与现有工程的接入

计划逐步完成：

1. 使用本包的 Xacro 为每台 AGV 提供独立的固定 TF。
2. 通过 profile 注入 `agv1/`、`agv2/` 前缀，并验证所有消息 frame。
3. EKF 使用与 profile 一致的 `odom`、`base_footprint` 名称发布动态 TF。
4. 全局定位发布共享 `map` 到各车 `odom` 的变换。
5. 雷达首版在确认外参为单位旋转时直接使用 `base_link`；否则启用独立
   `lidar_link`。
6. 轮胎检测统一输出到本车 `base_link`。
7. Nav2、NMPC 和碰撞检测参数中的 frame 名称显式使用车辆前缀。

## 13. 测试顺序

1. 配置测试：profile 前缀、共享 map、URDF 来源和版本字段完整。
2. URDF 测试：展开模型的固定父子关系正确，数值来源唯一。
3. TF 可达性测试：每台 AGV 的 L1-L3 链可查询。
4. 时间测试：动态 TF 新鲜、无异常回退、无长期未来时间。
5. 数值测试：运行固定 TF 与展开 URDF 一致。
6. 双车隔离测试：AGV 1 的消息不能引用 AGV 2 的 frame，反之亦然。
7. 外参测试：独立 `lidar_link` 启用时，点云通过 TF2 落到 `base_link` 后再检测。
8. 轮胎输出测试：结果 frame、时间戳和双车 namespace 正确。
9. 故障注入：EKF 停止、全局定位停止、TF 冻结、时间戳跳变时，就绪级别按规则降级。
10. 仿真运动测试：车辆平移和旋转时，`base_link` 下的轮心检测结果保持稳定。

## 14. 仍需要人工确认的机械参数

以下参数不得由设计文档擅自填写，必须在实车或正式 CAD 数据上确认：

| 参数 | 用途 | 当前状态 |
|---|---|---|
| 雷达旋转中心到局部地面投影平面的垂直距离 `H` | `base_footprint -> base_link` 的固定 Z 平移 | 待实测 |
| 局部地面和 `Z=0` 的测量基准 | 明确 `base_footprint` 投影面，例如轮胎接地面或规定基准面 | 待确认 |
| 雷达机械轴与 `base_link` X/Y/Z 轴的对应关系 | 判断首版能否省略 `lidar_link` | 待实测 |
| 雷达零角度方向与 AGV 前向的偏差 | 决定雷达 yaw 外参是否必须保留 | 待实测 |
| 雷达 roll/pitch 安装角 | 决定是否必须启用独立 `lidar_link` | 待实测 |
| 雷达实际测量原点与旋转中心的空间偏差 | 判断能否只用一个原点表示雷达数据 | 待实测 |
| 启用 `lidar_link` 时的 X/Y/Z 平移 | `base_link -> lidar_link` 固定外参 | 待标定 |
| 启用 `lidar_link` 时的 roll/pitch/yaw | `base_link -> lidar_link` 固定外参 | 待标定 |
| IMU 原点相对 `base_link` 的平移 | `base_link -> imu_link` 固定外参 | 待实测 |
| IMU 坐标轴相对 `base_link` 的旋转 | `base_link -> imu_link` 固定外参 | 待实测 |
| 悬架压缩、载荷变化对雷达中心高度的实际影响 | 决定 `H` 的适用工况和是否需要重新标定 | 待实测 |
| AGV 1 与 AGV 2 的机械安装差异 | 决定两份 URDF/profile 的差异范围 | 待确认 |
| 车辆序列号与 `agv1`、`agv2` 的映射 | 防止加载错误 profile | 待确认 |
| 若使用相机，相机原点和坐标轴相对 `base_link` 的外参 | 后续感知接入 | 待确认 |

用于轮胎检测独立验证的轮心、轮距或半径标定值可以在后续测试计划中补充，但它们不应
被复制进本包的固定 TF 配置来替代真实检测结果。

## 15. 待评审决策

开始实现前仍需确认：

1. `base_link` 的坐标轴是否与雷达机械轴完全同向，还是仅原点相同。
2. 首版是否直接省略 `lidar_link`，还是先保留一个来自真实外参的独立 frame。
3. `base_footprint` 的地面基准采用轮胎接地面还是车辆规定零高度面。
4. 雷达测量原点与机械旋转中心是否存在不可忽略的偏差。
5. `robot_localization` 的实际参数文件位置和输入话题。
6. 两台 AGV 是否在同一 ROS domain 中共享 `map` 和 TF 树。
7. EKF 参数中的 `base_link_frame` 是否允许直接改为
   `agvX/base_footprint`，并与滤波器状态定义保持一致。
8. 是否允许 `coordinate_manager` 启动 `robot_state_publisher`。
9. 轮胎检测输出的具体消息类型和双车话题命名。

首版默认架构为：

- 保留 `base_link`，原点为雷达旋转中心。
- 首版允许省略 `lidar_link`，但保留独立雷达外参扩展模式。
- `base_footprint` 位于地面投影点，局部基准面 Z=0。
- 固定 TF 以展开后的 URDF/Xacro 为唯一数值依据。
- EKF 发布 `odom -> base_footprint`，并与实际 `robot_localization` 参数一致。
- 双 AGV 共享 `map`，其余 frame 显式使用 `agv1/`、`agv2/` 前缀。
- `coordinate_manager` 只负责配置、固定 TF 生成协调和分级健康检查。
- 轮胎检测结果统一输出在本车 `base_link`。

## 16. 本次架构评审修改摘要

1. 明确 `base_link` 继续以雷达旋转中心为原点，但轴向必须经过实车确认。
2. 首版允许省略 `lidar_link`，同时增加独立雷达外参和独立 frame 的扩展方案；
   明确禁止通过修改 `PointCloud2.frame_id` 伪造变换。
3. 明确 `base_footprint` 位于地面投影点，其局部地面基准面为 `Z=0`。
4. 明确 EKF 必须发布 `odom -> base_footprint`，且必须与实际
   `robot_localization` 参数一致；禁止用静态 publisher 补偿错误参数。
5. 增加双 AGV 帧命名规范：共享 `map`，其余 frame 使用 `agv1/`、`agv2/` 前缀；
   明确 ROS namespace 不会自动前缀化 frame。
6. 简化 `frame_manager` 首版职责为 TF 可达性、时间戳、变换数值和配置一致性检查，
   不强制实现发布者身份检查。
7. 禁止重复实现 TF2 的数学功能，组合、逆变换和点变换直接使用 TF2。
8. 明确固定 TF 的实际数值来源和发布依据是 URDF/Xacro，profile YAML 不重复维护
   同一套外参。
9. 增加 L0-L5 分级系统就绪状态，并将自动运动许可与基础 TF、局部状态估计、全局定位
   和感知目标状态关联。
10. 保留轮胎检测结果统一输出在本车 `base_link` 的接口设计。

## 17. 首版实现与运行入口

首版已实现：

- C++ `frame_manager` 运行检查节点。
- profile 结构校验和 frame 前缀校验。
- EKF frame 参数与实际 EKF YAML 的一致性检查。
- 基于 TF2 的固定链可达性和 URDF 数值一致性检查。
- 动态 TF 时间戳、前进/回退和数值有效性检查。
- 点云和 `PoseArray` 轮胎检测结果的 frame/时间检查。
- L0-L5 分级就绪状态。
- `DiagnosticArray` 状态输出和自动运动许可布尔输出。
- 通用 Xacro 和 launch 入口。

启动示例：

```bash
ros2 launch coordinate_manager coordinate.launch.py \
  profile:=agv1_frames.yaml \
  base_link_height_m:=<measured_height>
```

`base_link_height_m` 没有默认机械值。未提供实测值时 launch 会直接失败，不生成带
伪造高度的 URDF。启用独立雷达或 IMU frame 时，还必须提供对应的实测外参启动参数。

运行话题：

| 话题 | 类型 | 含义 |
|---|---|---|
| `/agvX/coordinate_manager/status` | `diagnostic_msgs/msg/DiagnosticArray` | L0-L5 检查明细 |
| `/agvX/coordinate_manager/autonomous_motion_ready` | `std_msgs/msg/Bool` | L5 且严格模式通过 |

首版轮胎检测话题暂定为 `geometry_msgs/msg/PoseArray`，具体业务消息类型确认后替换
对应订阅器。当前 profile 引用的 EKF YAML 只固定了 frame 契约，传感器输入话题和
协方差尚未填写，因此不得把 `config_status` 改为 `verified`。
