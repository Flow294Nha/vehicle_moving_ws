# Stage 0 实操手册：小框架 + 中置宇树 4D LiDAR L2 短包录包与验收（Ubuntu 22.04 · ROS 2 Humble）

> **用途**：无需等整车完工，仅用装好中置宇树 4D LiDAR L2 的小框架与 22.04 工控机，按本手册完成 **第一段 15–30 s 实物短包录包与脚本验收**；短包通过后再按相同流程做中线与 `+0.346 m` 两静止停位正式采集。  
> **配套工具**：同目录下 [STAGE0_CENTER_L2_BENCH_CHECKLIST.md](STAGE0_CENTER_L2_BENCH_CHECKLIST.md)、[check_stage0_bag.py](check_stage0_bag.py)、[stage0_target_marks_template.csv](stage0_target_marks_template.csv)、[stage0_stance_metadata_template.yaml](stage0_stance_metadata_template.yaml)。

---

## 一、本阶段要回答的问题与验收目标

- **第一段短包（15–30 s）**：只做一个清楚动作（空背景 → 1 个编号目标从柱后露出 → 撤回），验证同一目标能否沿 `track_id` 完整追溯：**标线位置 → 首个原始 3D 命中点 → 切片保留 → 在线确认**，并检查字段、时钟、TF 和实测重访周期是否无误。
- **正式两停位采集（短包通过后）**：在同一立柱、同一目标、同一组地面标线下，分别在中线（$y = 0$）和侧移（$y = +0.346\text{ m}$）静止停位采集，保持车头最前缘至冲突区入口距离 $d_{\text{front}}$ 与车身朝向一致，输出**原始点云命中 / 切片保留 / 跟踪器确认**三层逐标线结果并对照规划器通视要求 $s_{\text{req}}$，据此裁决下一步是**改切片**还是做**同一台 L2 的临时前置支架对照**。

---

## 二、第 1 步：现场物理布置与卷尺记录（约 5 分钟）

1. **静止摆放小框架**：将装好中置宇树 L2 的小框架静止放在平地上（先摆**中线停位**）。
2. **布置模拟立柱**：在小框架斜前方一侧使用真实立柱或立放纸箱/木板挡板（宽 `40–60 cm`、高 `> 1.2 m`）形成遮挡拐角。
3. **准备 1 个测试目标**：立放纸箱 / 塑料桶 / 小推车（高 `0.5–1.0 m`、宽 `0.4–0.6 m`）。
4. **贴标线并拿卷尺记录 4 项实测数**（勿凭估测）：
   - **雷达坐标系约定**：以宇树 L2 光学中心为原点，正前方为 `+x`，正左方为 `+y`，正右方为 `-y`，向上为 `+z`。
   - **实测项 1**：L2 光学中心相对小框架几何中心的偏置 `(dx, dy)` 及离地高度 `z`（米）；
   - **实测项 2**：假想车头最前缘距冲突区入口线的距离 $d_{\text{front}}$（米）与车身偏航角（度）；
   - **实测项 3**：在柱后横穿车道地面贴 **1 条编号胶带标线 `M01`**（正式采集时从入口向外贴 `M01..Mk` 共 5–8 条），量出 `M01` 相对雷达光学中心的坐标 `(target_x_sensor_m, target_y_sensor_m)` 与沿横穿车道距入口距离 `s_cross_lane_m`；
   - **实测项 4**：拍 1 张包含小框架、立柱与地面标线的现场照片留档。

---

## 三、第 2 步：22.04 工控机开启 3 个终端（全部在车机本机运行）

> **重要**：所有节点与 `ros2 bag record` 必须运行在**同一台 Ubuntu 22.04 工控机**本地硬盘上，**不要**跨网连到 24.04 电脑远程录包（避免跨版本 DDS 丢帧与网络时钟抖动）。

### 终端 1：启动宇树 L2 驱动 + 保存实际参数快照

```bash
source /opt/ros/humble/setup.bash
source <你的unilidar工作空间>/install/setup.bash
ros2 launch unitree_lidar_ros2 launch.py
```

开一个临时终端核对点云字段并保存运行时参数（不要把默认 `cloud_scan_num=18` 直接当实测值）：

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/stage0_short_run && cd ~/stage0_short_run

# 1. 保存实际运行参数与 launch 文件副本
ros2 param dump /unitree_lidar_ros2_node > runtime_lidar_params.yaml
cp <实际使用的_launch.py> ./runtime_launch.py

# 2. 快速核对话题列表与 PointCloud2 字段（确认存在 x, y, z, ring, time）
ros2 topic list
ros2 topic echo /unilidar/cloud --once --no-arr | head -n 45
```

### 终端 2：启动静态 TF + 3D 高度切片 `/scan`（+ 在线跟踪器）

1. **发布静态 TF**（把 `0 0 0.085` 替换为第 1 步实测的 `dx dy z`；若车上 URDF 已发布 `base_link -> unilidar_lidar`，跳过此命令）：
   ```bash
   source /opt/ros/humble/setup.bash
   ros2 run tf2_ros static_transform_publisher 0 0 0.085 0 0 0 base_link unilidar_lidar
   ```
2. **启动 3D 点云高度切片节点**（若车机已有自己的切片节点，运行自己的并 `ros2 param dump` 保存参数；若尚未部署，可用 ROS 2 官方 `pointcloud_to_laserscan`，未安装先执行 `sudo apt install ros-humble-pointcloud-to-laserscan`）：
   ```bash
   source /opt/ros/humble/setup.bash
   ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node \
     --ros-args -r cloud_in:=/unilidar/cloud -r scan:=/scan \
     -p target_frame:=unilidar_lidar -p min_height:=0.05 -p max_height:=1.00 \
     -p range_min:=0.05 -p range_max:=15.0 -p use_inf:=true
   ```
3. **启动在线跟踪器节点**（发布 `/tracker/confirm_events` 或带状态的轨迹话题）：
   - 推荐事件 JSON 字段（`std_msgs/msg/String`）：
     ```json
     {
       "event": "confirmed",
       "track_id": "1",
       "frame_id": "unilidar_lidar",
       "stamp": 1733210005.812,
       "slice_rx_stamp": 1733210005.806,
       "slice_header_stamp": 1733210005.620,
       "x": 1.10,
       "y": -1.50,
       "n_points": 6,
       "consecutive_frames": 2
     }
     ```
   - `slice_rx_stamp`（跟踪器回调收到该切片的时刻）与 `slice_header_stamp`（对应切片帧头时间）为建议保留字段；若首次上电暂未打点，脚本会自动使用 rosbag 接收时刻并显式标为代理值 `bag_rx_proxy`（**绝不使用 `header.stamp + scan_time` 推算**）。
   - 若第一天车机尚未接通在线跟踪器，仍可先录 `/unilidar/cloud`、`/scan` 与 `/tf_static` 短包，后续验包时加 `--allow-offline-replay` 先核验点云字段、重访周期与切片质量。

---

## 四、第 3 步：录 20 秒实物短包（终端 3）

在 **终端 3** 运行录包命令（话题名如与现场不同，按 `ros2 topic list` 实际名称替换）：

```bash
cd ~/stage0_short_run
source /opt/ros/humble/setup.bash
ros2 bag record -o short_test_01 \
  /unilidar/cloud \
  /unilidar/imu \
  /scan \
  /tracker/confirm_events \
  /tf /tf_static \
  /stage0/mark_event
```

**回车开录后，照秒表完成下面 3 段单一清楚动作（共约 20 秒）：**

| 时间段 | 现场动作 | 目的 |
|---|---|---|
| **0 ~ 5 s** | 人退开，目标藏在立柱后完全不可见 | 录 5 s 纯空背景，核查背景误报与无目标状态 |
| **5 ~ 15 s** | 将目标推/搬至胶带标线 `M01` 并静止停稳约 10 s（操作人随即退离目标区域） | 产生 1 次清晰露头事件；记下到位与撤离的大致秒数 |
| **15 ~ 20 s** | 将目标撤回立柱后，静录 3–5 s 后按 `Ctrl + C` 停止录包 | 核查目标撤离与结束边界 |

> **可选精确打点**：如果身边多开一个终端，目标放上 `M01` 时敲一行，撤走时敲一行，脚本会自动按 bag 同一时钟锁定时间窗：
> ```bash
> ros2 topic pub --once /stage0/mark_event std_msgs/msg/String "{data: '{\"mark_id\":\"M01\",\"action\":\"enter\"}'}"
> ros2 topic pub --once /stage0/mark_event std_msgs/msg/String "{data: '{\"mark_id\":\"M01\",\"action\":\"leave\"}'}"
> ```

---

## 五、第 4 步：拷回电脑运行短包验收脚本

### 1. 完整拷贝短包目录
将车机上整个 `~/stage0_short_run/` 目录（**必须包含 `short_test_01/metadata.yaml` 与 `.db3` 文件，以及 `runtime_lidar_params.yaml`**）拷贝到电脑：
`D:\AGV_Experiments\sci_dynamic_pred_dwb\stage0_center_l2_bench\runs\short_test_01\`

### 2. 填写 1 行标线 CSV（`short_marks.csv`）
复制 [stage0_target_marks_template.csv](stage0_target_marks_template.csv) 为 `short_marks.csv`，只留 `M01` 这一行并填入第 1 步卷尺测得的坐标与第 3 步的相对秒数（如 `t_start_s = 5.0`、`t_end_s = 15.0`；若录了 `/stage0/mark_event` 会自动覆盖）。

### 3. 运行离线检查脚本
- **在电脑 WSL（Ubuntu 24.04 · ROS 2 Jazzy）运行**：
  ```bash
  source /opt/ros/jazzy/setup.bash
  python3 /mnt/d/AGV_Experiments/sci_dynamic_pred_dwb/stage0_center_l2_bench/check_stage0_bag.py \
    --bag /mnt/d/AGV_Experiments/sci_dynamic_pred_dwb/stage0_center_l2_bench/runs/short_test_01 \
    --marks-csv /mnt/d/AGV_Experiments/sci_dynamic_pred_dwb/stage0_center_l2_bench/runs/short_marks.csv \
    --out-dir /mnt/d/AGV_Experiments/sci_dynamic_pred_dwb/stage0_center_l2_bench/runs/short_out
  ```
- **或直接在 22.04 车机现场运行**（将 `jazzy` 换为 `humble` 并改路径即可，需安装 `python3-numpy python3-matplotlib python3-yaml`）。
- 若本次暂未运行在线跟踪器，在命令末尾追加 `--allow-offline-replay` 查看离线重放诊断（严格门禁仍会如实标明缺少在线话题）。

### 4. 短包验收通过标准（查 `stage0_bag_report.json` 与两张 PNG 图）
- `raw_has_per_point_time_and_ring = true`，且实测 `revisit_period.median_s` 正常可读（从点时间戳实测，不靠假设）；
- `tf_sensor_and_slice_connected = true`，且 `clocks_epoch_and_skew_ok = true`（无未来时间戳或超周期积压）；
- `M01` 能沿同一 `track_id` 清晰复核：**首个原始 3D 点 `(t_raw_first, x, y, z, ring)` → 首帧切片保留（标注 `tracker_rx_callback` 或 `bag_rx_proxy`）→ 经坐标系对齐后的在线确认（且 `causal_order_ok = true`）**。

---

## 六、第 5 步：短包通过后的正式两停位采集与决策口径

短包验收通过后，再正式采集三段数据（底盘仍保持静止）：

1. **已知背景自遮挡参照扫测（30 s）**：在 L2 四周已知半径区间（如 `1.5–2.5 m`）有实墙或手持标靶绕车走完 `360°`，将参照半径与实测覆盖角填入 `stage0_stance_metadata.yaml` 的 `self_occlusion_reference`（无参照物方向一律保持 `UNPROBED_NO_REF`，绝不将“无回波”直接判作车体遮挡）。
2. **中线停位（`S0_centerline`, $y = 0$）**：同一目标依次在地面共用标线 `M01 → Mk` 逐点静停（每标线 `≥ 2 s`）并做 3–5 次连续露头；**完整保留**“原始点云看得见但切片消失”和“始终未确认”的试次。
3. **侧移停位（`S1_peek_0346`, $y = +0.346\text{ m}$）**：保持**同一立柱、同一目标、同一组地面标线、同一车头至入口距离 $d_{\text{front}}$ 与车身朝向**，重复上述步骤。

**用两停位的三层实测图 + 规划器要求通视距离 $s_{\text{req}}$ 决定下一步：**
- **原始点云稳定看到、切片却持续丢失** → 优先修改高度切片/滤波参数；
- **两停位的原始点云都在同一近段被立柱或车体遮挡、连续通视距离不足 $s_{\text{req}}$** → 用同一台宇树 L2 做临时前置支架对照，用实测数据判断是否值得改支架。

---

## 附：22.04（Humble）与 24.04（Jazzy）跨环境 3 条避坑提醒

1. **必须在本机 22.04 录包**：切勿从 24.04 电脑跨网订阅 22.04 话题录包。
2. **拷贝必须带 `metadata.yaml`**：`rosbag2` 文件夹缺少 `metadata.yaml` 将无法打开；22.04 Humble 默认生成的 `sqlite3`（`.db3`）可直接由 24.04 Jazzy 的 `check_stage0_bag.py` 读取。
3. **不提前跑仿真复核**：拿到实测外参、参照自遮挡角与切片结果前，不动现有冻结稿件与 `v3_brake_fix/`，也不做 L2B / U01 / U11 的带假定复核。
