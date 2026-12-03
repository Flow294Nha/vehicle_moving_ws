# Stage 0：底盘静止 · 中置宇树 4D LiDAR L2 录包与验收清单（1 页执行版）

> **目的**：底盘全程静止，仅给宇树 4D LiDAR L2 通电，通过**先录 1 段 15–30 s 短包过脚本验收、再正式采集**，把三件事测清：**车体真实自遮挡扇角、目标刚露头时每帧有效点数、首个原始有效点到两帧确认的真实耗时**。  
> **红线**：拿到实测外参、遮挡角与切片参数前，**不跑** L2B / U01 / U11 仿真复核；**不动**现有冻结基线与英文/中文候选稿。

---

## 一、开录前 3 项必存现场快照（严禁把默认参数当实测值）

1. **保存实际运行配置**（存入本次采集目录 `run_YYYYMMDD_HHMM/`）：
   ```bash
   cp <实际使用的_launch.py> ./runtime_launch.py
   ros2 param dump /unitree_lidar_ros2_node > ./runtime_lidar_params.yaml
   ros2 param dump <切片节点名> > ./runtime_slicer_params.yaml
   ```
   核对并记录实际值：`work_mode`（**3D 点云高度切片** vs 原生 2D 180°/192° 单平面——本测试必须用 3D 模式做高度切片，勿与原生 2D 或仿真 360 束平面混为一谈）、`cloud_scan_num`（默认 18，仅作待核对预期）、`use_system_timestamp`、切片高度带 `[z_min, z_max]`。
2. **填写停位元数据**（复制 [stage0_stance_metadata_template.yaml](stage0_stance_metadata_template.yaml)）：
   - **两停位**：`S0_centerline`（中线 $y = 0$）与 `S1_peek_0346`（侧移 $y = +0.346\text{ m}$），均摆在停车线前缘余量处（如车头最前缘距冲突区入口 $d_{\text{front}} \approx 0.30\text{ m}$）。
   - **实测物理量**：车头最前缘至入口实测距离 $d_{\text{front}}$、车身相对通道偏航角 $\psi$、L2 光学中心相对 `base_link` 的实测外参 $(d_x, d_y, z, \text{roll}, \text{pitch}, \text{yaw})$，拍照留档。
3. **布置共用目标标线与独立记录表**（复制 [stage0_target_marks_template.csv](stage0_target_marks_template.csv)）：
   - 沿横穿车道从冲突区入口向外贴编号标线 `M01, M02, ...`（如每 `0.25–0.50 m` 一档，覆盖被柱子遮挡区与露出区）。
   - **两停位必须使用同一物理目标、同一组地面标线**，记录每条标线在雷达系下的坐标 $(x, y)$ 及沿横穿车道距离 $s$。

---

## 二、必录 ROS 2 话题（四层同钟，缺一不可）

```bash
ros2 bag record -o run_YYYYMMDD_short \
  /unilidar/cloud \
  /unilidar/imu \
  /scan \
  /tracker/confirm_events \
  /tf /tf_static \
  /stage0/mark_event
```

| 层次 | 推荐话题（若现场改名，在脚本参数指定） | 为什么绝不能漏 |
|---|---|---|
| **1. 原始 3D 点云** | `/unilidar/cloud`（`PointCloud2`） | 必须含逐点 `x, y, z, ring, time`；用于测**真实同方位角重访周期**与**首个原始命中点** |
| **2. 送入跟踪器的切片** | `/scan`（`LaserScan` 或切片后 `PointCloud2`） | 检出**“原始点云看得见、切片后消失”**的链路损失 |
| **3. 跟踪器确认事件** | `/tracker/confirm_events`（或带状态轨迹话题） | 同步记录 `track_id`、`frame_id`、`(x, y)`、确认时刻 `stamp`，**建议顺手附带跟踪器收到该切片的回调时刻 `slice_rx_stamp` 及对应切片的 `slice_header_stamp`**（若现场暂未加回调打点，脚本自动使用 rosbag 接收时刻并显式标注为 `bag_rx_proxy` 代理值，绝不拿 `header.stamp + scan_time` 推算） |
| **4. 坐标与标线同步** | `/tf`, `/tf_static`, `/stage0/mark_event`（可选 `std_msgs/String`） | 保证点云、切片、确认与目标编号处于同一系统时钟 |

> **极简标线打点命令**（目标到位停稳 2 s 时在终端敲一行，直接把标线号写入 bag 同一时钟）：
> ```bash
> ros2 topic pub --once /stage0/mark_event std_msgs/msg/String \
>   "{data: '{\"mark_id\":\"M03\",\"action\":\"enter\"}'}"
> ```

---

## 三、正式采集的三段内容（全部在底盘静止下完成）

1. **A. 已知背景自遮挡参照扫测（30 s）**：在 L2 四周已知半径（如 `1.5–2.5 m`）有连续实墙或手持标靶绕车走完整一圈 `360°`，记录参照半径区间。**严禁仅凭“某方向无回波”判定车体遮挡**——只有“明知该方向有近距参照物却无命中/出现近车体回波”才记为自遮挡。
2. **B. 中线停位 `S0_centerline` 立柱露头测试**：
   - **逐点静停**：同一目标依次停在 `M01 → Mk`（每标线静停 `≥ 2 s`，覆盖 ~10 圈扫描）；
   - **连续露头**：目标从柱后阴影以 ~`0.5–1.0 m/s` 连续移出（重复 3–5 次）。
   - **完整保留**“原始点云可见但切片消失”和“始终未确认”的试次，**禁止删档**。
3. **C. 侧移停位 `S1_peek_0346` 立柱露头测试**：保持同一立柱、同一目标、同一组地面标线 `M01..Mk`，重复 B。

---

## 四、第一次短包验收门禁（通过后再正式采集！）

**第一段 15–30 s 短包只需做一个清楚的动作**：在中线停位先录 **~5 s 空背景** → 让 **1 个编号目标**从柱后露出至指定标线 → 再撤回柱后。随后立即运行检查脚本：

```bash
source /opt/ros/jazzy/setup.bash
python3 /mnt/d/AGV_Experiments/sci_dynamic_pred_dwb/stage0_center_l2_bench/check_stage0_bag.py \
  --bag ./run_YYYYMMDD_short \
  --marks-csv ./stage0_target_marks.csv \
  --meta-yaml ./stage0_stance_metadata.yaml \
  --out-dir ./short_check_out
```

**短包 `PASS_STRICT_ONLINE` 的硬标准（全部满足方可正式采集）：**
- [ ] **字段齐全 + 亚周期时钟校验**：`/unilidar/cloud` 含逐点 `time` 与 `ring`；原始点云、切片与确认事件均无未来时间戳（`> 20 ms`）或超周期缓冲积压（不仅是粗略 `< 2 s` 判据），且 TF 实际连通 `sensor_frame ↔ base_frame` 与 `slice_frame`。
- [ ] **实测重访周期可读**：脚本从逐点时间戳算出实际方位角重访周期 $T_{\text{revisit}}$（而非直接假设 `1/5.55 s`）。
- [ ] **同一露头事件的因果顺序与身份可核对**：确认事件必须带有效 `track_id`、`frame_id`（非雷达系时经 bag 内 TF 自动变换对齐）及空间坐标 `(x, y)`，且严格满足因果先后：**首个原始点 $t_{\text{raw,first}}$ ≤ 切片到达时刻（优先取跟踪器回调 `slice_rx_stamp`，缺省标注为 rosbag 接收代理值 `bag_rx_proxy`，不用 `scan_time` 推算）≤ 在线确认时刻 $t_{\text{confirm,online}}$**；先于首点的旧轨迹确认会被自动剔除并报警。
- [ ] **两类距离严格分离**：输出图与表已分开报告**“最远检测标线”**与**“从入口起无遮挡空洞的连续通视距离 $s_{\text{clear,real}}$”**。
