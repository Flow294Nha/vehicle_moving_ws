# 队友实测交接包（Stage 0：小框架 + 中置宇树 4D L2，Ubuntu 22.04 · ROS 2 Humble）

> **免改主仓库**：本包为独立运行工具，**不需要修改 `vehicle_moving_ws` 任何文件**，也不需要额外 `apt install` 插件（仅依赖车机已有的 ROS 2 Humble + `numpy`；如需在车机本机跑离线验包脚本，另需 `python3-matplotlib`、`python3-yaml`）。

---

## 一、为什么多带了这两个脚本？（已对照 `vehicle_moving_ws` 源码确认）
- 你的 `vehicle_moving_ws` 里已有宇树 L2 驱动 `unilidar_sdk2`（发 `/unilidar/cloud`、`/unilidar/imu`，坐标系 `unilidar_lidar`）；
- 但库里目前缺少 **3D→2D 高度切片** 和 **2 帧在线目标确认节点**，且 `robot.urdf.xacro` 的雷达坐标系名是 `laser_link`（未连通 `unilidar_lidar`）。
- 本包里的 `stage0_slice_and_track_node.py` + `record_stage0_short_bag.sh` 一次性补齐这三处缺口。

---

## 二、现场 3 步录完第一段 20 秒短包（全在 22.04 车机本机跑）

### 准备（3 分钟）
1. 小框架（装好中置宇树 L2）静止摆在立柱前，在柱后横穿车道地上贴 **1 条胶带标线 `M01`**。
2. 卷尺量 3 个数记在手机备忘录：
   - L2 光学中心相对小框架中心 `(dx, dy)` 与离地高度 `z`（米）；
   - 假想车头最前缘距路口入口线距离 `d_front`（米）；
   - `M01` 相对雷达光学中心的坐标 `(x, y)`（正前 `+x`、正左 `+y`、正右 `-y`）。

### 终端 1：起你现有的宇树 L2 驱动
```bash
source /opt/ros/humble/setup.bash
source ~/vehicle_moving_ws/ros2_ws/install/setup.bash   # 替换为你的实际路径
# 若接了显示器可直接 launch；无显示器建议直接起节点避免 rviz2 报错：
ros2 run unitree_lidar_ros2 unitree_lidar_ros2_node --ros-args \
  -p initialize_type:=2 -p work_mode:=0 -p use_system_timestamp:=true \
  -p cloud_scan_num:=18 -p lidar_ip:=192.168.1.62 -p local_ip:=192.168.1.2 \
  -p lidar_port:=6101 -p local_port:=6201 \
  -p cloud_frame:=unilidar_lidar -p cloud_topic:=unilidar/cloud \
  -p imu_frame:=unilidar_imu -p imu_topic:=unilidar/imu
```

### 终端 2：起本包的高度切片 + 2 帧在线跟踪节点（注意：启动后前 4 秒请保持空背景！）
```bash
cd /path/to/teammate_stage0_handoff_humble
source /opt/ros/humble/setup.bash
python3 stage0_slice_and_track_node.py --z-min 0.05 --z-max 1.00 --bg-calib-sec 4.0
```
> 节点会自动在前 **4 秒** 学习空背景墙面/立柱，终端打印 **`Static background calibrated ... Tracking ACTIVE.`** 即可开始录包（或者先开终端 3 录包再让目标在第 5 秒出现，效果更好）。

### 终端 3：一键发静态 TF + 存参数 + 录 20 秒短包
```bash
cd /path/to/teammate_stage0_handoff_humble
# 把最后三个数 0.0 0.0 0.085 换成你卷尺量出的实测 dx dy z（米）
bash record_stage0_short_bag.sh short_test_01 0.0 0.0 0.085
```
**回车开录后，照秒表做这 1 个动作（约 20 秒）：**
1. **0 ~ 5 秒**：人闪开，目标藏在立柱后完全看不见（纯空背景）；
2. **5 ~ 15 秒**：把目标（纸箱/桶/小车）推到胶带标线 `M01` 停稳约 10 秒，操作人退开；
3. **15 ~ 20 秒**：把目标撤回立柱后，再静录 3 秒 → 按 **`Ctrl + C`** 结束。

---

## 三、录完发回什么？
直接把生成的 `./runs/short_test_01_YYYYMMDD_HHMMSS/` **整个文件夹**（里面有 `short_test_01/` 含 `metadata.yaml` + `.db3`，以及两个 `runtime_*_params.yaml`）打包发回，再附带手机记的那 **3 个卷尺数**（`dx dy z`、`d_front`、`M01` 的 `(x, y)` 坐标）即可！

> 如需在 22.04 车机现场立刻自检，也可直接运行本包内的 `check_stage0_bag.py`（命令见 [STAGE0_SHORT_BAG_OPERATION_GUIDE.md](STAGE0_SHORT_BAG_OPERATION_GUIDE.md)）。
