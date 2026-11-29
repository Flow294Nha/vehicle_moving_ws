# 轮胎检测算法设计过程

此目录用于记录轮胎检测算法的设计过程，包括思路、中间结果、实验脚本
和阶段性结论。算法成熟后，再迁移到正式的轮胎检测项目。

当前状态：第一版完整算法已完成。预处理和平面拟合的记录见
`docs/phase1_summary.md`，完整算法说明见 `docs/v1_algorithm.md`。

## 第一版算法流程

1. 读取原始 ASCII PCD；
2. 预处理：有效性检查、ROI 裁剪、圆柱过滤、x/y 边界过滤、
   体素降采样、统计离群点去除，得到 clean 点云；
3. 按 `x = 0` 把 clean 点云分成 `clean_left` 和 `clean_right`；
4. 对左右两侧分别用 RANSAC 分割内侧平面，并用 PCA 精化法向量；
5. 只保留位于平面胎体一侧的点，投影到各自平面；
6. 在投影点中自动发现圆：多假设 RANSAC + 角度覆盖率评分 +
   Taubin 精化，不需要人工指定 u/v 区域；
7. 输出左右圆心和半径，并在 RViz 中显示。

输入和输出 PCD 均使用 `x y z intensity` 四个 32 位浮点字段。

## 目录结构

```text
algorithm_design/
├── tire_preprocess/            # 预处理算法库
├── configs/
│   ├── preprocess.yaml         # 当前预处理参数
│   ├── rviz_v6.rviz            # 当前第一版 RViz 配置
│   └── experiments/            # 历史实验 RViz 配置
├── scripts/
│   ├── preprocess_cloud.py     # 单独运行预处理
│   ├── run_v1.py               # 预处理、分片、平面拟合
│   ├── run_circle_auto.py      # 自动圆拟合
│   ├── publish_circle_centers.py
│   ├── visualize_v6_rviz.sh    # 当前第一版 RViz 入口
│   └── experiments/            # 历史实验脚本
├── tests/                      # 单元测试
├── docs/                       # 阶段记录和算法说明
├── outputs/                    # 各版本输出
└── snapshot_*.pcd              # 原始样例
```

## 运行第一版算法

```bash
cd /home/sxl/ros2_ws/algorithm_design

# 1. 预处理、左右分片、平面拟合
python3 scripts/run_v1.py \
  --input snapshot_18frames.pcd \
  --config configs/preprocess.yaml \
  -o outputs/v1_18frames

# 2. 自动圆拟合
python3 scripts/run_circle_auto.py \
  --v1-dir outputs/v1_18frames \
  -o outputs/v6_auto
```

## RViz 展示

```bash
scripts/visualize_v6_rviz.sh
```

RViz 显示左右 clean 点云和两个拟合圆。点云样式为 Points。

## 单元测试

```bash
python3 -m pytest
```

`configs/preprocess.yaml` 中的 ROI、体素大小和离群点参数是实验初始值，
需要根据轮胎实际位置和目标分辨率继续调整。
