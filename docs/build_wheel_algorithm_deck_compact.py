# -*- coding: utf-8 -*-
"""精简版：导师汇报 PPT（8 页）。

反馈：算法细节不要铺开讲，按流程列一张表即可。
用法：
    python docs/build_wheel_algorithm_deck_compact.py
输出：
    2026-11-04_wheel-algorithm-design-compact.pptx
"""
from __future__ import annotations

import os

from pptx.dml.color import RGBColor

from build_wheel_algorithm_deck import (
    Presentation, Inches, Pt, PP_ALIGN, MSO_ANCHOR, MSO_SHAPE, MSO_LINE,
    NAVY, BLUE, RED, GREY, MUTED, LIGHT, PALE_RED, BORDER, RULE, WHITE, INK,
    DARK_BG, DARK_PANEL, FONT, MONO, SW, SH, MARGIN, CONTENT_W,
    add_title, add_text, add_panel, add_table, add_line, add_arrow, add_dot,
    add_notes, new_slide, shape_text, slide_mounting,
)


HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(HERE), "2026-11-04_wheel-algorithm-design-compact.pptx")


# ---------------------------------------------------------------- 封面
def slide_cover(prs):
    slide = new_slide(prs)
    add_panel(slide, 0, 0, 0.26, SH, fill=NAVY, line=None, shape=MSO_SHAPE.RECTANGLE)

    add_text(slide, 1.0, 1.00, 11.0, 0.35,
             [{"text": "算法设计结果  ·  导师汇报", "size": 13, "bold": True,
               "color": BLUE}])
    add_text(slide, 1.0, 1.60, 11.2, 0.75,
             [{"text": "左右双轮识别算法设计", "size": 40, "bold": True,
               "color": NAVY, "line_spacing": 1.0}])
    add_text(slide, 1.0, 2.45, 11.2, 0.55,
             [{"text": "五阶段方案与算法流程表", "size": 23, "color": BLUE}])
    add_line(slide, 1.0, 3.20, 3.20, 3.20, color=BLUE, width=2.2)

    add_text(slide, 1.0, 3.55, 11.0, 0.42,
             [{"text": "3D 激光雷达  ·  点云预处理  ·  单轮拟合  ·  双轮 / 四轮验证",
               "size": 16, "color": GREY}])
    add_text(slide, 1.0, 4.30, 10.5, 0.75,
             [{"text": "2026-11-04　　｜　　汇报人：＿＿＿", "size": 14,
               "color": GREY, "space_after": 4},
              {"text": "精简版：算法细节集中在第 4 页表格；精度数字均为建议门槛，尚未实测。",
               "size": 12.5, "color": MUTED}])

    add_text(slide, 1.0, 6.28, 11.0, 0.28,
             [{"text": "01 雷达选位   ›   02 预处理   ›   03 左右分割   ›   "
                       "04 单轮拟合   ›   05 双轮 / 四轮验证",
               "size": 11, "color": MUTED, "font": MONO}])
    add_notes(slide, "这次只讲一张图和一张表：五阶段怎么串，以及每一步用什么算法。"
                     "不再展开公式推导。")


# ---------------------------------------------------------------- 总体方案
def slide_overview(prs):
    slide = new_slide(prs)
    add_title(slide, "00　总体方案",
              "五阶段闭环：先分左右，再做单轮拟合，最后做双轮 / 四轮验证",
              2, "单机只做到双轮；四轮几何与矩形拟合在两机融合层完成")

    stages = [
        ("01", "雷达安装与选位", "外参 + 坐标转换"),
        ("02", "点云预处理", "ROI · 降采样 · 去噪 · 地面"),
        ("03", "左右轮胎分割", "按 y0 分成两个点云"),
        ("04", "单轮拟合", "聚类 · 平面 · 圆"),
        ("05", "双轮 / 四轮验证", "几何约束 + 矩形拟合"),
    ]
    w, gap, x0, y = 2.28, 0.20, 0.54, 1.52
    for i, (num, head, sub) in enumerate(stages):
        x = x0 + i * (w + gap)
        fill = NAVY if i == 3 else WHITE
        box = add_panel(slide, x, y, w, 1.40, fill=fill,
                        line=NAVY if i == 3 else BORDER, line_w=1.1, radius=0.07)
        add_text(slide, x + 0.15, y + 0.12, 0.45, 0.25,
                 [{"text": num, "size": 10, "bold": True,
                   "color": RGBColor(0x9D, 0xC3, 0xE6) if i == 3 else BLUE,
                   "font": MONO}])
        add_text(slide, x + 0.15, y + 0.40, w - 0.30, 0.42,
                 [{"text": head, "size": 15, "bold": True,
                   "color": WHITE if i == 3 else NAVY}])
        add_text(slide, x + 0.15, y + 0.92, w - 0.30, 0.38,
                 [{"text": sub, "size": 10.5,
                   "color": RGBColor(0xD6, 0xE4, 0xF2) if i == 3 else GREY}])
        if i < 4:
            add_arrow(slide, x + w + 0.02, y + 0.70, x + w + gap - 0.02, y + 0.70,
                      color=BLUE, width=1.2)

    # 三条设计原则
    items = [
        ("分治", "左右各成一个搜索空间，避免左右轮与车身混在一起。"),
        ("降维", "胎侧先拟合成平面，圆拟合只剩 (a, b, R)。"),
        ("互验", "单轮结果不直接输出，双轮 / 四轮约束通过才放行。"),
    ]
    cw, cgap = 3.95, 0.18
    for i, (head, body) in enumerate(items):
        x = 0.54 + i * (cw + cgap)
        add_panel(slide, x, 3.35, cw, 1.35, fill=LIGHT, line=None, radius=0.05)
        add_text(slide, x + 0.22, 3.48, cw - 0.44, 0.30,
                 [{"text": head, "size": 16, "bold": True, "color": NAVY}])
        add_text(slide, x + 0.22, 3.82, cw - 0.44, 0.72,
                 [{"text": body, "size": 12.5, "color": INK, "line_spacing": 1.12}])

    add_panel(slide, 0.54, 5.15, 12.25, 1.02, fill=PALE_RED,
              line=RGBColor(0xE6, 0xB8, 0xB8), line_w=0.9, radius=0.05)
    add_text(slide, 0.78, 5.25, 2.2, 0.28,
             [{"text": "唯一关键假设", "size": 12, "bold": True, "color": RED}])
    add_text(slide, 0.78, 5.56, 11.75, 0.50,
             [{"text": "单轮拟合阶段的外缘轮廓提取，能否在真实胎侧点云上稳定成立；"
                       "它决定后面的圆弧提取与圆拟合有没有意义。",
               "size": 14.5, "bold": True, "color": RED}])
    add_notes(slide, "先用一张图讲清五阶段，再翻到第 4 页的 11 步表。"
                     "强调单机和整车的边界：单机只做双轮，四轮和矩形拟合是融合层。")


# ---------------------------------------------------------------- 算法流程表
def slide_algorithm_table(prs):
    slide = new_slide(prs)
    add_title(slide, "02 / 04　算法流程",
              "算法流程可压缩成一张表：11 个阶段，先单轮后整车",
              4, "4b 为第 4 步与第 5 步之间的按 Y 轴分割，不单独编号；1–9 单机，10–11 两机融合后执行")

    rows = [
        ["阶段", "算法", "作用", "实现方法"],
        ["1", "Voxel Grid", "降低点云数量", "PCL VoxelGrid"],
        ["2", "地面 RANSAC", "去除地面和车底", "PCL SACSegmentation"],
        ["3", "KD-Tree", "建立邻域搜索", "PCL KdTreeFLANN"],
        ["4", "Euclidean Clustering", "将点云分成多个簇", "PCL EuclideanClusterExtraction"],
        ["4b", "按 Y 轴分割", "把左右轮胎分到两个点云", "手写 y0 阈值"],
        ["5", "尺寸与高度筛选", "找到轮胎候选簇", "手写规则：长宽高 / 离地高度"],
        ["6", "RANSAC + PCA", "拟合轮胎侧面", "PCL SACSegmentation + Eigen"],
        ["7", "Gram-Schmidt", "建立局部坐标系", "手写 + Eigen"],
        ["8", "RANSAC Circle", "提取轮胎圆弧", "手写三点定圆"],
        ["9", "Kasa + LM", "优化圆心和半径", "Eigen 最小二乘 + 手写 LM"],
        ["10", "四轮几何验证", "排除错误识别", "双轮约束 + 四轮一致性"],
        ["11", "矩形拟合", "估计车辆中心与朝向", "四个轮心拟合矩形 / 最小二乘"],
    ]
    tbl = add_table(slide, rows, 0.55, 1.38, 12.22,
                    [0.82, 2.55, 3.55, 5.30], row_h=0.37,
                    header_size=10.8, body_size=11.2,
                    aligns=[PP_ALIGN.CENTER, PP_ALIGN.LEFT, PP_ALIGN.LEFT, PP_ALIGN.LEFT])
    # 高亮“按 Y 轴分割”过渡行
    for c in range(4):
        cell = tbl.cell(5, c)
        cell.fill.solid()
        cell.fill.fore_color.rgb = LIGHT
        for p in cell.text_frame.paragraphs:
            for r in p.runs:
                r.font.bold = True
                r.font.color.rgb = NAVY
    add_notes(slide, "这一页就是原来第 2、第 4 部分的全部内容。"
                     "按 1 到 11 的顺序讲，不展开公式；导师问到哪一行，再翻详细版。"
                     "按 Y 轴分割放在聚类之后、尺寸筛选之前，是第 4b 步。")


# ---------------------------------------------------------------- 验证与输出
def slide_validation_table(prs):
    slide = new_slide(prs)
    add_title(slide, "05　验证与输出",
              "验证与输出只保留 9 个量，前端不需要看内部点云",
              5, "四个约束的阈值均为首版建议值；高度必须在地面局部坐标系中比较")

    rows = [
        ["项目", "判据 / 定义", "用途"],
        ["轮距 T", "||C_L − C_R|| ∈ [T_min, T_max]", "排除错配"],
        ["半径一致", "|R_L − R_R| ≤ ε_R", "排除错配"],
        ["高度一致", "|z_L − z_R| ≤ ε_z（地面系）", "排除坡度误判"],
        ["法向一致", "n_L · n_R ≥ cos ε_n（先统一符号）", "排除反向 / 错面"],
        ["双轮中点", "C_M = (C_L + C_R) / 2", "夹爪对正"],
        ["车轴方向", "v = (C_R − C_L) / ||C_R − C_L||", "单机姿态"],
        ["车辆中心", "四个轮心拟合矩形的中心", "整车对正"],
        ["车辆朝向", "矩形长轴方向", "整车姿态"],
        ["置信度", "min(conf_L, conf_R) · S_pair", "放行 / 重试"],
    ]
    add_table(slide, rows, 0.55, 1.50, 12.22, [2.05, 6.25, 3.92],
              row_h=0.50, header_size=13, body_size=13.5,
              aligns=[PP_ALIGN.LEFT, PP_ALIGN.LEFT, PP_ALIGN.LEFT])
    add_notes(slide, "双轮先过四个硬约束，再和另一台机器的结果做四轮一致性。"
                     "输出给上游的只有轮心、车轴、矩形中心 / 朝向和置信度。")


# ---------------------------------------------------------------- 风险与验证
def slide_risks(prs):
    slide = new_slide(prs)
    add_title(slide, "06　风险与验证",
              "先解决两条 P0：轮廓遮挡与胎侧粘连",
              6, "P1 / P2 可以在真实数据积累后逐步收紧")

    rows = [
        ["级别", "风险", "对策", "验证"],
        ["P0", "外缘被遮挡", "分箱覆盖门限 + 多帧累积", "真实胎侧标注"],
        ["P0", "胎侧与车身粘连", "RANSAC 预分割 + 半径先验", "找粘连帧"],
        ["P1", "固定 y0 失效", "首版限位姿；后续动态 y0", "偏航 / 横移扰动"],
        ["P1", "黑色橡胶弱回波", "强度筛选 + 近距离安装", "不同胎况"],
        ["P2", "地面有坡度", "地面局部坐标系比较", "坡道测试"],
    ]
    add_table(slide, rows, 0.55, 1.50, 12.22, [1.05, 3.10, 4.35, 3.72],
              row_h=0.68, header_size=13, body_size=13,
              aligns=[PP_ALIGN.CENTER, PP_ALIGN.LEFT, PP_ALIGN.LEFT, PP_ALIGN.LEFT])

    add_panel(slide, 0.55, 5.55, 12.22, 1.10, fill=LIGHT, line=None, radius=0.05)
    add_text(slide, 0.78, 5.65, 11.75, 0.92,
             [{"text": "验证顺序：G1 数学 → G2 真实点云 → G3 单轮 → G4 双轮 / 四轮。",
               "size": 14, "bold": True, "color": NAVY, "space_after": 4},
              {"text": "先做 G2：借一辆车，采一个轮位的连续多帧，先看轮廓覆盖，不先调圆拟合。",
               "size": 13.5, "color": INK}])
    add_notes(slide, "两条 P0 不解决，调 Kasa 或 LM 都没有意义。"
                     "下一步动作只有一个：真实胎侧点云的离线验证。")


# ---------------------------------------------------------------- 结论
def slide_conclusions(prs):
    slide = new_slide(prs)
    bg = slide.background
    bg.fill.solid()
    bg.fill.fore_color.rgb = DARK_BG

    add_text(slide, MARGIN, 0.30, 6.0, 0.30,
             [{"text": "07　结论", "size": 11, "bold": True,
               "color": RGBColor(0xA9, 0xC8, 0xE4)}])
    add_text(slide, 0.62, 0.78, 12.0, 0.95,
             [{"text": "首版方案已闭合，下一步先用真实胎侧点云验证轮廓提取",
               "size": 27, "bold": True, "color": WHITE, "line_spacing": 1.05}])

    items = [
        ("01", "五阶段 + 11 步算法表", "单机做到双轮，四轮与矩形拟合放在融合层。"),
        ("02", "关键难点不是圆拟合", "是外缘轮廓；极角分箱 + 径向分位 + 覆盖门限。"),
        ("03", "首版边界要明确", "接受固定 y0 与受限位姿；动态 y0、多帧是后续。"),
    ]
    y = 2.35
    for num, head, body in items:
        add_text(slide, 0.72, y, 0.55, 0.28,
                 [{"text": num, "size": 10.5, "bold": True,
                   "color": RGBColor(0x9D, 0xC3, 0xE6), "font": MONO}])
        add_text(slide, 1.30, y - 0.05, 6.55, 0.36,
                 [{"text": head, "size": 17, "bold": True, "color": WHITE}])
        add_text(slide, 1.30, y + 0.36, 6.55, 0.58,
                 [{"text": body, "size": 14, "color": RGBColor(0xD6, 0xE4, 0xF2),
                   "line_spacing": 1.10}])
        y += 1.08

    add_panel(slide, 8.55, 2.05, 4.10, 3.55, fill=DARK_PANEL,
              line=RGBColor(0x7F, 0xA8, 0xCB), line_w=1.0, radius=0.05)
    add_text(slide, 8.80, 2.18, 3.6, 0.30,
             [{"text": "请导师确认", "size": 13, "bold": True,
               "color": RGBColor(0xA9, 0xC8, 0xE4)}])
    asks = [
        "首版是否接受固定 y0 + 受限位姿？",
        "极角分箱取外缘，是否作为主方案？",
        "覆盖角、重复性、通过率门槛如何定？",
    ]
    yy = 2.62
    for i, ask in enumerate(asks):
        add_text(slide, 8.80, yy, 0.30, 0.28,
                 [{"text": f"{i + 1}", "size": 10.5, "bold": True,
                   "color": RGBColor(0x9D, 0xC3, 0xE6), "font": MONO}])
        add_text(slide, 9.12, yy - 0.02, 3.28, 0.72,
                 [{"text": ask, "size": 13, "color": WHITE, "line_spacing": 1.08}])
        yy += 0.92

    add_text(slide, 0.72, 5.92, 7.4, 0.42,
             [{"text": "下一步：采集首批真实胎侧点云，先做 G2 离线验证。",
               "size": 15, "bold": True, "color": WHITE}])
    add_text(slide, 0.72, 6.42, 10.5, 0.30,
             [{"text": "汇报人：＿＿＿　｜　2026-11-04　｜　算法设计稿，未实测",
               "size": 10.5, "color": RGBColor(0xA9, 0xC8, 0xE4)}])
    add_notes(slide, "结论只留三句，最后请导师确认三个边界：位姿范围、轮廓方案、验收门槛。")


# ---------------------------------------------------------------- 参考资料
def slide_references(prs):
    slide = new_slide(prs)
    add_title(slide, "参考资料", "所有算法均有成熟实现，首版优先调包", 8,
              "本稿未使用外部图片；所有示意图为原生形状绘制")

    refs = [
        "Fischler, M. A., & Bolles, R. C. (1981). Random sample consensus. "
        "Communications of the ACM, 24(6), 381–395.",
        "Kåsa, I. (1976). A circle fitting procedure and its error analysis. "
        "IEEE Transactions on Instrumentation and Measurement, 25(1), 8–14.",
        "Levenberg, K. (1944). A method for the solution of certain non-linear "
        "problems in least squares. Quarterly of Applied Mathematics, 2(2), 164–168.",
        "Marquardt, D. W. (1963). An algorithm for least-squares estimation of "
        "nonlinear parameters. SIAM Journal on Applied Mathematics, 11(2), 431–441.",
        "Rusu, R. B., & Cousins, S. (2011). 3D is here: Point Cloud Library (PCL). ICRA.",
    ]
    paras = []
    for r in refs:
        paras.append({"text": r, "size": 12.2, "color": INK, "space_after": 10,
                      "line_spacing": 1.08})
    add_text(slide, 0.70, 1.55, 7.0, 4.3, paras)

    add_panel(slide, 8.05, 1.55, 4.70, 3.55, fill=LIGHT, line=None, radius=0.05)
    add_text(slide, 8.30, 1.70, 4.2, 0.30,
             [{"text": "实现工具", "size": 13, "bold": True, "color": NAVY}])
    tools = [
        ("PCL", "PassThrough / VoxelGrid / SOR / SACSegmentation / "
                "EuclideanClusterExtraction / KdTreeFLANN"),
        ("Eigen", "矩阵、特征值分解、最小二乘、手写 LM"),
        ("Ceres", "后期圆拟合的非线性优化，首版可不引入"),
    ]
    yy = 2.08
    for name, desc in tools:
        add_text(slide, 8.30, yy, 4.1, 0.28,
                 [{"text": name, "size": 12, "bold": True, "color": NAVY}])
        add_text(slide, 8.30, yy + 0.30, 4.15, 0.62,
                 [{"text": desc, "size": 11, "color": GREY, "line_spacing": 1.08}])
        yy += 0.92

    add_text(slide, 0.70, 6.05, 11.8, 0.30,
             [{"text": "说明：本稿为算法设计稿，未做真实数据实验；阈值与精度均为建议门槛。",
               "size": 11, "color": MUTED}])
    add_notes(slide, "只列真正用到的算法和工具；详细推导和参数表留在详细版里，不在这次汇报展开。")


def main():
    prs = Presentation()
    prs.slide_width = Inches(SW)
    prs.slide_height = Inches(SH)
    slide_cover(prs)
    slide_overview(prs)
    slide_mounting(prs)
    slide_algorithm_table(prs)
    slide_validation_table(prs)
    slide_risks(prs)
    slide_conclusions(prs)
    slide_references(prs)
    prs.save(OUT)
    print(f"slides={len(prs.slides)}")
    print(f"saved: {OUT}")


if __name__ == "__main__":
    main()
