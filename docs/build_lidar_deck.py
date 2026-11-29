# -*- coding: utf-8 -*-
"""生成组会汇报 PPT：车底车轮定位方案（2D / 3D 激光雷达）。

用法（用 DSH 自带 Python）：
    python docs/build_lidar_deck.py

输出：docs/2026-10-27_组会_车底定位方案.pptx
所有图形用原生形状绘制，可编辑，不依赖外部图片。
"""
from __future__ import annotations

import os

from lxml import etree
from pptx import Presentation
from pptx.dml.color import RGBColor
from pptx.enum.dml import MSO_LINE
from pptx.enum.shapes import MSO_CONNECTOR, MSO_SHAPE
from pptx.enum.text import MSO_ANCHOR, PP_ALIGN
from pptx.oxml.ns import qn
from pptx.util import Inches, Pt

# ---------------------------------------------------------------- 设计常量
FONT = "微软雅黑"
NAVY = RGBColor(0x1F, 0x4E, 0x79)
BLUE = RGBColor(0x2E, 0x75, 0xB6)
RED = RGBColor(0xC0, 0x00, 0x00)
GREY = RGBColor(0x59, 0x59, 0x59)
LIGHT = RGBColor(0xEA, 0xF1, 0xF8)
WHITE = RGBColor(0xFF, 0xFF, 0xFF)
BORDER = RGBColor(0xBF, 0xBF, 0xBF)

SW = 13.333
SH = 7.5
MARGIN = 0.62
CONTENT_W = SW - 2 * MARGIN
FOOT_Y = 6.98

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "2026-10-27_lidar-docking-review.pptx")


# ---------------------------------------------------------------- 基础工具
def style_run(run, size=20, bold=False, color=NAVY, name=FONT):
    run.font.name = name
    run.font.size = Pt(size)
    run.font.bold = bold
    run.font.color.rgb = color
    rpr = run._r.get_or_add_rPr()
    ea = rpr.find(qn("a:ea"))
    if ea is None:
        ea = etree.SubElement(rpr, qn("a:ea"))
    ea.set("typeface", name)
    return run


def textbox(slide, left, top, width, height, margin=0.04, anchor=MSO_ANCHOR.TOP):
    box = slide.shapes.add_textbox(Inches(left), Inches(top), Inches(width), Inches(height))
    tf = box.text_frame
    tf.word_wrap = True
    tf.vertical_anchor = anchor
    tf.margin_left = Inches(margin)
    tf.margin_right = Inches(margin)
    tf.margin_top = Inches(0.02)
    tf.margin_bottom = Inches(0.02)
    return box


def write_para(tf, text, size=20, bold=False, color=NAVY, align=PP_ALIGN.LEFT,
               first=False, space_after=8, line_spacing=1.12):
    para = tf.paragraphs[0] if first else tf.add_paragraph()
    para.alignment = align
    para.space_after = Pt(space_after)
    para.line_spacing = line_spacing
    style_run(para.add_run(), size=size, bold=bold, color=color).text = text
    return para


def add_title(slide, text):
    box = textbox(slide, MARGIN, 0.26, CONTENT_W, 0.95, anchor=MSO_ANCHOR.MIDDLE)
    write_para(box.text_frame, text, size=24, bold=True, color=NAVY,
               align=PP_ALIGN.CENTER, first=True, space_after=0, line_spacing=1.05)
    return box


def add_footer(slide, page, source=None):
    if source:
        box = textbox(slide, MARGIN, FOOT_Y, 8.6, 0.3, anchor=MSO_ANCHOR.MIDDLE)
        write_para(box.text_frame, source, size=12, color=GREY, first=True, space_after=0)
    box = textbox(slide, SW - MARGIN - 0.9, FOOT_Y, 0.9, 0.3, anchor=MSO_ANCHOR.MIDDLE)
    write_para(box.text_frame, str(page), size=12, color=GREY,
               align=PP_ALIGN.RIGHT, first=True, space_after=0)


def add_rect(slide, left, top, width, height, fill=None, line=None, line_w=1.25,
             shape=MSO_SHAPE.ROUNDED_RECTANGLE, radius=0.08, dash=None):
    shp = slide.shapes.add_shape(shape, Inches(left), Inches(top), Inches(width), Inches(height))
    shp.shadow.inherit = False
    if shape == MSO_SHAPE.ROUNDED_RECTANGLE:
        try:
            shp.adjustments[0] = radius
        except Exception:
            pass
    if fill is None:
        shp.fill.background()
    else:
        shp.fill.solid()
        shp.fill.fore_color.rgb = fill
    if line is None:
        shp.line.fill.background()
    else:
        shp.line.color.rgb = line
        shp.line.width = Pt(line_w)
        if dash is not None:
            shp.line.dash_style = dash
    tf = shp.text_frame
    tf.word_wrap = True
    tf.vertical_anchor = MSO_ANCHOR.MIDDLE
    tf.margin_left = Inches(0.08)
    tf.margin_right = Inches(0.08)
    tf.margin_top = Inches(0.02)
    tf.margin_bottom = Inches(0.02)
    return shp


def shape_text(shp, lines, size=18, color=NAVY, bold=False, align=PP_ALIGN.CENTER):
    tf = shp.text_frame
    if isinstance(lines, str):
        lines = [lines]
    for i, ln in enumerate(lines):
        para = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        para.alignment = align
        para.space_after = Pt(2)
        para.line_spacing = 1.05
        style_run(para.add_run(), size=size, bold=bold, color=color).text = ln


def add_line(slide, x1, y1, x2, y2, color=GREY, width=1.25, dash=None,
             head=False, tail=True):
    conn = slide.shapes.add_connector(MSO_CONNECTOR.STRAIGHT, Inches(x1), Inches(y1),
                                      Inches(x2), Inches(y2))
    conn.line.color.rgb = color
    conn.line.width = Pt(width)
    if dash is not None:
        conn.line.dash_style = dash
    ln = conn.line._get_or_add_ln()
    if head:
        el = etree.SubElement(ln, qn("a:headEnd"))
        el.set("type", "triangle")
        el.set("w", "med")
        el.set("len", "med")
    if tail:
        el = etree.SubElement(ln, qn("a:tailEnd"))
        el.set("type", "triangle")
        el.set("w", "med")
        el.set("len", "med")
    return conn


def add_table(slide, rows, left, top, width, col_widths, row_h=0.42,
              header_size=18, body_size=18, first_col_bold=True):
    n_rows = len(rows)
    n_cols = len(rows[0])
    table = slide.shapes.add_table(n_rows, n_cols, Inches(left), Inches(top),
                                   Inches(width), Inches(row_h * n_rows)).table
    table.first_row = True
    table.horz_banding = False
    for i, w in enumerate(col_widths):
        table.columns[i].width = Inches(w)
    for r in range(n_rows):
        table.rows[r].height = Inches(row_h)
        for c in range(n_cols):
            cell = table.cell(r, c)
            cell.margin_left = Inches(0.10)
            cell.margin_right = Inches(0.08)
            cell.margin_top = Inches(0.03)
            cell.margin_bottom = Inches(0.03)
            cell.vertical_anchor = MSO_ANCHOR.MIDDLE
            cell.fill.solid()
            if r == 0:
                cell.fill.fore_color.rgb = NAVY
                color, bold = WHITE, True
            else:
                cell.fill.fore_color.rgb = WHITE if r % 2 else LIGHT
                color = NAVY
                bold = first_col_bold and c == 0
            tf = cell.text_frame
            tf.word_wrap = True
            para = tf.paragraphs[0]
            para.alignment = PP_ALIGN.CENTER if c > 0 else PP_ALIGN.LEFT
            para.space_after = Pt(0)
            para.line_spacing = 1.0
            style_run(para.add_run(), size=header_size if r == 0 else body_size,
                      bold=bold, color=color).text = str(rows[r][c])
    return table


def add_notes(slide, text):
    slide.notes_slide.notes_text_frame.text = text


def new_slide(prs):
    return prs.slides.add_slide(prs.slide_layouts[6])


# ---------------------------------------------------------------- 各页
def slide_title(prs):
    slide = new_slide(prs)
    add_rect(slide, 0, 0, 0.28, SH, fill=NAVY, line=None, shape=MSO_SHAPE.RECTANGLE)
    box = textbox(slide, 1.0, 1.95, 11.0, 1.75, anchor=MSO_ANCHOR.BOTTOM)
    write_para(box.text_frame, "潜入式移车平台：车底车轮定位的", size=34, bold=True,
               color=NAVY, first=True, space_after=2)
    write_para(box.text_frame, "2D / 3D 激光雷达路线", size=34, bold=True, color=NAVY)
    sub = textbox(slide, 1.0, 3.85, 11.0, 0.5)
    write_para(sub.text_frame, "方案调研与路线取舍 · 组会汇报", size=20, color=GREY, first=True)
    meta = textbox(slide, 1.0, 4.55, 11.0, 0.9)
    write_para(meta.text_frame, "2026-10-27　　汇报人：＿＿＿", size=16, color=GREY, first=True,
               space_after=4)
    write_para(meta.text_frame, "本稿全部结论为理论分析，实测结论见第 8 页", size=14, color=GREY)
    add_notes(slide, "开场：这次不汇报进度，汇报一个决策——2D 雷达到底行不行，不行的话 3D 怎么走。"
                     "全场 15 分钟，最后要落到一个动作：做 A1 的对照实验。")


def slide_background(prs):
    slide = new_slide(prs)
    add_title(slide, "平台必须潜入车底并在 ±30 mm 内夹住四个车轮，定位精度是首要指标")

    left = textbox(slide, MARGIN, 1.55, 6.35, 3.4)
    for i, t in enumerate([
        "总高必须比离地间隙再低 20 mm",
        "横向净空 ≈ 1.25 m，要能进两排轮胎之间",
        "夹爪窗口 60 mm，传感只剩 30 mm",
    ]):
        write_para(left.text_frame, "•  " + t, size=20, first=(i == 0), space_after=18)

    chart = textbox(slide, 7.3, 1.45, 5.2, 0.4)
    write_para(chart.text_frame, "误差预算（mm）", size=16, bold=True, color=GREY, first=True)

    bars = [("夹爪捕获窗口", 60, 4.3, NAVY), ("机械导向吃掉", 30, 2.15, BLUE),
            ("传感预算", 30, 2.15, RED)]
    top = 1.95
    for label, val, w, color in bars:
        txt = textbox(slide, 7.3, top - 0.02, 1.55, 0.4, anchor=MSO_ANCHOR.MIDDLE)
        write_para(txt.text_frame, label, size=14, color=NAVY, first=True, space_after=0)
        bar = add_rect(slide, 8.85, top, w, 0.42, fill=color, line=None,
                       shape=MSO_SHAPE.RECTANGLE)
        shape_text(bar, f"{val}", size=16, color=WHITE, bold=True, align=PP_ALIGN.LEFT)
        top += 0.78

    steps = ["接近", "潜入", "对正", "抱胎", "举升", "搬运"]
    bw, gap = 1.75, 0.32
    y = 5.35
    for i, s in enumerate(steps):
        x = MARGIN + i * (bw + gap)
        box = add_rect(slide, x, y, bw, 0.85, fill=LIGHT, line=BLUE, line_w=1.0)
        shape_text(box, s, size=18, color=NAVY)
        if i < len(steps) - 1:
            add_line(slide, x + bw + 0.05, y + 0.42, x + bw + gap - 0.05, y + 0.42,
                     color=BLUE, width=1.5)
    add_footer(slide, 2, "误差预算为本项目假设值，非实测")
    add_notes(slide, "先立规矩：这不是算法选型，是被机械约束逼出来的精度指标。"
                     "机械能吃掉一半误差，传感器只需要 30 mm，这个数字决定了后面所有传感器选型。")


def slide_question(prs):
    slide = new_slide(prs)
    add_title(slide, "核心问题：车底四个轮心能否用激光雷达在毫米级给出？")

    cards = [
        (MARGIN, "路线一：2D 单线雷达",
         ["360° 水平扫描，横切四个轮胎", "每轮得到一条约 465 mm 直线段", "算力极低，纯几何即可解"]),
        (6.85, "路线二：3D 激光雷达",
         ["整块胎侧变成点云面", "平面拟合直接读轮心与半径", "信息更全，高度与成本更高"]),
    ]
    for x, title, items in cards:
        box = add_rect(slide, x, 1.55, 5.85, 2.55, fill=WHITE, line=NAVY, line_w=1.5)
        tf = box.text_frame
        tf.word_wrap = True
        tf.vertical_anchor = MSO_ANCHOR.TOP
        tf.margin_left = Inches(0.25)
        tf.margin_top = Inches(0.18)
        write_para(tf, title, size=20, bold=True, color=NAVY, first=True, space_after=10)
        for it in items:
            write_para(tf, "•  " + it, size=18, color=NAVY, space_after=6)

    chips = ["精度", "鲁棒性", "算力", "成本", "首版周期"]
    cw, cgap = 1.9, 0.35
    total = len(chips) * cw + (len(chips) - 1) * cgap
    x0 = (SW - total) / 2
    for i, c in enumerate(chips):
        chip = add_rect(slide, x0 + i * (cw + cgap), 4.55, cw, 0.55, fill=LIGHT, line=BLUE,
                        line_w=1.0)
        shape_text(chip, c, size=16, color=NAVY)
    note = textbox(slide, MARGIN, 5.45, CONTENT_W, 0.6)
    write_para(note.text_frame, "两条路线用同一把尺子比；本稿所有数字为理论推算或厂商标称值。",
               size=18, color=GREY, align=PP_ALIGN.CENTER, first=True)
    add_footer(slide, 3)
    add_notes(slide, "提出研究问题，并声明评价维度。后面每一页都会回到这五个维度里的某一两个。")


def slide_2d_principle(prs):
    slide = new_slide(prs)
    add_title(slide, "水平面横切轮胎得到矩形，弦的中点就是轮轴位置")

    # --- 俯视示意图：1 m = 1.5 in
    body = add_rect(slide, 1.15, 2.65, 6.9, 2.7, fill=None, line=GREY, line_w=1.0,
                    shape=MSO_SHAPE.RECTANGLE, dash=MSO_LINE.DASH)
    shape_text(body, "", size=10)

    cx, cy = 4.6, 4.0
    wb, tr = 2.025, 1.1625          # 轴距一半、轮距一半（英寸）
    wl, ww = 0.945, 0.3375          # 2R 与 W
    cut_l, cut_w = 0.6975, 0.3375   # 弦长 465 mm 与胎宽

    centres = [(cx - wb, cy - tr), (cx - wb, cy + tr),
               (cx + wb, cy - tr), (cx + wb, cy + tr)]
    for (wx, wy) in centres:
        add_rect(slide, wx - wl / 2, wy - ww / 2, wl, ww, fill=RGBColor(0xD9, 0xD9, 0xD9),
                 line=GREY, line_w=1.0, shape=MSO_SHAPE.RECTANGLE)
        add_rect(slide, wx - cut_l / 2, wy - cut_w / 2, cut_l, cut_w, fill=None, line=BLUE,
                 line_w=1.5, shape=MSO_SHAPE.RECTANGLE)

    # 实测边：左下轮的内侧边（朝向车辆中线）
    wy = cy - tr + ww / 2
    add_line(slide, cx - wb - cut_l / 2, wy, cx - wb + cut_l / 2, wy, color=RED, width=4.0,
             tail=False)

    lidar = add_rect(slide, cx - 0.09, cy - 0.09, 0.18, 0.18, fill=NAVY, line=None,
                     shape=MSO_SHAPE.OVAL)
    shape_text(lidar, "", size=8)

    lbl = textbox(slide, cx + 0.15, cy - 0.32, 2.1, 0.3)
    write_para(lbl.text_frame, "2D 雷达", size=14, color=NAVY, first=True, space_after=0)

    # 标注：实测边
    note = textbox(slide, 1.32, 3.12, 3.6, 0.35)
    write_para(note.text_frame, "红线 = 雷达实测边（465 mm 直线段）", size=14, bold=True,
               color=RED, first=True, space_after=0)

    # 尺寸标注
    add_line(slide, cx - wb, 6.05, cx + wb, 6.05, color=GREY, width=1.0, head=True, tail=True)
    dim = textbox(slide, cx - 1.0, 5.70, 2.0, 0.3)
    write_para(dim.text_frame, "轴距 2.7 m", size=14, color=GREY, align=PP_ALIGN.CENTER,
               first=True, space_after=0)

    legend = textbox(slide, 1.15, 1.55, 6.9, 0.3)
    write_para(legend.text_frame, "俯视图：灰块 = 轮胎轮廓；蓝框 = h 处截面矩形；红线 = 雷达实测边",
               size=13, color=GREY, first=True, space_after=0)

    # --- 右侧文字
    right = textbox(slide, 8.5, 1.45, 4.2, 3.5)
    write_para(right.text_frame, "•  扫描高度 h 决定弦长", size=18, first=True, space_after=2)
    write_para(right.text_frame, "　 h = 80 / 100 / 120 mm", size=15, color=GREY, space_after=0)
    write_para(right.text_frame, "　 弦长 = 423 / 465 / 500 mm", size=15, color=GREY,
               space_after=18)
    write_para(right.text_frame, "•  弦的中点就是轮轴位置", size=18, space_after=18)
    write_para(right.text_frame, "•  前轮转向只改方向、不改中点", size=18, space_after=18)

    fbox = add_rect(slide, 8.5, 5.15, 4.2, 1.25, fill=LIGHT, line=BLUE, line_w=1.0)
    tf = fbox.text_frame
    tf.vertical_anchor = MSO_ANCHOR.MIDDLE
    write_para(tf, "c(h) = 2√(2Rh − h²)", size=18, bold=True, color=NAVY,
               align=PP_ALIGN.CENTER, first=True, space_after=2)
    write_para(tf, "R = 316 mm（205/55R16）", size=13, color=GREY, align=PP_ALIGN.CENTER)

    add_footer(slide, 4, "轮胎按圆柱近似；h 为扫描平面离地高度")
    add_notes(slide, "这一页是全稿的几何基础，讲慢一点。强调两点：一是截面确实是矩形，"
                     "二是雷达只测得到靠内那一条边，但那条边的长度就是弦、中点就是轮轴。")


def slide_2d_observation(prs):
    slide = new_slide(prs)
    add_title(slide, "四个矩形给出三样可直接用的量：横向位置、轮轴纵向位置、车轮朝向")
    rows = [
        ["观测量", "来源", "量级精度", "用途"],
        ["侧壁横向位置 y_s", "扇区内的稳定距离", "±10 mm", "横向对正"],
        ["轮轴纵向位置 x_w", "线段中点 / 两端跳变", "±20–30 mm", "纵向对正、夹爪行程"],
        ["车轮朝向", "线段方向", "0.5–1°", "判断前轮是否打偏"],
        ["轮胎半径 R", "两个扫描高度的弦长差", "±20 mm", "车型校验、一致性检查"],
    ]
    add_table(slide, rows, MARGIN, 1.55, CONTENT_W, [3.3, 3.9, 2.3, 2.59], row_h=0.72)
    note = textbox(slide, MARGIN, 5.55, CONTENT_W, 1.1)
    write_para(note.text_frame,
               "侧壁位置给横向，线段中点给纵向，线段方向给航向 —— 正好是夹爪要的三样。",
               size=18, color=NAVY, first=True, space_after=8)
    write_para(note.text_frame,
               "前轮打方向只改变方向、不改变中点，所以航向用后轮，前轮只用来看是否打偏。",
               size=18, color=GREY)
    add_footer(slide, 5)
    add_notes(slide, "重点是精度量级：横向最好，纵向最弱，这决定夹爪纵向开口不能小于 60 mm。")


def slide_2d_risk(prs):
    slide = new_slide(prs)
    add_title(slide, "几何不是瓶颈，真正的风险是遮挡与黑色橡胶的回波")
    cards = [
        ("伪线段", "悬挂、排气管、塑料护板同样出直线",
         "用长度、|y|、前后成对三条规则过滤"),
        ("自遮挡", "自己的夹爪臂和驱动轮穿过扫描面",
         "雷达前探安装，夹爪臂避开该高度"),
        ("低反射", "黑色哑光橡胶 + 三角测距",
         "唯一必须换传感器的风险 → 见第 7、8 页"),
        ("邻车干扰", "相邻车位同款轮胎同样出现在视野",
         "ROI 限定 + 轴距轮距自洽校验"),
    ]
    pos = [(MARGIN, 1.55), (6.82, 1.55), (MARGIN, 3.83), (6.82, 3.83)]
    for (x, y), (head, body1, body2) in zip(pos, cards):
        box = add_rect(slide, x, y, 5.9, 2.05, fill=WHITE, line=BORDER, line_w=1.0)
        tf = box.text_frame
        tf.word_wrap = True
        tf.vertical_anchor = MSO_ANCHOR.TOP
        tf.margin_left = Inches(0.22)
        tf.margin_top = Inches(0.16)
        write_para(tf, head, size=20, bold=True, color=NAVY, first=True, space_after=6)
        write_para(tf, body1, size=17, color=GREY, space_after=4)
        write_para(tf, "→ " + body2, size=17, color=BLUE)
    note = textbox(slide, MARGIN, 6.12, CONTENT_W, 0.5)
    write_para(note.text_frame, "四条风险里只有一条是传感器问题，其余三条都能用机械设计和 ROI 解决。",
               size=18, color=NAVY, align=PP_ALIGN.CENTER, first=True)
    add_footer(slide, 6)
    add_notes(slide, "这一页的作用是把'能不能用'拆开：几何成立，工程上有解，只剩回波要实测。")


def slide_sensor_principle(prs):
    slide = new_slide(prs)
    add_title(slide, "A1 用三角测距、S2/S3 用飞行时间，两者的失效机制完全不同")

    # 左：三角测距
    add_line(slide, 1.25, 2.95, 3.35, 2.95, color=GREY, width=1.0, tail=False)
    emit = add_rect(slide, 1.05, 2.78, 0.4, 0.34, fill=NAVY, line=None, shape=MSO_SHAPE.RECTANGLE)
    shape_text(emit, "", size=8)
    cam = add_rect(slide, 3.15, 2.78, 0.4, 0.34, fill=BLUE, line=None, shape=MSO_SHAPE.RECTANGLE)
    shape_text(cam, "", size=8)
    add_line(slide, 1.25, 2.95, 6.0, 2.45, color=RED, width=1.25)
    add_line(slide, 6.0, 2.45, 3.35, 2.95, color=BLUE, width=1.25)
    add_rect(slide, 5.95, 2.05, 0.12, 1.5, fill=GREY, line=None, shape=MSO_SHAPE.RECTANGLE)
    cap = textbox(slide, 1.0, 3.55, 5.3, 0.35)
    write_para(cap.text_frame, "发射器 —— 相机（基线 b），测光斑在像面上的偏移 x",
               size=14, color=GREY, first=True)
    f1 = textbox(slide, 3.8, 1.65, 2.4, 0.4)
    write_para(f1.text_frame, "d = f · b / x", size=18, bold=True, color=NAVY,
               align=PP_ALIGN.CENTER, first=True)

    # 右：ToF
    add_line(slide, 7.55, 2.78, 12.05, 2.78, color=RED, width=1.25)
    add_line(slide, 12.05, 3.12, 7.55, 3.12, color=BLUE, width=1.25)
    add_rect(slide, 7.35, 2.60, 0.4, 0.7, fill=NAVY, line=None, shape=MSO_SHAPE.RECTANGLE)
    add_rect(slide, 12.05, 2.05, 0.12, 1.5, fill=GREY, line=None, shape=MSO_SHAPE.RECTANGLE)
    cap2 = textbox(slide, 7.6, 3.55, 5.0, 0.35)
    write_para(cap2.text_frame, "发射脉冲 → 回波，测飞行时间差 Δt", size=14, color=GREY,
               first=True)
    f2 = textbox(slide, 9.35, 1.65, 2.6, 0.4)
    write_para(f2.text_frame, "d = c · Δt / 2", size=18, bold=True, color=NAVY,
               align=PP_ALIGN.CENTER, first=True)

    rows = [
        ["项目", "A1（三角测距）", "S2 / S3（飞行时间 ToF）"],
        ["测量原理", "光斑在相机像面上的偏移", "光子往返时间"],
        ["典型量程（白色高反板）", "12 m", "30 / 40 m"],
        ["角分辨率 · 扫描频率", "1° · 5.5 Hz", "约 0.1–0.3° · 10 Hz"],
        ["深色橡胶目标", "回波弱，易丢点或跳满量程", "近距余量充足，且输出强度值"],
        ["价格量级", "数百元", "2000–5000 元"],
    ]
    add_table(slide, rows, MARGIN, 4.02, CONTENT_W, [3.4, 4.4, 4.29], row_h=0.37,
              header_size=17, body_size=17)
    add_footer(slide, 7, "参数为厂商标称值（白板目标），以官方 datasheet 为准")
    add_notes(slide, "原理讲清楚就够，不要背规格。核心一句：三角测距必须'看见光斑'才算得出距离，"
                     "ToF 只要收到光子就能算，所以深色轮胎对两者的伤害不在一个量级。")


def slide_tradeoff(prs):
    slide = new_slide(prs)
    add_title(slide, "先用现有 A1 做同距离对照测试，一天内决定是否必须换 ToF")

    steps = [
        "同一 0.7 m：白卡 / 旧胎 / 黑色塑料",
        "记录 quality 与距离抖动，各重复 10 次",
        "平移 5 cm、转 3° 后复测中点是否稳定",
        "按判据出结论，决定是否采购 ToF",
    ]
    for i, s in enumerate(steps):
        y = 1.55 + i * 1.05
        num = add_rect(slide, MARGIN, y, 0.5, 0.5, fill=NAVY, line=None, shape=MSO_SHAPE.OVAL)
        shape_text(num, str(i + 1), size=17, color=WHITE, bold=True)
        txt = textbox(slide, MARGIN + 0.7, y - 0.02, 5.6, 0.55, anchor=MSO_ANCHOR.MIDDLE)
        write_para(txt.text_frame, s, size=19, color=NAVY, first=True, space_after=0)

    box = add_rect(slide, 7.0, 1.55, 5.7, 2.85, fill=LIGHT, line=BLUE, line_w=1.2)
    tf = box.text_frame
    tf.word_wrap = True
    tf.vertical_anchor = MSO_ANCHOR.TOP
    tf.margin_left = Inches(0.25)
    tf.margin_top = Inches(0.18)
    write_para(tf, "判据", size=20, bold=True, color=NAVY, first=True, space_after=10)
    write_para(tf, "通过：胎侧 quality ≥ 白卡 30%，跳变 < 2%",
               size=17, color=NAVY, space_after=6)
    write_para(tf, "不通过：换 ToF，成本增加 2000–5000 元",
               size=17, color=RED, space_after=6)
    write_para(tf, "相对整机成本，这不是决策瓶颈", size=16, color=GREY)

    box2 = add_rect(slide, 7.0, 4.62, 5.7, 1.35, fill=WHITE, line=NAVY, line_w=1.2)
    tf2 = box2.text_frame
    tf2.word_wrap = True
    tf2.margin_left = Inches(0.25)
    write_para(tf2, "为什么先做这一步", size=18, bold=True, color=NAVY, first=True, space_after=4)
    write_para(tf2, "探测器的取舍不该靠资料推断，桌面上一天就能测出结论，且不用等整机。",
               size=16, color=GREY)

    add_footer(slide, 8)
    add_notes(slide, "这一页要给组会一个明确动作：下周把 A1 架起来做这个测试，不花钱。")


def slide_3d_value(prs):
    slide = new_slide(prs)
    add_title(slide, "3D 雷达把一条弦变成一块面，纵向退化消失并附带垂直判别")

    cap1 = textbox(slide, MARGIN, 1.45, 2.95, 0.4)
    write_para(cap1.text_frame, "2D 观测：一条弦", size=17, bold=True, color=NAVY, first=True,
               space_after=0)
    p1 = add_rect(slide, MARGIN, 1.95, 2.95, 2.55, fill=WHITE, line=GREY, line_w=1.0)
    shape_text(p1, "", size=8)
    add_line(slide, MARGIN + 0.45, 3.35, MARGIN + 2.5, 3.35, color=RED, width=4.0, tail=False)
    lab = textbox(slide, MARGIN + 0.2, 3.62, 2.6, 0.6)
    write_para(lab.text_frame, "只有 x 中点，没有 z 与 R", size=14, color=GREY, first=True,
               space_after=0)

    cap2 = textbox(slide, 3.82, 1.45, 3.3, 0.4)
    write_para(cap2.text_frame, "3D 观测：一整块胎侧面", size=17, bold=True, color=NAVY,
               first=True, space_after=0)
    p2 = add_rect(slide, 3.82, 1.95, 3.3, 2.55, fill=WHITE, line=GREY, line_w=1.0)
    shape_text(p2, "", size=8)
    grid = add_rect(slide, 4.15, 2.2, 2.6, 1.5, fill=LIGHT, line=BLUE, line_w=1.2,
                    shape=MSO_SHAPE.RECTANGLE)
    shape_text(grid, "", size=8)
    for gx in (4.8, 5.45):
        add_line(slide, gx, 2.2, gx, 3.7, color=BLUE, width=0.75, tail=False)
    for gy in (2.7, 3.2):
        add_line(slide, 4.15, gy, 6.75, gy, color=BLUE, width=0.75, tail=False)
    lab2 = textbox(slide, 4.05, 3.82, 2.9, 0.5)
    write_para(lab2.text_frame, "法向、圆心与半径都能解", size=14, color=GREY, first=True,
               space_after=0)

    right = textbox(slide, 7.45, 1.55, 5.3, 5.0)
    items = [
        ("+", "轮心 (x, z) 与半径 R 直接读出", NAVY),
        ("+", "地面平面可用于俯仰 / 滚转补偿", NAVY),
        ("+", "同一雷达可兼做里程计（点云配准）", NAVY),
        ("−", "本体高 60–100 mm，可能是最高的零件", RED),
        ("−", "成本约为 2D 的 5–10 倍", RED),
    ]
    for i, (sign, t, color) in enumerate(items):
        write_para(right.text_frame, f"{sign}  {t}", size=18, color=color,
                   first=(i == 0), space_after=15)
    write_para(right.text_frame, "点密度够用：单轮每帧数百到数千点。",
               size=16, color=GREY, space_after=0)
    add_footer(slide, 9)
    add_notes(slide, "转折页：3D 不是更贵一点的 2D，它换掉了观测模型。但也别神化，高度和成本是硬代价。")


def _method_slide(prs, page, title, flow, pros, cons, verdict, notes):
    slide = new_slide(prs)
    add_title(slide, title)
    fx, fw, fh, fgap = MARGIN, 3.1, 0.66, 0.24
    fy = 1.7
    for i, label in enumerate(flow):
        box = add_rect(slide, fx, fy, fw, fh, fill=LIGHT, line=BLUE, line_w=1.0)
        shape_text(box, label, size=17, color=NAVY)
        if i < len(flow) - 1:
            add_line(slide, fx + fw / 2, fy + fh + 0.03, fx + fw / 2, fy + fh + fgap - 0.03,
                     color=BLUE, width=1.5)
        fy += fh + fgap

    right = textbox(slide, 4.4, 1.7, 8.3, 3.5)
    first = True
    for t in pros:
        write_para(right.text_frame, "+  " + t, size=18, color=NAVY, first=first, space_after=12)
        first = False
    for t in cons:
        write_para(right.text_frame, "−  " + t, size=18, color=RED, space_after=12)

    vbox = add_rect(slide, MARGIN, 5.45, CONTENT_W, 0.95, fill=LIGHT, line=BLUE, line_w=1.0)
    tf = vbox.text_frame
    tf.margin_left = Inches(0.3)
    write_para(tf, verdict, size=18, bold=True, color=NAVY, first=True, space_after=0)
    add_footer(slide, page)
    add_notes(slide, notes)
    return slide


def slide_method_a(prs):
    _method_slide(
        prs, 10,
        "方法 A 能买到语义鲁棒性，代价是标注数据和更低的位姿精度",
        ["点云", "深度/强度图", "YOLO 检测", "框反投影"],
        ["复用成熟的 2D 检测生态，跨车型潜力大", "有语义判断，能区分轮胎与其他圆柱物"],
        ["需千级标注帧，跨安装高度泛化差", "框反投影精度仅 10–30 mm，不比几何更好",
         "胎侧在深度图里常是空洞"],
        "结论：适合「找车」，不适合「最后 200 mm 对正」。",
        "方法 A 不是错，是时候未到。它的瓶颈是数据，不是算力。")


def slide_method_b(prs):
    _method_slide(
        prs, 11,
        "方法 B 无需标注、当天可跑，但聚类是在靠阈值猜「这团点是什么」",
        ["ROI 裁剪", "降采样", "欧氏聚类", "逐簇判定"],
        ["零标注、算力低、现场可解释", "工程上 2–4 周能跑通"],
        ["阈值对车型与安装高度敏感", "悬挂、排气管同样是点簇，靠硬规则排除",
         "缺轮时前后左右关联容易错"],
        "结论：能跑通，但鲁棒性靠调参堆出来，换车型要重调。",
        "方法 B 的问题是它没有用上'轮胎是一块竖直平面'这个先验，把几何问题当成了聚类问题。")


def slide_method_c(prs):
    _method_slide(
        prs, 12,
        "方法 C 直接把胎侧当作竖直平面来拟合，无标注也能到毫米级",
        ["ROI 高度带", "竖直面拟合", "面内圆拟合", "四轮参数约束"],
        ["自由度低，几百点即可稳定拟合", "法向→航向，平面位置→横向，圆心→轮心",
         "只看到 2–3 个轮也能解，残差即健康检查"],
        ["平台俯仰会让「竖直面」倾斜，须先用地面平面校正"],
        "结论：零标注条件下唯一能到毫米级的路线，且天然可解释。",
        "方法 C 是把物理先验写进模型。它比 B 少一步聚类，比 A 少一千张标注图。")


def slide_comparison(prs):
    slide = new_slide(prs)
    add_title(slide, "首版应选 C，A 只作为后续的语义校验而非位姿来源")
    rows = [
        ["方法", "标注数据", "算力", "位姿精度", "首版周期"],
        ["A　深度/强度图 + YOLO", "千级标注帧", "高，需 GPU", "10–30 mm", "3–6 个月"],
        ["B　点云聚类 + 拟合", "无", "低", "中高", "2–4 周"],
        ["C　竖直面 + 整车约束", "无", "低", "毫米级", "2–4 周"],
    ]
    add_table(slide, rows, MARGIN, 1.6, CONTENT_W, [3.7, 2.2, 1.9, 2.2, 2.09], row_h=0.72)
    note = textbox(slide, MARGIN, 4.95, CONTENT_W, 1.2)
    write_para(note.text_frame,
               "C 是唯一在零标注条件下还能做到毫米级的路线，且失效时能给出可解释的残差。",
               size=19, color=NAVY, align=PP_ALIGN.CENTER, first=True, space_after=10)
    write_para(note.text_frame,
               "A 留到有真实数据集之后，只用来回答「这里是不是轮子」。",
               size=17, color=GREY, align=PP_ALIGN.CENTER)
    add_footer(slide, 13)
    add_notes(slide, "这是全稿的决策页。如果只能记一页，记这一页。")


def slide_next(prs):
    slide = new_slide(prs)
    add_title(slide, "下一步：一次对照实验、一次真实车底采数、一份 3D 型号筛选清单")
    cards = [
        ("1", "A1 对照实验", "桌面 1 天；白卡 vs 轮胎，看 quality 与跳变"),
        ("2", "真实车底采数", "借车，车底与车侧各扫一轮，形成首个数据集"),
        ("3", "3D 型号筛选", "本体高度、最小量程、负角度 FOV、强度输出"),
    ]
    cw, gap = 3.85, 0.28
    for i, (num, head, body) in enumerate(cards):
        x = MARGIN + i * (cw + gap)
        box = add_rect(slide, x, 1.55, cw, 2.45, fill=WHITE, line=NAVY, line_w=1.2)
        tf = box.text_frame
        tf.word_wrap = True
        tf.vertical_anchor = MSO_ANCHOR.TOP
        tf.margin_left = Inches(0.22)
        tf.margin_top = Inches(0.18)
        write_para(tf, num, size=26, bold=True, color=BLUE, first=True, space_after=4)
        write_para(tf, head, size=19, bold=True, color=NAVY, space_after=8)
        write_para(tf, body, size=16, color=GREY)

    b1 = add_rect(slide, MARGIN, 4.55, 5.85, 0.85, fill=LIGHT, line=BLUE, line_w=1.0)
    shape_text(b1, "2D 验证通过 → 2D 雷达 + 机械容差", size=17, color=NAVY)
    b2 = add_rect(slide, 6.85, 4.55, 5.85, 0.85, fill=LIGHT, line=BLUE, line_w=1.0)
    shape_text(b2, "不通过 → 换 ToF，3D 走方法 C", size=17, color=NAVY)

    note = textbox(slide, MARGIN, 5.75, CONTENT_W, 0.6)
    write_para(note.text_frame, "三件事都不依赖整机，可以并行推进；第 1 件一周内就能出结论。",
               size=18, color=GREY, align=PP_ALIGN.CENTER, first=True)
    add_footer(slide, 14)
    add_notes(slide, "收尾给动作，不给愿景。三件事都有明确的时间点和判定标准。")


def slide_references(prs):
    slide = new_slide(prs)
    add_title(slide, "参考资料")
    refs = [
        "Slamtec. RPLIDAR A1 系列激光雷达数据手册.",
        "Slamtec. RPLIDAR S2 / S3 系列激光雷达数据手册.",
        "Livox. Mid-360 激光雷达用户手册.",
        "轮胎弦长、误差预算与高度预算为本次推导，未做实测验证.",
    ]
    box = textbox(slide, MARGIN, 1.7, CONTENT_W, 3.2)
    for i, r in enumerate(refs):
        write_para(box.text_frame, r, size=16, color=NAVY if i < 3 else GREY,
                   first=(i == 0), space_after=14)
    note = textbox(slide, MARGIN, 4.5, CONTENT_W, 1.0)
    write_para(note.text_frame, "相关论文调研（车底视觉定位方向）待补充，不在本次汇报范围内。",
               size=15, color=GREY, first=True)
    add_footer(slide, 15)
    add_notes(slide, "规格数字全部来自厂商公开手册，页面上的结论都是我们自己的推导，分开写。")


def slide_appendix(prs):
    slide = new_slide(prs)
    add_title(slide, "附录：弦长推导、平台高度预算与精度预算")

    left = textbox(slide, MARGIN, 1.6, 6.1, 4.6)
    tf = left.text_frame
    write_para(tf, "弦长推导", size=20, bold=True, color=NAVY, first=True, space_after=10)
    for t in [
        "轮胎近似圆柱：轴水平、半径 R、轴心离地 R。",
        "水平面 z = h 与圆柱相交，得矩形 W × c。",
        "半弦 √(R² − (R−h)²) = √(2Rh − h²)。",
        "c 关于轮轴对称，故线段中点即轮轴。",
    ]:
        write_para(tf, "•  " + t, size=17, color=NAVY, space_after=8)
    write_para(tf, "c(h) = 2√(2Rh − h²)", size=18, bold=True, color=BLUE, space_after=0)

    rows = [
        ["高度预算项", "取值"],
        ["轮胎直径", "60–80 mm"],
        ["底盘离地", "15–20 mm"],
        ["车体结构", "30 mm"],
        ["举升机构", "20 mm"],
        ["合计", "100–130 mm"],
    ]
    add_table(slide, rows, 7.0, 1.6, 5.7, [3.3, 2.4], row_h=0.55, header_size=17, body_size=17)
    add_footer(slide, 16, "目标车型为轿车，离地间隙 110–150 mm")
    add_notes(slide, "附录留给 Q&A：如果有人质疑高度或弦长，这两块能直接回答。")


# ---------------------------------------------------------------- main
def main():
    prs = Presentation()
    prs.slide_width = Inches(SW)
    prs.slide_height = Inches(SH)

    slide_title(prs)
    slide_background(prs)
    slide_question(prs)
    slide_2d_principle(prs)
    slide_2d_observation(prs)
    slide_2d_risk(prs)
    slide_sensor_principle(prs)
    slide_tradeoff(prs)
    slide_3d_value(prs)
    slide_method_a(prs)
    slide_method_b(prs)
    slide_method_c(prs)
    slide_comparison(prs)
    slide_next(prs)
    slide_references(prs)
    slide_appendix(prs)

    prs.save(OUT)
    print(f"slides={len(prs.slides)}")
    print(f"saved: {OUT}")


if __name__ == "__main__":
    main()
