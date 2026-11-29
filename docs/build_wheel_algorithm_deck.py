# -*- coding: utf-8 -*-
"""生成导师汇报 PPT：左右双轮识别算法设计（3D 激光雷达）。

用法（DSH 自带 Python）：
    python docs/build_wheel_algorithm_deck.py

输出：docs/2026-11-04_wheel-algorithm-design.pptx
所有示意图均为原生形状，文字可编辑，不依赖外部图片。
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
MONO = "Consolas"

NAVY = RGBColor(0x1F, 0x4E, 0x79)
BLUE = RGBColor(0x2E, 0x75, 0xB6)
RED = RGBColor(0xC0, 0x00, 0x00)
GREY = RGBColor(0x59, 0x59, 0x59)
MUTED = RGBColor(0x7F, 0x7F, 0x7F)
LIGHT = RGBColor(0xEA, 0xF1, 0xF8)
PALE_RED = RGBColor(0xFB, 0xEA, 0xEA)
CODE_BG = RGBColor(0xF4, 0xF6, 0xF8)
BORDER = RGBColor(0xBF, 0xCC, 0xD8)
RULE = RGBColor(0xDD, 0xE3, 0xE9)
WHITE = RGBColor(0xFF, 0xFF, 0xFF)
INK = RGBColor(0x2D, 0x2D, 0x2D)
DARK_BG = RGBColor(0x1F, 0x4E, 0x79)
DARK_PANEL = RGBColor(0x2A, 0x5A, 0x86)

SW, SH = 13.333, 7.5
MARGIN = 0.62
CONTENT_W = SW - 2 * MARGIN
FOOT_Y = 6.92

HERE = os.path.dirname(os.path.abspath(__file__))
# 输出放在工作区根目录：当前 Windows 沙箱对 docs/ 子目录的新建写入有限制。
OUT = os.path.join(os.path.dirname(HERE), "2026-11-04_wheel-algorithm-design.pptx")


# ---------------------------------------------------------------- 基础工具
def _plain(shape):
    """去掉主题样式，避免 Office/LibreOffice 渲染出默认阴影。"""
    style = shape._element.find(qn("p:style"))
    if style is not None:
        shape._element.remove(style)
    try:
        shape.shadow.inherit = False
    except Exception:
        pass


def style_run(run, size=18, bold=False, color=NAVY, font=FONT, italic=False):
    run.font.name = font
    run.font.size = Pt(size)
    run.font.bold = bold
    run.font.italic = italic
    run.font.color.rgb = color
    rpr = run._r.get_or_add_rPr()
    ea = rpr.find(qn("a:ea"))
    if ea is None:
        ea = etree.SubElement(rpr, qn("a:ea"))
    ea.set("typeface", font)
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


def add_text(slide, left, top, width, height, paras, align=PP_ALIGN.LEFT,
             anchor=MSO_ANCHOR.TOP, margin=0.04, line_spacing=1.12):
    """paras: str 或 dict 列表；dict 可覆盖 size/bold/color/align/space_after。"""
    box = textbox(slide, left, top, width, height, margin=margin, anchor=anchor)
    tf = box.text_frame
    if isinstance(paras, str):
        paras = [paras]
    for i, item in enumerate(paras):
        p = {"text": item} if isinstance(item, str) else dict(item)
        para = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        para.alignment = p.get("align", align)
        para.space_before = Pt(p.get("space_before", 0))
        para.space_after = Pt(p.get("space_after", 4))
        para.line_spacing = p.get("line_spacing", line_spacing)
        run = para.add_run()
        run.text = p["text"]
        style_run(run, size=p.get("size", 18), bold=p.get("bold", False),
                  color=p.get("color", NAVY), font=p.get("font", FONT),
                  italic=p.get("italic", False))
    return box


def add_title(slide, section, title, page, source=None):
    # 版式标签
    add_text(slide, MARGIN, 0.10, 6.4, 0.28,
             [{"text": section, "size": 10.5, "bold": True, "color": BLUE}])
    # 动作标题：居中，完整句子
    size = 24 if len(title) <= 36 else 23
    add_text(slide, 0.45, 0.36, SW - 0.9, 0.98,
             [{"text": title, "size": size, "bold": True, "color": NAVY,
               "align": PP_ALIGN.CENTER, "line_spacing": 1.04}],
             align=PP_ALIGN.CENTER, anchor=MSO_ANCHOR.MIDDLE)
    # 页脚
    add_line(slide, MARGIN, 6.86, SW - MARGIN, 6.86, color=RULE, width=0.75)
    if source:
        add_text(slide, MARGIN, FOOT_Y, 10.8, 0.28,
                 [{"text": source, "size": 10.5, "color": MUTED}])
    add_text(slide, SW - MARGIN - 0.8, FOOT_Y, 0.8, 0.28,
             [{"text": str(page), "size": 10.5, "color": MUTED,
               "align": PP_ALIGN.RIGHT}])


def add_notes(slide, text):
    slide.notes_slide.notes_text_frame.text = text


def add_line(slide, x1, y1, x2, y2, color=GREY, width=1.0, dash=None,
             head=False, tail=False):
    conn = slide.shapes.add_connector(MSO_CONNECTOR.STRAIGHT, Inches(x1), Inches(y1),
                                      Inches(x2), Inches(y2))
    conn.line.color.rgb = color
    conn.line.width = Pt(width)
    if dash is not None:
        conn.line.dash_style = dash
    ln = conn.line._get_or_add_ln()
    for tag, on in (("a:headEnd", head), ("a:tailEnd", tail)):
        if on:
            el = ln.find(qn(tag))
            if el is None:
                el = etree.SubElement(ln, qn(tag))
            el.set("type", "triangle")
            el.set("w", "med")
            el.set("len", "med")
    return conn


def add_arrow(slide, x1, y1, x2, y2, color=BLUE, width=1.4, dash=None):
    return add_line(slide, x1, y1, x2, y2, color=color, width=width, dash=dash, tail=True)


def add_panel(slide, x, y, w, h, fill=WHITE, line=BORDER, line_w=1.0,
              shape=MSO_SHAPE.ROUNDED_RECTANGLE, radius=0.06, dash=None):
    shp = slide.shapes.add_shape(shape, Inches(x), Inches(y), Inches(w), Inches(h))
    _plain(shp)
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
    tf.margin_left = Inches(0.05)
    tf.margin_right = Inches(0.05)
    tf.margin_top = Inches(0.02)
    tf.margin_bottom = Inches(0.02)
    return shp


def shape_text(shp, lines, size=16, color=NAVY, bold=False, align=PP_ALIGN.CENTER,
               font=FONT):
    tf = shp.text_frame
    if isinstance(lines, str):
        lines = [lines]
    for i, ln in enumerate(lines):
        para = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        para.alignment = align
        para.space_after = Pt(1)
        para.line_spacing = 1.02
        run = para.add_run()
        run.text = ln
        style_run(run, size=size, bold=bold, color=color, font=font)


def add_dot(slide, x, y, d=0.075, color=BLUE, line=None):
    dot = slide.shapes.add_shape(MSO_SHAPE.OVAL, Inches(x - d / 2), Inches(y - d / 2),
                                 Inches(d), Inches(d))
    _plain(dot)
    dot.fill.solid()
    dot.fill.fore_color.rgb = color
    if line is None:
        dot.line.fill.background()
    else:
        dot.line.color.rgb = line
        dot.line.width = Pt(0.5)
    return dot


def add_bullets(slide, x, y, w, h, items, size=17, color=NAVY, gap=8,
                bullet="•  ", line_spacing=1.1):
    paras = []
    for it in items:
        if isinstance(it, tuple):
            head, body = it
            paras.append({"text": bullet + head, "size": size, "bold": True,
                          "color": color, "space_after": 2})
            paras.append({"text": "　" + body, "size": size - 1, "color": GREY,
                          "space_after": gap})
        else:
            paras.append({"text": bullet + it, "size": size, "color": color,
                          "space_after": gap})
    return add_text(slide, x, y, w, h, paras, line_spacing=line_spacing)


def add_table(slide, rows, left, top, width, col_widths, row_h=0.55,
              header_size=15, body_size=14, first_col_bold=True,
              aligns=None, header_fill=NAVY, row_fills=(WHITE, LIGHT)):
    n_rows, n_cols = len(rows), len(rows[0])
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
            cell.margin_left = Inches(0.08)
            cell.margin_right = Inches(0.06)
            cell.margin_top = Inches(0.02)
            cell.margin_bottom = Inches(0.02)
            cell.vertical_anchor = MSO_ANCHOR.MIDDLE
            cell.fill.solid()
            if r == 0:
                cell.fill.fore_color.rgb = header_fill
                color, bold = WHITE, True
            else:
                cell.fill.fore_color.rgb = row_fills[(r - 1) % len(row_fills)]
                color = NAVY
                bold = first_col_bold and c == 0
            tf = cell.text_frame
            tf.word_wrap = True
            para = tf.paragraphs[0]
            if aligns:
                para.alignment = aligns[c]
            else:
                para.alignment = PP_ALIGN.CENTER if c > 0 else PP_ALIGN.LEFT
            para.space_after = Pt(0)
            para.line_spacing = 1.0
            run = para.add_run()
            run.text = str(rows[r][c])
            style_run(run, size=header_size if r == 0 else body_size,
                      bold=bold, color=color)
    return table


def add_code(slide, x, y, w, h, lines, size=12.5, title=None):
    add_panel(slide, x, y, w, h, fill=CODE_BG, line=RULE, line_w=0.8, radius=0.04)
    top = y + 0.10
    if title:
        add_text(slide, x + 0.12, top, w - 0.2, 0.26,
                 [{"text": title, "size": 10.5, "bold": True, "color": MUTED,
                   "font": MONO}])
        top += 0.30
    box = textbox(slide, x + 0.12, top, w - 0.22, h - (top - y) - 0.08, margin=0.0)
    tf = box.text_frame
    for i, line in enumerate(lines):
        para = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        para.space_after = Pt(0)
        para.space_before = Pt(0)
        para.line_spacing = 1.0
        num = para.add_run()
        num.text = f"{i + 1:2d}  "
        style_run(num, size=size - 1.5, color=RGBColor(0x9A, 0xA5, 0xB1), font=MONO)
        code = para.add_run()
        code.text = line.replace(" ", "\u00a0") if line.startswith(" ") else line
        style_run(code, size=size, color=INK, font=MONO)


def add_chip(slide, x, y, w, h, text, fill=LIGHT, line=BLUE, color=NAVY,
             size=13, bold=False):
    shp = add_panel(slide, x, y, w, h, fill=fill, line=line, line_w=0.9, radius=0.12)
    shape_text(shp, text, size=size, color=color, bold=bold)
    return shp


def new_slide(prs):
    return prs.slides.add_slide(prs.slide_layouts[6])


# ---------------------------------------------------------------- 第 1 页：封面
def slide_cover(prs):
    slide = new_slide(prs)
    add_panel(slide, 0, 0, 0.26, SH, fill=NAVY, line=None, shape=MSO_SHAPE.RECTANGLE)

    add_text(slide, 1.0, 0.95, 11.0, 0.35,
             [{"text": "算法设计结果  ·  导师汇报", "size": 13, "bold": True,
               "color": BLUE, "space_after": 0}])

    add_text(slide, 1.0, 1.55, 11.3, 1.35,
             [{"text": "左右双轮识别算法设计", "size": 40, "bold": True,
               "color": NAVY, "line_spacing": 1.0, "space_after": 2}])
    add_text(slide, 1.0, 2.85, 11.3, 0.55,
             [{"text": "从雷达选位到双轮几何验证的五阶段方案", "size": 24,
               "color": BLUE, "space_after": 0}])
    add_line(slide, 1.0, 3.58, 3.25, 3.58, color=BLUE, width=2.2)

    add_text(slide, 1.0, 3.85, 11.0, 0.45,
             [{"text": "3D 激光雷达  ·  点云预处理  ·  单轮拟合  ·  双轮验证",
               "size": 17, "color": GREY, "space_after": 0}])
    add_text(slide, 1.0, 4.52, 10.5, 0.75,
             [{"text": "2026-11-04　　｜　　汇报人：＿＿＿", "size": 14,
               "color": GREY, "space_after": 4},
              {"text": "本稿为算法设计稿；所有精度数字均为建议门槛，尚未实测。",
               "size": 12.5, "color": MUTED, "space_after": 0}])

    # 底部五阶段导航
    labels = ["01 雷达选位", "02 预处理", "03 左右分割", "04 单轮拟合", "05 双轮验证"]
    x = 1.0
    for i, lab in enumerate(labels):
        add_text(slide, x, 6.20, 2.15, 0.3,
                 [{"text": lab, "size": 11.5, "color": MUTED, "font": MONO}])
        if i < len(labels) - 1:
            add_text(slide, x + 2.02, 6.20, 0.25, 0.3,
                     [{"text": "›", "size": 14, "color": BORDER}])
        x += 2.28
    add_notes(slide, "开场只讲三件事：为什么要分五个阶段、每个阶段交付什么、"
                     "以及当前唯一没有真实数据验证的环节是外缘轮廓提取。")


# ---------------------------------------------------------------- 第 2 页：设计结论
def slide_conclusion_map(prs):
    slide = new_slide(prs)
    add_title(slide, "00　设计结论",
              "先分左右、再单轮拟合、最后双轮互验，是当前约束下最稳的首版路线",
              2, "五阶段均以 AGV 坐标系为统一参考；阈值需实车标定")

    stages = [
        ("01", "雷达安装与选位", "外参标定 + 坐标转换", "把点云落到 AGV 系"),
        ("02", "点云预处理", "ROI · 降采样 · 去噪", "地面 → 只留轮胎候选"),
        ("03", "左右轮胎分割", "按 y0 一分为二", "左右各自成问题"),
        ("04", "单轮拟合", "聚类 · 平面 · 投影 · 圆", "输出单轮轮心"),
        ("05", "双轮验证", "轮距 · 半径 · 高度", "法向 → 通过才放行"),
    ]
    w, gap, x0, y = 2.24, 0.26, 0.55, 1.55
    for i, (num, head, body, tail) in enumerate(stages):
        x = x0 + i * (w + gap)
        fill = NAVY if i == 3 else WHITE
        line = NAVY if i == 3 else BORDER
        box = add_panel(slide, x, y, w, 1.26, fill=fill, line=line, line_w=1.1, radius=0.08)
        head_color = WHITE if i == 3 else NAVY
        body_color = RGBColor(0xDC, 0xE8, 0xF4) if i == 3 else GREY
        add_text(slide, x + 0.13, y + 0.10, 0.45, 0.28,
                 [{"text": num, "size": 10.5, "bold": True,
                   "color": RGBColor(0x9D, 0xC3, 0xE6) if i == 3 else BLUE,
                   "font": MONO}])
        add_text(slide, x + 0.13, y + 0.37, w - 0.26, 0.35,
                 [{"text": head, "size": 15.5, "bold": True, "color": head_color}])
        add_text(slide, x + 0.13, y + 0.72, w - 0.26, 0.52,
                 [{"text": body, "size": 10.5, "color": body_color, "space_after": 2},
                  {"text": tail, "size": 10.5, "color": body_color}])
        if i < len(stages) - 1:
            add_arrow(slide, x + w + 0.03, y + 0.63, x + w + gap - 0.03, y + 0.63,
                      color=BLUE, width=1.2)

    # 三条设计决策
    cards = [
        ("① 分治", "左右各成一个搜索空间，避免左右轮、车身和邻车轮混在一起。"),
        ("② 降维", "胎侧先拟合成平面，圆拟合只剩 a、b、R 三个参数。"),
        ("③ 互验", "单轮结果不直接输出，双轮几何约束通过才放行。"),
    ]
    cw, cgap, cy = 3.92, 0.22, 3.22
    for i, (head, body) in enumerate(cards):
        x = 0.56 + i * (cw + cgap)
        add_panel(slide, x, cy, cw, 1.68, fill=LIGHT, line=None, radius=0.06)
        add_text(slide, x + 0.22, cy + 0.16, cw - 0.44, 0.36,
                 [{"text": head, "size": 17, "bold": True, "color": NAVY}])
        add_text(slide, x + 0.22, cy + 0.60, cw - 0.44, 0.95,
                 [{"text": body, "size": 15, "color": INK, "line_spacing": 1.15}])

    box = add_panel(slide, 0.55, 5.22, CONTENT_W, 1.18, fill=PALE_RED,
                    line=RGBColor(0xE6, 0xB8, 0xB8), line_w=1.0, radius=0.05)
    add_text(slide, 0.78, 5.34, 2.15, 0.35,
             [{"text": "当前唯一关键假设", "size": 13, "bold": True, "color": RED}])
    add_text(slide, 0.78, 5.66, CONTENT_W - 0.45, 0.62,
             [{"text": "第 4 阶段的「外缘轮廓提取」能否在真实胎侧点云上稳定成立——"
                      "它决定后面所有圆拟合是否有意义。",
               "size": 17, "color": RED, "bold": True, "line_spacing": 1.05}])
    add_notes(slide, "这一页是全稿地图。强调第 4 阶段被标成深色，不是因为它最重要，"
                     "而是因为它是唯一还没有被真实数据验证的环节。")


# ---------------------------------------------------------------- 第 3 页：安装与坐标
def slide_mounting(prs):
    slide = new_slide(prs)
    add_title(slide, "01　雷达与坐标",
              "雷达放在夹爪中心、X 轴朝前，左右轮胎才会落在 X 轴两侧",
              3, "示意图为俯视图；单机只负责同一根轴上的左右两轮，前后机各一套")

    # 左侧：俯视示意图
    add_text(slide, 0.75, 1.45, 6.8, 0.28,
             [{"text": "单机俯视（前机或后机）", "size": 11.5, "color": MUTED}])
    # 车身
    body = add_panel(slide, 2.25, 2.02, 4.0, 3.52, fill=RGBColor(0xF7, 0xF9, 0xFB),
                     line=GREY, line_w=1.0, radius=0.16)
    shape_text(body, "", size=8)
    # 车轮
    for cx, label, color in ((2.56, "左轮 L", BLUE), (5.94, "右轮 R", RED)):
        wheel = add_panel(slide, cx - 0.31, 3.28, 0.62, 1.22, fill=RGBColor(0xE6, 0xE6, 0xE6),
                          line=GREY, line_w=1.0, radius=0.16)
        shape_text(wheel, "", size=8)
        add_text(slide, cx - 0.52, 4.62, 1.04, 0.28,
                 [{"text": label, "size": 10.5, "color": color, "bold": True,
                   "align": PP_ALIGN.CENTER}], align=PP_ALIGN.CENTER)
    # 扫描射线
    for tx, ty in ((2.86, 3.35), (2.86, 4.42), (5.64, 3.35), (5.64, 4.42)):
        add_line(slide, 4.25, 3.88, tx, ty, color=RGBColor(0x9D, 0xC3, 0xE6),
                 width=0.9, dash=MSO_LINE.DASH)
    # y 轴：穿过左右轮心的车轴线
    add_line(slide, 1.95, 3.88, 6.55, 3.88, color=GREY, width=1.0, tail=False)
    add_arrow(slide, 4.25, 3.88, 3.10, 3.88, color=NAVY, width=1.6)
    add_text(slide, 3.02, 3.62, 0.8, 0.25,
             [{"text": "y 左向", "size": 11, "bold": True, "color": NAVY}])
    # x 轴 = y0 分界：把左右点云分开
    add_line(slide, 4.25, 1.95, 4.25, 5.58, color=RED, width=1.4, dash=MSO_LINE.DASH)
    add_arrow(slide, 4.25, 3.88, 4.25, 2.55, color=NAVY, width=1.6)
    add_text(slide, 4.34, 2.40, 0.8, 0.25,
             [{"text": "x 前向", "size": 11, "bold": True, "color": NAVY}])
    add_text(slide, 4.34, 5.16, 1.05, 0.25,
             [{"text": "y0 分界", "size": 10.5, "bold": True, "color": RED}])
    # 雷达
    add_dot(slide, 4.25, 3.88, d=0.16, color=NAVY)
    add_text(slide, 4.33, 4.00, 0.65, 0.24,
             [{"text": "雷达", "size": 9.5, "bold": True, "color": NAVY}])
    # 点云示意
    for x, y in ((2.18, 3.10), (2.10, 3.48), (2.22, 4.22), (2.12, 4.52)):
        add_dot(slide, x, y, d=0.065, color=BLUE)
    for x, y in ((6.30, 3.12), (6.38, 3.50), (6.28, 4.18), (6.36, 4.50)):
        add_dot(slide, x, y, d=0.065, color=RED)
    add_text(slide, 1.92, 2.70, 1.0, 0.28,
             [{"text": "P_L", "size": 12, "bold": True, "color": BLUE}])
    add_text(slide, 6.08, 2.70, 1.0, 0.28,
             [{"text": "P_R", "size": 12, "bold": True, "color": RED}])
    # 轮距标注
    add_line(slide, 2.56, 5.86, 5.94, 5.86, color=GREY, width=0.9, head=True, tail=True)
    add_text(slide, 3.80, 5.54, 1.1, 0.26,
             [{"text": "轮距 T", "size": 10.5, "color": GREY, "align": PP_ALIGN.CENTER}],
             align=PP_ALIGN.CENTER)
    add_text(slide, 2.18, 1.72, 1.0, 0.25,
             [{"text": "车头", "size": 10.5, "color": MUTED}])
    add_arrow(slide, 4.25, 1.92, 4.25, 1.68, color=MUTED, width=0.9)

    # 右侧说明
    x, y, w = 8.12, 1.48, 4.68
    add_text(slide, x, y, w, 0.30,
             [{"text": "安装", "size": 13, "bold": True, "color": BLUE}])
    add_text(slide, x, y + 0.32, w, 0.92,
             [{"text": "•  雷达放在左右夹爪的中心", "size": 15, "color": INK, "space_after": 4},
              {"text": "•  本体与线缆不遮挡两侧轮胎", "size": 15, "color": INK}])
    add_text(slide, x, y + 1.35, w, 0.30,
             [{"text": "坐标", "size": 13, "bold": True, "color": BLUE}])
    add_text(slide, x, y + 1.67, w, 0.92,
             [{"text": "•  x 前向、y 左向、z 向上", "size": 15, "color": INK, "space_after": 4},
              {"text": "•  左右轮分居 x 轴两侧，y0 ≈ 0", "size": 15, "color": INK}])
    add_text(slide, x, y + 2.48, w, 0.30,
             [{"text": "成立条件", "size": 13, "bold": True, "color": BLUE}])
    add_text(slide, x, y + 2.80, w, 1.10,
             [{"text": "•  两轮关于 x 轴近似对称", "size": 15, "color": INK, "space_after": 4},
              {"text": "•  AGV 与车辆姿态差受限", "size": 15, "color": INK, "space_after": 4},
              {"text": "•  外参已完成标定", "size": 15, "color": INK}])
    box = add_panel(slide, x, 5.42, w, 0.96, fill=LIGHT, line=None, radius=0.05)
    add_text(slide, x + 0.18, 5.50, w - 0.36, 0.80,
             [{"text": "左右划分不是聚类技巧，", "size": 14, "bold": True, "color": NAVY,
               "space_after": 2},
              {"text": "而是安装几何的直接结果。", "size": 14, "bold": True, "color": NAVY}])

    add_notes(slide, "先讲机械：雷达为什么在夹爪中心。因为这样两侧轮胎在视野里近似对称，"
                     "x 轴天然穿过两个轮胎，y0 才能稳定分左右。"
                     "如果雷达偏装，左右点云不对称，后面的阈值会被迫放宽。")


# ---------------------------------------------------------------- 第 4 页：坐标转换与标定
def slide_frames(prs):
    slide = new_slide(prs)
    add_title(slide, "01　雷达与坐标",
              "外参标定把雷达点云落到 AGV 坐标系，后续所有几何量才在同一框架内闭合",
              4, "标定值随温度、负载、碰撞漂移；首版每次上电做一次地面自检")

    # TF 链
    chain = [("lidar_link", "雷达系"), ("agv_base", "AGV 系"), ("ground_local", "地面局部系")]
    x0, y0, w, h, gap = 0.75, 1.62, 2.00, 0.82, 0.38
    for i, (name, sub) in enumerate(chain):
        x = x0 + i * (w + gap)
        fill = NAVY if i == 1 else WHITE
        line = NAVY if i == 1 else BORDER
        box = add_panel(slide, x, y0, w, h, fill=fill, line=line, line_w=1.0, radius=0.06)
        add_text(slide, x + 0.08, y0 + 0.14, w - 0.16, 0.30,
                 [{"text": name, "size": 15, "bold": True,
                   "color": WHITE if i == 1 else NAVY, "font": MONO,
                   "align": PP_ALIGN.CENTER}], align=PP_ALIGN.CENTER)
        add_text(slide, x + 0.08, y0 + 0.48, w - 0.16, 0.24,
                 [{"text": sub, "size": 11, "color": RGBColor(0xD6, 0xE4, 0xF2) if i == 1 else MUTED,
                   "align": PP_ALIGN.CENTER}], align=PP_ALIGN.CENTER)
        if i < 2:
            add_arrow(slide, x + w + 0.04, y0 + h / 2, x + w + gap - 0.04, y0 + h / 2,
                      color=BLUE, width=1.4)
    add_text(slide, 0.75, y0 + 0.95, 6.6, 0.28,
             [{"text": "T_l2a：4×4 齐次变换，6 自由度（x, y, z, roll, pitch, yaw）",
               "size": 11.5, "color": MUTED}])

    # 公式
    add_panel(slide, 0.75, 3.00, 6.55, 1.63, fill=LIGHT, line=None, radius=0.05)
    add_text(slide, 1.00, 3.15, 6.05, 1.35,
             [{"text": "P_a = R_l→a · P_l + t_l→a", "size": 20, "bold": True,
               "color": NAVY, "font": FONT, "space_after": 8},
              {"text": "n_a = R_l→a · n_l　（法向只旋转，不平移）", "size": 16,
               "color": INK}])

    # 标定检查
    add_text(slide, 0.75, 4.88, 6.5, 0.30,
             [{"text": "标定后的三项自检", "size": 13, "bold": True, "color": BLUE}])
    checks = [
        ("地面法向", "与 AGV z 轴一致，偏差进入地面局部系"),
        ("左右对称", "同一轴两轮轮心关于 x 轴近似对称"),
        ("重投影残差", "标定板/地面点回投残差在可接受范围"),
    ]
    yy = 5.22
    for i, (head, body) in enumerate(checks):
        num = add_panel(slide, 0.78, yy, 0.30, 0.30, fill=NAVY, line=None,
                        shape=MSO_SHAPE.OVAL)
        shape_text(num, str(i + 1), size=10, color=WHITE, bold=True)
        add_text(slide, 1.20, yy - 0.02, 6.0, 0.48,
                 [{"text": head + "：", "size": 14, "bold": True, "color": NAVY,
                   "space_after": 0},
                  {"text": body, "size": 12.5, "color": GREY}])
        yy += 0.47

    # 右侧：输出与失败处理
    x, y, w = 7.75, 1.62, 4.95
    add_text(slide, x, y, w, 0.30,
             [{"text": "标定输出", "size": 13, "bold": True, "color": BLUE}])
    rows = [
        ("R_l→a", "3×3 旋转矩阵"),
        ("t_l→a", "3×1 平移向量"),
        ("stamp", "标定时间与温度"),
    ]
    yy = y + 0.38
    for name, desc in rows:
        add_panel(slide, x, yy, w, 0.62, fill=WHITE, line=BORDER, line_w=0.8, radius=0.05)
        add_text(slide, x + 0.15, yy + 0.08, 1.15, 0.28,
                 [{"text": name, "size": 14, "bold": True, "color": NAVY, "font": MONO}])
        add_text(slide, x + 1.30, yy + 0.10, w - 1.45, 0.44,
                 [{"text": desc, "size": 12.5, "color": GREY}])
        yy += 0.72

    add_panel(slide, x, 4.55, w, 1.15, fill=PALE_RED, line=RGBColor(0xE6, 0xB8, 0xB8),
              line_w=0.9, radius=0.05)
    add_text(slide, x + 0.18, 4.64, w - 0.36, 0.95,
             [{"text": "失败处理", "size": 13, "bold": True, "color": RED, "space_after": 3},
              {"text": "自检不通过就重标定，不把带姿态误差的点云送进识别；"
                       "否则后面的圆拟合会替标定背锅。", "size": 13.5, "color": INK,
               "line_spacing": 1.12}])

    add_notes(slide, "这一页不展开标定算法，只讲接口和验收。"
                     "导师如果问误差，回答：首版先看地面法向和左右对称，具体毫米数要等实车标定数据。")



# ---------------------------------------------------------------- 第 5 页：预处理
def slide_preprocess(prs):
    slide = new_slide(prs)
    add_title(slide, "02　点云预处理",
              "四步预处理把点云压到轮胎尺度，同时去掉地面与孤立噪点",
              5, "实现优先调用 PCL；参数通过 ROS 2 参数服务器暴露，便于现场调整")

    cards = [
        ("1", "ROI 裁剪", "PassThrough",
         "只保留轮胎可能出现的空间，去掉远处无关点。",
         "调参：x / y / z 上下限"),
        ("2", "体素降采样", "VoxelGrid",
         "每个小立方体用一个代表点，降低点数，同时保留轮胎结构。",
         "调参：体素边长"),
        ("3", "离群点去除", "StatisticalOutlierRemoval",
         "去掉邻居过少、距离异常的孤立点，减少后续聚类的伪簇。",
         "调参：邻域 k、标准差倍数"),
        ("4", "地面分割", "SACSegmentation",
         "RANSAC 拟合地面平面，去掉地面点，避免地面参与轮胎拟合。",
         "调参：距离阈值、迭代次数"),
    ]
    w, gap, x0, y, h = 2.95, 0.15, 0.54, 1.55, 2.62
    for i, (num, head, pcl, body, param) in enumerate(cards):
        x = x0 + i * (w + gap)
        add_panel(slide, x, y, w, h, fill=WHITE, line=BORDER, line_w=1.0, radius=0.05)
        circle = add_panel(slide, x + 0.15, y + 0.14, 0.34, 0.34, fill=NAVY,
                           line=None, shape=MSO_SHAPE.OVAL)
        shape_text(circle, num, size=9.5, color=WHITE, bold=True)
        add_text(slide, x + 0.57, y + 0.14, w - 0.68, 0.34,
                 [{"text": head, "size": 16.5, "bold": True, "color": NAVY}])
        add_text(slide, x + 0.16, y + 0.58, w - 0.30, 0.26,
                 [{"text": pcl, "size": 11.5, "color": BLUE, "font": MONO}])
        add_text(slide, x + 0.16, y + 0.92, w - 0.30, 0.95,
                 [{"text": body, "size": 14, "color": INK, "line_spacing": 1.15}])
        add_text(slide, x + 0.16, y + 1.98, w - 0.30, 0.50,
                 [{"text": param, "size": 11.5, "color": GREY, "line_spacing": 1.1}])

    add_panel(slide, 0.55, 4.38, 7.45, 1.95, fill=LIGHT, line=None, radius=0.05)
    add_text(slide, 0.78, 4.50, 6.95, 0.30,
             [{"text": "为什么是这个顺序", "size": 15, "bold": True, "color": NAVY}])
    add_text(slide, 0.78, 4.84, 6.95, 1.35,
             [{"text": "•  ROI 先做，后面的降采样、邻域搜索都在更小的点云上跑。",
               "size": 14, "color": INK, "space_after": 5},
              {"text": "•  降采样放在 SOR 前，邻域搜索的点数更少，统计更稳定。",
               "size": 14, "color": INK, "space_after": 5},
              {"text": "•  地面分割最后做，避免地面点把低处轮胎点一起带走。",
               "size": 14, "color": INK}])

    add_panel(slide, 8.22, 4.38, 4.48, 1.95, fill=WHITE, line=BORDER, line_w=1.0, radius=0.05)
    add_text(slide, 8.42, 4.50, 4.05, 0.30,
             [{"text": "参数策略", "size": 15, "bold": True, "color": NAVY}])
    add_text(slide, 8.42, 4.84, 4.05, 1.35,
             [{"text": "•  首版固定一组，记录版本号。", "size": 13.5, "color": INK,
               "space_after": 5},
              {"text": "•  体素、地面阈值、聚类容差用真实数据扫参。", "size": 13.5,
               "color": INK, "space_after": 5},
              {"text": "•  换车型或安装高度，阈值必须重标。", "size": 13.5, "color": INK}])
    add_notes(slide, "这一页只讲四件事和四个调参对象，不报参数。"
                     "导师如果问具体值，回答：首版按 PCL 常用量级起步，真实数据扫参后再冻结。")


# ---------------------------------------------------------------- 第 6 页：左右划分
def slide_split(prs):
    slide = new_slide(prs)
    add_title(slide, "03　左右分割",
              "用 y0 把点云一分为二，左右轮胎从全局搜索变成两个独立小问题",
              6, "首版只允许小角度、小横向偏移的对接位姿；具体范围由实车标定")

    # 左图：点云散点
    add_panel(slide, 1.0, 1.95, 2.75, 3.62, fill=LIGHT, line=None, radius=0.02)
    add_panel(slide, 3.75, 1.95, 2.85, 3.62, fill=PALE_RED, line=None, radius=0.02)
    add_line(slide, 1.05, 5.58, 6.62, 5.58, color=GREY, width=1.0, tail=True)
    add_line(slide, 1.05, 5.58, 1.05, 1.92, color=GREY, width=1.0, tail=True)
    add_line(slide, 3.75, 1.95, 3.75, 5.58, color=RED, width=1.5, dash=MSO_LINE.DASH)
    add_text(slide, 6.67, 5.42, 0.25, 0.25,
             [{"text": "y", "size": 12, "color": GREY, "bold": True}])
    add_text(slide, 0.95, 1.80, 0.25, 0.25,
             [{"text": "x", "size": 12, "color": GREY, "bold": True}])
    add_text(slide, 3.82, 1.72, 0.55, 0.25,
             [{"text": "y0", "size": 13, "color": RED, "bold": True}])
    add_text(slide, 1.30, 2.02, 1.7, 0.28,
             [{"text": "P_L（左轮）", "size": 12.5, "bold": True, "color": BLUE}])
    add_text(slide, 5.30, 2.02, 1.5, 0.28,
             [{"text": "P_R（右轮）", "size": 12.5, "bold": True, "color": RED}])

    blue_pts = [(1.55, 2.45), (1.85, 2.95), (1.55, 3.45), (1.95, 3.95),
                (1.65, 4.45), (2.15, 4.85), (2.45, 2.65), (2.55, 3.55),
                (2.35, 4.15), (2.75, 4.65), (2.05, 2.20), (2.85, 3.10)]
    red_pts = [(4.55, 2.35), (4.95, 2.85), (5.35, 3.35), (5.75, 3.85),
               (5.35, 4.35), (5.85, 4.85), (4.75, 2.65), (5.05, 3.65),
               (5.55, 4.15), (6.05, 4.55), (5.25, 2.25), (6.15, 3.25)]
    gray_pts = [(3.25, 2.60), (3.45, 3.20), (3.20, 3.80), (3.55, 4.40),
                (3.70, 5.00), (3.95, 2.40), (3.40, 4.90)]
    for x, y in blue_pts:
        add_dot(slide, x, y, d=0.085, color=BLUE)
    for x, y in red_pts:
        add_dot(slide, x, y, d=0.085, color=RED)
    for x, y in gray_pts:
        add_dot(slide, x, y, d=0.075, color=RGBColor(0x9A, 0x9A, 0x9A))
    add_text(slide, 1.15, 5.22, 2.5, 0.24,
             [{"text": "蓝点：左轮候选", "size": 10.5, "color": BLUE}])
    add_text(slide, 4.55, 5.22, 1.9, 0.24,
             [{"text": "灰点：非轮胎", "size": 10.5, "color": GREY}])

    # 右：代码
    add_code(slide, 7.12, 1.55, 5.58, 2.10, [
        "for (const auto& p : cloud->points)",
        "{",
        "    if (p.y > y0)",
        "        left_cloud->push_back(p);",
        "    else",
        "        right_cloud->push_back(p);",
        "}",
    ], size=12.5, title="// 手搓：按 Y 坐标分桶")

    add_panel(slide, 7.12, 3.80, 5.58, 0.92, fill=LIGHT, line=None, radius=0.05)
    add_text(slide, 7.30, 3.90, 5.20, 0.72,
             [{"text": "P_L = { p_i | y_i > y0 }", "size": 15, "bold": True,
               "color": NAVY, "font": FONT, "space_after": 2},
              {"text": "P_R = { p_i | y_i < y0 }", "size": 15, "bold": True,
               "color": NAVY, "font": FONT}])

    add_panel(slide, 7.12, 4.88, 5.58, 1.45, fill=PALE_RED,
              line=RGBColor(0xE6, 0xB8, 0xB8), line_w=0.9, radius=0.05)
    add_text(slide, 7.32, 4.98, 5.18, 1.25,
             [{"text": "固定 y0 的边界", "size": 12.5, "bold": True, "color": RED,
               "space_after": 3},
              {"text": "只在 AGV 与车辆相对姿态受限时成立。位姿变化大 → 左右串点 → "
                       "后续用地面/轮轴估计动态 y0。", "size": 12.5, "color": INK,
               "line_spacing": 1.12}])
    add_notes(slide, "这一页说明为什么可以手搓：坐标轴已经由安装保证，"
                     "左右分割只是按 y 分桶。同时把限制条件讲清楚：固定 y0 只在受限位姿下成立。")


# ---------------------------------------------------------------- 第 7 页：候选与平面
def slide_candidate_plane(prs):
    slide = new_slide(prs)
    add_title(slide, "04　单轮拟合",
              "欧式聚类只产生候选，RANSAC 平面 + PCA 精修才把候选变成轮胎侧面",
              7, "聚类与平面拟合调用 PCL（Rusu & Cousins, 2011）；PCA 用 Eigen 的 SelfAdjointEigenSolver")

    w, gap, x0, y, h = 3.95, 0.20, 0.54, 1.52, 3.05
    titles = ["欧式聚类：产生候选簇", "RANSAC：拟合侧面平面", "PCA：精修法向"]
    captions = [
        "KD-Tree + 欧氏距离；一个簇 ≠ 一个轮胎",
        "内点率决定这一步是否可信；外点不参与精修",
        "协方差最小特征向量 = 平面法向",
    ]
    for i in range(3):
        x = x0 + i * (w + gap)
        add_panel(slide, x, y, w, h, fill=WHITE, line=BORDER, line_w=1.0, radius=0.05)
        add_text(slide, x + 0.18, y + 0.12, 1.2, 0.24,
                 [{"text": f"STEP {i + 1}", "size": 9.5, "bold": True,
                   "color": BLUE, "font": MONO}])
        add_text(slide, x + 0.18, y + 0.38, w - 0.36, 0.32,
                 [{"text": titles[i], "size": 15.5, "bold": True, "color": NAVY}])
        add_text(slide, x + 0.18, y + 2.48, w - 0.36, 0.48,
                 [{"text": captions[i], "size": 11.5, "color": GREY, "line_spacing": 1.08}])

    # 卡片 1：三个簇
    c1 = x0
    for dx, dy, color in [(0.58, 1.05, BLUE), (0.75, 1.20, BLUE), (0.63, 1.38, BLUE),
                          (0.90, 1.10, BLUE), (0.82, 1.50, BLUE),
                          (1.65, 1.02, RGBColor(0x9A, 0x9A, 0x9A)),
                          (1.82, 1.18, RGBColor(0x9A, 0x9A, 0x9A)),
                          (1.70, 1.40, RGBColor(0x9A, 0x9A, 0x9A)),
                          (1.92, 1.48, RGBColor(0x9A, 0x9A, 0x9A)),
                          (2.62, 1.05, RGBColor(0x9A, 0x9A, 0x9A)),
                          (2.80, 1.20, RGBColor(0x9A, 0x9A, 0x9A)),
                          (2.68, 1.42, RGBColor(0x9A, 0x9A, 0x9A))]:
        add_dot(slide, c1 + dx, y + dy, d=0.10, color=color)
    oval = slide.shapes.add_shape(MSO_SHAPE.OVAL, Inches(c1 + 1.47), Inches(y + 0.88),
                                  Inches(0.70), Inches(0.82))
    _plain(oval)
    oval.fill.background()
    oval.line.color.rgb = RED
    oval.line.width = Pt(1.2)
    oval.line.dash_style = MSO_LINE.DASH
    add_text(slide, c1 + 1.44, y + 1.76, 0.80, 0.22,
             [{"text": "候选", "size": 10, "color": RED, "bold": True}])

    # 卡片 2：平面 + 内点/外点
    c2 = x0 + w + gap
    plane = add_panel(slide, c2 + 0.58, y + 0.94, 2.65, 0.95,
                      fill=LIGHT, line=BLUE, line_w=1.0, radius=0.02,
                      shape=MSO_SHAPE.PARALLELOGRAM)
    plane.rotation = -7
    shape_text(plane, "", size=8)
    for dx, dy in [(0.85, 1.10), (1.15, 1.25), (1.45, 1.12), (1.75, 1.28),
                   (2.05, 1.10), (2.35, 1.25), (1.05, 1.50), (1.55, 1.54),
                   (2.15, 1.48)]:
        add_dot(slide, c2 + dx, y + dy, d=0.08, color=BLUE)
    for dx, dy in [(0.72, 1.65), (1.35, 0.92), (2.55, 1.58), (2.05, 1.70)]:
        add_dot(slide, c2 + dx, y + dy, d=0.08, color=RGBColor(0x9A, 0x9A, 0x9A))
    add_text(slide, c2 + 0.58, y + 1.95, 1.0, 0.22,
             [{"text": "内点", "size": 9.5, "color": BLUE}])
    add_text(slide, c2 + 2.55, y + 1.95, 1.0, 0.22,
             [{"text": "外点", "size": 9.5, "color": GREY}])

    # 卡片 3：PCA 轴
    c3 = x0 + 2 * (w + gap)
    plane3 = add_panel(slide, c3 + 0.48, y + 0.96, 2.55, 0.95,
                       fill=LIGHT, line=BLUE, line_w=1.0, radius=0.02,
                       shape=MSO_SHAPE.PARALLELOGRAM)
    plane3.rotation = -7
    shape_text(plane3, "", size=8)
    add_arrow(slide, c3 + 1.40, y + 1.62, c3 + 2.55, y + 1.35, color=BLUE, width=1.3)
    add_arrow(slide, c3 + 1.40, y + 1.62, c3 + 1.95, y + 1.02, color=BLUE, width=1.3)
    add_arrow(slide, c3 + 1.40, y + 1.62, c3 + 1.05, y + 0.85, color=RED, width=1.4)
    add_text(slide, c3 + 2.35, y + 1.16, 0.45, 0.22,
             [{"text": "e1", "size": 10, "color": BLUE, "bold": True}])
    add_text(slide, c3 + 1.98, y + 0.90, 0.45, 0.22,
             [{"text": "e2", "size": 10, "color": BLUE, "bold": True}])
    add_text(slide, c3 + 0.62, y + 0.72, 0.45, 0.22,
             [{"text": "n", "size": 10, "color": RED, "bold": True}])

    # 底部两个解释
    add_panel(slide, 0.55, 4.78, 5.95, 1.55, fill=LIGHT, line=None, radius=0.05)
    add_text(slide, 0.76, 4.88, 5.55, 0.28,
             [{"text": "聚类只产生候选", "size": 14, "bold": True, "color": NAVY}])
    add_text(slide, 0.76, 5.20, 5.55, 1.05,
             [{"text": "•  遮挡会让一个轮胎断成两簇；", "size": 13, "color": INK,
               "space_after": 3},
              {"text": "•  轮胎也可能和车身、悬架连成一簇；", "size": 13, "color": INK,
               "space_after": 3},
              {"text": "•  所以簇只是候选，不能直接当轮胎。", "size": 13, "color": INK}])

    add_panel(slide, 6.68, 4.78, 6.02, 1.55, fill=WHITE, line=BORDER, line_w=1.0, radius=0.05)
    add_text(slide, 6.88, 4.88, 5.62, 0.28,
             [{"text": "平面给出什么、不给什么", "size": 14, "bold": True, "color": NAVY}])
    add_text(slide, 6.88, 5.20, 5.62, 1.05,
             [{"text": "•  给出法向 n、内点集和离面残差；", "size": 13, "color": INK,
               "space_after": 3},
              {"text": "•  还不给轮心和半径；", "size": 13, "color": INK,
               "space_after": 3},
              {"text": "•  胎侧曲率大时先分片，再拟合平面；", "size": 13, "color": INK,
               "space_after": 3},
              {"text": "•  下一步投影到平面内做圆拟合。", "size": 13, "color": INK}])
    add_notes(slide, "这一页的核心句：聚类是候选生成器，不是识别器。"
                     "平面拟合把轮胎侧面从三维点云变成一个带法向的二维问题。")


# ---------------------------------------------------------------- 第 8 页：局部二维坐标系
def slide_projection(prs):
    slide = new_slide(prs)
    add_title(slide, "04　单轮拟合",
              "把侧面点投影到平面内的 (u, v)，三维圆拟合就降成二维圆拟合",
              8, "平面内坐标与 AGV 轴向对齐；离面残差单独保留，作为平面质量指标")

    # 左侧：平面与投影轴
    add_panel(slide, 0.55, 1.55, 6.25, 4.12, fill=WHITE, line=BORDER, line_w=0.8, radius=0.04)
    add_text(slide, 0.78, 1.66, 5.7, 0.26,
             [{"text": "胎侧内点集 → 平面局部坐标系", "size": 11.5, "color": MUTED}])
    plane = add_panel(slide, 1.35, 2.28, 4.35, 2.72, fill=LIGHT, line=BLUE,
                      line_w=1.2, radius=0.02, shape=MSO_SHAPE.PARALLELOGRAM)
    plane.rotation = -8
    shape_text(plane, "", size=8)
    pts = [(1.80, 2.85), (2.10, 3.25), (2.50, 3.05), (2.80, 3.55), (3.15, 3.25),
           (3.45, 3.85), (3.75, 3.45), (4.05, 4.05), (4.35, 3.70), (4.65, 4.25),
           (2.35, 4.25), (3.05, 4.55), (3.95, 4.70), (4.85, 4.05)]
    for x, y in pts:
        add_dot(slide, x, y, d=0.085, color=BLUE)
    for x, y in [(2.25, 2.65), (3.60, 2.55), (4.90, 3.20), (2.90, 4.85)]:
        add_dot(slide, x, y, d=0.075, color=RGBColor(0x9A, 0x9A, 0x9A))
    add_dot(slide, 3.45, 3.62, d=0.13, color=NAVY)
    add_text(slide, 3.55, 3.65, 0.55, 0.24,
             [{"text": "P0", "size": 11, "color": NAVY, "bold": True}])
    add_arrow(slide, 2.25, 4.28, 4.45, 3.85, color=BLUE, width=1.5)
    add_text(slide, 4.48, 3.68, 0.55, 0.24,
             [{"text": "e1", "size": 11.5, "color": BLUE, "bold": True}])
    add_arrow(slide, 2.95, 4.40, 3.30, 2.72, color=BLUE, width=1.5)
    add_text(slide, 3.18, 2.46, 0.55, 0.24,
             [{"text": "e2", "size": 11.5, "color": BLUE, "bold": True}])
    add_arrow(slide, 3.45, 3.62, 4.45, 2.52, color=RED, width=1.5, dash=MSO_LINE.DASH)
    add_text(slide, 4.42, 2.28, 0.45, 0.24,
             [{"text": "n", "size": 11.5, "color": RED, "bold": True}])
    add_text(slide, 1.35, 5.05, 4.55, 0.28,
             [{"text": "灰点：离面点，不参与平面内拟合", "size": 10.5, "color": GREY}])

    # 右侧：公式
    add_panel(slide, 7.02, 1.55, 5.68, 3.55, fill=WHITE, line=BORDER, line_w=1.0, radius=0.05)
    add_text(slide, 7.25, 1.68, 5.30, 0.28,
             [{"text": "五步投影", "size": 13, "bold": True, "color": BLUE}])
    formulas = [
        ("1", "P0 = mean(P_i)"),
        ("2", "n = eigenvector(λ_min(C))"),
        ("3", "e1 = normalize(a − (a·n)n)"),
        ("4", "e2 = n × e1"),
        ("5", "u_i = (P_i − P0)·e1，v_i = (P_i − P0)·e2"),
    ]
    yy = 2.08
    for num, formula in formulas:
        add_text(slide, 7.25, yy, 0.28, 0.28,
                 [{"text": num, "size": 10.5, "bold": True, "color": BLUE, "font": MONO}])
        add_text(slide, 7.55, yy - 0.02, 4.95, 0.38,
                 [{"text": formula, "size": 14.5, "color": NAVY, "font": FONT}])
        yy += 0.47
    add_text(slide, 7.25, 4.56, 5.15, 0.42,
             [{"text": "还原：C = P0 + a·e1 + b·e2", "size": 15, "bold": True,
               "color": RED}])

    # 底部两条注意事项
    add_panel(slide, 0.55, 5.86, 6.0, 0.85, fill=LIGHT, line=None, radius=0.05)
    add_text(slide, 0.75, 5.94, 5.62, 0.70,
             [{"text": "参考轴 a 的选择", "size": 11.5, "bold": True, "color": NAVY,
               "space_after": 2},
              {"text": "首版取 AGV x 轴；若 |a·n| > 0.95，改用 y 轴，避免退化。",
               "size": 11.5, "color": INK}])
    add_panel(slide, 6.75, 5.86, 6.0, 0.85, fill=PALE_RED,
              line=RGBColor(0xE6, 0xB8, 0xB8), line_w=0.8, radius=0.05)
    add_text(slide, 6.95, 5.94, 5.62, 0.70,
             [{"text": "法向符号", "size": 11.5, "bold": True, "color": RED,
               "space_after": 2},
              {"text": "统一指向雷达一侧；否则双轮 n_L·n_R 可能为 −1。",
               "size": 11.5, "color": INK}])
    add_notes(slide, "投影这一步是纯几何，不难，但必须讲清楚两个细节：参考轴不能和法向平行，"
                     "法向符号必须统一。否则后面双轮验证会误判。")


# ---------------------------------------------------------------- 第 9 页：外缘轮廓
def slide_contour(prs):
    slide = new_slide(prs)
    add_title(slide, "04　单轮拟合",
              "轮廓提取不能直接拟合整块胎侧：按极角分箱取外缘，才拿到真正的圆证据",
              9, "红点为每个角度扇区的径向外缘代表点；灰点为轮毂、辐条与胎侧内点")

    # 左侧：轮胎侧视示意
    add_panel(slide, 0.55, 1.50, 6.75, 4.42, fill=WHITE, line=BORDER, line_w=0.8, radius=0.04)
    cx, cy, R = 3.85, 3.68, 1.60
    outer = slide.shapes.add_shape(MSO_SHAPE.OVAL, Inches(cx - R), Inches(cy - R),
                                   Inches(2 * R), Inches(2 * R))
    _plain(outer)
    outer.fill.solid()
    outer.fill.fore_color.rgb = RGBColor(0xF8, 0xFB, 0xFE)
    outer.line.color.rgb = BLUE
    outer.line.width = Pt(1.5)
    inner = slide.shapes.add_shape(MSO_SHAPE.OVAL, Inches(cx - 0.98), Inches(cy - 0.98),
                                   Inches(1.96), Inches(1.96))
    _plain(inner)
    inner.fill.solid()
    inner.fill.fore_color.rgb = RGBColor(0xEF, 0xF1, 0xF3)
    inner.line.color.rgb = BORDER
    inner.line.width = Pt(1.0)
    hub = slide.shapes.add_shape(MSO_SHAPE.OVAL, Inches(cx - 0.38), Inches(cy - 0.38),
                                 Inches(0.76), Inches(0.76))
    _plain(hub)
    hub.fill.solid()
    hub.fill.fore_color.rgb = RGBColor(0xD5, 0xD9, 0xDD)
    hub.line.color.rgb = GREY
    hub.line.width = Pt(0.8)

    import math
    for k in range(12):
        ang = math.radians(k * 30)
        add_line(slide, cx, cy, cx + R * math.cos(ang), cy + R * math.sin(ang),
                 color=RGBColor(0xE1, 0xE6, 0xEC), width=0.6)
    for k in range(24):
        ang = math.radians(k * 15 + 7)
        r = R * 0.985
        add_dot(slide, cx + r * math.cos(ang), cy + r * math.sin(ang), d=0.085, color=RED)
    for ang, r in [(20, 0.55), (55, 0.78), (80, 0.92), (110, 0.60), (140, 0.85),
                   (170, 0.70), (200, 0.95), (225, 0.55), (250, 0.82), (280, 0.65),
                   (305, 0.90), (335, 0.72), (45, 1.10), (150, 1.08), (260, 1.08)]:
        a = math.radians(ang)
        add_dot(slide, cx + r * math.cos(a), cy + r * math.sin(a), d=0.07,
                color=RGBColor(0xA6, 0xA6, 0xA6))
    add_text(slide, 4.55, 1.78, 2.3, 0.28,
             [{"text": "红点：外缘候选", "size": 11.5, "bold": True, "color": RED}])
    add_text(slide, 2.85, 4.52, 2.6, 0.28,
             [{"text": "灰点：内点，全部丢弃", "size": 11.5, "color": GREY}])
    add_text(slide, 3.94, 3.40, 0.45, 0.24,
             [{"text": "P0", "size": 9.5, "color": MUTED, "bold": True}])

    # 右侧：四步
    steps = [
        ("1", "粗定心", "用包围盒中心或稳健 Kasa 估一个粗略圆心，只用于分角度区间，不追求精度。"),
        ("2", "极角分箱", "以 Δθ 把 0–360° 分成若干扇区；每个扇区收集落在其中的轮廓点。"),
        ("3", "取径向外缘分位", "每箱取径向距离的 90–95% 分位，而不是绝对最大值；点数太少的箱直接丢弃。"),
        ("4", "连续性与覆盖", "对 r(θ) 中值滤波，剔除明显小于邻域的箱；覆盖率 = 有效箱数 / 总箱数。"),
    ]
    x, y, w = 7.55, 1.50, 5.2
    for i, (num, head, body) in enumerate(steps):
        yy = y + i * 1.08
        circle = add_panel(slide, x, yy + 0.02, 0.34, 0.34, fill=NAVY, line=None,
                           shape=MSO_SHAPE.OVAL)
        shape_text(circle, num, size=9.5, color=WHITE, bold=True)
        add_text(slide, x + 0.48, yy, w - 0.48, 0.30,
                 [{"text": head, "size": 14, "bold": True, "color": NAVY}])
        add_text(slide, x + 0.48, yy + 0.32, w - 0.48, 0.68,
                 [{"text": body, "size": 12.2, "color": INK, "line_spacing": 1.08}])

    # 底部结论
    add_panel(slide, 0.55, 6.02, 12.2, 0.66, fill=PALE_RED,
              line=RGBColor(0xE6, 0xB8, 0xB8), line_w=0.9, radius=0.05)
    add_text(slide, 0.78, 6.10, 11.75, 0.50,
             [{"text": "这一步没有通用参数：分箱宽度、最小点数、分位值必须用真实胎侧点云标定。",
               "size": 13.2, "bold": True, "color": RED}])
    add_notes(slide, "这是全稿最关键的一页。圆拟合不难，难在喂给它的点是不是外缘。"
                     "极角分箱 + 径向高分位，是把轮毂、辐条和胎侧弧度排除掉的最小可行方法。")


# ---------------------------------------------------------------- 第 10 页：圆拟合
def slide_circle_fit(prs):
    slide = new_slide(prs)
    add_title(slide, "04　单轮拟合",
              "Kasa 给初值、RANSAC 剔外点、LM 收紧参数，三步把圆拟合做稳",
              10, "圆拟合：Kasa (1976)；RANSAC (Fischler & Bolles, 1981)；LM (Levenberg, 1944; Marquardt, 1963)")

    cards = [
        ("1", "Kasa 初值", "把圆方程线性化，闭式解出 (a, b, R)。",
         "u² + v² + A·u + B·v + C = 0",
         "a = −A/2，b = −B/2，R = √(a²+b²−C)"),
        ("2", "RANSAC 剔外点", "随机三点定圆，按内点重拟合。",
         "|√((u−a)²+(v−b)²) − R| < ε",
         "保留内点最多的圆，再用全部内点重拟合"),
        ("3", "LM 收紧", "最小化径向残差，精修三个参数。",
         "min Σ (√((u−a)²+(v−b)²) − R)²",
         "首版 Eigen 手写；后期可直接接 Ceres"),
    ]
    w, gap, x0, y, h = 3.95, 0.20, 0.54, 1.55, 2.55
    for i, (num, head, desc, formula, note) in enumerate(cards):
        x = x0 + i * (w + gap)
        add_panel(slide, x, y, w, h, fill=WHITE, line=BORDER, line_w=1.0, radius=0.05)
        circle = add_panel(slide, x + 0.17, y + 0.15, 0.34, 0.34, fill=NAVY,
                           line=None, shape=MSO_SHAPE.OVAL)
        shape_text(circle, num, size=10, color=WHITE, bold=True)
        add_text(slide, x + 0.60, y + 0.15, w - 0.72, 0.32,
                 [{"text": head, "size": 16, "bold": True, "color": NAVY}])
        add_text(slide, x + 0.17, y + 0.62, w - 0.34, 0.52,
                 [{"text": desc, "size": 13.5, "color": INK}])
        add_panel(slide, x + 0.17, y + 1.22, w - 0.34, 0.62, fill=LIGHT,
                  line=None, radius=0.04)
        add_text(slide, x + 0.28, y + 1.28, w - 0.54, 0.50,
                 [{"text": formula, "size": 12.2, "bold": True, "color": NAVY,
                   "align": PP_ALIGN.CENTER, "line_spacing": 1.0}],
                 align=PP_ALIGN.CENTER, anchor=MSO_ANCHOR.MIDDLE)
        add_text(slide, x + 0.17, y + 1.96, w - 0.34, 0.46,
                 [{"text": note, "size": 11.5, "color": GREY, "line_spacing": 1.08}])

    # 左下：方程与还原
    add_panel(slide, 0.55, 4.38, 6.20, 1.55, fill=LIGHT, line=None, radius=0.05)
    add_text(slide, 0.76, 4.48, 5.8, 0.28,
             [{"text": "二维圆方程与三维还原", "size": 13, "bold": True, "color": NAVY}])
    add_text(slide, 0.76, 4.80, 5.8, 1.02,
             [{"text": "(u−a)² + (v−b)² = R²　　→　　u²+v²+A·u+B·v+C = 0",
               "size": 13.5, "color": INK, "space_after": 4},
              {"text": "C = P0 + a·e1 + b·e2　（a, b 为二维轮心）", "size": 13.5,
               "color": NAVY, "bold": True}])

    # 右下：质量门限
    add_panel(slide, 6.95, 4.38, 5.78, 1.38, fill=WHITE, line=BORDER, line_w=1.0, radius=0.05)
    add_text(slide, 7.15, 4.48, 5.4, 0.28,
             [{"text": "质量门限（建议）", "size": 13, "bold": True, "color": NAVY}])
    chips = ["内点率", "残差 RMS", "角度覆盖", "半径先验"]
    cx, cy, cw, ch, cgap = 7.15, 4.86, 1.28, 0.44, 0.08
    for i, text in enumerate(chips):
        add_chip(slide, cx + i * (cw + cgap), cy, cw, ch, text,
                 fill=LIGHT, line=BLUE, size=10.5)
    add_text(slide, 7.15, 5.42, 5.4, 0.26,
             [{"text": "四项全过，才进入双轮验证。", "size": 11.5, "color": GREY}])
    add_notes(slide, "三步的分工要讲清楚：Kasa 只负责给初值，RANSAC 负责把混进来的外点剔掉，"
                     "LM 只在最后收紧。不要一上来就非线性优化。")


# ---------------------------------------------------------------- 第 11 页：双轮验证
def slide_dual_validate(prs):
    slide = new_slide(prs)
    add_title(slide, "05　双轮验证",
              "双轮验证用轮距、半径、高度、法向四个约束，把误识别挡在输出之前",
              11, "四个约束的阈值均为首版建议值；高度必须在地面局部坐标系中比较")

    # 左侧：俯视配对示意
    add_panel(slide, 0.55, 1.55, 6.0, 3.48, fill=WHITE, line=BORDER, line_w=0.8, radius=0.04)
    add_text(slide, 0.78, 1.66, 5.5, 0.26,
             [{"text": "俯视：左右轮心、轮距与车轴方向", "size": 11.5, "color": MUTED}])
    for cx, color, label in ((2.35, BLUE, "C_L"), (5.55, RED, "C_R")):
        tire = add_panel(slide, cx - 0.36, 2.55, 0.72, 1.35, fill=RGBColor(0xE6, 0xE6, 0xE6),
                         line=color, line_w=1.4, radius=0.18)
        shape_text(tire, "", size=8)
        add_dot(slide, cx, 3.22, d=0.12, color=color)
        add_text(slide, cx - 0.35, 3.98, 0.70, 0.26,
                 [{"text": label, "size": 11.5, "bold": True, "color": color,
                   "align": PP_ALIGN.CENTER}], align=PP_ALIGN.CENTER)
    add_line(slide, 2.35, 3.22, 5.55, 3.22, color=NAVY, width=1.4, dash=MSO_LINE.DASH)
    add_dot(slide, 3.95, 3.22, d=0.14, color=NAVY)
    add_text(slide, 3.82, 3.40, 0.26, 0.22,
             [{"text": "M", "size": 9.5, "color": NAVY, "bold": True}])
    add_arrow(slide, 2.05, 3.22, 1.55, 3.22, color=BLUE, width=1.3)
    add_text(slide, 1.20, 2.92, 0.34, 0.42,
             [{"text": "n_L", "size": 10, "color": BLUE, "bold": True}])
    add_arrow(slide, 5.85, 3.22, 6.35, 3.22, color=RED, width=1.3)
    add_text(slide, 6.05, 2.92, 0.34, 0.42,
             [{"text": "n_R", "size": 10, "color": RED, "bold": True}])
    add_line(slide, 2.35, 4.42, 5.55, 4.42, color=GREY, width=0.9, head=True, tail=True)
    add_text(slide, 3.72, 4.10, 0.55, 0.24,
             [{"text": "T", "size": 11, "color": GREY, "bold": True,
               "align": PP_ALIGN.CENTER}], align=PP_ALIGN.CENTER)
    add_text(slide, 0.80, 4.65, 5.4, 0.24,
             [{"text": "n_L、n_R 为胎侧法向；比较前先统一符号。", "size": 9.5, "color": MUTED}])

    # 右侧：四个约束
    x, y, w = 6.80, 1.55, 5.94
    constraints = [
        ("①", "轮距", "T = ||C_L − C_R|| ∈ [T_min, T_max]", "车型参数或标定值"),
        ("②", "半径", "|R_L − R_R| ≤ ε_R", "同轴轮胎半径应一致"),
        ("③", "高度", "|z_L − z_R| ≤ ε_z", "地面局部系比较，避免坡度误判"),
        ("④", "法向", "n_L · n_R ≥ cos ε_n", "先统一符号，再比较方向"),
    ]
    for i, (num, head, formula, note) in enumerate(constraints):
        yy = y + i * 0.84
        add_text(slide, x, yy, 0.30, 0.30,
                 [{"text": num, "size": 12, "bold": True, "color": BLUE}])
        add_text(slide, x + 0.34, yy - 0.02, 1.00, 0.28,
                 [{"text": head, "size": 13, "bold": True, "color": NAVY}])
        add_text(slide, x + 1.35, yy - 0.04, 4.45, 0.30,
                 [{"text": formula, "size": 12.5, "color": NAVY}])
        add_text(slide, x + 1.35, yy + 0.28, 4.45, 0.24,
                 [{"text": note, "size": 10.5, "color": GREY}])

    # 底部：评分与输出
    add_panel(slide, 0.55, 5.22, 7.30, 1.42, fill=LIGHT, line=None, radius=0.05)
    add_text(slide, 0.78, 5.32, 6.85, 0.28,
             [{"text": "配对评分（权重为首版建议）", "size": 12.5, "bold": True, "color": NAVY}])
    add_text(slide, 0.78, 5.64, 6.85, 0.36,
             [{"text": "S_pair = 0.35·s_T + 0.25·s_R + 0.20·s_z + 0.20·s_n",
               "size": 13, "bold": True, "color": NAVY}])
    add_text(slide, 0.78, 6.04, 6.85, 0.42,
             [{"text": "硬约束全过 + S_pair 达阈值 → 放行；否则输出失败码。",
               "size": 11.5, "color": INK}])

    add_panel(slide, 8.05, 5.22, 4.68, 1.42, fill=WHITE, line=BORDER, line_w=1.0, radius=0.05)
    add_text(slide, 8.25, 5.32, 4.3, 0.28,
             [{"text": "输出", "size": 12.5, "bold": True, "color": BLUE}])
    add_text(slide, 8.25, 5.62, 4.3, 0.92,
             [{"text": "C_M = (C_L + C_R) / 2", "size": 12.5, "bold": True, "color": NAVY,
               "space_after": 3},
              {"text": "v = (C_R − C_L) / ||C_R − C_L||", "size": 12.5, "bold": True,
               "color": NAVY, "space_after": 3},
              {"text": "T，R_mean，confidence", "size": 11, "color": GREY}])
    add_notes(slide, "双轮验证不是再算一遍，而是用四个物理约束做一致性检查。"
                     "四个约束里，高度最容易出错，因为地面有坡度；所以强调地面局部系。")


# ---------------------------------------------------------------- 第 12 页：输出接口
def slide_interface(prs):
    slide = new_slide(prs)
    add_title(slide, "05　双轮验证",
              "输出不止轮心：双轮中点、车轴方向与置信度共同构成可判定的结果",
              12, "坐标系 agv_base；长度单位 m，角度单位 rad；每帧点云触发一次")

    add_code(slide, 0.55, 1.50, 6.35, 4.55, [
        "struct WheelObs {",
        "    Vector3d center;   // 轮心，agv_base",
        "    double   radius;   // 外半径",
        "    Vector3d normal;   // 胎侧法向",
        "    double   coverage; // 轮廓覆盖，[0,1]",
        "    double   inlier;   // 圆内点率，[0,1]",
        "    double   rms;      // 径向残差 RMS",
        "    double   conf;     // 单轮置信度，[0,1]",
        "};",
        "",
        "struct AxleObs {",
        "    Vector3d midpoint; // 双轮中点",
        "    Vector3d axis;     // C_R - C_L，单位向量",
        "    double   track;    // 轮距",
        "    double   radius_mean;",
        "    bool     valid;",
        "    int      fail_code;",
        "};",
    ], size=12.2, title="// 对上游只暴露观测，不暴露内部点云")

    rows = [
        ["字段", "用途"],
        ["center", "单轮轮心，夹爪对正"],
        ["midpoint / axis", "双轮中点与车轴方向"],
        ["coverage / inlier / rms", "质量证据，进置信度"],
        ["confidence", "放行或重试"],
        ["fail_code", "告诉上游为什么失败"],
    ]
    add_table(slide, rows, 7.10, 1.52, 5.62, [2.18, 3.44], row_h=0.62,
              header_size=12.5, body_size=11.8, aligns=[PP_ALIGN.LEFT, PP_ALIGN.LEFT])

    add_panel(slide, 0.55, 6.18, 12.2, 0.50, fill=PALE_RED,
              line=RGBColor(0xE6, 0xB8, 0xB8), line_w=0.8, radius=0.04)
    add_text(slide, 0.78, 6.24, 11.7, 0.38,
             [{"text": "失败码：NO_PLANE  /  LOW_COVERAGE  /  CIRCLE_BAD  /  PAIR_REJECT"
                       "　　—— 失败时输出原因，不输出猜测值。",
               "size": 11.5, "bold": True, "color": RED}])
    add_notes(slide, "工程接口尽量简单：上游只拿观测和失败码，不需要知道内部用了几个聚类、几个阈值。"
                     "这样算法迭代不会影响下游。")


# ---------------------------------------------------------------- 第 13 页：风险
def slide_risks(prs):
    slide = new_slide(prs)
    add_title(slide, "06　风险与验证",
              "真正的风险不在圆拟合，而在轮廓被遮挡、聚类被粘连、安装姿态漂移",
              13, "P0 必须在首版验证；P1/P2 可以在真实数据积累后逐步收紧")

    rows = [
        ["级别", "风险", "现象", "对策", "验证"],
        ["P0", "外缘被遮挡", "覆盖角不足、圆偏", "分箱覆盖门限 + 多帧累积", "真实胎侧标注"],
        ["P0", "胎侧与车身粘连", "平面内点率低", "RANSAC 预分割 + 法向/半径先验", "找粘连帧"],
        ["P1", "轮毂 / 胎侧弧度", "半径偏小", "只取径向外缘分位点", "与人工圆比"],
        ["P1", "黑色橡胶弱回波", "点稀疏、强度低", "强度筛选 + 近距离安装", "不同胎况"],
        ["P1", "固定 y0 失效", "左右串点", "首版限位姿；后续动态 y0", "偏航 / 横移扰动"],
        ["P2", "地面有坡度", "高度差误判", "地面局部坐标系比较", "坡道测试"],
    ]
    add_table(slide, rows, 0.55, 1.50, 12.2, [0.70, 2.60, 3.15, 3.60, 2.15],
              row_h=0.64, header_size=12.5, body_size=11.5,
              aligns=[PP_ALIGN.CENTER, PP_ALIGN.LEFT, PP_ALIGN.LEFT, PP_ALIGN.LEFT, PP_ALIGN.LEFT])

    add_panel(slide, 0.55, 6.02, 12.2, 0.62, fill=PALE_RED,
              line=RGBColor(0xE6, 0xB8, 0xB8), line_w=0.8, radius=0.04)
    add_text(slide, 0.78, 6.10, 11.7, 0.48,
             [{"text": "排序原则：先验证 P0，再谈精度；P0 不通过，后面的拟合优化没有意义。",
               "size": 12.5, "bold": True, "color": RED}])
    add_notes(slide, "风险页不要平均用力。P0 只有两个：轮廓遮挡和车身粘连。"
                     "这两个不解决，调 Kasa 或 LM 都是自欺欺人。")


# ---------------------------------------------------------------- 第 14 页：验证计划
def slide_validation(prs):
    slide = new_slide(prs)
    add_title(slide, "06　风险与验证",
              "按四级门槛推进验证：先数学、再真实点云、再单轮、最后双轮",
              14, "门槛为首版建议值，尚未实测；确认后写入验收表")

    gates = [
        ("G1", "数学闭环", "合成圆弧 + 带噪平面", "圆心 / 半径、法向误差",
         "无外点时 < 1 mm；10% 外点仍收敛"),
        ("G2", "真实点云离线", "单帧胎侧 + 人工外缘", "覆盖角、残差、半径",
         "覆盖 ≥ 180°；残差 ≤ 5 mm"),
        ("G3", "单轮在线", "同一轮胎重复 10 次", "轮心重复性、半径波动",
         "≤ 5 mm；≤ 3 mm"),
        ("G4", "双轮在线", "连续夹取", "通过率、误放行",
         "≥ 95%；≤ 1%"),
    ]
    w, gap, x0, y, h = 2.95, 0.15, 0.54, 1.55, 2.92
    for i, (tag, head, source, metric, gate) in enumerate(gates):
        x = x0 + i * (w + gap)
        add_panel(slide, x, y, w, h, fill=WHITE, line=BORDER, line_w=1.0, radius=0.05)
        add_text(slide, x + 0.16, y + 0.12, 0.55, 0.26,
                 [{"text": tag, "size": 11, "bold": True, "color": BLUE, "font": MONO}])
        add_text(slide, x + 0.16, y + 0.40, w - 0.32, 0.30,
                 [{"text": head, "size": 15.5, "bold": True, "color": NAVY}])
        add_text(slide, x + 0.16, y + 0.82, w - 0.32, 0.46,
                 [{"text": "输入：", "size": 10.5, "bold": True, "color": GREY,
                   "space_after": 0},
                  {"text": source, "size": 11.5, "color": INK}])
        add_text(slide, x + 0.16, y + 1.34, w - 0.32, 0.46,
                 [{"text": "指标：", "size": 10.5, "bold": True, "color": GREY,
                   "space_after": 0},
                  {"text": metric, "size": 11.5, "color": INK}])
        add_text(slide, x + 0.16, y + 1.86, w - 0.32, 0.68,
                 [{"text": "通过（建议）：", "size": 10.5, "bold": True, "color": RED,
                   "space_after": 0},
                  {"text": gate, "size": 11.5, "color": INK, "line_spacing": 1.04}])
        if i < 3:
            add_arrow(slide, x + w + 0.015, y + h / 2, x + w + gap - 0.015, y + h / 2,
                      color=BLUE, width=1.0)

    add_panel(slide, 0.55, 4.82, 12.2, 1.68, fill=LIGHT, line=None, radius=0.05)
    add_text(slide, 0.78, 4.94, 2.4, 0.34,
             [{"text": "先做 G2", "size": 18, "bold": True, "color": NAVY}])
    add_text(slide, 0.78, 5.32, 11.6, 1.05,
             [{"text": "借一辆车，采一个轮位的连续多帧，先看轮廓覆盖，不先调圆拟合。",
               "size": 16, "color": NAVY, "bold": True, "space_after": 5},
              {"text": "如果真实胎侧的外缘点根本连不成连续弧，G1 的合成数据再漂亮也不能说明方案成立。",
               "size": 13, "color": INK}])
    add_notes(slide, "验证顺序不能反：先用真实数据回答轮廓能不能提，再谈精度。"
                     "G2 是最便宜、信息量最大的一步。本周就可以做。")


# ---------------------------------------------------------------- 第 15 页：参考资料
def slide_references(prs):
    slide = new_slide(prs)
    add_title(slide, "参考资料", "所有方法均可追溯到原始文献与官方文档", 15,
              "本稿未使用外部图片；所有示意图为原生形状绘制")

    add_text(slide, 0.70, 1.55, 5.7, 0.30,
             [{"text": "方法", "size": 13, "bold": True, "color": BLUE}])
    refs = [
        "Fischler, M. A., & Bolles, R. C. (1981). Random sample consensus: "
        "A paradigm for model fitting with applications to image analysis and "
        "automated cartography. Communications of the ACM, 24(6), 381–395.",
        "Kåsa, I. (1976). A circle fitting procedure and its error analysis. "
        "IEEE Transactions on Instrumentation and Measurement, 25(1), 8–14.",
        "Levenberg, K. (1944). A method for the solution of certain non-linear "
        "problems in least squares. Quarterly of Applied Mathematics, 2(2), 164–168.",
        "Marquardt, D. W. (1963). An algorithm for least-squares estimation of "
        "nonlinear parameters. SIAM Journal on Applied Mathematics, 11(2), 431–441.",
        "Rusu, R. B., & Cousins, S. (2011). 3D is here: Point Cloud Library (PCL). "
        "IEEE International Conference on Robotics and Automation (ICRA).",
    ]
    paras = []
    for r in refs:
        paras.append({"text": r, "size": 11.8, "color": INK, "space_after": 9,
                      "line_spacing": 1.08})
    add_text(slide, 0.70, 1.92, 6.0, 4.4, paras)

    add_text(slide, 7.05, 1.55, 5.6, 0.30,
             [{"text": "工具文档", "size": 13, "bold": True, "color": BLUE}])
    tools = [
        ("PCL", "Point Cloud Library：PassThrough、VoxelGrid、SOR、SACSegmentation、"
                "EuclideanClusterExtraction。"),
        ("Eigen", "矩阵、特征值分解与最小二乘；PCA 法向精修与手写 LM。"),
        ("Ceres Solver", "后期圆拟合的非线性最小二乘实现，首版可不引入。"),
    ]
    yy = 1.95
    for name, desc in tools:
        add_text(slide, 7.05, yy, 5.5, 0.28,
                 [{"text": name, "size": 12.5, "bold": True, "color": NAVY}])
        add_text(slide, 7.05, yy + 0.30, 5.5, 0.62,
                 [{"text": desc, "size": 11.5, "color": GREY, "line_spacing": 1.08}])
        yy += 0.95

    add_panel(slide, 0.70, 5.95, 11.9, 0.62, fill=LIGHT, line=None, radius=0.04)
    add_text(slide, 0.90, 6.04, 11.5, 0.45,
             [{"text": "说明：本稿为算法设计稿，未做真实数据实验；文中阈值、精度均为建议门槛。",
               "size": 11.5, "color": NAVY}])
    add_notes(slide, "参考文献只列真正用到的算法和工具，不堆砌。"
                     "如果导师问 Kasa 的推导，翻到附录。")


# ---------------------------------------------------------------- 第 16 页：结论
def slide_conclusions(prs):
    slide = new_slide(prs)
    bg = slide.background
    bg.fill.solid()
    bg.fill.fore_color.rgb = DARK_BG

    add_text(slide, MARGIN, 0.28, 6.0, 0.30,
             [{"text": "07　结论", "size": 11, "bold": True,
               "color": RGBColor(0xA9, 0xC8, 0xE4)}])
    add_text(slide, 0.62, 0.72, 12.0, 1.25,
             [{"text": "首版路线已闭合，唯一待验证的是外缘轮廓能否稳定提取",
               "size": 27, "bold": True, "color": WHITE, "line_spacing": 1.05}])

    items = [
        ("01", "五阶段闭环", "选位与标定 → 预处理 → 左右分治 → 单轮拟合 → 双轮互验。"),
        ("02", "关键降维", "平面拟合把 3D 圆拟合变成 2D 的 (a, b, R)；Kasa、RANSAC、LM 分工明确。"),
        ("03", "关键风险", "不是圆拟合，而是外缘轮廓；需要真实胎侧点云先验证。"),
    ]
    y = 2.25
    for num, head, body in items:
        add_text(slide, 0.72, y, 0.55, 0.28,
                 [{"text": num, "size": 11, "bold": True, "color": RGBColor(0x9D, 0xC3, 0xE6),
                   "font": MONO}])
        add_text(slide, 1.30, y - 0.04, 6.55, 0.36,
                 [{"text": head, "size": 17, "bold": True, "color": WHITE}])
        add_text(slide, 1.30, y + 0.36, 6.55, 0.62,
                 [{"text": body, "size": 14.5, "color": RGBColor(0xD6, 0xE4, 0xF2),
                   "line_spacing": 1.12}])
        y += 1.10

    add_panel(slide, 8.55, 1.98, 4.10, 3.78, fill=DARK_PANEL,
              line=RGBColor(0x7F, 0xA8, 0xCB), line_w=1.0, radius=0.05)
    add_text(slide, 8.80, 2.12, 3.6, 0.32,
             [{"text": "请导师确认", "size": 13, "bold": True,
               "color": RGBColor(0xA9, 0xC8, 0xE4)}])
    asks = [
        ("首版是否接受固定 y0 + 受限位姿？", "决定固定 y0 是否还能作为前提。"),
        ("极角分箱取外缘，是否作为主方案？", "决定第 4 阶段是否按这条主线实现。"),
        ("覆盖角、重复性、通过率门槛如何定？", "决定验收表里写什么数字。"),
    ]
    yy = 2.56
    for i, (ask, note) in enumerate(asks):
        add_text(slide, 8.80, yy, 0.30, 0.28,
                 [{"text": f"{i + 1}", "size": 10.5, "bold": True,
                   "color": RGBColor(0x9D, 0xC3, 0xE6), "font": MONO}])
        add_text(slide, 9.12, yy - 0.02, 3.28, 0.32,
                 [{"text": ask, "size": 12.5, "color": WHITE, "line_spacing": 1.05}])
        add_text(slide, 9.12, yy + 0.34, 3.28, 0.26,
                 [{"text": note, "size": 9.5, "color": RGBColor(0xA9, 0xC8, 0xE4)}])
        yy += 1.02

    add_text(slide, 0.72, 5.95, 7.4, 0.52,
             [{"text": "下一步：采集首批真实胎侧点云，先做 G2 离线验证。",
               "size": 15, "bold": True, "color": WHITE}])
    add_text(slide, 0.72, 6.48, 10.5, 0.30,
             [{"text": "汇报人：＿＿＿　｜　2026-11-04　｜　算法设计稿，未实测",
               "size": 10.5, "color": RGBColor(0xA9, 0xC8, 0xE4)}])
    add_notes(slide, "收尾只留三句话和一个请求。不要用“谢谢”，把结论页留在屏幕上。"
                     "请导师确认三个边界：位姿范围、轮廓方案、验收门槛。")


# ---------------------------------------------------------------- 第 17 页：附录
def slide_appendix(prs):
    slide = new_slide(prs)
    add_title(slide, "附录", "Kasa 可线性求解，参数初值应按「先粗后细」顺序标定",
              17, "初值来自 PCL 常用量级，不是本车实测最优值")

    add_panel(slide, 0.55, 1.52, 6.05, 4.85, fill=LIGHT, line=None, radius=0.05)
    add_text(slide, 0.78, 1.64, 5.6, 0.30,
             [{"text": "Kasa 线性化（推导）", "size": 14, "bold": True, "color": NAVY}])
    lines = [
        ("圆方程", "(u − a)² + (v − b)² = R²"),
        ("展开", "u² + v² − 2au − 2bv + a² + b² − R² = 0"),
        ("令", "A = −2a，B = −2b，C = a² + b² − R²"),
        ("线性形式", "u² + v² + A·u + B·v + C = 0"),
        ("最小二乘", "[u  v  1] · [A  B  C]ᵀ = −(u² + v²)"),
        ("回代", "a = −A/2，b = −B/2，R = √(a² + b² − C)"),
    ]
    yy = 2.10
    for label, formula in lines:
        add_text(slide, 0.80, yy, 1.10, 0.26,
                 [{"text": label, "size": 10.5, "bold": True, "color": BLUE}])
        add_text(slide, 1.92, yy - 0.02, 4.45, 0.50,
                 [{"text": formula, "size": 12.5, "color": INK, "line_spacing": 1.05}])
        yy += 0.62
    add_text(slide, 0.80, 5.98, 5.5, 0.28,
             [{"text": "一次求解，不需要迭代；只负责给后续步骤一个初值。",
               "size": 10.5, "color": GREY}])

    rows = [
        ["阶段", "参数", "建议初值", "顺序"],
        ["ROI", "x/y/z 上下限", "按车型包络", "1"],
        ["Voxel", "体素边长", "0.01–0.02 m", "2"],
        ["SOR", "k / std", "20–50 / 1.0–2.0", "3"],
        ["Ground", "距离阈值", "0.01–0.02 m", "4"],
        ["Cluster", "容差", "0.03–0.05 m", "5"],
        ["Plane", "距离阈值", "0.005–0.01 m", "6"],
        ["Circle", "内点阈值", "0.005–0.01 m", "7"],
        ["Contour", "分箱 / 最小点", "5° / 10 点", "与真实点云"],
    ]
    add_table(slide, rows, 6.95, 1.55, 5.78, [1.10, 1.55, 2.03, 1.10],
              row_h=0.45, header_size=10.5, body_size=10.2,
              aligns=[PP_ALIGN.LEFT, PP_ALIGN.LEFT, PP_ALIGN.LEFT, PP_ALIGN.CENTER])
    add_notes(slide, "附录只放两个东西：Kasa 的推导和参数起点。"
                     "如果导师追问参数，先说明这些是起点，不是实测最优值。")


if __name__ == "__main__":
    prs = Presentation()
    prs.slide_width = Inches(SW)
    prs.slide_height = Inches(SH)
    slide_cover(prs)
    slide_conclusion_map(prs)
    slide_mounting(prs)
    slide_frames(prs)
    slide_preprocess(prs)
    slide_split(prs)
    slide_candidate_plane(prs)
    slide_projection(prs)
    slide_contour(prs)
    slide_circle_fit(prs)
    slide_dual_validate(prs)
    slide_interface(prs)
    slide_risks(prs)
    slide_validation(prs)
    slide_references(prs)
    slide_conclusions(prs)
    slide_appendix(prs)
    prs.save(OUT)
    print(f"slides={len(prs.slides)}")
    print(f"saved: {OUT}")
