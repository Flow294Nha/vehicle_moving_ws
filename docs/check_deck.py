# -*- coding: utf-8 -*-
"""结构校验：页数、标题、越界与文本溢出（估算）。

用法：python docs/check_deck.py <pptx>
"""
from __future__ import annotations

import math
import sys

from pptx import Presentation
from pptx.util import Emu

EMU_PER_IN = 914400


def estimate_lines(text: str, box_w_in: float, size_pt: float) -> int:
    """按中文全角宽度估算行数（英文按 0.55 折算）。"""
    if not text.strip():
        return 0
    # 微软雅黑中文约等于 1.0 em，英文约 0.55 em
    width_em = sum(1.0 if ord(ch) > 0x2E80 else 0.55 for ch in text)
    cpl = max(1.0, (box_w_in * 72.0) / size_pt)
    return max(1, math.ceil(width_em / cpl))


def main(path: str) -> int:
    prs = Presentation(path)
    print(f"file: {path}")
    print(f"slides: {len(prs.slides)}")
    print(f"size: {prs.slide_width / EMU_PER_IN:.3f} x {prs.slide_height / EMU_PER_IN:.3f} in")
    problems = []
    for idx, slide in enumerate(prs.slides, 1):
        title = ""
        for shape in slide.shapes:
            if shape.has_text_frame and shape.text_frame.text.strip():
                title = shape.text_frame.text.strip().split("\n")[0]
                break
        notes = ""
        if slide.has_notes_slide:
            notes = slide.notes_slide.notes_text_frame.text.strip()
        print(f"[{idx:02d}] shapes={len(slide.shapes):2d} notes={'y' if notes else 'n'} | {title}")

        for shape in slide.shapes:
            left = shape.left or 0
            top = shape.top or 0
            width = shape.width or 0
            height = shape.height or 0
            if left < 0 or top < 0 or left + width > prs.slide_width + 10000 or \
                    top + height > prs.slide_height + 10000:
                problems.append(f"slide {idx}: shape out of bounds {shape.name}")
            if not shape.has_text_frame:
                continue
            tf = shape.text_frame
            box_w = width / EMU_PER_IN - 0.12
            lines = 0
            for para in tf.paragraphs:
                size = 18.0
                for run in para.runs:
                    if run.font.size is not None:
                        size = run.font.size.pt
                        break
                lines += estimate_lines(para.text, box_w, size)
            need = lines * 1.30 * (size / 72.0) + 0.06
            if need > height / EMU_PER_IN + 0.06:
                problems.append(
                    f"slide {idx}: possible overflow {shape.name} "
                    f"need≈{need:.2f}in box={height / EMU_PER_IN:.2f}in :: {tf.text[:28]!r}")
    print()
    if problems:
        print("WARN")
        for p in problems:
            print("  -", p)
        return 1
    print("OK: no structural warnings")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else "docs/2026-10-27_lidar-docking-review.pptx"))
