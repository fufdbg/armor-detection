#!/usr/bin/env python3
"""Render a one-page overview of the detection pipeline (1600x1000 PNG).

This is the same kind of programmatic rendering used for the teaching video:
OpenCV draws the detection stages on the real frame, PIL composes the layout
with a Chinese font. No generative image model is involved.
"""
import json
import os

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FONT_REG = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
FONT_BOLD = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'
FONT_INDEX = 2  # Noto Sans CJK SC

BG = (11, 16, 32)
CARD = (20, 27, 48)
BORDER = (38, 49, 77)
TEXT = (233, 238, 248)
MUTED = (148, 160, 184)
RED = (255, 84, 100)
BLUE = (74, 148, 255)
GREEN = (62, 205, 145)
YELLOW = (255, 202, 72)


def font(size, bold=False):
    return ImageFont.truetype(FONT_BOLD if bold else FONT_REG, size, index=FONT_INDEX)


def overlay_poly(img, pts, color, alpha):
    overlay = img.copy()
    cv2.fillPoly(overlay, [np.int32(pts)], color, cv2.LINE_AA)
    cv2.addWeighted(overlay, alpha, img, 1 - alpha, 0, img)


def bar_box(bar):
    rect = ((bar['cx'], bar['cy']), (bar['w'], bar['l']), bar['angle'])
    return np.int32(cv2.boxPoints(rect))


def stage_images():
    img = cv2.imread(os.path.join(ROOT, 'assets/offline_frame.jpg'))
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    _, mask = cv2.threshold(gray, 150, 255, cv2.THRESH_BINARY)

    bars = [
        dict(cx=291.5, cy=139.0, l=24, w=5, angle=0, color='R', true=True),
        dict(cx=353.5, cy=140.0, l=24, w=5, angle=0, color='R', true=True),
        dict(cx=596.5, cy=101.5, l=11, w=5, angle=0, color='B', true=True),
        dict(cx=622.0, cy=101.5, l=11, w=4, angle=0, color='B', true=True),
        dict(cx=443.6, cy=150.6, l=21.8, w=2.6, angle=12.5, color='R', true=False),
        dict(cx=648.0, cy=98.0, l=8.2, w=2.75, angle=11.3, color='B', true=False),
        dict(cx=612.8, cy=99.1, l=6.7, w=2.04, angle=21.8, color='B', true=False),
    ]

    # 1. original
    s1 = img.copy()

    # 2. threshold mask
    s2 = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
    s2 = cv2.addWeighted(s2, 0.55, np.full_like(img, (28, 20, 12)), 0.45, 0)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cv2.drawContours(s2, contours, -1, (90, 230, 160), 1, cv2.LINE_AA)
    for c in contours:
        x, y, w, h = cv2.boundingRect(c)
        if w * h >= 6:
            cv2.rectangle(s2, (x, y), (x + w, y + h), (120, 255, 190), 1)
    cv2.putText(s2, '40 contours', (16, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                (120, 255, 200), 2, cv2.LINE_AA)

    # 3. single bars
    s3 = img.copy()
    for bar in bars:
        pts = bar_box(bar)
        col = GREEN if bar['true'] else YELLOW
        cv2.polylines(s3, [pts], True, col, 2, cv2.LINE_AA)
    cv2.putText(s3, '7 bars (4 true, 3 false)', (16, 30), cv2.FONT_HERSHEY_SIMPLEX,
                0.7, (140, 255, 190), 2, cv2.LINE_AA)

    # 4. geometry pairing
    s4 = (img.astype(np.float32) * 0.55).astype(np.uint8)
    pairs = [
        ((291.5, 139.0), (353.5, 140.0), '2.48', (0, -12), RED),
        ((596.5, 101.5), (622.0, 101.5), '2.32', (-16, -14), BLUE),
        ((622.0, 101.5), (648.0, 98.0), '2.70', (-2, 26), YELLOW),
    ]
    for a, b, label, off, col in pairs:
        cv2.line(s4, (int(a[0]), int(a[1])), (int(b[0]), int(b[1])), col, 2, cv2.LINE_AA)
        cv2.putText(s4, label,
                    (int((a[0] + b[0]) / 2) + off[0], int((a[1] + b[1]) / 2) + off[1]),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2, cv2.LINE_AA)
    cv2.putText(s4, '3 pairs', (16, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (220, 220, 120),
                2, cv2.LINE_AA)

    # 5. number evidence
    s5 = img.copy()
    quads = [
        ([(291.5, 126.4), (353.5, 127.2), (353.5, 152.4), (291.5, 151.3)], '75%', RED),
        ([(596.5, 96.0), (622.0, 96.0), (622.0, 107.0), (596.5, 107.0)], '42%', BLUE),
        ([(622.0, 97.5), (648.0, 94.0), (648.0, 102.0), (622.0, 105.5)], None, YELLOW),
    ]
    for quad, label, col in quads:
        q = np.array(quad)
        lt, rt, rb, lb = q
        strip = np.array([lt + (rt - lt) * 0.30, lt + (rt - lt) * 0.70,
                          lb + (rb - lb) * 0.70, lb + (rb - lb) * 0.30])
        overlay_poly(s5, strip, (int(col[0] * 0.6), int(col[1] * 0.6), int(col[2] * 0.6)), 0.65)
        cv2.polylines(s5, [np.int32(strip)], True, col, 1, cv2.LINE_AA)
        cv2.putText(s5, label, (int(strip[:, 0].mean()) - 18, int(strip[:, 1].mean()) + 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
    cv2.putText(s5, 'number evidence', (16, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                (230, 210, 255), 2, cv2.LINE_AA)

    # 6. final keypoints
    s6 = cv2.imread(os.path.join(ROOT, 'docs/result_offline.png'))
    if s6 is None:
        s6 = img.copy()

    return [s1, s2, s3, s4, s5, s6]


def main():
    stages = stage_images()
    W, H = 1600, 1000
    canvas = Image.new('RGB', (W, H), BG)
    draw = ImageDraw.Draw(canvas)

    for x in range(0, W, 40):
        draw.line([(x, 0), (x, H)], fill=(14, 20, 38))
    for y in range(0, H, 40):
        draw.line([(0, y), (W, y)], fill=(14, 20, 38))

    draw.text((70, 52), '实时装甲板识别：一条检测流程的六个阶段', font=font(46, True), fill=TEXT)
    draw.text((72, 118), '第三讲（下）作业 · 720×432 离线帧 · 近处红「4」 / 远处蓝「2」',
              font=font(23), fill=MUTED)

    labels = [
        ('① 原图', '720×432，背景平均灰度 24'),
        ('② 灰度阈值 150', '外轮廓 40 个（含数字与干扰灯光）'),
        ('③ 单灯条筛选', '长宽比 / 倾角 / 颜色 → 7 根'),
        ('④ 几何配对', '3 对，其中蓝灯条那对是假对'),
        ('⑤ 数字证据', '假对中间几乎无亮像素（0.8%）'),
        ('⑥ 关键点 0–3', '每根灯条上下端点 + 亚像素细化'),
    ]

    cw, ch, gx, gy = 460, 340, 40, 24
    x0 = (W - (3 * cw + 2 * gx)) // 2
    y0 = 170
    for i, (stage, (title, sub)) in enumerate(zip(stages, labels)):
        col, row = i % 3, i // 3
        x = x0 + col * (cw + gx)
        y = y0 + row * (ch + gy)
        draw.rounded_rectangle([x, y, x + cw, y + ch], radius=18, fill=CARD,
                               outline=BORDER, width=2)
        thumb = cv2.cvtColor(cv2.resize(stage, (440, 264), interpolation=cv2.INTER_AREA),
                             cv2.COLOR_BGR2RGB)
        canvas.paste(Image.fromarray(thumb), (x + 10, y + 10))
        draw.text((x + 14, y + 284), title, font=font(25, True), fill=TEXT)
        draw.text((x + 14, y + 314), sub, font=font(17), fill=MUTED)
        if col < 2:
            draw.text((x + cw + 8, y + 120), '→', font=font(34, True), fill=(70, 86, 120))

    draw.text((70, 900),
              '逐级通过：40 轮廓 → 7 灯条 → 3 配对 → 2 装甲板        '
              '单帧 0.44 ms · 端到端 21/21 检查 · 订阅 keep_last(1)',
              font=font(24), fill=(196, 208, 230))

    out = os.path.join(ROOT, 'docs/pipeline_overview.png')
    canvas.save(out)
    print('wrote', out, canvas.size)


if __name__ == '__main__':
    main()
