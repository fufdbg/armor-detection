#!/usr/bin/env python3
"""Offline analysis used for the README design record.

Produces:
  docs/feature_distribution.png  target/background histograms (gray + chroma)
  docs/feature_stats.json        threshold counts for the segmentation table
  docs/exposure_sweep.png        synthetic exposure sweep readings
  docs/exposure_table.csv        background / bar / number readings per stop
  docs/boundary_results.json     distance / roll / exposure failure boundaries

The exposure sweep is a *linear scaling with clipping* of the provided offline
frame: no camera is available in this environment, so it demonstrates how the
readings and the detector react to exposure. tools/measure_exposure.py applies
the same measurement to real recordings at different exposure settings.
"""
import argparse
import csv
import json
import os
import subprocess

import cv2
import numpy as np

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

# Bar rectangles measured on the 720x432 offline frame (x, y, w, h).
RED_BARS = [(288, 126, 7, 26), (350, 127, 10, 26)]
BLUE_BARS = [(594, 96, 6, 12), (620, 96, 5, 12)]
PLATE_BOXES = [(272, 96, 374, 172), (582, 84, 638, 132)]
NUMBER_BOXES = [(304, 117, 39, 47), (601, 92, 26, 29)]


def run_detector(binary, params, image_path, tmpdir, tag):
    json_path = os.path.join(tmpdir, f'result_{tag}.json')
    cmd = [binary, '--input', image_path, '--params', params, '--quiet',
           '--out-json', json_path]
    subprocess.run(cmd, capture_output=True, text=True, check=True)
    with open(json_path) as f:
        data = json.load(f)
    return {
        'n': data['n'],
        'stats': data['stats'],
        'colors': [a['color'] for a in data['armors']],
        'armors': data['armors'],
    }


def mask_from_boxes(shape, boxes):
    mask = np.zeros(shape, np.uint8)
    for x, y, w, h in boxes:
        mask[y:y + h, x:x + w] = 255
    return mask


def feature_stats(image):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    b, g, r = cv2.split(image.astype(np.int16))
    chroma = r - b
    h, w = gray.shape
    plate = mask_from_boxes((h, w), PLATE_BOXES) > 0
    background = ~plate
    result = {}
    for name, bars, sign in (('red', RED_BARS, 1), ('blue', BLUE_BARS, -1)):
        bar_mask = mask_from_boxes((h, w), bars) > 0
        # Keep only luminous bar pixels: the rectangle corners include a bit of
        # dark background.
        target = bar_mask & (gray > 40)
        bg = background
        tg, bgv = gray[target].astype(np.float64), gray[bg].astype(np.float64)
        tc = chroma[target].astype(np.float64) * sign
        bc = chroma[bg].astype(np.float64) * sign
        row = {
            'target_pixels': int(target.sum()),
            'background_pixels': int(bg.sum()),
            'gray_target_median': float(np.median(tg)),
            'gray_background_median': float(np.median(bgv)),
            'chroma_target_median': float(np.median(tc)),
            'chroma_background_median': float(np.median(bc)),
            'threshold_table': [],
        }
        for th in (60, 100, 150, 200):
            row['threshold_table'].append({
                'feature': 'gray', 'threshold': th,
                'target_kept': int((tg > th).sum()),
                'target_fraction': round(float((tg > th).mean()), 4),
                'background_admitted': int((bgv > th).sum()),
            })
        for th in (40, 60, 100):
            row['threshold_table'].append({
                'feature': 'chroma', 'threshold': th,
                'target_kept': int((tc > th).sum()),
                'target_fraction': round(float((tc > th).mean()), 4),
                'background_admitted': int((bc > th).sum()),
            })
        result[name] = row
        result[name]['_target_gray'] = tg
        result[name]['_bg_gray'] = bgv
        result[name]['_target_chroma'] = tc
        result[name]['_bg_chroma'] = bc
    return result, gray, chroma


def plot_distribution(stats, out_path):
    fig, axes = plt.subplots(2, 2, figsize=(11, 7.5))
    bins = np.arange(0, 256, 8)
    for row, name in enumerate(('red', 'blue')):
        s = stats[name]
        axes[row, 0].hist(s['_bg_gray'], bins=bins, alpha=0.55, label='background',
                          color='gray', log=True)
        axes[row, 0].hist(s['_target_gray'], bins=bins, alpha=0.75,
                          label=f'{name} bar pixels', color='tab:red' if name == 'red'
                          else 'tab:blue', log=True)
        axes[row, 0].set_title(f'{name}: luma distribution')
        axes[row, 0].set_xlabel('gray value')
        axes[row, 0].set_ylabel('pixel count (log)')
        axes[row, 0].legend(loc='upper right', fontsize=8)
        axes[row, 0].grid(alpha=0.3)

        axes[row, 1].hist(s['_bg_chroma'], bins=bins, alpha=0.55, label='background',
                          color='gray', log=True)
        axes[row, 1].hist(s['_target_chroma'], bins=bins, alpha=0.75,
                          label=f'{name} bar pixels', color='tab:red' if name == 'red'
                          else 'tab:blue', log=True)
        feature = 'R - B' if name == 'red' else 'B - R'
        axes[row, 1].set_title(f'{name}: chroma {feature}')
        axes[row, 1].set_xlabel(f'{feature} (clipped at 0 for display)')
        axes[row, 1].set_ylabel('pixel count (log)')
        axes[row, 1].legend(loc='upper right', fontsize=8)
        axes[row, 1].grid(alpha=0.3)
    fig.suptitle('Offline frame 720x432: target light-bar pixels vs background',
                 fontsize=12)
    fig.tight_layout()
    fig.savefig(out_path, dpi=130)
    print('wrote', out_path)


def measure_readings(image):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    bar_mask = mask_from_boxes(gray.shape, RED_BARS + BLUE_BARS) > 0
    bar = gray[bar_mask]
    number = np.concatenate([gray[y:y + h, x:x + w].ravel()
                             for x, y, w, h in NUMBER_BOXES])
    return {
        'background_mean': round(float(gray.mean()), 2),
        'bar_median': round(float(np.median(bar)), 1),
        'bar_max': int(bar.max()),
        'number_mean': round(float(number.mean()), 1),
        'number_max': int(number.max()),
    }


def scaled(image, factor):
    return np.clip(image.astype(np.float32) * factor, 0, 255).astype(np.uint8)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--binary', required=True)
    ap.add_argument('--params', required=True)
    ap.add_argument('--image', required=True)
    ap.add_argument('--out-dir', default='docs')
    ap.add_argument('--work-dir', default='/tmp/armor_analysis')
    args = ap.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)
    os.makedirs(args.work_dir, exist_ok=True)

    image = cv2.imread(args.image)
    assert image is not None
    stats, _, _ = feature_stats(image)
    plot_distribution(stats, os.path.join(args.out_dir, 'feature_distribution.png'))

    table = {}
    for name in ('red', 'blue'):
        table[name] = {
            'target_pixels': stats[name]['target_pixels'],
            'gray_median': stats[name]['gray_target_median'],
            'chroma_median': stats[name]['chroma_target_median'],
            'threshold_table': stats[name]['threshold_table'],
        }
    with open(os.path.join(args.out_dir, 'feature_stats.json'), 'w') as f:
        json.dump(table, f, indent=2)

    # ---- synthetic exposure sweep -----------------------------------------
    rows = []
    fig, ax = plt.subplots(figsize=(7.5, 4.5))
    xs, bg, med, mx = [], [], [], []
    for factor in (0.2, 0.3, 0.4, 0.5, 0.7, 1.0, 1.3, 1.6, 2.0):
        scaled_image = scaled(image, factor)
        path = os.path.join(args.work_dir, f'exposure_{factor:.1f}.png')
        cv2.imwrite(path, scaled_image)
        readings = measure_readings(scaled_image)
        result = run_detector(args.binary, args.params, path, args.work_dir, f'exposure_{factor:.1f}')
        rows.append({'exposure_scale': factor, **readings,
                     'detections': result['n'], 'colors': '/'.join(result['colors']),
                     'stats': result['stats']})
        xs.append(factor)
        bg.append(readings['background_mean'])
        med.append(readings['bar_median'])
        mx.append(readings['bar_max'])
    with open(os.path.join(args.out_dir, 'exposure_table.csv'), 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    ax.plot(xs, med, 'o-', label='bar median')
    ax.plot(xs, mx, 's--', label='bar max')
    ax.plot(xs, bg, '^-', label='background mean')
    ax.axhline(150, color='k', ls=':', label='gray_threshold = 150')
    ax.set_xlabel('synthetic exposure scale (x nominal)')
    ax.set_ylabel('gray value')
    ax.set_title('Offline frame exposure sweep (linear scaling with clipping)')
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(args.out_dir, 'exposure_sweep.png'), dpi=130)
    print('wrote', os.path.join(args.out_dir, 'exposure_sweep.png'))

    # ---- boundary experiments ----------------------------------------------
    boundary = []
    h, w = image.shape[:2]
    for scale in (0.9, 0.8, 0.7, 0.6, 0.55, 0.5, 0.45, 0.4):
        resized = cv2.resize(image, (int(w * scale), int(h * scale)),
                              interpolation=cv2.INTER_AREA)
        path = os.path.join(args.work_dir, f'scale_{scale:.2f}.png')
        cv2.imwrite(path, resized)
        result = run_detector(args.binary, args.params, path, args.work_dir, f'scale_{scale:.2f}')
        # same distance law: pixel length scales with 1/Z
        boundary.append({'kind': 'distance', 'scale': scale,
                         'implied_distance_factor': round(1.0 / scale, 2),
                         'n': result['n'], 'colors': result['colors'],
                         'stats': result['stats']})

    for angle in (0, 10, 20, 25, 30, 35, 40, 45, 60):
        m = cv2.getRotationMatrix2D((w / 2, h / 2), angle, 1.0)
        rotated = cv2.warpAffine(image, m, (w, h), flags=cv2.INTER_LINEAR,
                                 borderMode=cv2.BORDER_REFLECT_101)
        path = os.path.join(args.work_dir, f'roll_{angle}.png')
        cv2.imwrite(path, rotated)
        result = run_detector(args.binary, args.params, path, args.work_dir, f'roll_{angle}')
        boundary.append({'kind': 'roll', 'angle_deg': angle, 'n': result['n'],
                         'colors': result['colors'], 'stats': result['stats']})

    with open(os.path.join(args.out_dir, 'boundary_results.json'), 'w') as f:
        json.dump(boundary, f, indent=2)

    print(json.dumps({'feature': table, 'exposure': rows, 'boundary': boundary},
                     indent=2)[:4000])


if __name__ == '__main__':
    main()
