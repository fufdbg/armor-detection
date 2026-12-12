#!/usr/bin/env python3
"""Measure background / light-bar / number-sticker readings from real
recordings taken at different exposure settings.

The light-bar geometry is taken from the offline detector, so the same
measurement can be repeated on any recording:

  tools/measure_exposure.py \
      --binary install/armor_detector/lib/armor_detector/armor_detector_offline \
      --params src/armor_detector/config/camera.yaml \
      --item 1000:recordings/red_1000/frame0.png \
      --item 3000:recordings/red_3000/frame0.png \
      --item 5000:recordings/red_5000/frame0.png \
      --out docs/exposure_measured.csv

The frame used for measurements should contain at least one armor plate; if the
detector finds none, only the background mean is reported for that exposure.
"""
import argparse
import csv
import json
import os
import subprocess

import cv2
import numpy as np


def detector_boxes(binary, params, image_path, work_dir, tag):
    json_path = os.path.join(work_dir, f'measure_{tag}.json')
    subprocess.run([binary, '--input', image_path, '--params', params,
                    '--quiet', '--out-json', json_path], check=True)
    with open(json_path) as f:
        return json.load(f)


def band_polygon(p0, p1, width_px):
    """Thin quad around the segment p0-p1 (a light bar edge)."""
    d = np.array(p1) - np.array(p0)
    norm = np.linalg.norm(d)
    if norm < 1e-6:
        return None
    d /= norm
    n = np.array([-d[1], d[0]]) * (width_px / 2.0)
    p0 = np.array(p0) + d * 1.0
    p1 = np.array(p1) - d * 1.0
    return np.array([p0 + n, p1 + n, p1 - n, p0 - n], np.float32)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--binary', required=True)
    ap.add_argument('--params', required=True)
    ap.add_argument('--item', action='append', required=True,
                    help='LABEL:IMAGE_PATH, repeatable')
    ap.add_argument('--out', default='docs/exposure_measured.csv')
    ap.add_argument('--work-dir', default='/tmp/armor_exposure')
    args = ap.parse_args()
    os.makedirs(args.work_dir, exist_ok=True)
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)

    rows = []
    for item in args.item:
        label, path = item.split(':', 1)
        image = cv2.imread(path)
        if image is None:
            print(f'warning: cannot read {path}')
            continue
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        data = detector_boxes(args.binary, args.params, path, args.work_dir, label)
        row = {'label': label, 'image': path, 'n_armors': data['n'],
               'background_mean': round(float(gray.mean()), 2)}

        bar_mask = np.zeros(gray.shape, np.uint8)
        num_mask = np.zeros(gray.shape, np.uint8)
        for armor in data['armors']:
            q = armor['corners']
            for p0, p1 in ((q[0], q[3]), (q[1], q[2])):
                poly = band_polygon(p0, p1, 3.0)
                if poly is not None:
                    cv2.fillPoly(bar_mask, [poly.astype(np.int32)], 255)
            top = [np.array(q[0]) + (np.array(q[1]) - np.array(q[0])) * t
                   for t in (0.30, 0.70)]
            bottom = [np.array(q[3]) + (np.array(q[2]) - np.array(q[3])) * t
                      for t in (0.70, 0.30)]
            cv2.fillPoly(num_mask, [np.array(top + bottom, np.int32)], 255)
        if data['n']:
            bars = gray[bar_mask > 0]
            number = gray[num_mask > 0]
            row.update({
                'bar_median': round(float(np.median(bars)), 1),
                'bar_max': int(bars.max()),
                'number_mean': round(float(number.mean()), 1),
                'number_max': int(number.max()),
            })
        rows.append(row)

    if not rows:
        raise SystemExit('no readable inputs')
    fieldnames = []
    for row in rows:
        for key in row:
            if key not in fieldnames:
                fieldnames.append(key)
    with open(args.out, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames, restval='')
        writer.writeheader()
        writer.writerows(rows)
    for row in rows:
        print(row)
    print('wrote', args.out)


if __name__ == '__main__':
    main()
