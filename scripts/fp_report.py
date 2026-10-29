#!/usr/bin/env python3
"""گزارش موقعیت false positive ها از frames.csv (خروجی evaluation_node).

استفاده:
    python3 fp_report.py <exp_dir>/frames.csv [--tol 0.5] [--top 10]

برای هر فریم، مارکرهای ثبت‌شده (marker0..2) که نزدیک موقعیت مورد انتظار هدف
(expected_distance_m روی محور x) نیستند «extra» حساب می‌شوند. خروجی: خوشه‌بندی
ساده‌ی موقعیت‌های extra (شبکهٔ 0.5 m) تا ببینید FPها در چند نقطهٔ ثابت تکرار می‌شوند
(مثلاً مخروط/دیوار/بدنهٔ ربات) یا پراکنده‌اند (نویز). فقط ۳ مارکر اول هر فریم ثبت می‌شود.
"""
import argparse
import csv
import math
from collections import Counter


def f(v):
    try:
        x = float(v)
        return x if math.isfinite(x) else None
    except (TypeError, ValueError):
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('frames_csv')
    ap.add_argument('--tol', type=float, default=0.5, help='شعاع هدف [m]')
    ap.add_argument('--cell', type=float, default=0.5, help='اندازهٔ سلول خوشه‌بندی [m]')
    ap.add_argument('--top', type=int, default=10)
    a = ap.parse_args()

    n_frames = n_with_fp = n_extra = 0
    cells = Counter()
    for row in csv.DictReader(open(a.frames_csv, encoding='utf-8')):
        n_frames += 1
        exp = f(row.get('expected_distance_m'))
        frame_has_fp = False
        for i in range(3):
            x, y = f(row.get(f'marker{i}_x')), f(row.get(f'marker{i}_y'))
            if x is None or y is None:
                continue
            if exp is not None and math.hypot(x - exp, y) <= a.tol:
                continue  # مارکر هدف
            n_extra += 1
            frame_has_fp = True
            cells[(round(x / a.cell) * a.cell, round(y / a.cell) * a.cell)] += 1
        n_with_fp += frame_has_fp

    print(f'frames: {n_frames}   frames with extra markers: {n_with_fp}   extra markers: {n_extra}')
    print(f'top {a.top} positions (x, y) in base_link, count:')
    for (cx, cy), c in cells.most_common(a.top):
        print(f'  x={cx:6.2f}  y={cy:6.2f}   {c:4d} frames')
    print('توجه: اگر expected_distance_m خالی است (distance_m=-1) همهٔ مارکرها extra شمرده می‌شوند.')


if __name__ == '__main__':
    main()
