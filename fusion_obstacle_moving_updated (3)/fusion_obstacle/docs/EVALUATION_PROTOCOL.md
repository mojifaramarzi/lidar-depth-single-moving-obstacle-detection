# پروتکل ارزیابی Detection Rate و False Positive

این سند پاسخ مستقیم به خواستهٔ سوپروایزر است: **تعریف دقیق ROI**، **معیار
تشخیص** و **معیار FP** — قبل از هر گزارش نتیجه باید این پروتکل در گزارش
بازتولید شود.

## ۱. تعریف ROI

ROI یک منطقهٔ چهاربُعدی در فریم `base_link` است (پارامترهای `evaluation_node`):

| پارامتر | پیش‌فرض | توضیح |
|---|---|---|
| `roi_min_range` / `roi_max_range` | 0.30 / 12.0 m | شعاع از مبدأ ربات. `max` باید با `max_range` نود فیوژن برابر باشد |
| `roi_min_angle_deg` / `roi_max_angle_deg` | ±180° | سمت؛ ۰° = محور +x (جلو)، مثبت = چپ/CCW |
| `roi_min_z` / `roi_max_z` | −0.50 / 2.00 m | ارتفاع از کف ربات |

**قاعده:** هر مارکر (جعبهٔ تشخیص) خارج از ROI نه «تشخیص» حساب می‌شود نه
«FP» — کاملاً نادیده گرفته می‌شود. دلیل: تشخیص‌های خارج ROI خارج کنترل
الگوریتم‌اند (کانفیگ `max_range` آن‌ها را تعیین می‌کند).

## ۲. معیار «Detected»

صحنه با **لیست اهداف مورد انتظار** توصیف می‌شود:

- هدف ۰: `(expected_angle_deg, distance_m)` — در approach: `(angle, d0 − v·t)`.
- اهداف اضافه: آرایه‌های `extra_target_angles_deg` + `extra_target_distances_m`
  (برای آزمایش چندجسمی — همهٔ اجسام + رمپ همزمان).

یک مارکر داخل ROI «تشخیصِ هدف» است اگر:

1. فاصلهٔ افقی (XY) مرکز مارکر از موقعیت مورد انتظار هدف ≤ `match_tolerance_m`
   (پیش‌فرض ۰٫۵ m) باشد، و
2. اختلاف ارتفاع مارکر از `expected_target_z_m` (پیش‌فرض ۰٫۳۰ m) حداکثر
   `match_max_dz_m` (پیش‌فرض ۰٫۶ m) باشد. **چرا گیت z جداگانه؟** چون
   `pose.position.z` مارکر، مرکز جعبهٔ OBB است (≈ نیم‌ارتفاع جسم) و نه کف؛
   تطبیق سه‌بُعدی خالص با z هدف=۰ عملاً هیچ‌وقت match نمی‌دهد.
3. نزدیک‌ترین کاندید به آن هدف باشد (هر کاندید حداکثر به یک هدف نسبت می‌گیرد).

**مدل توقف (approach):** اگر ربات در فاصلهٔ معلومی از مانع می‌ایستد ولی odom
فیک/TF ادامه می‌دهد، `expected_stop_distance_m` را برابر فاصلهٔ توقف بگذار
(مثلاً ۰٫۹۵ m) تا `expected(t)` پس از توقف روی همان مقدار بماند.

**تأیید زمانی:** به‌خاطر `min_track_hits=2` در نود پردازش، ۱ فریم اول هر
جسم ممکن است مارکر ندهد. هدف در فریم جاری «تشخیص‌یافته» گزارش می‌شود اگر در
همین فریم یا `confirmation_frames−1` فریم اخیر حداقل یک match داشته باشد
(پیش‌فرض `confirmation_frames=2`). **Detection Rate** سپس:

```
detection_rate = frames_with_any_confirmed_target / frames_evaluable
```

فریم‌هایی که مانع به ربات رسیده (`expected < 0.1 m`) از مخرج حذف می‌شوند.

## ۳. معیار «False Positive»

هر مارکر داخل ROI که به **هیچ** هدفی match نشود = یک FP.

```
fp_rate = frames_with_>=1_FP / total_frames
```

## ۴. Raw false-positive points (قبل از خوشه‌بندی)

ستون جدید `raw_fp_points` در `frames.csv` و `results_table.csv`: تعداد نقاط
تاپیک `/obstacle_cloud` (خروجی segmentation، **قبل** از خوشه‌بندی و فیلترهای
ابعادی) که داخل ROI هستند. تفسیر:

- `raw_fp_points` زیاد + FP مارکری کم ← فیلترهای پایین‌دست (چگالی/خوشه/
  ابعاد) سنگینی می‌کنند؛ برای سرکوب FP در منبع (segmentation) تلاش کن.
- `raw_fp_points` زیاد + FP مارکری زیاد ← segmentation خود مشکل دارد؛
  ابر نقطه‌ای را در RViz ببین (دستور سوپروایزر: *look at the resulting
  point cloud*).

## ۵. خروجی‌های استاندارد

- `frames.csv`: `..., raw_fp_points, n_detections, n_in_roi, n_matched, n_fp, ...`
- `summary.txt`: بخش‌های `[ROI definition]`, `[Detection / FP metrics]`
- `results_table.csv`: ستون‌های `raw_fp_points_mean`, `det_rate_percent`,
  `fp_rate_percent`, `total_fp_markers`

## ۷. اعتبارسنجی depth-confirm در حرکت (FP پایین‌تر از انتظارِ Detection)

اگر در سناریوی moving **Detection Rate افت کرد** ولی `raw_fp_points` تقریباً
ثابت ماند، علت محتمل حذف خوشه‌های `Camera-only` توسط
`fusion.confirm_depth_with_lidar` است (عدم‌هم‌زمانی stamp دوربین در حرکت).
مراحل:

1. `fusion.confirm_depth_with_lidar: false` → اجرای آزمایش.
2. اگر Detection Rate برگشت ← علت confirm است.
3. `fusion.depth_confirm_radius_xy` را با گام ۰٫۰۵ از ۰٫۴۵ بالا ببر (تا ۰٫۶)
   تا matchهای لیداری پیدا شوند؛ FP را همزمان چک کن.
4. اگر با ۰٫۶ هم درست نشد، `depth_stamp_shift_ms` را کالیبره کن
   (cross-correlation لیدار/دوربین روی مانع ثابت).

## ۸. چک‌لیست قبل از اجرای هر آزمایش

- [ ] ROI در launch با `max_range` فیوژن سازگار است
- [ ] لیست اهداف کامل است (همهٔ اجسام؛ رمپ فقط اگر تست رمپ موفق بود)
- [ ] `confirmation_frames` ≥ `min_track_hits` پردازش
- [ ] `motion_compensation` مطابق docs/MOTION_COMPENSATION_DECISION.md
- [ ] پارامترها برای همهٔ آزمایش‌ها **یکسان‌اند** (یک کانفیگ، نه per-experiment)
