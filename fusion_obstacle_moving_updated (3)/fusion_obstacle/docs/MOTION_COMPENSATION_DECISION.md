# تصمیم نهایی: جبران حرکت و همگام‌سازی ساعت‌ها

**قاعدهٔ طلایی: motion_compensation و stamp_doctor هرگز همزمان فعال نباشند.**

## دو حالت معتبر

### حالت الف — stamp_doctor فعال (پیش‌فرض فعلی پکیج)

`stamp_doctor.py` stamp هر پیام را با زمان wall-clock رسیدن جایگزین می‌کند.
این یعنی عدم‌هم‌زمانی سنسورها در حرکت از بین می‌رود (همه تقریباً با هم
می‌رسند)، اما خودِ حرکت فیزیکی بین فریم‌ها (۵ cm در ۱۰ Hz با ۰٫۵ m/s)
جبران نمی‌شود — فقط برای سرعت پایین قابل‌قبول است.

```
motion_compensation: false
fixed_frame: "odom"
```

### حالت ب — stamp اصلی سنسورها معتبر است

اگر stampهای داخل bag واقعی‌اند (همان دامنهٔ `/clock`)، جبران حرکت واقعی:

```
motion_compensation: true
fixed_frame: "odom"
```

## چطور بفهمیم کدام حالت؟

```bash
ros2 topic echo /fix/airy1/points --once --field header.stamp
ros2 topic echo /clock --once
```

- اگر stamp ≈ زمان فعلی سیستم (wall-clock) → حالت الف.
- اگر stamp ≈ clock bag → حالت ب.

## اثر روی معیارها

| | حالت الف | حالت ب |
|---|---|---|
| خطای تطبیق در حرکت | کم (stamp تازه) | وابسته به کیفیت odom |
| risk اصلی | motion blur بین فریم‌ها | دریفت TF odom |
| توصیه برای ۰٫۵ m/s | قابل‌قبول | بهتر برای سرعت بالاتر |

**تصمیم فعلی: حالت الف** (چون fake_odom برای TF استفاده می‌شود و
`stamp_doctor` در لانچ اجرا می‌شود). اگر در آزمایش moving خطای فاصله
(range_err) بیشتر از ~۰٫۱۵ m شد، به حالت ب مهاجرت کن و odom واقعی ربات را
به `fixed_frame` بده.
