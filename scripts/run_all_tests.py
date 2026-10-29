#!/usr/bin/env python3
"""اجرای خودکار همهٔ تست‌ها (case × algorithm) + بررسی تنظیمات + جدول نتایج.

نمونه:
  python3 run_all_tests.py                         # همهٔ case ها × csf,gem,gpf
  python3 run_all_tests.py --cases wood0 --algos csf gem gpf
  python3 run_all_tests.py --cases wood0 --algos csf --low-band 0.08 0.10 0.12
  python3 run_all_tests.py --t0 wood0=209.5 wood90=...   # t0 در دامنهٔ زمانی bag پخش‌شده
  python3 run_all_tests.py --parse ~/experiment_results/EXP_wood0_CSF_001   # فقط خواندن یک نتیجه

پیش‌نیاز: ترمینال با source ~/ros2_ws/install/setup.bash؛ all_sensors_tf و stamp_doctor در حال اجرا
(یا --start-infra تا خود اسکریپت اجرایشان کند).
"""
import argparse, csv, importlib.util, json, os, re, signal, subprocess, sys, time

WS = os.path.expanduser('~/ros2_ws')
SRC_LAUNCH = f'{WS}/src/fusion_obstacle/launch/moving_case.launch.py'
INST_LAUNCH = f'{WS}/install/fusion_obstacle/share/fusion_obstacle/launch/moving_case.launch.py'
SRC_YAML = f'{WS}/src/fusion_obstacle/config/obstacle_detection_moving.yaml'
INST_YAML = f'{WS}/install/fusion_obstacle/share/fusion_obstacle/config/obstacle_detection_moving.yaml'
OUT = os.path.expanduser('~/experiment_results')
TOPICS = ['/airy1/points', '/airy2/points', '/camera/camera/depth/color/points']
FIX = ['/fix/airy1/points', '/fix/airy2/points', '/fix/camera/camera/depth/color/points']
T0_CACHE = os.path.join(OUT, 't0_cache.json')


def sh(cmd, **kw):
    return subprocess.run(cmd, shell=True, capture_output=True, text=True, **kw).stdout


def load_cases():
    spec = importlib.util.spec_from_file_location('mc', SRC_LAUNCH)
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
    return m.CASES, m.BAG_DIR


# ── ۱) بررسی تنظیمات ─────────────────────────────────────────────────────
def preflight(cases, bag_dir, selected, start_infra):
    ok = True
    for a, b in ((SRC_LAUNCH, INST_LAUNCH), (SRC_YAML, INST_YAML)):
        if not os.path.exists(b) or open(a).read() != open(b).read():
            print(f'✗ نسخهٔ install با src فرق دارد/نیست: {os.path.basename(a)}  → cp آن را به install کپی کن'); ok = False
    for k in selected:
        if not os.path.isdir(bag_dir + cases[k]['bag']):
            print(f'✗ bag پیدا نشد: {bag_dir + cases[k]["bag"]}'); ok = False
    if any(x in selected for x in ('abzar90', 'danger')):
        print('⚠ مقادیر ارزیابی abzar90/danger در جدول «فرض‌شده» است (به ⚠ داخل launch نگاه کن)')
    if not all(t in sh('ros2 topic list') for t in FIX):
        if start_infra:
            print('… اجرای all_sensors_tf و stamp_doctor')
            subprocess.Popen('ros2 launch fusion_obstacle all_sensors_tf.launch_after.py', shell=True, preexec_fn=os.setsid,
                             stdout=open('/tmp/infra_tf.log', 'w'), stderr=subprocess.STDOUT)
            subprocess.Popen(f'python3 {WS}/stamp_doctor.py {" ".join(TOPICS)} --ros-args -p use_sim_time:=true', shell=True,
                             preexec_fn=os.setsid, stdout=open('/tmp/infra_stamp.log', 'w'), stderr=subprocess.STDOUT)
            time.sleep(8)
        else:
            print('✗ تاپیک‌های /fix/... نیست: all_sensors_tf و stamp_doctor را اجرا کن (یا --start-infra)'); ok = False
    return ok


def settings_line(c, algo, lb):
    f, e = c['flt'], c['ev']
    return (f"low_band={lb if lb is not None else c['low_band'][algo]} p2_max={c['p2_max'][algo]} y_gate={c['y_gate']} "
            f"speed(flt/ev)={f['speed']}/{e['speed']} d0(flt/ev)={f['d0']}/{e['dist']} stop={e['stop']} angle={e['angle']}")


# ── ۲) خواندن نتیجه ──────────────────────────────────────────────────────
KEYS = {'frames': r'^frames:\s*(\S+)', 'mismatch': r'time_domain_mismatch:\s*(\S+)', 'restarts': r'bag_restarts:\s*(\d+)',
        'coverage': r'frame_coverage_percent:\s*(\S+)', 'DR': r'^detection_rate_percent:\s*(\S+)',
        'fp_frames': r'^frames_with_fp:\s*(\d+)', 'fp_markers': r'^total_fp_markers:\s*(\d+)',
        'range_err': r'mean_abs_range_err_m:\s*(\S+)', 'first_det': r'first_detection_range_m:\s*(\S+)'}


def parse_dir(d):
    t = open(os.path.join(d, 'summary.txt'), encoding='utf-8').read()
    r = {}
    for k, pat in KEYS.items():
        m = re.search(pat, t, re.M); r[k] = m.group(1) if m else ''
    for k, sec in (('latency_ms', r'\[Runtime / pipeline latency\]'), ('cycle_ms', r'\[Total cycle time')):
        m = re.search(sec + r'.*?mean:\s*([\d.]+)', t, re.S); r[k] = m.group(1) if m else ''
    bad = []
    if r['mismatch'] == 'yes': bad.append('time_domain_mismatch')
    if r['restarts'] not in ('', '0'): bad.append('bag_restarts')
    if r['coverage'] and float(r['coverage']) < 95: bad.append('coverage<95')
    if r['frames'] and int(r['frames']) < 20: bad.append('few_frames')
    r['status'] = 'INVALID:' + '+'.join(bad) if bad else 'ok'
    return r


def estimate_t0(d):
    """t0 تخمینی = اولین فریمی که برد تشخیص ≥5cm از برد اولیه کم شده − 0.3s (تقریبی؛ شروع شتابدار)."""
    rows = [x for x in csv.DictReader(open(os.path.join(d, 'frames.csv'))) if x['det_range_m'] not in ('', 'nan')]
    r0 = float(rows[0]['det_range_m'])
    for x in rows:
        if float(x['det_range_m']) < r0 - 0.05:
            return round(float(x['stamp_sec']) - 0.3, 2)
    return None


# ── کالیبراسیون t0 از روی خود bag ────────────────────────────────────────
def bag_offset(path):
    """offset = (stamp داخل header پیام lidar) − (زمان ضبط bag) (منفی است).
    t0 جدول در دامنهٔ زمان ضبط bag است ولی stamp پیام‌ها (که فیوژن/ارزیابی می‌بینند) = header؛
    پس t0_replay = t0_table + offset. پیام‌هایی با header≈0 (قبل از sync سنسور) نادیده گرفته می‌شوند."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2
    for sid in ('sqlite3', 'mcap'):
        try:
            r = rosbag2_py.SequentialReader()
            r.open(rosbag2_py.StorageOptions(uri=path, storage_id=sid), rosbag2_py.ConverterOptions('', ''))
            while r.has_next():
                topic, data, t = r.read_next()
                if topic == '/airy1/points':
                    h = deserialize_message(data, PointCloud2).header.stamp
                    if h.sec < 1: continue
                    return h.sec + h.nanosec * 1e-9 - t * 1e-9, t * 1e-9
        except Exception:
            continue
    return None, None


def calibrate(cases, bag_dir, sel, cache, override):
    for k in sel:
        off, rec = bag_offset(bag_dir + cases[k]['bag'])
        if off is None: print(f'{k}: خواندن bag ممکن نشد (rosbag2_py/sensor_msgs؟)'); continue
        t0 = round(cases[k]['flt']['t0'] + off, 2)
        print(f'{k}: record_start={rec:.2f}  offset={off:.2f}  → t0_replay={t0}'
              + (f'   (قبلاً دستی/اجرا: {override[k]})' if k in override else ''))
        if k not in override: cache[k] = t0


# ── ۳) اجرای یک تست ──────────────────────────────────────────────────────
def run_one(case, algo, c, bag_dir, run_id, t0, lb, accel=None, extra='', rate=1.0):
    sh('killall -9 evaluation_node ground_segmentation_fusion_node 2>/dev/null')
    args = f'case:={case} algorithm:={algo} run_id:={run_id}' + (f' t0:={t0}' if t0 else '') + (f' low_band:={lb}' if lb is not None else '') + (f' accel:={accel}' if accel is not None else '') + extra
    log = open(f'{OUT}/run_{case}_{algo}_{run_id}.log', 'w')
    lp = subprocess.Popen(f'ros2 launch fusion_obstacle moving_case.launch.py {args}', shell=True, preexec_fn=os.setsid,
                          stdout=log, stderr=subprocess.STDOUT)
    for _ in range(40):                                   # صبر تا هر دو نود بالا بیایند
        nl = sh('ros2 node list')
        if 'ground_segmentation_fusion' in nl and 'evaluation_node' in nl: break
        time.sleep(1)
    time.sleep(3)
    subprocess.run(f'ros2 bag play {bag_dir}{c["bag"]} --clock -r {rate} --topics {" ".join(TOPICS)}', shell=True,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(4)
    os.killpg(os.getpgid(lp.pid), signal.SIGINT)            # شبیه Ctrl+C → نود ارزیابی summary را می‌نویسد
    try: lp.wait(timeout=40)
    except subprocess.TimeoutExpired: os.killpg(os.getpgid(lp.pid), signal.SIGKILL)
    d = f"{OUT}/EXP_{c['ev']['tag']}_{algo.upper()}_{run_id}"
    return d if os.path.exists(d + '/summary.txt') else None


REPEATS = {'wood0': 5, 'wood90': 5, 'danger': 5, 'abzar0': 3, 'abzar90': 3}   # تعداد پیش‌فرض تکرار هر case


def _f(v):
    try:
        x = float(v); return x if x == x else None
    except (TypeError, ValueError):
        return None


def summarize(res, path):
    """میانگین ± انحراف معیار روی اجراهای معتبر هر (case, algo, low_band)."""
    import statistics as st
    keys = ('DR', 'fp_frames', 'range_err', 'first_det', 'latency_ms', 'cycle_ms')
    groups = {}
    for r in res:
        groups.setdefault((r.get('case'), r.get('algo'), r.get('low_band')), []).append(r)
    rows = []
    for (case, algo, lb), rs in groups.items():
        ok = [r for r in rs if r.get('status') == 'ok']
        row = {'case': case, 'algo': algo, 'low_band': lb, 'n_valid': len(ok), 'n_total': len(rs)}
        for k in keys:
            v = [x for x in (_f(r.get(k)) for r in ok) if x is not None]
            row[k + '_mean'] = round(st.mean(v), 3) if v else ''
            row[k + '_std'] = round(st.stdev(v), 3) if len(v) > 1 else ''
        rows.append(row)
    cols = ['case', 'algo', 'low_band', 'n_valid', 'n_total'] + [k + s for k in keys for s in ('_mean', '_std')]
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, cols); w.writeheader(); w.writerows(rows)
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cases', nargs='*'); ap.add_argument('--algos', nargs='*', default=['csf', 'gem', 'gpf'])
    ap.add_argument('--low-band', nargs='*', type=float, default=[None]); ap.add_argument('--t0', nargs='*', default=[])
    ap.add_argument('--start-infra', action='store_true'); ap.add_argument('--parse')
    ap.add_argument('--calibrate', action='store_true', help='فقط t0 هر case را از روی bag حساب کن و چاپ/ذخیره کن')
    ap.add_argument('--accel', type=float, default=None)
    ap.add_argument('--repeats', type=int, default=None, help='تعداد تکرار همهٔ تست‌ها (پیش‌فرض: wood/danger=5، screw=3)')
    ap.add_argument('--raw', action='store_true', help='تاپیک خام bag (بدون /fix)؛ t0 خودکار از روی bag حساب می‌شود')
    ap.add_argument('--rate', type=float, default=1.0, help='سرعت پخش bag (مثلاً 0.5)؛ stamp ها در دامنهٔ /clock می‌مانند')
    ap.add_argument('--extra', default='', help='آرگومان اضافهٔ launch، مثلاً "coasted:=false exclude:=false"')
    ap.add_argument('--dump', action='store_true', help='PCD اطراف هدف ذخیره شود')
    ap.add_argument('--dyn', default=None, help='false → crop داینامیک خاموش')
    a = ap.parse_args()
    if a.parse:
        print(json.dumps(parse_dir(os.path.expanduser(a.parse)), indent=1, ensure_ascii=False)); return
    cases, bag_dir = load_cases()
    sel = a.cases or list(cases)
    os.makedirs(OUT, exist_ok=True)
    cache = {}
    given = {kv.split('=')[0]: float(kv.split('=')[1]) for kv in a.t0}
    cache.update(given)
    if a.raw and not a.calibrate:
        calibrate(cases, bag_dir, sel, cache, given)
    if a.calibrate:
        calibrate(cases, bag_dir, sel, cache, given); json.dump(cache, open(T0_CACHE, 'w')); return
    if not preflight(cases, bag_dir, sel, a.start_infra):
        sys.exit('پیش‌بررسی ناموفق؛ موارد ✗ را درست کن.')
    stamp = time.strftime('%m%d%H%M'); res = []
    cols = ['case', 'algo', 'rep', 'low_band', 't0', 't0_source', 'status', 'frames', 'coverage', 'DR', 'fp_frames', 'fp_markers',
            'range_err', 'first_det', 'latency_ms', 'cycle_ms', 'dir']
    path = f'{OUT}/all_tests_{stamp}.csv'; spath = f'{OUT}/summary_{stamp}.csv'
    nrep = lambda case: a.repeats or REPEATS.get(case, 1)
    for rep in range(max(nrep(k) for k in sel)):          # تکرار بیرونی: اجراها در زمان پخش می‌شوند
      for case in sel:
        if rep >= nrep(case): continue
        for algo in a.algos:
            for lb in a.low_band:
                c = cases[case]; src = 'table'
                for attempt in (1, 2):
                    t0 = cache.get(case); src = 'cache/arg' if t0 else 'table'
                    rid = f'{stamp}_r{rep + 1}_{attempt}' + (f'_lb{lb}' if lb is not None else '')
                    print(f'\n▶ {case}/{algo} rep {rep + 1}/{nrep(case)} (try {attempt}) {settings_line(c, algo, lb)} t0={t0 or "table"}')
                    d = run_one(case, algo, c, bag_dir, rid, t0, lb, a.accel,
                                (' dump:=true' if a.dump else '') + (f' dyn:={a.dyn}' if a.dyn else '') + (' ' + a.extra if a.extra else '') + (' raw:=true' if a.raw else ''),
                                a.rate)
                    if not d: r = {'status': 'NO_SUMMARY (log را ببین)'}; break
                    r = parse_dir(d)
                    if r['frames'] in ('', '0') and attempt == 1:     # نود منتظر سنسور مانده / داده نرسیده
                        print('  ۰ فریم پردازش شد (لاگ: waiting for sensors؟) → تکرار'); time.sleep(3); continue
                    if r['mismatch'] == 'yes' and attempt == 1:
                        est = estimate_t0(d)
                        if est: cache[case] = est; print(f'  دامنهٔ زمانی نمی‌خواند → t0 تخمینی {est} و تکرار'); continue
                    break
                r.update(case=case, algo=algo, rep=rep + 1, low_band=lb if lb is not None else c['low_band'][algo],
                         t0=cache.get(case, 'table'), t0_source=src if attempt == 1 else 'auto-estimated(from data)', dir=d or '')
                res.append(r); print('  ', {k: r.get(k) for k in ('status', 'DR', 'fp_frames', 'range_err', 'cycle_ms')})
                json.dump(cache, open(T0_CACHE, 'w'))
                with open(path, 'w', newline='') as f:             # بعد از هر اجرا ذخیره: با قطع شدن چیزی از دست نرود
                    w = csv.DictWriter(f, cols, extrasaction='ignore'); w.writeheader(); w.writerows(res)
                summarize(res, spath)
    print(f'\nجدول همهٔ اجراها: {path}\nخلاصه (میانگین ± std): {spath}')
    for r in summarize(res, spath):
        print(f"  {r['case']:8s} {r['algo']:4s} n={r['n_valid']}/{r['n_total']}  DR {r['DR_mean']}±{r['DR_std']}  FP-frames {r['fp_frames_mean']}±{r['fp_frames_std']}")


if __name__ == '__main__':
    main()
