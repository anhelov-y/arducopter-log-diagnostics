#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""diagnose.py: програмний засіб автоматизованої діагностики польотних журналів ArduPilot (.bin), один файл.

Потрібно: pip install pymavlink numpy (для режиму ml ще scikit-learn).

Діагностика журналу або папки зі звітом:
  python diagnose.py "C:\\logs\\00000002.BIN"                    один журнал, звіт у папці diagnose_out\\<ім'я журналу>
  python diagnose.py "C:\\logs\\папка" -o "C:\\out"               усі .bin у папці (з підпапками), підсумок у summary.csv
  python diagnose.py log.bin --ref 0 3                            еталонне вікно вручну (секунди від активації)
  python diagnose.py log.bin --no-ext                             без розширеного блоку
  python diagnose.py log.bin --short                              скорочений звіт: лише проблеми, без графіків і нормальних значень
  python diagnose.py папка --cache C:\\cache                      кеш розбору (прискорює повторні запуски)

Режими експериментів роботи (параметри K, P, REF1, FS із params.json):
  python diagnose.py basic "<папка BASiC>" "<вихід>"                   навчальні групи 1,2,4,5,7,8,10, тестові 3,6,9
  python diagnose.py basic_noimu2 "<папка BASiC>" "<вихід>"            абляція: без різниці двох екземплярів IMU
  python diagnose.py basic_fixed "<папка BASiC>" "<вихід>" params.json готові параметри, аналіз чутливості DET2_START
  python diagnose.py groupb "<папка>" "<вихід>" params.json [a b]      група Б, еталон t_a+8..t_a+15
  python diagnose.py groupb_sens "<папка>" "<вихід>" grid.csv          чутливість групи Б до параметрів
  python diagnose.py ml "<папка BASiC>" "<вихід>" ["<папка Б>"]        ML-підхід (випадковий ліс)
  python diagnose.py own "<журнал.bin>" "<вихід>" a b                  один журнал, еталон від t_a+a до t_a+b

Два шари аналізу.
  1. Статистичний шар: ознаки журналу порівнюються з еталоном того ж журналу (t_a+REF0..t_a+REF1); аналіз від t_a+REF1.
  2. Пороговий шар: пороги з документації ArduPilot застосовуються від АРМ; еталон не потрібен.
Параметри SIM_* використовуються лише для оцінювання (t_f у BASiC), детектору вони недоступні."""
import sys, os, re, glob, csv, json, pickle, itertools, html, argparse, time, hashlib, datetime
import numpy as np
from pymavlink import mavutil

# --- сімейства ознак (задано до експерименту за фізичним змістом) ---
# значення = мінімальне змістовне відхилення від еталона в одиницях ознаки (нижня межа порога)
FLAGS = {('IMU','AH'):.5, ('IMU','GH'):.5, ('MAG','Health'):.5, ('BARO','Health'):.5, ('GPS','Status'):.5, ('GPS','NSats'):2.0, ('VIBE','Clip'):.5}
RATIO = {('XKF4','SV'):.3, ('XKF4','SP'):.3, ('XKF4','SH'):.3, ('XKF4','SM'):.3, ('XKF4','errRP'):.05, ('XKF4','PI'):.5,
         ('ATT','ErrRP'):.05, ('ATT','ErrYaw'):.05, ('GPS','HDop'):1.0, ('GPA','HAcc'):5.0,
         ('VIBE','VibeX'):5.0, ('VIBE','VibeY'):5.0, ('VIBE','VibeZ'):5.0}
DIFF = [('IMU','AccX',.3), ('IMU','AccY',.3), ('IMU','AccZ',.3), ('IMU','GyrX',.05), ('IMU','GyrY',.05), ('IMU','GyrZ',.05), ('BARO','Alt',2.0)]
JUMP_ACC, JUMP_GYR = .3, .03      # ознака «шум IMU»: найбільша зміна між сусідніми відліками за осями (м/с2, рад/с)
MSGS = {'CTUN','IMU','MAG','BARO','GPS','GPA','XKF4','ATT','VIBE','PARM','ERR','EV','MODE','MSG'}
CRIT_SUBSYS = (5, 6, 8, 9, 17, 23, 29, 12)      # критична подія: failsafe або Crash Check (ECode не 0)
RADIO_EVENTS = (2, 5)                           # події-ознаки для RC (ERR підсистем RADIO і FAILSAFE_RADIO, ECode не 0)
TEST_GROUPS = (3, 6, 9)                          # номери тестових груп (1..10, групи по 7 логів за часом у назві)
GRID_K, GRID_P, GRID_R1, GRID_FS = (6, 8, 12), (3, 5, 10, 20), (15, 30, 50), (1, 2, 4, 8)
EXCL = None   # режим abl: виключити різницю екземплярів IMU (ознаки IMU.Acc/Gyr[0-1]) для перевірки залежності від двох IMU
REF0 = 10.0
START = float(os.environ['DET2_START']) if os.environ.get('DET2_START') not in (None, '') else None   # початок аналізу, с від t_a; за замовчуванням t_a+REF1 (як у роботі)
TYPES = ['RC', 'GPS', 'Accelerometer', 'Gyro', 'Compass', 'Barometer', 'No Failure']

# ---------------------------------------------------------------- розбір логу
def load(path):
    m = mavutil.mavlink_connection(path); d = {}
    while True:
        g = m.recv_match(type=list(MSGS))
        if g is None: break
        r = g.to_dict(); r.pop('mavpackettype', None); d.setdefault(g.get_type(), []).append(r)
    return d

def t_inj(d):
    last = {}
    for r in d.get('PARM', []):
        n, v = r['Name'], r['Value']
        if n.startswith('SIM_'):
            if n in last and last[n] == 0 and v != 0: return r['TimeUS']/1e6, n
            last[n] = v
    return None, None

def signals(d, old_vibe=False):
    inst = {}
    need = {k[0] for k in list(FLAGS)+list(RATIO)}|{k[0] for k in DIFF}
    for msg in need:
        for r in d.get(msg, []):
            i = r.get('I', r.get('C', r.get('Instance', r.get('IMU', 0) if (msg == 'VIBE' and not old_vibe) else 0))); t = r['TimeUS']/1e6
            for k, v in r.items():
                if isinstance(v, (int, float)) and k not in ('TimeUS','I','C','Instance') and not (msg == 'VIBE' and k == 'IMU' and not old_vibe):
                    a = inst.setdefault((msg,k,i), ([],[])); a[0].append(t); a[1].append(v)
    out = {}
    for (msg,k,i),(t,v) in inst.items():
        if (msg,k) in FLAGS or (msg,k) in RATIO:
            out['%s.%s[%d]'%(msg,k,i)] = (np.array(t), np.array(v,float), FLAGS.get((msg,k), RATIO.get((msg,k))))
    for msg,k,fl in DIFF:
        a, b = inst.get((msg,k,0)), inst.get((msg,k,1))
        if a and b:
            ta, va = np.array(a[0]), np.array(a[1],float); tb, vb = np.array(b[0]), np.array(b[1],float)
            out['%s.%s[0-1]'%(msg,k)] = (ta, va-np.interp(ta,tb,vb), fl)
    # шум IMU по кожному екземпляру: найбільша зміна між сусідніми відліками за осями
    for i in (0, 1, 2):
        cols = {k: inst.get(('IMU',k,i)) for k in ('AccX','AccY','AccZ','GyrX','GyrY','GyrZ')}
        if all(cols.values()):
            t = np.array(cols['AccX'][0])
            ja = np.max([np.abs(np.diff(np.array(cols[k][1],float))) for k in ('AccX','AccY','AccZ')], axis=0)
            jg = np.max([np.abs(np.diff(np.array(cols[k][1],float))) for k in ('GyrX','GyrY','GyrZ')], axis=0)
            out['IMU.JumpAcc[%d]'%i] = (t[1:], ja, JUMP_ACC)
            out['IMU.JumpGyr[%d]'%i] = (t[1:], jg, JUMP_GYR)
    return out

def variant(ex):
    """діагностичні перемикачі (змінні середовища; за замовчуванням нічого не змінюється):
    DET2_OLD_VIBE=1 старе читання VIBE (екземпляри зливаються); DET2_NO_CLIP=1 без ознак VIBE.Clip; DET2_OLD_TEND=1 t_end лише за посадкою"""
    ex = dict(ex)
    if os.environ.get('DET2_OLD_VIBE') == '1': ex['sig'] = ex['sig_oldvibe']
    if os.environ.get('DET2_NO_CLIP') == '1': ex['sig'] = {k: v for k, v in ex['sig'].items() if not k.startswith('VIBE.Clip')}
    if os.environ.get('DET2_OLD_TEND') == '1': ex['t_end'] = ex['t_end_old']
    return ex

def extract(path, cache):
    cdir = os.environ.get('DET2_CACHE') or cache      # DET2_CACHE: спільний каталог кешу для кількох запусків
    key = (os.path.abspath(path) if os.environ.get('DET2_CACHE') else (os.path.relpath(path, os.path.dirname(cache)) if cache else path))
    cp = os.path.join(cdir, re.sub(r'[^\w.-]+', '_', key) + '.v3.pkl') if cdir else None
    if cp and os.path.exists(cp):
        try:
            with open(cp, 'rb') as f: ex = pickle.load(f)
            if cache: ex['name'] = os.path.relpath(path, os.path.dirname(cache))
            return variant(ex)
        except (pickle.UnpicklingError, EOFError, AttributeError, KeyError): pass   # пошкоджений кеш: журнал розбирається заново
    d = load(path)
    t_a = min([r['TimeUS']/1e6 for r in d.get('EV', []) if r['Id'] in (10, 15)] or [d['ATT'][0]['TimeUS']/1e6])
    t_end = d['ATT'][-1]['TimeUS']/1e6                  # кінець аналізу: найраніше з трьох моментів
    t_end_old = t_end; up = False
    for r in d.get('CTUN', []):          # (1) посадка: CTUN.Alt < 1 м після набору понад 10 м
        if r['Alt'] > 10: up = True
        elif up and r['Alt'] < 1.0 and r['TimeUS']/1e6 > t_a + 30: t_end = min(t_end, r['TimeUS']/1e6); t_end_old = r['TimeUS']/1e6; break
    dis = [r['TimeUS']/1e6 for r in d.get('EV', []) if r['Id'] == 11 and r['TimeUS']/1e6 > t_a]
    if dis: t_end = min(t_end, min(dis))                # (2) перша деактивація силової установки (EV 11) після t_a; (3) останній запис ATT
    tf, par = t_inj(d)
    ex = {'path': path, 'name': os.path.relpath(path, os.path.dirname(cache)) if cache else os.path.basename(path),
          't_a': t_a, 't_end': t_end, 't_f': tf, 'param': par,
          'err': [(r['TimeUS']/1e6, r['Subsys'], r['ECode']) for r in d.get('ERR', [])],
          'mode': [(r['TimeUS']/1e6, r.get('ModeNum', r.get('Mode'))) for r in d.get('MODE', [])],
          'msg': [(r['TimeUS']/1e6, r['Message']) for r in d.get('MSG', [])],
          'sig': signals(d), 'sig_oldvibe': signals(d, True), 't_end_old': t_end_old}
    if cp:
        os.makedirs(cdir, exist_ok=True)
        with open(cp, 'wb') as f: pickle.dump(ex, f)
    return variant(ex)

# ---------------------------------------------------------------- детектор
def first_run(bad, P):
    if len(bad) < P: return None
    c = np.convolve(bad.astype(np.int8), np.ones(P, np.int8), 'valid')
    idx = np.flatnonzero(c == P)
    return int(idx[0]) if len(idx) else None

def detect(ex, K, P, r0, r1, FS, events=True):
    """Правило: |x - медіана еталона| > max(K*sd_еталона, FS*мінімальне відхилення) P відліків підряд.
    Еталон: t_a+r0 .. t_a+r1 того ж логу; аналіз від t_a+r1 до посадки. Повертає список (t, ознака, еталон, значення, відхилення в одиницях порога)."""
    t_a, t_end = ex['t_a'], ex['t_end']; alerts = []
    for name, (t, v, floor) in ex['sig'].items():
        if EXCL is not None and EXCL.match(name): continue
        m0 = (t >= t_a + r0) & (t < t_a + r1)
        if m0.sum() < 20: continue
        fs = 1.0 if re.match(r'(IMU\.(AH|GH)|MAG\.Health|BARO\.Health|GPS\.Status|GPS\.NSats|VIBE\.Clip)\[', name) else FS   # множник лише для неперервних ознак
        ref = v[m0]; med = np.median(ref); thr = max(K*np.std(ref), floor*fs)
        m = (t >= t_a + (r1 if START is None else START)) & (t < t_end)
        if not m.any(): continue
        tt, vv = t[m], v[m]
        i = first_run(np.abs(vv - med) > thr, P)
        if i is not None: alerts.append((float(tt[i]), name, float(med), float(vv[i+P-1]), float((vv[i+P-1]-med)/(thr/K))))
    if events:                              # події RC: немає безперервного сигналу, тому ознакою є запис ERR
        for t, s, e in ex['err']:
            if s in RADIO_EVENTS and e != 0 and t_a + (r1 if START is None else START) <= t < t_end:
                alerts.append((t, 'ERR.%d/%d'%(s, e), 0.0, 1.0, 99.0)); break
    alerts.sort()
    return alerts

def first_crit(ex):
    c = [t for t, s, e in ex['err'] if s in CRIT_SUBSYS and e != 0 and t > ex['t_a']]
    return min(c) if c else None

def base_event(ex):
    a = [t for t, s, e in ex['err'] if t > ex['t_a']]
    return (min(a) if a else None, first_crit(ex))

def base_thr(ex, P, r1):
    """пороговий підхід (рекомендовані значення документації): VIBE>30, XKF4 SV/SP/SH>1, GPS.HDop>2, P відліків підряд"""
    c = []
    for name, (t, v, _) in ex['sig'].items():
        lim = 30.0 if name.startswith('VIBE.Vibe') else 1.0 if re.match(r'XKF4\.(SV|SP|SH)\[', name) else 2.0 if name.startswith('GPS.HDop') else None
        if lim is None: continue
        m = (t >= ex['t_a'] + REF0) & (t < ex['t_end']) & (t >= ex['t_a'] + r1 - 0)
        i = first_run(v[m] > lim, P)
        if i is not None: c.append(float(t[m][i]))
    return min(c) if c else None


# ---------------------------------------------------------------- клас і пояснення (підрозділ 2.5)
GROUP_PRIORITY = ['RC', 'GPS', 'Compass', 'Barometer', 'Accelerometer', 'Gyro', 'Vibration', 'EKF/ATT']
GROUP_NAME = {'RC': 'канал радіокерування', 'GPS': 'GPS', 'Compass': 'компас', 'Barometer': 'барометр',
              'Accelerometer': 'акселерометр', 'Gyro': 'гіроскоп', 'Vibration': 'вібрація (VIBE)',
              'EKF/ATT': 'навігаційний фільтр і орієнтація (XKF4, ATT)'}

def feature_group(name):
    """відображення ознаки в групу (правила підрозділу 2.5, таблиця 2.4)"""
    if name.startswith('ERR.'): return 'RC'
    if name.startswith(('GPS.', 'GPA.')): return 'GPS'
    if name.startswith('MAG.'): return 'Compass'
    if name.startswith('BARO.'): return 'Barometer'
    if re.match(r'IMU\.(AH|AccX|AccY|AccZ|JumpAcc)', name): return 'Accelerometer'
    if re.match(r'IMU\.(GH|GyrX|GyrY|GyrZ|JumpGyr)', name): return 'Gyro'
    if name.startswith('VIBE.'): return 'Vibration'
    if name.startswith(('XKF4.', 'ATT.')): return 'EKF/ATT'
    return None

def classify(al, window=0.05):
    """список груп-кандидатів за часом першого спрацювання; за рівних часів (в межах window) порядок GROUP_PRIORITY"""
    first = {}
    for t, n, *_ in al:
        g = feature_group(n)
        if g is not None and g not in first: first[g] = t
    return sorted(first, key=lambda g: (round(first[g] / window), GROUP_PRIORITY.index(g)))

def param_class(p):
    """клас за першим параметром SIM_* (лише для оцінювання)"""
    if not p: return ''
    return ('RC' if 'RC' in p else 'GPS' if 'GPS' in p else 'Accelerometer' if 'ACC' in p else 'Gyro' if 'GYR' in p else
            'Compass' if 'MAG' in p else 'Barometer' if 'BARO' in p else '')

def explain(ex, al, tc=None, top=4):
    """пояснення E: текст за правилом спрацювання; без апроксимацій"""
    if not al: return 'Ознак несправності відносно еталона не знайдено.'
    cl = classify(al); t0 = al[0][0]
    s = ['Перше сповіщення на %.2f с (%.2f с після активації силової установки).' % (t0, t0 - ex['t_a'])]
    if tc is not None: s.append('Критична подія (запис ERR) на %.2f с: випередження %.2f с.' % (tc, tc - t0))
    ea = base_event(ex)[0]
    if ea is not None: s.append('Перший запис ERR після активації на %.2f с: сповіщення %s на %.2f с.' % (ea, 'раніше' if t0 < ea else 'пізніше', abs(ea - t0)))
    if cl: s.append('Групи ознак за порядком появи: %s.' % ', '.join(GROUP_NAME[g] for g in cl))
    for t, n, m, v, z in al[:top]:
        s.append('Ознака %s на %.2f с: еталонне значення %.4g, значення %.4g, відхилення %.1f порога.' % (n, t, m, v, abs(z)))
        if n.startswith('VIBE.Clip'):
            s.append('Рівні кліпінгу: значення %.0f %s (документація: до 100 допустимо, практика автора: до 20).' % (v, 'перевищує 100' if v > 100 else 'перевищує 20, але не 100' if v > 20 else 'не перевищує 20'))
    return ' '.join(s)

def class_report(title, rows):
    ok = [r for r in rows if r['o'] == 'TP' and r['type'] != 'No Failure']
    if not ok: return ''
    m1 = sum(1 for r in ok if r['cls'] and r['cls'][0] == r['ptrue']); m2 = sum(1 for r in ok if r['cls'] and r['cls'][0] == r['type'])
    conf = {}
    for r in ok: conf[(r['type'], r['cls'][0] if r['cls'] else '-')] = conf.get((r['type'], r['cls'][0] if r['cls'] else '-'), 0) + 1
    s = ['Клас за першим спрацюванням, %s (TP %d): збіг із класом за першим SIM_*: %d; збіг із типом у назві файлу: %d' % (title, len(ok), m1, m2)]
    for (a, b), n in sorted(conf.items()): s.append('   тип %-14s передбачено %-14s %d' % (a, b, n))
    return '\n'.join(s)

# ---------------------------------------------------------------- метрики
def wilson(k, n, z=1.96):
    if n == 0: return (float('nan'),)*2
    p = k/n; den = 1 + z*z/n; c = (p + z*z/(2*n))/den; h = z*np.sqrt(p*(1-p)/n + z*z/(4*n*n))/den
    return (max(0, c-h), min(1, c+h))

def outcome(td, tf, no_failure):
    """TP / FP (хибне до t_f або в No Failure) / FN / TN на рівні логу"""
    if no_failure: return 'FP' if td is not None else 'TN'
    if td is None: return 'FN'
    return 'TP' if td >= tf else 'FP'

def score(rows):
    c = {k: sum(1 for r in rows if r['o'] == k) for k in ('TP', 'FP', 'FN', 'TN')}
    f1 = 2*c['TP']/max(1, 2*c['TP'] + c['FP'] + c['FN'])
    taus = [r['tau'] for r in rows if r['o'] == 'TP' and r['tau'] is not None]
    return c, f1, (float(np.median(taus)) if taus else float('inf'))

def log_type(name):
    b = os.path.basename(name)
    for key, ty in (('No_Failure', 'No Failure'), ('No Failure', 'No Failure'), ('RC', 'RC'), ('GPS', 'GPS'), ('Accelerometer', 'Accelerometer'),
                    ('Gyro', 'Gyro'), ('Compass', 'Compass'), ('Barometer', 'Barometer')):
        if key in b: return ty
    m = re.search(r'\((.*?)\)', b); return m.group(1) if m else ''

def run_method(exs, params, nf_types=('No Failure',)):
    K, P, r1, FS = params
    rows = []
    for ex in exs:
        al = detect(ex, K, P, REF0, r1, FS); td = al[0][0] if al else None
        ty = log_type(ex['name']); nf = ty in nf_types
        rows.append({'name': ex['name'], 'type': ty, 'o': outcome(td, ex['t_f'], nf), 'td': td, 'tf': ex['t_f'], 'tc': first_crit(ex),
                     'tau': (td - ex['t_f']) if td is not None and ex['t_f'] is not None else None,
                     'feat': al[0][1] if al else '', 'al': al, 'cls': classify(al), 'ptrue': param_class(ex['param'])})
    return rows

def run_baselines(exs, P, r1):
    out = {'any_ERR': [], 'failsafe_ERR': [], 'threshold': []}
    for ex in exs:
        ty = log_type(ex['name']); nf = ty == 'No Failure'; ea, ec = base_event(ex); th = base_thr(ex, P, r1)
        for k, td in (('any_ERR', ea), ('failsafe_ERR', ec), ('threshold', th)):
            out[k].append({'name': ex['name'], 'type': ty, 'o': outcome(td, ex['t_f'], nf), 'td': td, 'tf': ex['t_f'],
                           'tau': (td - ex['t_f']) if td is not None and ex['t_f'] is not None else None})
    return out

def summarize(title, rows, tc_by_name=None):
    c, f1, mt = score(rows)
    n_fail = c['TP'] + c['FN'] + sum(1 for r in rows if r['o'] == 'FP' and r['type'] != 'No Failure')
    n_nf = sum(1 for r in rows if r['type'] == 'No Failure')
    pos = sum(1 for r in rows if r['type'] != 'No Failure')
    rec = wilson(c['TP'], pos); fpr = wilson(c['FP'], len(rows))
    prec = c['TP']/max(1, c['TP'] + c['FP'])
    s = ['%s: логів %d (з відмовою %d, без %d); TP %d, FP %d, FN %d, TN %d; precision %.3f; recall %.3f [%.3f; %.3f]; F1 %.3f; частка логів із хибним сповіщенням %.3f [%.3f; %.3f]; медіана τ %s с'
         % (title, len(rows), pos, n_nf, c['TP'], c['FP'], c['FN'], c['TN'], prec, c['TP']/max(1, pos), rec[0], rec[1], f1,
            c['FP']/max(1, len(rows)), fpr[0], fpr[1], 'немає' if mt == float('inf') else '%.3f' % mt)]
    for ty in TYPES:
        r = [x for x in rows if x['type'] == ty]
        if not r: continue
        det = [x for x in r if x['o'] == 'TP']; taus = [x['tau'] for x in det if x['tau'] is not None]
        fa = sum(1 for x in r if x['o'] == 'FP')
        s.append('   %-14s логів %2d, виявлено %2d, хибних %2d, τ медіана %s (мін %s, макс %s)'
                 % (ty, len(r), len(det), fa, '%.3f' % np.median(taus) if taus else 'немає',
                    '%.3f' % min(taus) if taus else '-', '%.3f' % max(taus) if taus else '-'))
    return '\n'.join(s)

# ---------------------------------------------------------------- режими
def files_of(src):
    """src: одна папка або кілька через ';' (напр. "C:\\magistr\\1;C:\\magistr\\2"); повертає список шляхів"""
    out = []
    for d in [x.strip() for x in src.split(';') if x.strip()]:
        if not os.path.isdir(d): print('УВАГА: папку не знайдено: %s' % d)
        out += sorted(glob.glob(os.path.join(d, '**', '*.[bB][iI][nN]'), recursive=True))
    return out

def mode_basic(src, out):
    os.makedirs(out, exist_ok=True); cache = os.path.join(out, 'cache')
    files = files_of(src); exs = []
    for i, p in enumerate(files):
        print('розбір %d/%d %s' % (i+1, len(files), os.path.basename(p)), flush=True)
        exs.append(extract(p, cache))
    for i, ex in enumerate(exs): ex['group'] = i//7 + 1
    with open(os.path.join(out, 'groups.csv'), 'w', encoding='utf-8-sig', newline='') as f:
        w = csv.writer(f, delimiter=';'); w.writerow(['group', 'part', 'file', 'type'])
        for ex in exs: w.writerow([ex['group'], 'test' if ex['group'] in TEST_GROUPS else 'train', ex['name'], log_type(ex['name'])])
    comp = {}
    for ex in exs: comp.setdefault(ex['group'], []).append(log_type(ex['name']))
    print('\nСклад груп (гіпотеза: у групі по одному логу кожного з 7 типів):')
    for g, t in sorted(comp.items()): print(' група %d: %s%s' % (g, ', '.join(sorted(t)), '' if len(set(t)) == 7 else '   <-- не 7 різних типів'))
    train = [e for e in exs if e['group'] not in TEST_GROUPS]; test = [e for e in exs if e['group'] in TEST_GROUPS]
    # --- налаштування на навчальній частині
    grid = []
    for K, P, r1, FS in itertools.product(GRID_K, GRID_P, GRID_R1, GRID_FS):
        rows = run_method(train, (K, P, r1, FS)); c, f1, mt = score(rows)
        grid.append((f1, -c['FP'], -mt, K, P, r1, FS, c['TP'], c['FP'], c['FN'], mt))
    grid.sort(key=lambda g: (-g[0], -g[1], -g[2], g[4], g[6], g[3], g[5]))   # F1, менше хибних, менша медіана τ; за рівності найменші P і FS (простіше правило)
    best = grid[0]; params = (best[3], best[4], best[5], best[6])
    with open(os.path.join(out, 'grid.csv'), 'w', encoding='utf-8-sig', newline='') as f:
        w = csv.writer(f, delimiter=';'); w.writerow(['F1_train', 'K', 'P', 'REF1', 'FS', 'TP', 'FP', 'FN', 'median_tau'])
        for g in grid: w.writerow(['%.3f' % g[0], g[3], g[4], g[5], g[6], g[7], g[8], g[9], '%.3f' % g[10]])
    json.dump({'K': params[0], 'P': params[1], 'REF0': REF0, 'REF1': params[2], 'FS': params[3]}, open(os.path.join(out, 'params.json'), 'w'))
    txt = ['Параметри за навчальною частиною (K, P, REF1, FS): %s; еталон t_a+%g..t_a+%g с.' % (params, REF0, params[2]),
           'Навчальна частина: групи %s; тестова: групи %s.' % ([g for g in sorted(comp) if g not in TEST_GROUPS], [g for g in sorted(comp) if g in TEST_GROUPS]), '']
    rows_all = []
    for title, part in (('НАВЧАЛЬНА', train), ('ТЕСТОВА', test)):
        if not part: continue
        rows = run_method(part, params); rows_all += [dict(r, part=title) for r in rows]
        txt.append(summarize('Метод, ' + title, rows)); txt.append(''); cr = class_report(title, rows)
        if cr: txt.append(cr); txt.append('')
        for k, b in run_baselines(part, params[1], params[2]).items(): txt.append(summarize('Базовий (%s), %s' % (k, title), b)); txt.append('')
    # чутливість до параметрів: найкращі 5 за F1
    txt.append('Найкращі 5 наборів на навчальній частині (F1, K, P, REF1, FS, TP, FP, FN, медіана τ):')
    for g in grid[:5]: txt.append('   %.3f  %s  %s  %s  %s   %d %d %d   %.3f' % (g[0], g[3], g[4], g[5], g[6], g[7], g[8], g[9], g[10]))
    open(os.path.join(out, 'summary.txt'), 'w', encoding='utf-8-sig').write('\n'.join(txt))
    with open(os.path.join(out, 'results_basic.csv'), 'w', encoding='utf-8-sig', newline='') as f:
        w = csv.writer(f, delimiter=';'); w.writerow(['part', 'file', 'type', 't_f', 't_c', 't_d', 'feature', 'tau', 'delta', 'outcome', 'class_pred', 'class_first_SIM'])
        for r in rows_all:
            w.writerow([r['part'], r['name'], r['type'], fmt(r['tf']), fmt(r['tc']), fmt(r['td']), r['feat'], fmt(r['tau']),
                        fmt(r['tc'] - r['td']) if r['tc'] is not None and r['td'] is not None else '', r['o'], r['cls'][0] if r['cls'] else '', r['ptrue']])
    print('\n'.join(txt))

def fmt(x): return '' if x is None else '%.3f' % x

def mode_basic_fixed(src, out, pj):
    """BASiC з готовими параметрами (без налаштування): корисно разом із DET2_START для аналізу чутливості до початку аналізу"""
    os.makedirs(out, exist_ok=True); cache = os.path.join(out, 'cache'); p = json.load(open(pj))
    params = (p['K'], p['P'], p['REF1'], p['FS']); files = files_of(src); exs = []
    for i, f_ in enumerate(files):
        print('розбір %d/%d %s' % (i+1, len(files), os.path.basename(f_)), flush=True); exs.append(extract(f_, cache))
    for i, ex in enumerate(exs): ex['group'] = i//7 + 1
    txt = ['Параметри з %s (K, P, REF1, FS): %s; початок аналізу: %s' % (pj, params, 't_a+REF1' if START is None else 't_a+%g с' % START), '']
    rows_all = []
    for title, part in (('НАВЧАЛЬНА', [e for e in exs if e['group'] not in TEST_GROUPS]), ('ТЕСТОВА', [e for e in exs if e['group'] in TEST_GROUPS])):
        if not part: continue
        rows = run_method(part, params); rows_all += [dict(r, part=title) for r in rows]
        txt.append(summarize('Метод, ' + title, rows)); txt.append('')
    open(os.path.join(out, 'summary_fixed.txt'), 'w', encoding='utf-8-sig').write('\n'.join(txt))
    with open(os.path.join(out, 'results_fixed.csv'), 'w', encoding='utf-8-sig', newline='') as f:
        w = csv.writer(f, delimiter=';'); w.writerow(['part', 'file', 'type', 't_f', 't_d', 'feature', 'tau', 'outcome'])
        for r in rows_all: w.writerow([r['part'], r['name'], r['type'], fmt(r['tf']), fmt(r['td']), r['feat'], fmt(r['tau']), r['o']])
    print('\n'.join(txt))

def onset(ex):
    """початок спотворення IMU у групі Б: перший стрибок значень між сусідніми відліками після t_a+3 с (для порівняння; оцінка за тим самим сигналом)"""
    c = []
    for name in ('IMU.JumpAcc[0]', 'IMU.JumpGyr[0]'):
        if name in ex['sig']:
            t, v, fl = ex['sig'][name]; m = t > ex['t_a'] + 7; i = np.flatnonzero(v[m] > fl)
            if len(i): c.append(float(t[m][i[0]]))
    return min(c) if c else None

def mode_groupb(src, out, pj, g0=8.0, g1=15.0):
    """K, P, FS беруться з params.json (навчання на BASiC); еталонне вікно задано правилом: початок атаки не раніше t_a+15,5 с, тому еталон t_a+g0..t_a+g1"""
    os.makedirs(out, exist_ok=True); p = json.load(open(pj)); cache = os.path.join(out, 'cache')
    K, P, r1, FS = p['K'], p['P'], g1, p['FS']
    files = files_of(src); rows = []
    if not files: sys.exit('Не знайдено жодного .bin. Перевірте шлях (кілька папок розділяють символом ;).')
    for i, f_ in enumerate(files):
        print('розбір %d/%d %s' % (i+1, len(files), f_), flush=True)
        ex = extract(f_, cache); ex['name'] = os.path.join(os.path.basename(os.path.dirname(f_)), os.path.basename(f_)); al = detect(ex, K, P, g0, r1, FS, events=False)
        td = al[0][0] if al else None; tc = first_crit(ex); ea, ec = base_event(ex); th = base_thr(ex, P, r1); on = onset(ex)
        rows.append({'file': ex['name'], 't_a': ex['t_a'], 'onset': on, 't_d': td, 'feat': al[0][1] if al else '', 't_c': tc,
                     'delta': tc - td if tc is not None and td is not None else None, 'any_ERR': ea, 'failsafe_ERR': ec, 'thr': th,
                     'early': td is not None and on is not None and td < on - 0.05})
    with open(os.path.join(out, 'results_groupb.csv'), 'w', encoding='utf-8-sig', newline='') as f:
        w = csv.writer(f, delimiter=';')
        w.writerow(['file', 't_a', 'onset_IMU', 't_d', 'feature', 't_c', 'delta', 't_any_ERR', 't_failsafe_ERR', 't_threshold', 'alarm_before_onset'])
        for r in rows: w.writerow([r['file'], fmt(r['t_a']), fmt(r['onset']), fmt(r['t_d']), r['feat'], fmt(r['t_c']), fmt(r['delta']),
                                   fmt(r['any_ERR']), fmt(r['failsafe_ERR']), fmt(r['thr']), int(r['early'])])
    det = [r for r in rows if r['t_d'] is not None]; wc = [r for r in rows if r['t_c'] is not None]
    d = [r['delta'] for r in wc if r['delta'] is not None]; l = wilson(len(det), len(rows))
    s = ['Група Б: логів %d; виявлено методом %d [%.3f; %.3f]; сповіщення до початку спотворення IMU: %d' % (len(rows), len(det), l[0], l[1], sum(r['early'] for r in rows)),
         'З критичною подією: %d; Δ методу, с: медіана %s (мін %s, макс %s)' % (len(wc), '%.3f' % np.median(d) if d else '-', '%.3f' % min(d) if d else '-', '%.3f' % max(d) if d else '-'),
         'Подієвий «будь-який ERR» виявив %d із %d; «failsafe ERR» %d; пороговий %d' % (sum(r['any_ERR'] is not None for r in rows), len(rows), sum(r['failsafe_ERR'] is not None for r in rows), sum(r['thr'] is not None for r in rows))]
    on = [(r['any_ERR'] - r['onset']) for r in rows if r['any_ERR'] is not None and r['onset'] is not None]
    dm = [(r['t_d'] - r['onset']) for r in det if r['onset'] is not None]
    s.append('Від початку спотворення IMU до першого сповіщення методу, с: медіана %s; до першого ERR: медіана %s' % ('%.3f' % np.median(dm) if dm else '-', '%.3f' % np.median(on) if on else '-'))
    open(os.path.join(out, 'summary_groupb.txt'), 'w', encoding='utf-8-sig').write('\n'.join(s)); print('\n'.join(s))


def mode_groupb_sens(src, out, grid_csv, g0=8.0, g1=15.0):
    """Чутливість результатів групи Б до параметрів: усі набори K, P, FS з найвищим F1 на навчальній частині BASiC (REF1 для групи Б задано правилом g1)"""
    os.makedirs(out, exist_ok=True); cache = os.path.join(out, 'cache')
    rows = list(csv.DictReader(open(grid_csv, encoding='utf-8-sig'), delimiter=';'))
    top = max(float(r['F1_train']) for r in rows)
    sets = sorted({(float(r['K']), int(r['P']), float(r['FS'])) for r in rows if float(r['F1_train']) == top})
    files = files_of(src)
    if not files: sys.exit('Не знайдено жодного .bin.')
    exs = []
    for i, f_ in enumerate(files):
        print('розбір %d/%d %s' % (i+1, len(files), f_), flush=True)
        ex = extract(f_, cache); ex['name'] = os.path.join(os.path.basename(os.path.dirname(f_)), os.path.basename(f_)); exs.append(ex)
    res = []
    for k, (K, P, FS) in enumerate(sets):
        det = 0; early = 0; late = 0; d = []; e = []
        for ex in exs:
            al = detect(ex, K, P, g0, g1, FS, events=False); td = al[0][0] if al else None
            if td is None: continue
            det += 1; ea = base_event(ex)[0]; tc = first_crit(ex)
            if ea is not None:
                e.append(ea - td)
            if tc is not None: d.append(tc - td)
        res.append((K, P, FS, det, sum(1 for z in e if z > 0.05), sum(1 for z in e if z < -0.05), len(e),
                    float(np.median(e)) if e else float('nan'), sum(1 for z in d if z > 0), len(d), float(np.median(d)) if d else float('nan')))
    with open(os.path.join(out, 'sens_groupb.csv'), 'w', encoding='utf-8-sig', newline='') as f:
        w = csv.writer(f, delimiter=';'); w.writerow(['K', 'P', 'FS', 'detected_of_%d' % len(exs), 'ERR_later', 'ERR_earlier', 'logs_with_ERR', 'median_ERR_minus_td', 'delta_positive', 'logs_with_crit', 'median_delta'])
        for r in res: w.writerow([r[0], r[1], r[2], r[3], r[4], r[5], r[6], fmt(r[7]), r[8], r[9], fmt(r[10])])
    det = [r[3] for r in res]; me = [r[7] for r in res]; dp = [r[8] for r in res]
    s = ['Наборів з максимальним F1 (%.3f): %d; логів групи Б: %d' % (top, len(res), len(exs)),
         'Виявлено: мін %d, медіана %g, макс %d' % (min(det), np.median(det), max(det)),
         'Логів, де перший ERR пізніше за сповіщення (з %d логів із ERR): мін %d, макс %d' % (res[0][6], min(r[4] for r in res), max(r[4] for r in res)),
         'Медіана (перший ERR мінус t_d), с: мін %.2f, макс %.2f' % (min(me), max(me)),
         'Δ>0: мін %d, макс %d (з %d)' % (min(dp), max(dp), res[0][9])]
    open(os.path.join(out, 'summary_sens.txt'), 'w', encoding='utf-8-sig').write('\n'.join(s)); print('\n'.join(s))


# ---------------------------------------------------------------- ML-підхід (підрозділ 2.4)
ML_W, ML_R1, ML_TREES, ML_THETA, ML_P = 1.0, 15.0, 200, (0.5, 0.7, 0.9, 0.95), 2

def ml_features(ex, names, t0, W=ML_W):
    """узагальнення сигналів у вікнах довжиною W с: середнє, стандартне відхилення, найбільше за модулем значення; кількість записів ERR (будь-які, підсистеми 2 і 5)"""
    t1 = ex['t_end']; edges = np.arange(t0, t1 + W, W)
    if len(edges) < 2: return None, None
    n = len(edges) - 1; cols = []
    for nm in names:
        if nm not in ex['sig']: cols += [np.full(n, np.nan)] * 3; continue
        t, v, _ = ex['sig'][nm]; idx = np.searchsorted(t, edges); s, e = idx[:-1], idx[1:]
        ok = (e > s) & (s < len(v)); mean = np.full(n, np.nan); sd = np.full(n, np.nan); mx = np.full(n, np.nan)
        vv = np.nan_to_num(np.asarray(v, float)); cs = np.concatenate([[0.0], np.cumsum(vv)]); cq = np.concatenate([[0.0], np.cumsum(vv * vv)])
        c = (e - s).astype(float)
        with np.errstate(invalid='ignore', divide='ignore'):
            mean = np.where(ok, (cs[e] - cs[s]) / c, np.nan); sd = np.where(ok, np.sqrt(np.maximum((cq[e] - cq[s]) / c - mean ** 2, 0)), np.nan)
        for i in np.flatnonzero(ok): mx[i] = np.max(np.abs(vv[s[i]:e[i]]))
        cols += [mean, sd, mx]
    errs = [(t, sub) for t, sub, e in ex['err'] if e != 0]
    for sel in (None, 2, 5):
        tt = np.array([t for t, sub in errs if sel is None or sub == sel]); cols.append(np.histogram(tt, bins=edges)[0].astype(float) if len(tt) else np.zeros(n))
    X = np.column_stack(cols); X = np.nan_to_num(X, nan=-999.0)
    return edges[:-1], X

def ml_names(exs):
    s = set()
    for ex in exs: s |= set(ex['sig'])
    return sorted(s)

def ml_feature_labels(names):
    return [f'{n}:{k}' for n in names for k in ('mean', 'sd', 'max')] + ['ERR.count', 'ERR.2', 'ERR.5']

def ml_prepare(exs, names):
    out = []
    for ex in exs:
        t0 = ex['t_a'] + ML_R1; ts, X = ml_features(ex, names, t0)
        out.append((ex, ts, X))
    return out

def ml_labels(ex, ts):
    return (ts >= ex['t_f']).astype(int) if ex['t_f'] is not None else np.zeros(len(ts), int)

def ml_alert(ts, p, theta, W=ML_W):
    ok = (p >= theta).astype(int)
    if len(ok) < ML_P: return None
    run = np.convolve(ok, np.ones(ML_P, int), 'valid') == ML_P
    i = np.flatnonzero(run)
    return float(ts[i[0]]) if len(i) else None

def mode_ml(src, out, srcb=None):
    from sklearn.ensemble import RandomForestClassifier
    os.makedirs(out, exist_ok=True); cache = os.path.join(out, 'cache')
    files = files_of(src); exs = [extract(f, cache) for f in files]
    for i, ex in enumerate(exs): ex['group'] = i // 7 + 1
    train = [e for e in exs if e['group'] not in TEST_GROUPS]; test = [e for e in exs if e['group'] in TEST_GROUPS]
    names = ml_names(train)
    P = {id(ex): (ts, X) for ex, ts, X in ml_prepare(exs, names)}
    mk = lambda: RandomForestClassifier(n_estimators=ML_TREES, class_weight='balanced', n_jobs=-1, random_state=0)
    def fit(group_exs):
        Xs = np.vstack([P[id(e)][1] for e in group_exs]); ys = np.concatenate([ml_labels(e, P[id(e)][0]) for e in group_exs])
        return mk().fit(Xs, ys)
    def rows_for(model, group_exs, theta):
        rows = []
        for ex in group_exs:
            ts, X = P[id(ex)]; p = model.predict_proba(X)[:, 1]
            td = ml_alert(ts, p, theta); ty = log_type(ex['name']); nf = ty == 'No Failure'
            rows.append({'name': ex['name'], 'type': ty, 'o': outcome(td, ex['t_f'], nf), 'td': td, 'tf': ex['t_f'], 'tc': first_crit(ex),
                         'tau': (td - ex['t_f']) if td is not None and ex['t_f'] is not None else None})
        return rows
    # вибір порога за навчальними групами: перехресна перевірка із залишенням однієї групи
    gids = sorted({e['group'] for e in train}); oof = {th: [] for th in ML_THETA}
    for g in gids:
        m = fit([e for e in train if e['group'] != g])
        for th in ML_THETA: oof[th] += rows_for(m, [e for e in train if e['group'] == g], th)
    sc = {th: score(r) for th, r in oof.items()}
    best = max(ML_THETA, key=lambda th: (sc[th][1], -sc[th][0]['FP'], -sc[th][2], -th))
    model = fit(train)
    txt = ['ML (випадковий ліс, %d дерев, вікно %g с, ознаки: середнє, стандартне відхилення, максимум модуля, кількість ERR); поріг ймовірності за перехресною перевіркою на навчальних групах: %g' % (ML_TREES, ML_W, best),
           'Перехресна перевірка (F1 за порогами): ' + ', '.join('%g: %.3f' % (th, sc[th][1]) for th in ML_THETA), '']
    allrows = []
    for title, part in (('навчальна (перехресна)', None), ('ТЕСТОВА', test)):
        rows = oof[best] if part is None else rows_for(model, part, best)
        allrows += [dict(r, part=title) for r in rows]; txt.append(summarize('ML, ' + title, rows)); txt.append('')
    imp = sorted(zip(model.feature_importances_, ml_feature_labels(names)), reverse=True)[:10]
    txt.append('Найважливіші ознаки (внесок у зменшення неоднорідності):'); txt += ['   %.4f  %s' % (v, n) for v, n in imp]
    with open(os.path.join(out, 'results_ml.csv'), 'w', encoding='utf-8-sig', newline='') as f:
        w = csv.writer(f, delimiter=';'); w.writerow(['part', 'file', 'type', 't_f', 't_c', 't_d', 'tau', 'outcome'])
        for r in allrows: w.writerow([r['part'], r['name'], r['type'], fmt(r['tf']), fmt(r['tc']), fmt(r['td']), fmt(r['tau']), r['o']])
    # група Б без дотренування
    if srcb:
        cb = os.path.join(out, 'groupb', 'cache'); fb = files_of(srcb); gx = []
        for f_ in fb:
            ex = extract(f_, cb); ex['name'] = os.path.join(os.path.basename(os.path.dirname(f_)), os.path.basename(f_)); gx.append(ex)
        rowsb = []
        for ex, ts, X in ml_prepare(gx, names):
            if ts is None: rowsb.append((ex['name'], None, None, None, None)); continue
            p = model.predict_proba(X)[:, 1]; td = ml_alert(ts, p, best); ea = base_event(ex)[0]; tc = first_crit(ex)
            rowsb.append((ex['name'], td, ea, tc, (tc - td) if td is not None and tc is not None else None))
        with open(os.path.join(out, 'results_ml_groupb.csv'), 'w', encoding='utf-8-sig', newline='') as f:
            w = csv.writer(f, delimiter=';'); w.writerow(['file', 't_d', 't_any_ERR', 't_c', 'delta'])
            for r in rowsb: w.writerow([r[0], fmt(r[1]), fmt(r[2]), fmt(r[3]), fmt(r[4])])
        det = [r for r in rowsb if r[1] is not None]; wc = [r for r in rowsb if r[3] is not None]
        d = [r[4] for r in wc if r[4] is not None]; l = wilson(len(det), len(rowsb))
        e = [r[2] - r[1] for r in det if r[2] is not None]
        txt += ['', 'Група Б (без дотренування): логів %d; сповіщення %d [%.3f; %.3f]; логів із критичною подією %d, Δ>0 у %d, медіана Δ %s с; логів із ERR %d, сповіщення раніше за перший ERR у %d, медіана (ERR мінус t_d) %s с'
                % (len(rowsb), len(det), l[0], l[1], len(wc), sum(1 for z in d if z > 0), '%.2f' % np.median(d) if d else '-', len(e), sum(1 for z in e if z > 0.05), '%.2f' % np.median(e) if e else '-')]
    open(os.path.join(out, 'summary_ml.txt'), 'w', encoding='utf-8-sig').write('\n'.join(txt)); print('\n'.join(txt))

def mode_own(path, out, a, b):
    """один лог без t_f: еталон t_a+a .. t_a+b, аналіз до першої критичної події + 5 с"""
    os.makedirs(out, exist_ok=True); p = json.load(open(os.path.join(os.path.dirname(out), 'params.json'))) if os.path.exists(os.path.join(os.path.dirname(out), 'params.json')) else {'K': 8, 'P': 3, 'FS': 1}
    ex = extract(path, os.path.join(out, 'cache')); tc = first_crit(ex)
    ex['t_end'] = (tc + 5) if tc else ex['t_end']
    al = detect(ex, p['K'], p['P'], a, b, p['FS'], events=True)
    s = ['Лог %s: t_a %.2f с, критична подія t_c %s, еталон t_a+%g..t_a+%g с, K=%s, P=%s, FS=%s' % (os.path.basename(path), ex['t_a'], fmt(tc), a, b, p['K'], p['P'], p['FS'])]
    for t, n, m, v, z in al[:12]: s.append('  t=%.3f  %-22s еталон %.4g  значення %.4g  відхилення %.1f' % (t, n, m, v, z))
    if al and tc: s.append('Δ = t_c − t_d = %.3f с (перша ознака %s)' % (tc - al[0][0], al[0][1]))
    s.append(''); s.append('Пояснення: ' + explain(ex, al, tc))
    open(os.path.join(out, 'own_report.txt'), 'w', encoding='utf-8-sig').write('\n'.join(s)); print('\n'.join(s))


# ================================================================ діагностика журналу зі звітом
__version__ = '1.3'
DEFAULT_PARAMS = {'K': 6, 'P': 3, 'REF0': 10.0, 'REF1': 15, 'FS': 8}
MIN_FULL = 25.0        # політ коротший за цю межу: еталонне вікно скорочується (правило програми, не частина перевіреного методу)
SHORT_FRAC = 0.2       # скорочене вікно: перші 20 % польоту після АРМ
MIN_EVAL = 5           # менше ознак із достатнім числом еталонних відліків: еталон ненадійний

# ---------------------------------------------------------------- довідники (за документацією ArduPilot)
SUBSYS = {2: 'Radio', 3: 'Compass', 5: 'Radio Failsafe', 6: 'Battery Failsafe', 8: 'GCS Failsafe', 9: 'Fence Failsafe',
          10: 'Flight mode change failure', 11: 'GPS', 12: 'Crash Check', 13: 'Flip mode', 15: 'Parachute', 16: 'EKF Check',
          17: 'EKF Failsafe', 18: 'Barometer', 19: 'CPU Load Watchdog', 20: 'ADSB Failsafe', 21: 'Terrain Data',
          22: 'Navigation', 23: 'Terrain Failsafe', 24: 'EKF Primary changed', 25: 'Thrust Loss Check', 29: 'Vibration Failsafe'}
ECODE = {(2, 0): 'усунено', (2, 2): 'пізній кадр, немає оновлень приймача 2 с', (3, 0): 'усунено',
         (3, 1): 'не ініціалізовано (ймовірно апаратна несправність)', (3, 4): 'нездоровий, помилка читання датчика',
         (5, 0): 'усунено', (5, 1): 'спрацювало', (6, 0): 'усунено', (6, 1): 'спрацювало', (8, 0): 'усунено', (8, 1): 'спрацювало',
         (9, 0): 'усунено', (9, 1): 'порушено висотну межу', (9, 2): 'порушено колову межу', (9, 3): 'порушено обидві межі',
         (9, 4): 'порушено багатокутну межу', (11, 0): 'збій усунено', (11, 2): 'збій GPS',
         (12, 1): 'виявлено удар об землю', (12, 2): 'виявлено втрату керування', (16, 0): 'дисперсію знижено, позиція в нормі',
         (16, 2): 'велика дисперсія, позиція ненадійна', (17, 0): 'усунено', (17, 1): 'спрацювало', (18, 0): 'усунено',
         (18, 4): 'нездоровий, помилка читання датчика', (19, 0): 'усунено', (19, 1): 'спрацював (зазвичай дизарм)',
         (23, 0): 'усунено', (23, 1): 'спрацювало', (24, 0): 'основним став перший EKF', (24, 1): 'основним став другий EKF',
         (25, 0): 'тягу відновлено', (25, 1): 'виявлено втрату тяги', (29, 0): 'компенсацію вібрації вимкнено',
         (29, 1): 'компенсацію вібрації увімкнено'}
EV_NAME = {10: 'АРМ (активація)', 15: 'АРМ (автоматична активація)', 11: 'ДИЗАРМ'}
COPTER_MODES = {0: 'Stabilize', 1: 'Acro', 2: 'AltHold', 3: 'Auto', 4: 'Guided', 5: 'Loiter', 6: 'RTL', 7: 'Circle', 9: 'Land',
                11: 'Drift', 13: 'Sport', 14: 'Flip', 15: 'AutoTune', 16: 'PosHold', 17: 'Brake', 18: 'Throw',
                19: 'Avoid_ADSB', 20: 'Guided_NoGPS', 21: 'Smart_RTL', 22: 'FlowHold', 23: 'Follow', 24: 'ZigZag'}
EXT_MSGS = ['BAT', 'POWR', 'MCU', 'RCOU', 'MOTB', 'RATE', 'XKF3', 'PM', 'ESC', 'CTUN', 'ATT', 'MAG', 'EV', 'PARM']
INST_FIELD = {'BAT': 'Inst', 'ESC': 'Instance', 'XKF3': 'C', 'MAG': 'I'}


def nf(x, d=2):
    """число з десятковою комою"""
    if x is None or (isinstance(x, float) and not np.isfinite(x)): return '-'
    return ('%.' + str(d) + 'f') % x if isinstance(x, (float, np.floating)) else str(x)


def nfc(x, d=2): return nf(x, d).replace('.', ',')


# ---------------------------------------------------------------- читання додаткових повідомлень
def load_ext(path):
    """додаткові повідомлення для розширеного блоку: {(тип, екземпляр): {поле: масив}}"""
    from pymavlink import mavutil
    m = mavutil.mavlink_connection(path); acc = {}; prm = {}
    while True:
        g = m.recv_match(type=EXT_MSGS)
        if g is None: break
        r = g.to_dict(); ty = g.get_type(); r.pop('mavpackettype', None)
        if ty == 'PARM':                                  # параметри апарата: ім'я, значення, час запису
            nm = r.get('Name'); nm = nm.decode(errors='ignore') if isinstance(nm, bytes) else str(nm)
            prm.setdefault(nm.strip('\x00 '), []).append((r['TimeUS'] / 1e6, float(r['Value']))); continue
        inst = r.get(INST_FIELD[ty], 0) if ty in INST_FIELD else 0
        d = acc.setdefault((ty, int(inst) if isinstance(inst, (int, float)) else 0), {})
        d.setdefault('t', []).append(r['TimeUS'] / 1e6)
        for k, v in r.items():
            if k != 'TimeUS' and isinstance(v, (int, float)): d.setdefault(k, []).append(v)
    out = {}
    for key, d in acc.items():
        n = len(d['t'])
        out[key] = {k: np.array(v, float) for k, v in d.items() if len(v) == n}
    out[('_params', 0)] = prm
    return out


def vehicle_param(ext, name, t_ref=None):
    """значення параметра апарата з PARM журналу: останнє не пізніше t_ref (або останнє в журналі); None, якщо не записано"""
    d = E(ext, '_params', 0) or {}
    lst = d.get(name)
    if not lst: return None
    if t_ref is not None:
        before = [v for t, v in lst if t <= t_ref]
        if before: return before[-1]
    return lst[-1][1]


def insts(ext, ty): return sorted(i for (t, i) in ext if t == ty)
def E(ext, ty, i=0): return ext.get((ty, i))


def sel(t, v, a, b):
    m = (t >= a) & (t <= b) & np.isfinite(v)
    return t[m], v[m]


# ---------------------------------------------------------------- вікно еталона
def pick_window(ex, tc, p, ref):
    """правило вікна: за методом роботи t_a+REF0..t_a+REF1; для коротких польотів скорочене; або задане користувачем"""
    if ref: return float(ref[0]), float(ref[1]), 'задано користувачем'
    stop = min(ex['t_end'], tc) if tc else ex['t_end']
    L = stop - ex['t_a']
    if L >= MIN_FULL: return float(p['REF0']), float(p['REF1']), 'за методом роботи'
    return 0.0, round(SHORT_FRAC * max(L, 0.0), 2), 'скорочене: політ %s с коротший за %g с, еталон перші %d %% польоту після АРМ' % (nfc(L, 1), MIN_FULL, int(SHORT_FRAC * 100))


def count_eval(ex, a, b):
    return sum(1 for name, (t, v, fl) in ex['sig'].items()
               if not (EXCL is not None and EXCL.match(name)) and ((t >= ex['t_a'] + a) & (t < ex['t_a'] + b)).sum() >= 20)


# ---------------------------------------------------------------- пороги порогового шару
# Усі значення за замовчуванням взято з документації ArduPilot; для іншого типу техніки їх змінюють файлом --thresholds (див. README).
THRESH_DEFAULT = {
    'vibe_warn': 30.0,        # м/с2, VIBE.VibeX/Y/Z: можливі проблеми (документація, Measuring Vibration / Diagnosing problems using Logs)
    'vibe_crit': 60.0,        # м/с2: майже завжди проблеми з утриманням висоти й позиції
    'hdop_bad': 2.0,          # GPS.HDop: понад 2,0 позиція погана
    'nsats_min': 12,          # GPS.NSats: менше 12 супутників погано
    'clip_any': True,         # VIBE.Clip: будь-який приріст лічильника (досягнення межі 16 g)
    'crash_angle_deg': 30.0,  # розходження кута: умова Crash Check (документація Crash Check)
    'crash_hold_s': 2.0,      # тривалість умови, с (Crash Check)
    'ekf_ratio': 1.0,         # XKF4.SV, SP, SH, SM: значення 1 і більше означає, що вимірювання не пройшло перевірку фільтра
    'batt_low_volt': None,    # В; None означає взяти BATT_LOW_VOLT з параметрів апарата в журналі (залежить від батареї й конфігурації)
    'batt_crt_volt': None,    # В; None означає взяти BATT_CRT_VOLT з параметрів апарата в журналі
    'batt_timer_s': None,     # с; None означає BATT_LOW_TIMER з журналу, а якщо його немає, 10 с
    'batt_capacity_mah': None,  # мА·год; None означає BATT_CAPACITY з параметрів апарата (залежить від батареї)
    'batt_low_mah': None,     # мА·год залишку; None означає BATT_LOW_MAH з журналу (0 вимикає перевірку)
    'batt_crt_mah': None,     # мА·год залишку; None означає BATT_CRT_MAH з журналу (0 вимикає перевірку)
    'health_flags': True,     # прапорці здоров'я IMU.AH, IMU.GH, MAG.Health, BARO.Health і тип фіксації GPS.Status
    'gps_fix_min': 3,         # GPS.Status: 3 означає 3D-фіксацію (документація, журнальні повідомлення GPS)
    'mag_span_warn': 30.0,    # %, розмах довжини вектора поля компаса: сіра зона (документація)
    'mag_span_crit': 60.0,    # %, серйозні завади (документація)
    'rcou_sat_us': None,      # мкс; None вимикає перевірку. Значення задає користувач: від якого виходу на мотор канал вважається насиченим (залежить від налаштувань ESC і MOT_PWM_MAX)
    'rcou_sat_hold_s': 1.0,   # с, тривалість насичення для перевірки rcou_sat_us
    'err_subsys': [2, 3, 5, 6, 8, 9, 10, 11, 12, 16, 17, 18, 19, 23, 24, 25, 29],   # підсистеми ERR, перший ненульовий код яких виводиться в пороговий шар
}
THRESH = dict(THRESH_DEFAULT)
VEHICLE_PARAMS = ['BATT_LOW_VOLT', 'BATT_CRT_VOLT', 'BATT_LOW_TIMER', 'BATT_LOW_MAH', 'BATT_CRT_MAH', 'BATT_CAPACITY', 'BATT_FS_LOW_ACT', 'BATT_FS_CRT_ACT',
                  'FS_CRASH_CHECK', 'FS_EKF_THRESH', 'FS_EKF_ACTION', 'FS_VIBE_ENABLE', 'ANGLE_MAX', 'FS_THR_ENABLE', 'FS_GCS_ENABLE']


def load_thresholds(path):
    """файл порогів JSON: достатньо вказати лише змінювані ключі; невідомий ключ вважається помилкою"""
    with open(path, encoding='utf-8') as f: user = json.load(f)
    bad = [k for k in user if k not in THRESH_DEFAULT]
    if bad: raise SystemExit('Невідомі ключі в %s: %s. Допустимі: %s' % (path, ', '.join(bad), ', '.join(THRESH_DEFAULT)))
    THRESH.update(user)


def thr_src(key, doc='документація ArduPilot'):
    return doc if THRESH[key] == THRESH_DEFAULT[key] else 'задано користувачем'


# ---------------------------------------------------------------- пороговий шар від АРМ
def abs_first(ex, t_a, t_stop, ext=None):
    """пороговий шар: перше виконання умови після АРМ (еталон не потрібен); [(подія, секунди від АРМ, значення, ознака, джерело порога)]"""
    out = []; sig = ex['sig']; ext = ext or {}; T = THRESH

    def first(pattern, cond):
        best = None
        for k, (t, v, _) in sig.items():
            if not re.match(pattern, k): continue
            tt, vv = sel(t, v, t_a, t_stop)
            if not len(vv): continue
            idx = np.where(cond(vv))[0]
            if len(idx) and (best is None or tt[idx[0]] < best[0]): best = (float(tt[idx[0]]), float(vv[idx[0]]), k)
        return best

    def add(label, r, src):
        if r: out.append((label, r[0] - t_a, r[1], r[2], src))
    add('VIBE понад %s м/с² (можливі проблеми)' % nfc(T['vibe_warn'], 0), first(r'VIBE\.Vibe', lambda v: v > T['vibe_warn']), thr_src('vibe_warn'))
    add('VIBE понад %s м/с² (майже завжди проблеми)' % nfc(T['vibe_crit'], 0), first(r'VIBE\.Vibe', lambda v: v > T['vibe_crit']), thr_src('vibe_crit'))
    if T['clip_any']:
        best = None                    # кліпінг накопичувальний: перше збільшення відносно значення на початку польоту
        for k, (t, v, _) in sig.items():
            if not k.startswith('VIBE.Clip'): continue
            tt, vv = sel(t, v, t_a, t_stop)
            if len(vv) > 1:
                idx = np.where(vv > vv[0])[0]
                if len(idx) and (best is None or tt[idx[0]] < best[0]): best = (float(tt[idx[0]]), float(vv[idx[0]]), k)
        add('Clip: перше збільшення (акселерометр досяг межі 16 g)', best, 'документація ArduPilot')
    add('GPS HDop понад %s (позиція погана)' % nfc(T['hdop_bad'], 1), first(r'GPS\.HDop', lambda v: v > T['hdop_bad']), thr_src('hdop_bad'))
    add('GPS менше %d супутників%s' % (T['nsats_min'], ' (документація ArduPilot: кількість супутників нижче 12 погана)' if T['nsats_min'] == THRESH_DEFAULT['nsats_min'] else ''), first(r'GPS\.NSats', lambda v: v < T['nsats_min']), thr_src('nsats_min'))
    add('EKF: відношення інновацій SV, SP, SH або SM від %s (вимірювання відхилено фільтром)' % nfc(T['ekf_ratio'], 1), first(r'XKF4\.(SV|SP|SH|SM)\[', lambda v: v >= T['ekf_ratio']), thr_src('ekf_ratio'))
    at = E(ext, 'ATT', 0)
    if at is not None and all(k in at for k in ('Roll', 'DesRoll', 'Pitch', 'DesPitch')):
        t = at['t']; er = np.maximum(np.abs(at['Roll'] - at['DesRoll']), np.abs(at['Pitch'] - at['DesPitch']))
        m = (t >= t_a) & (t <= t_stop); t2 = t[m]; e2 = er[m]; bad = e2 > T['crash_angle_deg']; hit = None; run0 = None
        for i in range(len(t2)):
            if bad[i]:
                if run0 is None: run0 = i
                if t2[i] - t2[run0] >= T['crash_hold_s']: hit = (float(t2[run0]), float(e2[run0:i + 1].max()), 'ATT.Roll, Pitch'); break
            else: run0 = None
        add('Крен або тангаж розходяться із заданим понад %s° не менше %s с (умова Crash Check)' % (nfc(T['crash_angle_deg'], 0), nfc(T['crash_hold_s'], 0)), hit, thr_src('crash_angle_deg'))
    mb = E(ext, 'MOTB', 0)
    if mb is not None and 'FailFlags' in mb:
        ff = mb['FailFlags'].astype(int); m = (mb['t'] >= t_a) & (mb['t'] <= t_stop) & ((ff & 1) == 1)
        if m.any(): add('MOTB.FailFlags: мотор відмовив (біт 0)', (float(mb['t'][m][0]), 1.0, 'MOTB.FailFlags'), 'документація ArduPilot')
    # батарея: пороги апарата з параметрів у журналі (або задані користувачем), бо залежать від батареї й конфігурації
    tmr = T['batt_timer_s'] if T['batt_timer_s'] is not None else vehicle_param(ext, 'BATT_LOW_TIMER', t_a)
    tmr = 10.0 if tmr is None else float(tmr)
    for key, pname, lab in (('batt_low_volt', 'BATT_LOW_VOLT', 'нижче низького порога'), ('batt_crt_volt', 'BATT_CRT_VOLT', 'нижче критичного порога')):
        lim = T[key]; src = 'задано користувачем'
        if lim is None: lim = vehicle_param(ext, pname, t_a); src = 'параметр апарата %s у журналі' % pname
        if not lim or lim <= 0: continue
        for i in insts(ext, 'BAT'):
            b = E(ext, 'BAT', i)
            if 'Volt' not in b: continue
            m = (b['t'] >= t_a) & (b['t'] <= t_stop); tt = b['t'][m]; vv = b['Volt'][m]; run0 = None; hit = None
            for k in range(len(tt)):
                if vv[k] < lim:
                    if run0 is None: run0 = k
                    if tt[k] - tt[run0] >= tmr: hit = (float(tt[run0]), float(vv[k]), 'BAT[%d].Volt' % i); break
                else: run0 = None
            add('Напруга батареї %s (%s В) понад %s с' % (lab, nfc(lim, 2), nfc(tmr, 0)), hit, src)
    # ємність батареї: залишок = ємність мінус витрачене (BAT.CurrTot, мА·год; одиницю підтверджено порівнянням з інтегралом струму), пороги з параметрів апарата
    cap = T['batt_capacity_mah'] if T['batt_capacity_mah'] is not None else vehicle_param(ext, 'BATT_CAPACITY', t_a)
    if cap and cap > 0:
        b0 = E(ext, 'BAT', 0)
        if b0 is not None and 'CurrTot' in b0:
            for key, pname, lab in (('batt_low_mah', 'BATT_LOW_MAH', 'нижче низького порога'), ('batt_crt_mah', 'BATT_CRT_MAH', 'нижче критичного порога')):
                lim = T[key]; src = 'задано користувачем'
                if lim is None: lim = vehicle_param(ext, pname, t_a); src = 'параметр апарата %s у журналі' % pname
                if not lim or lim <= 0: continue
                m = (b0['t'] >= t_a) & (b0['t'] <= t_stop); tt = b0['t'][m]; rem = cap - b0['CurrTot'][m]; idx = np.where(rem < lim)[0]
                if len(idx): add('Залишок ємності батареї %s (%s мА·год; ємність %s)' % (lab, nfc(lim, 0), nfc(cap, 0)), (float(tt[idx[0]]), float(rem[idx[0]]), 'BAT[0].CurrTot'), src)
    # прапорці здоров'я датчиків і тип фіксації GPS: від АРМ, тобто й у перші 15 с, де статистичного шару ще немає
    if T['health_flags']:
        for lab, pat in (('IMU: акселерометр нездоровий (AH = 0)', r'IMU\.AH'), ('IMU: гіроскоп нездоровий (GH = 0)', r'IMU\.GH'),
                         ('Компас нездоровий (MAG.Health = 0)', r'MAG\.Health'), ('Барометр нездоровий (BARO.Health = 0)', r'BARO\.Health')):
            add(lab, first(pat, lambda v: v < 0.5), 'документація ArduPilot (журнальні повідомлення)')
        add('GPS: тип фіксації нижче %d (немає 3D-фіксації)' % T['gps_fix_min'], first(r'GPS\.Status', lambda v: v < T['gps_fix_min']), thr_src('gps_fix_min'))
    # насичення виходів на мотори: лише якщо користувач задав межу
    if T['rcou_sat_us'] is not None:
        rc = E(ext, 'RCOU', 0)
        if rc is not None:
            best = None
            for k in [k for k in rc if re.fullmatch(r'C\d+', k)]:
                m = (rc['t'] >= t_a) & (rc['t'] <= t_stop); tt = rc['t'][m]; vv = rc[k][m]
                if not len(vv) or vv.mean() <= 1050: continue
                run0 = None
                for i in range(len(tt)):
                    if vv[i] >= T['rcou_sat_us']:
                        if run0 is None: run0 = i
                        if tt[i] - tt[run0] >= T['rcou_sat_hold_s']:
                            if best is None or tt[run0] < best[0]: best = (float(tt[run0]), float(vv[i]), 'RCOU.' + k)
                            break
                    else: run0 = None
            add('Вихід на мотор не менше %s мкс не менше %s с (насичення)' % (nfc(T['rcou_sat_us'], 0), nfc(T['rcou_sat_hold_s'], 0)), best, 'задано користувачем')
    # текстові повідомлення автопілота (MSG): його власні попередження про втрату тяги, дисбаланс за рисканням, аварію й відмови
    for lab, pat in (('Попередження автопілота про втрату тяги', r'(?i)thrust loss'), ('Попередження автопілота про дисбаланс за рисканням', r'(?i)yaw imbalance'),
                     ('Автопілот зафіксував аварію (Crash Check)', r'(?i)^crash:'), ('Повідомлення автопілота про відмову (Failsafe)', r'(?i)failsafe')):
        for t, m in ex.get('msg', []):
            if t_a < t <= t_stop and re.search(pat, str(m)):
                out.append((lab, float(t) - t_a, float('nan'), str(m)[:70], 'повідомлення автопілота MSG')); break
    ER = {}
    for t, sub, c in ex['err']:
        if t > t_a and t <= t_stop and int(sub) in T['err_subsys'] and int(c) != 0 and int(sub) not in ER: ER[int(sub)] = (float(t), int(c))
    for sub, (t, c) in ER.items():
        add('ERR: %s, код %d%s' % (SUBSYS.get(sub, 'підсистема %d' % sub), c, ERR_CAVEAT.get(sub, '')), (t, float(c), 'ERR.%d' % sub), 'документація ArduPilot (таблиця ERR)')
    return sorted(out, key=lambda x: x[1])


ERR_CAVEAT = {24: ' (перемикання основного EKF; саме по собі не завжди відмова, оцінювати разом із записами EKF)',
              10: ' (автопілот не виконав зміну режиму)'}


def abs_params(ext, t_a):
    return [(n, vehicle_param(ext, n, t_a)) for n in VEHICLE_PARAMS]


# ---------------------------------------------------------------- розширені перевірки
def check(name, status, value, basis=''):
    return {'name': name, 'status': status, 'value': value, 'basis': basis}


def ext_checks(ex, ext, t_a, t_last):
    rows = []
    sig = ex['sig']

    def sig_stats(prefix):
        out = []
        for k, (t, v, _) in sig.items():
            if k.startswith(prefix):
                tt, vv = sel(t, v, t_a, t_last)
                if len(vv): out.append((k, tt, vv))
        return out

    # вібрація
    vb = sig_stats('VIBE.Vibe')
    if vb:
        k, tt, vv = max(vb, key=lambda x: x[2].max()); mx = float(vv.max()); tm = float(tt[int(np.argmax(vv))])
        st = 'ТРИВОГА' if mx > THRESH['vibe_warn'] else 'норма'
        txt = 'максимум %s м/с² (%s) на %s с' % (nfc(mx, 1), k, nfc(tm))
        rows.append(check('Вібрація (VIBE)', st, txt + ('; понад 60: майже завжди проблеми з утриманням висоти й позиції' if mx > THRESH['vibe_crit'] else '; понад 30: можливі проблеми' if mx > THRESH['vibe_warn'] else '; нижче 30: зазвичай прийнятно'), 'документація ArduPilot, діагностика за журналами: 30 і 60 м/с²'))
    else:
        rows.append(check('Вібрація (VIBE)', 'не записано', 'повідомлення VIBE відсутнє', ''))
    cl = sig_stats('VIBE.Clip')
    if cl:
        grow = max(float(vv.max() - vv[0]) for _, _, vv in cl); mx = max(float(vv.max()) for _, _, vv in cl)
        rows.append(check('Кліпінг акселерометра (VIBE.Clip)', 'УВАГА' if grow > 0 else 'норма',
                          'лічильник в кінці аналізу %.0f, приріст за політ %.0f' % (mx, grow),
                          'документація: лічильник росте щоразу, коли акселерометр досягає межі 16 g; числового порога немає, тому УВАГА означає будь-який приріст'))
    # GPS
    hd = sig_stats('GPS.HDop[0]')
    if hd:
        _, tt, vv = hd[0]; sh = float((vv > THRESH['hdop_bad']).mean()) * 100
        rows.append(check('GPS: HDop', 'ТРИВОГА' if vv.max() > THRESH['hdop_bad'] else 'норма', 'максимум %s, частка відліків понад 2,0: %s %%' % (nfc(float(vv.max())), nfc(sh, 1)), 'документація: нижче 1,5 дуже добре, понад 2,0 позиція погана'))
    ns = sig_stats('GPS.NSats[0]')
    if ns:
        _, tt, vv = ns[0]
        rows.append(check('GPS: кількість супутників', 'ТРИВОГА' if vv.min() < THRESH['nsats_min'] else 'норма', 'мінімум %.0f' % vv.min(), 'документація: менше 12 супутників погано'))
    if not hd and not ns:
        rows.append(check('GPS: HDop і супутники', 'не записано', 'повідомлення GPS відсутнє', ''))
    # компас
    mg = E(ext, 'MAG', 0)
    if mg is not None and all(k in mg for k in ('MagX', 'MagY', 'MagZ')):
        t = mg['t']; Lm = np.sqrt(mg['MagX'] ** 2 + mg['MagY'] ** 2 + mg['MagZ'] ** 2); tt, vv = sel(t, Lm, t_a, t_last)
        if len(vv) > 20:
            med = float(np.median(vv)); span = (np.percentile(vv, 95) - np.percentile(vv, 5)) / med * 100 if med else float('nan')
            st = 'ТРИВОГА' if span > THRESH['mag_span_crit'] else 'УВАГА' if span > THRESH['mag_span_warn'] else 'норма'
            extra = '' if 120 <= med <= 550 else '; медіана поза типовим діапазоном 120 до 550'
            rows.append(check('Компас: довжина вектора поля', st if not extra or st != 'норма' else 'УВАГА', 'медіана %s, розмах (5 до 95 перцентиль) %s %%%s' % (nfc(med, 0), nfc(span, 1), extra),
                              'документація: коливання до 30 % прийнятні, від 30 до 60 % сіра зона, понад 60 % серйозні завади; оцінка наближена (документація порівнює із зростанням газу)'))
    else:
        rows.append(check('Компас: довжина вектора поля', 'не записано', 'повідомлення MAG (MagX, MagY, MagZ) відсутнє; воно вмикається окремим бітом LOG_BITMASK', ''))
    # живлення
    pw = E(ext, 'POWR', 0)
    if pw is not None and 'Vcc' in pw:
        tt, vv = sel(pw['t'], pw['Vcc'], t_a, t_last)
        if len(vv):
            rg = float(vv.max() - vv.min())
            rows.append(check('Напруга плати (POWR.Vcc)', 'УВАГА' if rg > 0.15 else 'норма', 'діапазон %s В (від %s до %s)' % (nfc(rg, 3), nfc(float(vv.min()), 3), nfc(float(vv.max()), 3)), 'документація: зміни 0,10 до 0,15 В нормальні, більші просідання чи пульсації вказують на завади від спільного живлення'))
    else:
        rows.append(check('Напруга плати (POWR.Vcc)', 'не записано', 'повідомлення POWR відсутнє', ''))
    # батарея
    bi = insts(ext, 'BAT')
    if bi:
        for i in bi:
            b = E(ext, 'BAT', i); tt, vv = sel(b['t'], b['Volt'], t_a, t_last) if 'Volt' in b else (b['t'][:0], b['t'][:0])
            if len(vv):
                cur = sel(b['t'], b['Curr'], t_a, t_last)[1] if 'Curr' in b else np.array([])
                txt = 'напруга: початок %s В, мінімум %s В, кінець %s В' % (nfc(float(vv[0])), nfc(float(vv.min())), nfc(float(vv[-1])))
                if len(cur): txt += '; струм: максимум %s А' % nfc(float(cur.max()), 1)
                if 'RemPct' in b: txt += '; залишок %s %%' % nfc(float(sel(b['t'], b['RemPct'], t_a, t_last)[1][-1]), 0)
                rows.append(check('Батарея %d (BAT)' % i, 'інформація', txt, 'числових порогів у документації немає; подія Battery Failsafe показана в таймлайні'))
    else:
        rows.append(check('Батарея (BAT)', 'не записано', 'повідомлення BAT відсутнє', ''))
    # мотори
    mb = E(ext, 'MOTB', 0)
    if mb is not None and 'FailFlags' in mb:
        ff = mb['FailFlags'].astype(int); tt = mb['t']
        any_fail = bool((ff & 1).any()); fl = tt >= t_a + 15
        unb = float(((ff[fl] & 2) == 0).mean()) * 100 if fl.any() else float('nan')
        st = 'ТРИВОГА' if any_fail else ('УВАГА' if unb > 10 else 'норма')
        rows.append(check('Мотори: MOTB.FailFlags', st, 'біт 0 (мотор відмовив): %s; польоту без прапора «збалансовано» (біт 1): %s %%' % ('так' if any_fail else 'ні', nfc(unb, 1)), 'документація: біт 0 мотор відмовив, біт 1 мотори збалансовані (у нормальному польоті значення 2)'))
    else:
        rows.append(check('Мотори: MOTB.FailFlags', 'не записано', 'повідомлення MOTB відсутнє (вмикається бітом MOTBATT)', ''))
    rc = E(ext, 'RCOU', 0)
    if rc is not None:
        ch = [k for k in rc if re.fullmatch(r'C\d+', k)]; ms = []
        for k in sorted(ch, key=lambda s: int(s[1:])):
            tt, vv = sel(rc['t'], rc[k], t_a + 15, t_last)
            if len(vv) and vv.mean() > 1050: ms.append('%s %.0f' % (k, vv.mean()))
        rows.append(check('Виходи на мотори (RCOU), середні значення в польоті', 'інформація', '; '.join(ms[:8]) if ms else 'активних каналів не знайдено', 'документація: виходи від 1000 (зупинка) до 2000 (повна потужність); дисбаланс видно за розбіжністю між каналами'))
    else:
        rows.append(check('Виходи на мотори (RCOU)', 'не записано', 'повідомлення RCOU відсутнє (вмикається бітом RCOUT)', ''))
    ei = insts(ext, 'ESC')
    if ei:
        for i in ei:
            e = E(ext, 'ESC', i); parts = []
            if 'RPM' in e: parts.append('RPM максимум %.0f' % np.nanmax(e['RPM']))
            if 'Temp' in e: parts.append('температура максимум %s' % nfc(float(np.nanmax(e['Temp'])), 0))
            rows.append(check('ESC %d (телеметрія)' % i, 'інформація', '; '.join(parts), 'числових порогів у документації немає'))
    # відстеження керування
    at = E(ext, 'ATT', 0)
    if at is not None and all(k in at for k in ('Roll', 'DesRoll', 'Pitch', 'DesPitch')):
        t = at['t']; er = np.abs(at['Roll'] - at['DesRoll']); ep = np.abs(at['Pitch'] - at['DesPitch'])
        tr, vr = sel(t, er, t_a, t_last); tp, vp = sel(t, ep, t_a, t_last)
        if len(vr):
            last = t >= t_last - 5
            rows.append(check('Відстеження крену й тангажа (ATT)', 'інформація',
                              'найбільше розходження: крен %s° на %s с, тангаж %s° на %s с; в останні 5 с: %s° і %s°' % (
                                  nfc(float(vr.max()), 1), nfc(float(tr[int(np.argmax(vr))]), 1), nfc(float(vp.max()), 1), nfc(float(tp[int(np.argmax(vp))]), 1),
                                  nfc(float(er[last].max()) if last.any() else float('nan'), 1), nfc(float(ep[last].max()) if last.any() else float('nan'), 1)),
                              'документація: механічна відмова проявляється як раптове розходження DesRoll і Roll, DesPitch і Pitch; числового порога немає'))
    rt = E(ext, 'RATE', 0)
    if rt is not None and all(k in rt for k in ('R', 'RDes', 'P', 'PDes')):
        tr, vr = sel(rt['t'], np.abs(rt['R'] - rt['RDes']), t_a, t_last); tp, vp = sel(rt['t'], np.abs(rt['P'] - rt['PDes']), t_a, t_last)
        if len(vr): rows.append(check('Відстеження кутових швидкостей (RATE)', 'інформація', 'найбільше розходження: крен %s °/с, тангаж %s °/с' % (nfc(float(vr.max()), 1), nfc(float(vp.max()), 1)), 'числових порогів у документації немає'))
    # EKF3
    xi = insts(ext, 'XKF3')
    for i in xi:
        x = E(ext, 'XKF3', i); parts = []
        for k in ('IVN', 'IVE', 'IVD', 'IPN', 'IPE', 'IPD', 'IYAW', 'ErSc'):
            if k in x:
                tt, vv = sel(x['t'], np.abs(x[k]), t_a, t_last)
                if len(vv): parts.append('%s %s' % (k, nfc(float(vv.max()), 2)))
        if parts: rows.append(check('EKF3, ядро %d: найбільші модулі інновацій' % i, 'інформація', '; '.join(parts), 'числових порогів у документації немає'))
    # навантаження
    pm = E(ext, 'PM', 0)
    if pm is not None:
        parts = []; st = 'інформація'
        if 'Load' in pm:
            tt, vv = sel(pm['t'], pm['Load'], t_a, t_last)
            if len(vv): parts.append('навантаження процесора: максимум %s %%' % nfc(float(vv.max()) / 10, 1))
        if 'ErC' in pm:
            tt, vv = sel(pm['t'], pm['ErC'], t_a, t_last)
            if len(vv) and vv.max() > 0: parts.append('лічильник внутрішніх помилок: %.0f' % vv.max()); st = 'УВАГА'
        if 'NLon' in pm:
            tt, vv = sel(pm['t'], pm['NLon'], t_a, t_last)
            if len(vv): parts.append('довгих циклів: %.0f' % vv.sum())
        rows.append(check('Продуктивність (PM)', st, '; '.join(parts), 'Load у десятих частках відсотка; числових порогів у документації немає'))
    mc = E(ext, 'MCU', 0)
    # кінець журналу
    ct = E(ext, 'CTUN', 0); ev = E(ext, 'EV', 0)
    if ct is not None and 'Alt' in ct:
        tt, vv = sel(ct['t'], ct['Alt'], t_a, t_last + 1)
        dis = ev is not None and 'Id' in ev and bool(((ev['Id'] == 11) & (ev['t'] > t_a)).any())
        if len(vv):
            if not dis and vv[-1] > 5:
                rows.append(check('Кінець журналу', 'УВАГА', 'журнал завершується без дизарму на висоті %s м (CTUN.Alt)' % nfc(float(vv[-1]), 1), 'документація: раптовий обрив журналу в польоті характерний для просідання живлення; перевірити POWR.Vcc і BAT; поріг 5 м обрано в програмі'))
            else:
                rows.append(check('Кінець журналу', 'норма' if dis else 'інформація', ('є запис дизарму' if dis else 'висота наприкінці %s м' % nfc(float(vv[-1]), 1)), ''))
    return rows


# ---------------------------------------------------------------- таймлайн
def timeline(ex, ext, t_a, t_last):
    ev = []
    e = E(ext, 'EV', 0)
    if e is not None and 'Id' in e:
        for t, i in zip(e['t'], e['Id']):
            if int(i) in EV_NAME and t >= t_a - 1: ev.append((float(t), 'подія', EV_NAME[int(i)], 'ok'))
    for t, s, c in ex['err']:
        if t >= t_a - 1:
            nm = SUBSYS.get(int(s), 'підсистема %d' % s); tx = ECODE.get((int(s), int(c)), 'ECode %d' % c)
            ev.append((float(t), 'ERR', '%s (%d), код %d: %s' % (nm, s, c, tx), 'ok' if c == 0 else 'bad'))
    for t, m in ex['mode']:
        if t >= t_a - 1 and m is not None: ev.append((float(t), 'режим', 'режим %s (Copter)' % COPTER_MODES.get(int(m), str(m)), 'ok'))
    for t, m in ex['msg']:
        if t >= t_a - 1: ev.append((float(t), 'MSG', str(m), 'warn' if re.search(r'(?i)loss|imbalance|fail|error|crash|low', str(m)) else 'ok'))
    ev.sort(key=lambda x: x[0])
    return ev[:150]


# ---------------------------------------------------------------- графіки (SVG без залежностей)
COLORS = ['#0d47a1', '#8e24aa', '#00acc1', '#6d4c41', '#ec407a', '#546e7a', '#7cb342', '#fbc02d']   # синій, пурпурний, бірюзовий, коричневий, рожевий, сірий, салатовий, жовтий; червоний, зелений і чорний залишено для позначок АРМ, t_d, t_c


def nice_ticks(lo, hi, n=5):
    if not np.isfinite(lo) or not np.isfinite(hi) or hi <= lo: return [lo]
    step = (hi - lo) / n; mag = 10 ** np.floor(np.log10(step))
    for m in (1, 2, 2.5, 5, 10):
        if step <= m * mag: step = m * mag; break
    s = np.ceil(lo / step) * step
    return [s + i * step for i in range(int((hi - s) / step + 1e-9) + 1)]


def decimate(t, v, nb=400):
    n = len(t)
    if n <= 2 * nb: return t, v
    idx = np.linspace(0, n, nb + 1).astype(int); out = []
    for a, b in zip(idx[:-1], idx[1:]):
        if b <= a: continue
        seg = v[a:b]; out += sorted({a + int(np.argmin(seg)), a + int(np.argmax(seg))})
    out = np.array(out); return t[out], v[out]


def svg_plot(title, series, x0, x1, hl=(), vl=(), shade=None, w=920, h=230):
    L, R, T, B = 62, 14, 28, 32; pw, ph = w - L - R, h - T - B; clean = []; ys = []
    for lab, t, v, col in series:
        m = (t >= x0) & (t <= x1) & np.isfinite(v)
        if m.sum() < 2: continue
        tt, vv = decimate(t[m], v[m]); dash = '6,3' if re.search(r'\[1\]$', lab) or lab.startswith(('Des', 'DAlt')) else None   # штрих: другий екземпляр датчика або задане значення
        clean.append((lab, tt, vv, col, dash)); ys += [float(vv.min()), float(vv.max())]
    if not clean: return ''
    ymin, ymax = min(ys), max(ys); span = (ymax - ymin) or max(abs(ymax), 1.0)
    for y, _, _ in hl:
        if ymin - span <= y <= ymax + span: ymin, ymax = min(ymin, y), max(ymax, y)
    pad = (ymax - ymin) * 0.06 or 1.0; ymin -= pad; ymax += pad
    X = lambda t: L + (t - x0) / ((x1 - x0) or 1) * pw
    Y = lambda v: T + (1 - (v - ymin) / ((ymax - ymin) or 1)) * ph
    s = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 %d %d" width="100%%" style="max-width:%dpx;background:#fff;border:1px solid #ddd">' % (w, h, w),
         '<text x="%d" y="16" font-size="13" font-weight="bold" fill="#222">%s</text>' % (L, html.escape(title))]
    if shade and shade[1] > x0 and shade[0] < x1:
        a, b = max(shade[0], x0), min(shade[1], x1)
        s.append('<rect x="%.1f" y="%d" width="%.1f" height="%d" fill="#fff3b0" opacity="0.7"/>' % (X(a), T, max(X(b) - X(a), 1), ph))
    for yv in nice_ticks(ymin, ymax, 4):
        s.append('<line x1="%d" x2="%d" y1="%.1f" y2="%.1f" stroke="#eee"/><text x="%d" y="%.1f" font-size="10" text-anchor="end" fill="#555">%s</text>' % (L, L + pw, Y(yv), Y(yv), L - 4, Y(yv) + 3, ('%g' % round(yv, 3)).replace('.', ',')))
    for xv in nice_ticks(x0, x1, 6):
        s.append('<line x1="%.1f" x2="%.1f" y1="%d" y2="%d" stroke="#f3f3f3"/><text x="%.1f" y="%d" font-size="10" text-anchor="middle" fill="#555">%s</text>' % (X(xv), X(xv), T, T + ph, X(xv), h - 14, ('%g' % round(xv, 1)).replace('.', ',')))
    s.append('<rect x="%d" y="%d" width="%d" height="%d" fill="none" stroke="#999"/>' % (L, T, pw, ph))
    for y, lab, col in hl:
        if ymin <= y <= ymax: s.append('<line x1="%d" x2="%d" y1="%.1f" y2="%.1f" stroke="%s" stroke-dasharray="5,3"/><text x="%d" y="%.1f" font-size="10" text-anchor="end" fill="%s">%s</text>' % (L, L + pw, Y(y), Y(y), col, L + pw - 3, Y(y) - 3, col, html.escape(lab)))
    for t, lab, col in vl:
        if t is not None and x0 <= t <= x1: s.append('<line x1="%.1f" x2="%.1f" y1="%d" y2="%d" stroke="%s" stroke-width="1.5"/><text x="%.1f" y="%d" font-size="10" fill="%s">%s</text>' % (X(t), X(t), T, T + ph, col, X(t) + 3, T + 11, col, html.escape(lab)))
    step = 92
    for i, (lab, tt, vv, col, dash) in enumerate(clean):
        pts = ' '.join('%.1f,%.1f' % (X(a), Y(b)) for a, b in zip(tt, vv)); da = ' stroke-dasharray="%s"' % dash if dash else ''
        s.append('<polyline fill="none" stroke="%s" stroke-width="1.5"%s points="%s"/>' % (col, da, pts))
        x = L + pw - 6 - step * (len(clean) - i)
        s.append('<line x1="%d" x2="%d" y1="%d" y2="%d" stroke="%s" stroke-width="2"%s/><text x="%d" y="%d" font-size="10" fill="#222">%s</text>' % (x, x + 14, h - 5, h - 5, col, da, x + 17, h - 2, html.escape(lab)))
    s.append('<text x="%d" y="%d" font-size="10" fill="#555">час журналу, с</text></svg>' % (L, h - 2))
    return '\n'.join(s)


# ---------------------------------------------------------------- аналіз одного журналу

# ---------------------------------------------------------------- журнали з кількома польотами
MIN_FLIGHT_GAP = 0.0


def flights_from_ev(ext, t_log_end):
    """польоти як пари АРМ (EV 10 або 15) і ДИЗАРМ (EV 11); повторна активація в межах польоту ігнорується; політ без дизарму триває до кінця журналу"""
    e = E(ext, 'EV', 0)
    if e is None or 'Id' not in e: return []
    ev = sorted((float(t), 'a' if int(i) in (10, 15) else 'd') for t, i in zip(e['t'], e['Id']) if int(i) in (10, 15, 11))
    fl = []; cur = None
    for t, k in ev:
        if k == 'a':
            if cur is None: cur = t
        elif cur is not None: fl.append((cur, t)); cur = None
    if cur is not None: fl.append((cur, t_log_end))
    return fl


def segment_ex(ex, t_a, t_end):
    """копія розбору журналу для одного польоту: свої t_a і t_end і записи ERR цього польоту"""
    s = dict(ex); s['t_a'] = t_a; s['t_end'] = t_end
    s['err'] = [x for x in ex['err'] if t_a <= x[0] <= t_end + 1.0]
    return s


def analyze(path, p, ref=None, use_ext=True, cache=None, seg=None, ext=None, t_next=None):
    res = {'path': path, 'error': None}
    try: ex = extract(path, None)
    except Exception:                                # пошкоджений файл кешу (напр. перервано запис): розбір без кешу
        saved = os.environ.pop('DET2_CACHE', None)
        try: ex = extract(path, None)
        finally:
            if saved: os.environ['DET2_CACHE'] = saved
    if seg: ex = segment_ex(ex, seg[0], seg[1])
    res['ex'] = ex; t_a = ex['t_a']
    tc = first_crit(ex); res['tc'] = tc
    a, b, how = pick_window(ex, tc, p, ref); res['win'] = (a, b, how)
    res['n_eval'] = count_eval(ex, a, b)
    al = detect(ex, p['K'], p['P'], a, b, p['FS'], events=True); res['al'] = al
    res['td'] = al[0][0] if al else None
    res['cls'] = classify(al); res['explain'] = explain(ex, al, tc)
    res['delta'] = (tc - res['td']) if (tc is not None and res['td'] is not None) else None
    name = ex['name']; ty = log_type(name); nfail = ty == 'No Failure'
    res['type'] = ty
    res['tau'] = (res['td'] - ex['t_f']) if (res['td'] is not None and ex['t_f'] is not None) else None
    res['outcome'] = outcome(res['td'], ex['t_f'], nfail) if (ex['t_f'] is not None or nfail) else ''
    res['ext'] = None; res['checks'] = []
    if ext is None: ext = {}
    if use_ext and not ext:
        try: ext = load_ext(path)
        except Exception as e: res['ext_error'] = str(e)
    res['ext'] = ext
    at = E(ext, 'ATT', 0)
    t_last = float(at['t'][-1]) if at is not None else float(ex['t_end'])
    if t_next is not None: t_last = min(t_last, t_next)         # політ у журналі з кількома польотами: події до початку наступного
    res['t_last'] = t_last
    dis = None; e_ = E(ext, 'EV', 0)                  # розширений аналіз і графіки: до першого дизарму після АРМ плюс 5 с
    if e_ is not None and 'Id' in e_:
        d_ = e_['t'][(e_['Id'] == 11) & (e_['t'] > t_a)]
        if len(d_): dis = float(d_.min())
    t_stop = min(t_last, dis + 5) if dis else t_last
    res['t_stop'] = t_stop
    res['abs'] = abs_first(ex, t_a, t_stop, ext)
    res['vparams'] = abs_params(ext, t_a) if ext else []
    if use_ext: res['checks'] = ext_checks(ex, ext, t_a, t_stop)
    res['timeline'] = timeline(ex, ext, t_a, t_last)
    if t_next is not None: res['timeline'] = [x for x in res['timeline'] if x[0] <= t_next]
    return res


# ---------------------------------------------------------------- звіти
CSS = '''body{font-family:Arial,Helvetica,sans-serif;max-width:980px;margin:20px auto;padding:0 12px;color:#222}
h1{font-size:22px}h2{font-size:17px;border-bottom:1px solid #ccc;padding-bottom:3px;margin-top:28px}table{border-collapse:collapse;width:100%;font-size:13px;margin:8px 0}
td,th{border:1px solid #ccc;padding:4px 6px;vertical-align:top}th{background:#f2f2f2;text-align:left}.bad{background:#fde0dd}.warn{background:#fff3cd}.ok{background:#fff}.gray{color:#666}
.st-ТРИВОГА{background:#f8c4c0;font-weight:bold}.st-УВАГА{background:#fff3cd;font-weight:bold}.st-норма{background:#d9f0d3}.st-інформація{background:#eef}.st-не{background:#eee;color:#555}
.box{background:#f7f7f7;border:1px solid #ddd;padding:8px 10px;margin:8px 0;font-size:13px}svg{margin:6px 0}
.foot{margin-top:36px;border-top:2px solid #ccc;padding-top:6px;font-size:12px;color:#444}.foot h3{font-size:13px;margin:4px 0}.foot table{font-size:12px}.foot td,.foot th{padding:2px 5px}'''


def alert_signal_plot(res, p):
    ex = res['ex']; al = res['al']
    if not al: return ''
    t0, name, med, val, z = al[0]
    if name not in ex['sig']: return ''
    t, v, floor = ex['sig'][name]; a, b, _ = res['win']
    fs = 1.0 if re.match(r'(IMU\.(AH|GH)|MAG\.Health|BARO\.Health|GPS\.Status|GPS\.NSats|VIBE\.Clip)\[', name) else p['FS']
    m0 = (t >= ex['t_a'] + a) & (t < ex['t_a'] + b); thr = max(p['K'] * float(np.std(v[m0])), floor * fs) if m0.sum() else floor * fs
    x0 = max(ex['t_a'] - 2, float(t.min())); x1 = min(max(t0 + 20, (res['tc'] or t0) + 5), res['t_stop'])
    vl = [(ex['t_a'], 't_a', '#1e7b1e'), (t0, 't_d', '#d62728'), (res['tc'], 't_c', '#000')]
    hl = [(med, 'еталон', '#1e7b1e'), (med + thr, 'поріг', '#d62728'), (med - thr, 'поріг', '#d62728')]
    return svg_plot('Ознака першого сповіщення: %s (жовта смуга: еталонне вікно)' % name, [(name, t, v, COLORS[0])], x0, x1, hl, vl, (ex['t_a'] + a, ex['t_a'] + b))


def ext_plots(res):
    ex = res['ex']; ext = res['ext']; t_a = ex['t_a']; t_last = res['t_stop']; x0 = t_a - 2; out = []
    vl = [(t_a, 'АРМ', '#1e7b1e'), (res['td'], 't_d', '#d62728'), (res['tc'], 't_c', '#000')]
    vib = [(k, t, v, COLORS['XYZ'.find(k[9]) % 8]) for k, (t, v, _) in [x for x in ex['sig'].items() if x[0].startswith('VIBE.Vibe')]]   # колір за віссю X, Y, Z; штрих для другого екземпляра
    if vib: out.append(svg_plot('Вібрація VIBE, м/с²', vib, x0, t_last, [(30, '30', '#b36b00'), (60, '60', '#d62728')], vl))
    for i in insts(ext, 'BAT'):
        b = E(ext, 'BAT', i)
        ser = [('Volt', b['t'], b['Volt'], COLORS[0])] if 'Volt' in b else []
        if ser: out.append(svg_plot('Батарея %d: напруга, В' % i, ser, x0, t_last, (), vl))
        if 'Curr' in b: out.append(svg_plot('Батарея %d: струм, А' % i, [('Curr', b['t'], b['Curr'], COLORS[1])], x0, t_last, (), vl))
    pw = E(ext, 'POWR', 0)
    if pw is not None and 'Vcc' in pw: out.append(svg_plot('Напруга плати POWR.Vcc, В', [('Vcc', pw['t'], pw['Vcc'], COLORS[2])], x0, t_last, (), vl))
    rc = E(ext, 'RCOU', 0)
    if rc is not None:
        ch = sorted([k for k in rc if re.fullmatch(r'C\d+', k) and np.nanmean(rc[k]) > 1050], key=lambda s: int(s[1:]))[:8]
        if ch: out.append(svg_plot('Виходи на мотори RCOU, мкс', [(k, rc['t'], rc[k], COLORS[j % 8]) for j, k in enumerate(ch)], x0, t_last, (), vl))
    at = E(ext, 'ATT', 0)
    if at is not None and 'Roll' in at and 'DesRoll' in at:
        out.append(svg_plot('Відстеження: Roll і DesRoll, градуси', [('Roll', at['t'], at['Roll'], COLORS[0]), ('DesRoll', at['t'], at['DesRoll'], COLORS[1])], x0, t_last, (), vl))
        out.append(svg_plot('Відстеження: Pitch і DesPitch, градуси', [('Pitch', at['t'], at['Pitch'], COLORS[0]), ('DesPitch', at['t'], at['DesPitch'], COLORS[1])], x0, t_last, (), vl))
    ct = E(ext, 'CTUN', 0)
    if ct is not None and 'Alt' in ct:
        ser = [('Alt', ct['t'], ct['Alt'], COLORS[0])] + ([('DAlt', ct['t'], ct['DAlt'], COLORS[1])] if 'DAlt' in ct else [])
        out.append(svg_plot('Висота CTUN, м', ser, x0, t_last, (), vl))
    return [o for o in out if o]



# ---------------------------------------------------------------- астрономічний час за GPS
GPS_LEAP_S = 18                 # різниця GPS і UTC, с (з 2017 р.); змінюється лише при введенні нової високосної секунди
GPS_EPOCH_POSIX = 315964800     # 06.01.1980 00:00:00 UTC


def gps_clock(path):
    """відповідність часу журналу (с) і астрономічного часу UTC за записами GPS (GWk, GMS); None, якщо GPS-часу в журналі немає"""
    try:
        from pymavlink import mavutil
        m = mavutil.mavlink_connection(path); tt = []; uu = []
        while True:
            x = m.recv_match(type='GPS', blocking=False)
            if x is None: break
            d = x.to_dict(); wk = d.get('GWk', 0); ms = d.get('GMS', 0)
            if wk and wk > 0 and ms and ms > 0:
                tt.append(d['TimeUS'] / 1e6); uu.append(GPS_EPOCH_POSIX + wk * 604800 + ms / 1000.0 - GPS_LEAP_S)
        if not tt: return None
        return {'t': np.array(tt), 'u': np.array(uu)}
    except Exception:
        return None


def clock_at(clock, t, max_gap=120.0):
    """астрономічний час (POSIX, с) для часу журналу t; None, якщо ближчий запис GPS далі за max_gap секунд"""
    if not clock or t is None: return None
    i = int(np.searchsorted(clock['t'], t)); c = [j for j in (i - 1, i) if 0 <= j < len(clock['t'])]
    j = min(c, key=lambda k: abs(clock['t'][k] - t))
    if abs(clock['t'][j] - t) > max_gap: return None
    return float(clock['u'][j] + (t - clock['t'][j]))


def fmt_utc(clock, t, date=False):
    u = clock_at(clock, t)
    if u is None: return ''
    d = datetime.datetime.fromtimestamp(u, datetime.timezone.utc)
    return d.strftime('%d.%m.%Y %H:%M:%S.') + '%d' % (d.microsecond // 100000) if date else d.strftime('%H:%M:%S.') + '%d' % (d.microsecond // 100000)


def add_utc(text, clock):
    """до фрагментів «на 87,30 с» у тексті перевірок додається час UTC"""
    if not clock: return text
    def f(mo):
        t = float(mo.group(1).replace(',', '.')); u = fmt_utc(clock, t)
        return mo.group(0) + (' (%s UTC)' % u if u else '')
    return re.sub(r'на (\d+(?:,\d+)?) с(?![\w/])', f, text)


# ---------------------------------------------------------------- загальний висновок і довідка
# напрями перевірки: (ключ, назва, регулярний вираз за текстом події або назвою перевірки, на що звернути увагу)
AREAS = [
    ('vibe', 'вібрація', r'VIBE|Вібрація|Clip|Клінг', 'Перевірити баланс і стан гвинтів, кріплення та демпфування польотного контролера, підшипники моторів. За документацією ArduPilot вібрація понад 30 м/с² означає можливі проблеми, понад 60 м/с² майже завжди проблеми з утриманням висоти й позиції; досягнення межі акселерометра (Clip) означає, що вимірювання спотворено.'),
    ('att', 'орієнтація й керування', r'Крен|тангаж|Crash|аварі|Відстеження крену|Відстеження кутових', 'Розходження фактичного й заданого кута свідчить про втрату керування орієнтацією. Напрями перевірки: мотори, регулятори ESC, гвинти, налаштування контурів керування, дії пілота. Запис Crash Check означає, що автопілот сам розпізнав аварію й вимкнув мотори.'),
    ('motor', 'мотори й силова установка', r'MOTB|мотор|Мотор|RCOU|Виходи на мотори|thrust|Thrust|yaw imbalance', 'Перевірити мотори, регулятори ESC, гвинти й проводку. Прапорці MOTB і розбіжність виходів RCOU між каналами можуть вказувати на втрату тяги або дисбаланс.'),
    ('ekf', 'навігаційний фільтр (EKF)', r'EKF|XKF|SV, SP', 'Фільтр відхиляв вимірювання або перемикав ядро. Можливі причини: вібрація, магнітні завади, якість GPS. Саме по собі перемикання ядра не завжди означає відмову, його оцінюють разом із записами EKF.'),
    ('gps', 'GPS', r'GPS|супутник|HDop|фіксац', 'Перевірити положення антени GPS, екранування й радіозавади. За документацією ArduPilot менше 12 супутників і HDop понад 2,0 погані. У приміщенні й у симуляції ці ознаки очікувані.'),
    ('mag', 'компас', r'Компас|компас|MAG', 'Перевірити відстань компаса до силових кабелів і моторів, повторити калібрування. Розмах довжини вектора поля понад 30 % потребує уваги, понад 60 % означає серйозні завади.'),
    ('batt', 'батарея й живлення', r'Батаре|батаре|BAT|Напруга|POWR|ємност', 'Перевірити стан і налаштування батареї (BATT_LOW_VOLT, BATT_CRT_VOLT, BATT_CAPACITY, BATT_LOW_MAH) і живлення польотного контролера. Пороги залежать від типу й ємності батареї.'),
    ('radio', 'радіоканал і наземна станція', r'RC|радіо|Радіо|Radio|GCS', 'Перевірити радіоканал і налаштування FS_THR_ENABLE, FS_GCS_ENABLE.'),
    ('sensor', 'датчики IMU, барометр', r'IMU|BARO|Барометр|прапорц|Health|здоров', 'Ознака збою датчика: перевірити датчик, його живлення й кріплення.'),
]
STATUS_BAD = ('ТРИВОГА', 'УВАГА')


def conclusion_text(res, p):
    """загальний висновок за правилами; повертає (заголовок підсумку, список абзаців, список напрямів [(назва, перший час, джерела, увага)])"""
    ex = res['ex']; t_a = ex['t_a']; clock = res.get('clock'); al = res['al']; tc = res['tc']; chk = res.get('checks') or []
    def when(t):
        u = fmt_utc(clock, t)
        return '%s с після АРМ%s' % (nfc(t - t_a, 2), (', %s UTC' % u) if u else '')
    hits = {}                      # напрям: [час, джерела]
    def add(area_text, t, src, layer):
        for key, name, rx, att in AREAS:
            if re.search(rx, area_text):
                h = hits.setdefault(key, [None, [], set()])
                if t is not None and (h[0] is None or t < h[0]): h[0] = t
                h[1].append(src); h[2].add(layer); return
    for tx, dt, v, k, srcp in res.get('abs', []): add(tx + ' ' + k, t_a + dt, tx, 'abs')
    for t, n, m, v, z in al: add(GROUP_NAME.get(feature_group(n), '') + ' ' + n, t, n, 'stat')
    for c in chk:
        if c['status'].split()[0] in STATUS_BAD: add(c['name'], None, '%s (%s)' % (c['name'], c['status'].split()[0]), 'chk')
    first = []
    if res.get('abs'): first.append(('пороговий шар', t_a + min(x[1] for x in res['abs'])))
    if al: first.append(('статистичний шар', al[0][0]))
    if tc is not None: first.append(('критична подія', tc))
    n_bad = sum(1 for c in chk if c['status'].split()[0] in STATUS_BAD)
    par = []
    if not hits and not al and tc is None and not res.get('abs') and n_bad == 0:
        head = 'Ознак несправності за правилами програми не виявлено.'
        par.append('Це не доказ справності апарата: програма не перевіряє те, що названо в розділі 7, а еталон і пороги мають межі застосування.')
    else:
        head = 'У журналі є ознаки, що потребують перевірки.'
        parts = []
        if res.get('abs'): parts.append('пороговий шар: %d подій' % len(res['abs']))
        if al: parts.append('статистичний шар: сповіщення на %s' % when(al[0][0]))
        if n_bad: parts.append('розширені перевірки: %d зі статусом ТРИВОГА або УВАГА' % n_bad)
        par.append('Результати: ' + '; '.join(parts) + '.')
        if tc is not None:
            par.append('Критична подія (запис ERR, що означає аварійний стан): на %s.' % when(tc) + (' Попередження статистичного шару випередило її на %s с.' % nfc(res['delta'], 1) if res.get('delta') is not None and res['delta'] > 0 and not res['win'][2].startswith('скорочене') else ''))
        ev = res.get('timeline') or []
        dis = [t for t, ty, tx, cls in ev if 'ДИЗАРМ' in tx]
        if dis: par.append('Журнал завершується дизармом на %s.' % when(dis[-1]))
    if res['win'][2].startswith('скорочене'):
        par.append('Еталон узято зі скороченого вікна (%s). У цьому вікні апарат міг бути на землі на холостому ході, тому перше сповіщення статистичного шару могло бути спричинене переходом до польоту (зліт), а не несправністю. Порівняйте час сповіщення з моментом зльоту (різке збільшення виходів на мотори, розділ 5).' % res['win'][2].split(': ', 1)[1])
    out = []; short = res['win'][2].startswith('скорочене')
    for key, name, rx, att in AREAS:
        if key in hits:
            t, src, layers = hits[key]; seen = []
            for x in src:
                if x not in seen: seen.append(x)
            if short and layers == {'stat'}: att = 'Можливо, ознака пов\'язана зі зльотом, а не з несправністю (еталон узято зі скороченого вікна). ' + att
            out.append((name, t, seen[:3], att))
    if 'gps' in hits and any(re.search(r'(?i)spoof|jamm', tx) for t, ty, tx, cls in (res.get('timeline') or [])):
        out = [(n, t, sr, (a + ' У журналі є повідомлення про підміну (spoofing) сигналу GPS: втрата позиції може бути наслідком радіоелектронної дії, а не відмови апарата.') if n == 'GPS' else a) for n, t, sr, a in out]
    out.sort(key=lambda r: (r[1] is None, r[1] if r[1] is not None else 0))
    return head, par, out, when


def legend_items(res, p):
    """довідка до умовних позначень звіту (назви полів ArduPilot не пояснюються, їх дає документація ArduPilot)"""
    ex = res['ex']
    L = [('АРМ', 'увімкнення моторів (активація). Час АРМ береться із запису EV журналу (код 10 або 15).'),
         ('t_a', 'момент АРМ за годинником журналу, с від початку журналу.'),
         ('t_end', 'кінець аналізу: дизарм або останній запис журналу.'),
         ('t_d', 'момент першого сповіщення статистичного шару, с від початку журналу.'),
         ('t_c', 'критична подія: перший запис ERR після АРМ з підсистем, що означають аварійний стан (радіо, GPS, EKF, відмова мотора або Crash Check), з ненульовим кодом.'),
         ('Δ = t_c − t_d', 'випередження: на скільки секунд перше сповіщення статистичного шару передує критичній події.'),
         ('Еталонне вікно', 'відрізок польоту, за яким визначається «нормальна» поведінка ознаки: медіана й розкид значень у цьому вікні.'),
         ('K', 'множник стандартного відхилення еталона (для ознаки порогом є K·σ, де σ стандартне відхилення значень в еталоні).'),
         ('FS', 'множник мінімального відхилення ознаки: поріг не може бути меншим за FS · мінімальне відхилення, щоб майже сталі ознаки не давали хибних сповіщень.'),
         ('P', 'скільки відліків підряд мають виходити за поріг, щоб ознака спрацювала.'),
         ('Відхилення в одиницях порога', 'у скільки разів відхилення від медіани еталона перевищує поріг; значення 99 мають події радіоканалу, для яких порога немає.'),
         ('Пороговий шар', 'перевірка умов із документації ArduPilot від моменту АРМ; не потребує еталона.'),
         ('Статистичний шар', 'виявлення відхилень від еталона самого журналу; діє після завершення еталонного вікна.'),
         ('Етап', 'до чи після завершення еталонного вікна відбулась подія порогового шару.'),
         ('Кандидати класу', 'групи ознак (датчик або підсистема) у порядку, в якому в них з\'явилися відхилення. Це підказка, де шукати, а не діагноз.'),
         ('ТРИВОГА, УВАГА, норма, інформація, не записано', 'статус розширеної перевірки: ТРИВОГА означає перевищення критичної межі з документації, УВАГА проміжну зону або подію без числового порога, норма в межах, інформація показник без числового порога, не записано повідомлення немає в журналі (це не означає норму).'),
         ('UTC', 'всесвітній координований час за GPS (GPS-час мінус %d с). Є лише в журналах із записами GPS, що містять тиждень і мілісекунди тижня. Київський час: UTC+2 взимку, UTC+3 влітку.' % GPS_LEAP_S)]
    if ex.get('t_f') is not None:
        L.insert(5, ('t_f, τ', 'момент зміни параметрів SIM_* (лише для оцінювання на симуляційних журналах) і запізнення τ = t_d − t_f.'))
    return L


def phase(dt, start):
    """етап польоту, до якого належить подія порогового шару; start: секунди від АРМ до початку статистичного аналізу"""
    return 'до %s с, статистичного шару ще немає' % nfc(start, 1) if dt < start else 'після %s с, діє і статистичний шар' % nfc(start, 1)


def limits_text(res, p):
    a, b, how = res['win']; s = []
    s.append('Статистичний аналіз починається через %g с після АРМ (кінець еталонного вікна). Перші %g с польоту, зокрема зліт і початок набору висоти, статистичним шаром не перевірялись: у цьому відрізку працюють пороговий шар (розділ 2 звіту) і події з розділу 4.' % (b, b))
    s.append('Набір ознак статистичного детектора охоплює датчики IMU, компас, барометр, GPS, навігаційний фільтр, вібрацію та події радіоканалу. Відмови батареї й силової установки детектором кількісно не перевірялись, бо в наборах даних BASiC, RAPIDGUARD і IMUFUZZER немає розмічених журналів із такими відмовами.')
    s.append('Пороговий шар охоплює умови, для яких документація ArduPilot дає числові пороги, і події, які автопілот записує як ERR або MSG. Він не перевіряє розрахунок позиції без GPS (Dead Reckoning) і незалежний сторожовий таймер; телеметрія ESC і температури подані лише як довідка; насичення виходів на мотори перевіряється лише за межею, яку задає користувач; пороги батареї беруться з параметрів апарата в журналі або задаються користувачем, бо залежать від батареї й конфігурації. Повнота охоплення всіх причин аварії не стверджується.')
    s.append('Пороговий шар і розширений блок (розділ 5) діагностичні: пороги взято з документації ArduPilot там, де вони є; його точність не оцінювалась і в кількісні результати методу не входить. Повідомлення, яких немає в журналі, позначено «не записано» і не означають норму.')
    if res['win'][2] != 'за методом роботи':
        s.append('Вікно еталона: %s. Правило скорочення вікна для коротких польотів є можливістю програми, не частиною перевіреного методу.' % how)
    return s



# ---------------------------------------------------------------- пояснення до записів ERR
# (що означає запис, де дивитися в журналі, що перевірити); тексти спираються на документацію ArduPilot (ERR_HELP_SRC);
# ознаки, яких немає в документації, позначено в тексті прямо
ERR_HELP = {
    2: ('Код 2: приймач не оновлював дані 2 с (запізнілий кадр). Код 0: стан відновлено.',
        'RCIN навколо події; чи за нею йде ERR 5 (Radio Failsafe) і повідомлення MSG про failsafe.',
        'FS_THR_ENABLE, FS_THR_VALUE, FS_OPTIONS у PARM; стан радіоканалу між передавачем і приймачем.'),
    3: ('Код 1: помилка ініціалізації компаса. Код 4: компас нездоровий (помилка читання датчика).',
        'MAG.Health і поле MAG навколо події.',
        'підключення компаса, його відстань до силових кабелів і моторів, повторне калібрування.'),
    5: ('Радіо failsafe: втрачено зв\'язок між передавачем і приймачем, або пілот опустив канал газу нижче FS_THR_VALUE. Дію (нічого, посадка, RTL, SmartRTL) задає FS_THR_ENABLE.',
        'MSG «Radio Failsafe»; MODE одразу після події (RTL, Land, SmartRTL); RCIN.C3 та інші канали.',
        'FS_THR_ENABLE (1 RTL, 3 Land, 4 SmartRTL або RTL, 5 SmartRTL або Land), FS_THR_VALUE (діапазон 910 до 1100 мкс), FS_OPTIONS (біт 0: у Auto продовжити місію; біт 2: у Guided; біт 3: продовжити посадку). '
        'Якщо RCIN.C3 не опустився до FS_THR_VALUE, причина не в значенні газу: початок втрати зв\'язку за каналами RCIN не відновлюється.'),
    6: ('Батарейний failsafe: напруга нижче BATT_LOW_VOLT або залишок ємності нижче BATT_LOW_MAH; критичні пороги BATT_CRT_VOLT і BATT_CRT_MAH. Дії задають BATT_FS_LOW_ACT і BATT_FS_CRT_ACT.',
        'BAT: напруга, струм і спожита ємність до події; MODE після неї.',
        'чи відповідають пороги в PARM типу й ємності батареї; чи не просідає напруга під навантаженням; чи BATT_LOW_VOLT і BATT_CRT_VOLT різні (за обговоренням на форумі ArduPilot, не за документацією).'),
    8: ('GCS failsafe: від наземної станції немає MAVLink heartbeat довше FS_GCS_TIMEOUT с (за замовчуванням 5 с). Без підключеної станції failsafe неактивний.',
        'MSG про GCS failsafe; MODE після події; наявність телеметрії в журналі.',
        'FS_GCS_ENABLE, FS_GCS_TIMEOUT; станція не вимкнена; дальність і живлення телеметричного радіо; проводи до нього.'),
    9: ('Failsafe огородження. Код 1: порушено висотну межу, 2: колову, 3: обидві, 4: багатокутну.',
        'POS: висота й координати на момент події; MODE після неї.',
        'параметри FENCE_ у PARM (межі й дія); маршрут місії відносно меж.'),
    10: ('Автопілот не зміг увійти в запитаний режим через поганий оцінений стан (позиція).',
         'MODE і повідомлення MSG навколо події; GPS і XKF4 до спроби.',
         'якість GPS і стан EKF перед зміною режиму.'),
    11: ('Код 2: збій (глітч) GPS. Код 0: збій усунено.',
         'GPS.Status, GPS.NSats, GPS.HDop, GPA.HAcc навколо події.',
         'антена GPS, екранування, радіозавади.'),
    12: ('Перевірка аварії. Код 1: виявлено удар об землю. Код 2: виявлено втрату керування. Умови тримаються 2 с поспіль: апарат заармлений, не в режимі ACRO чи FLIP, прискорюється менш ніж на 3 м/с², а кут нахилу розійшовся з бажаним (за вихідним кодом на 30° і більше).',
         'ATT: бажані й фактичні кути за 2 с до події; RCOU.',
         'FS_CRASH_CHECK; мотори, гвинти, ESC.'),
    16: ('Перевірка EKF. Код 2: погана дисперсія, позиція ненадійна. Код 0: дисперсію знято.',
         'XKF4: SV, SP, SH, SM навколо події.',
         'GPS, компас, вібрація (VIBE).'),
    17: ('EKF failsafe: щонайменше дві з дисперсій компаса, позиції й швидкості вищі за FS_EKF_THRESH протягом 1 с; часто причина в збоях GPS чи помилках компаса. Дію задає FS_EKF_ACTION.',
         'XKF4: SV, SP, SH, SM; MODE після події (Land або AltHold за FS_EKF_ACTION).',
         'FS_EKF_THRESH, FS_EKF_ACTION у PARM; GPS, компас, вібрація.'),
    18: ('Код 4: барометр нездоровий (помилка читання датчика). Код 0: усунуто.',
         'BARO.H і BARO.Alt навколо події.',
         'датчик, його живлення й кріплення.'),
    19: ('Спрацював сторожовий таймер завантаження процесора (код 1); зазвичай закінчується дизармом.',
         'записи журналу й MSG безпосередньо перед подією.',
         'навантаження процесора польотного контролера (загальна порада, у документації прямо не сформульована).'),
    23: ('Failsafe за даними рельєфу (код 1); зазвичай RTL.',
         'ERR 21 (відсутні дані рельєфу), MODE після події.',
         'наявність даних рельєфу на маршруті (загальна порада).'),
    24: ('Змінилося основне ядро EKF: код 0 основним став перший EKF, код 1 другий. Саме по собі не завжди відмова.',
         'XKF4 і XKF3 обох ядер; чи йдуть за перемиканням ERR 16 або 17.',
         'GPS, компас, вібрація, якість даних IMU.'),
    25: ('Код 1: виявлено втрату тяги. За коментарем у вихідному коді ознака: 1 с зниження за майже рівного положення та високого газу.',
         'RCOU (чи вийшли виходи моторів на максимум), BAT (просадка напруги), VIBE.',
         'мотори, гвинти, ESC, стан акумулятора, злітна вага (типові причини за обговореннями на форумі ArduPilot, не за документацією).'),
    29: ('Код 1: увімкнено компенсацію вібрацій. Умова: понад 1 с вертикальна швидкість і позиція мають додатні інновації (XKF3.IVD, XKF3.IPD), а дисперсія швидкості XKF4.SV дорівнює 1 або більше. Код 0: компенсацію вимкнено.',
         'VIBE.VibeX, VibeY, VibeZ і VIBE.Clip; XKF3.IVD, XKF3.IPD, XKF4.SV.',
         'рівень VIBE (за документацією до 30 м/с² зазвичай прийнятно, понад 60 майже завжди проблеми з утриманням позиції чи висоти); баланс гвинтів, кріплення польотного контролера; FS_VIBE_ENABLE.'),
}
ERR_HELP_SRC = [('Таблиця ERR (Mission Planner)', 'https://ardupilot.org/copter/docs/common-downloading-and-analyzing-data-logs-in-mission-planner.html'),
                ('Діагностика за журналами', 'https://ardupilot.org/copter/docs/common-diagnosing-problems-using-logs.html'),
                ('Radio Failsafe', 'https://ardupilot.org/copter/docs/radio-failsafe.html'),
                ('GCS Failsafe', 'https://ardupilot.org/copter/docs/gcs-failsafe.html'),
                ('Battery Failsafe', 'https://ardupilot.org/copter/docs/failsafe-battery.html'),
                ('EKF Failsafe', 'https://ardupilot.org/copter/docs/common-ekf-inav-failsafe.html'),
                ('Vibration Failsafe', 'https://ardupilot.org/copter/docs/vibration-failsafe.html'),
                ('Crash Check', 'https://ardupilot.org/copter/docs/crash_check.html'),
                ('Параметри Copter', 'https://ardupilot.org/copter/docs/parameters.html')]


def err_help(res):
    """для кожної підсистеми ERR, що мала ненульовий код після АРМ: [(секунди після АРМ, заголовок, що означає, де дивитися, що перевірити)] за часом першої появи"""
    ex = res['ex']; t_a = ex['t_a']; seen = {}
    for t, s, c in ex.get('err', []):
        s = int(s); c = int(c)
        if t >= t_a and c != 0 and s in ERR_HELP and s not in seen: seen[s] = (float(t), c)
    out = []
    for s, (t, c) in sorted(seen.items(), key=lambda kv: kv[1][0]):
        cause, where, check = ERR_HELP[s]
        out.append((t - t_a, '%s, код %d (%s)' % (SUBSYS.get(s, 'підсистема %d' % s), c, ECODE.get((s, c), 'ECode %d' % c)), cause, where, check.rstrip('.')))
    return out


def build_html(res, p):
    ex = res['ex']; a, b, how = res['win']; al = res['al']; e = html.escape
    h = ['<!DOCTYPE html><html lang="uk"><head><meta charset="utf-8"><title>Звіт діагностики</title><style>%s</style></head><body>' % CSS,
         '<h1>Звіт діагностики польотного журналу ArduPilot</h1>',
         '<p class="gray">Файл: %s<br>Створено: %s, diagnose.py %s</p>' % (e(os.path.basename(res['path'])), time.strftime('%d.%m.%Y %H:%M'), __version__)]
    h.append('<h2>1. Підсумок</h2><table>')
    rows = [('АРМ (t_a)', '%s с' % nfc(ex['t_a'])), ('Кінець аналізу детектора (t_end)', '%s с' % nfc(ex['t_end'])),
            ('Параметри детектора', 'K=%s, P=%s, FS=%s' % (p['K'], p['P'], p['FS'])),
            ('Еталонне вікно', 'від t_a + %s до t_a + %s с (%s); ознак із достатнім числом відліків: %d' % (nfc(a, 1), nfc(b, 1), e(how), res['n_eval'])),
            ('Результат', ('сповіщення на %s с (%s с після АРМ), ознака %s' % (nfc(res['td']), nfc(res['td'] - ex['t_a']), e(al[0][1]))) if al else 'ознак несправності відносно еталона не знайдено')]
    cl = res.get('clock')
    if res.get('flight'): rows.insert(0, ('Політ у журналі', '%d з %d (усі польоти: report.html у цій папці)' % res['flight']))
    if cl:
        u0, u1 = fmt_utc(cl, ex['t_a']), fmt_utc(cl, ex['t_end'])
        if u0: rows.insert(1, ('Астрономічний час (UTC)', 'дата %s; АРМ о %s; кінець аналізу о %s (за годинником GPS, поправка %d с)' % (fmt_utc(cl, ex['t_a'], True).split(' ')[0], u0, u1, GPS_LEAP_S)))
    else: rows.insert(1, ('Астрономічний час (UTC)', 'недоступний: у журналі немає записів GPS із часом'))
    if res['cls']: rows.append(('Кандидати класу (за порядком появи)', ', '.join(GROUP_NAME[g] for g in res['cls'])))
    rows.append(('Критична подія (t_c)', ('%s с' % nfc(res['tc'])) if res['tc'] is not None else 'не зафіксована'))
    if res['delta'] is not None: rows.append(('Випередження Δ = t_c − t_d', '%s с' % nfc(res['delta'], 3)))
    if ex['t_f'] is not None: rows.append(('Зміна параметрів SIM_* (лише для оцінювання)', 't_f = %s с%s' % (nfc(ex['t_f']), ('; τ = %s с' % nfc(res['tau'], 3)) if res['tau'] is not None else '')))
    for k, v in rows: h.append('<tr><th style="width:34%%">%s</th><td>%s</td></tr>' % (e(k), v))
    h.append('</table>')
    if res['n_eval'] < MIN_EVAL: h.append('<div class="box warn"><b>Еталон ненадійний:</b> лише %d ознак мали не менше 20 відліків у еталонному вікні. Відсутність сповіщень у цьому випадку не підтверджує норму.</div>' % res['n_eval'])
    if res.get('abs') or res.get('vparams'):
        h.append('<h2>2. Пороговий шар від АРМ</h2>')
    if res.get('abs'):
        h.append('<table><tr><th>Подія</th><th>Через, с після АРМ</th><th>Час UTC</th><th>Етап</th><th>Значення</th><th>Ознака</th><th>Джерело порога</th></tr>')
        for tx, dt, v, k, src in res['abs']: h.append('<tr><td>%s</td><td>%s</td><td>%s</td><td>%s</td><td>%s</td><td>%s</td><td class="gray">%s</td></tr>' % (e(tx), nfc(dt, 2), fmt_utc(cl, ex['t_a'] + dt), e(phase(dt, res['win'][1])), nfc(v, 2), e(k), e(src)))
        h.append('</table>')
    else: h.append('<p>Жодна з умов порогового шару не виконана.</p>')
    vp = [(n, v) for n, v in res.get('vparams', []) if v is not None]
    if vp: h.append('<div class="box">Параметри апарата з журналу, що задають пороги: %s. Пороги батареї залежать від типу й ємності батареї та конфігурації апарата, тому беруться з цих параметрів.</div>' % e('; '.join('%s = %s' % (n, nfc(v, 2).rstrip('0').rstrip(',') if v != int(v) else str(int(v))) for n, v in vp)))
    h.append('<h2>3. Сповіщення статистичного детектора</h2>')
    if al:
        h.append('<table><tr><th>Час, с</th><th>Час UTC</th><th>Ознака</th><th>Еталон</th><th>Значення</th><th>Відхилення (в одиницях порога)</th></tr>')
        for t, n, m, v, z in al[:12]: h.append('<tr><td>%s</td><td>%s</td><td>%s</td><td>%s</td><td>%s</td><td>%s</td></tr>' % (nfc(t, 3), fmt_utc(cl, t), e(n), nfc(m, 4), nfc(v, 4), nfc(abs(z), 1)))
        h.append('</table>')
    h.append('<div class="box">%s</div>' % e(res['explain']))
    pl = alert_signal_plot(res, p)
    if pl: h.append(pl)
    h.append('<h2>4. Події від АРМ</h2>')
    if res['timeline']:
        h.append('<table><tr><th>Час, с</th><th>Час UTC</th><th>Тип</th><th>Опис</th></tr>')
        for t, ty, tx, cls in res['timeline']: h.append('<tr class="%s"><td>%s</td><td>%s</td><td>%s</td><td>%s</td></tr>' % (cls, nfc(t, 3), fmt_utc(cl, t), ty, e(tx)))
        h.append('</table>')
    else: h.append('<p>Подій не знайдено.</p>')
    eh = err_help(res)
    if eh:
        h.append('<h3>Пояснення до записів ERR</h3><table><tr><th style="width:9%">Через, с</th><th style="width:17%">Запис</th><th>Що означає</th><th style="width:22%">Де дивитися</th><th style="width:26%">Що перевірити</th></tr>')
        for dt, title, cause, where, check in eh: h.append('<tr><td>%s</td><td>%s</td><td>%s</td><td class="gray">%s</td><td class="gray">%s</td></tr>' % (nfc(dt, 2), e(title), e(cause), e(where), e(check)))
        h.append('</table><p class="gray">Джерела пояснень (документація ArduPilot): %s.</p>' % '; '.join('<a href="%s">%s</a>' % (u, e(n)) for n, u in ERR_HELP_SRC))
    if res['checks']:
        h.append('<h2>5. Розширені перевірки за документацією ArduPilot</h2><table><tr><th style="width:22%">Перевірка</th><th style="width:11%">Статус</th><th>Значення</th><th style="width:28%">Підстава</th></tr>')
        for c in res['checks']:
            h.append('<tr><td>%s</td><td class="st-%s">%s</td><td>%s</td><td class="gray">%s</td></tr>' % (e(c['name']), c['status'].split()[0], e(c['status']), e(add_utc(c['value'], cl)), e(c['basis'])))
        h.append('</table>')
        for pl in ext_plots(res): h.append(pl)
    head, par, areas, when = conclusion_text(res, p)
    h.append('<h2>6. Загальний висновок</h2><div class="box"><b>%s</b></div>' % e(head))
    for x in par: h.append('<p>%s</p>' % e(x))
    if areas:
        h.append('<p>Напрями перевірки в порядку першої появи ознак:</p><table><tr><th style="width:18%">Напрям</th><th style="width:14%">Перша поява</th><th>Ознаки</th><th style="width:40%">На що звернути увагу</th></tr>')
        for name, t, src, att in areas:
            h.append('<tr><td>%s</td><td>%s</td><td>%s</td><td class="gray">%s</td></tr>' % (e(name), e(when(t)) if t is not None else 'див. розділ 5', e('; '.join(src)), e(att)))
        h.append('</table>')
    h.append('<div class="box warn">Висновок побудовано за правилами програми з ознак журналу. Це перелік напрямів перевірки й гіпотези, а не встановлена причина: причину підтверджують огляд апарата, запис польоту й пояснення пілота.</div>')
    h.append('<h2>7. Межі застосування</h2><ul>%s</ul>' % ''.join('<li>%s</li>' % e(x) for x in limits_text(res, p)))
    h.append('<div class="foot"><h3>Умовні позначення</h3><p class="gray">Назви полів ArduPilot (наприклад, VIBE.VibeX[0], GPS.Status[0]) наведено за документацією ArduPilot і тут не пояснюються.</p><table><tr><th style="width:24%">Позначення</th><th>Значення</th></tr>')
    for k, v in legend_items(res, p): h.append('<tr><td>%s</td><td>%s</td></tr>' % (e(k), e(v)))
    h.append('</table></div></body></html>')
    return '\n'.join(h)


def build_txt(res, p):
    ex = res['ex']; a, b, how = res['win']; al = res['al']
    s = ['ЗВІТ ДІАГНОСТИКИ ПОЛЬОТНОГО ЖУРНАЛУ ARDUPILOT', 'Файл: %s' % os.path.basename(res['path']), 't_a = %s с, t_end = %s с' % (nfc(ex['t_a']), nfc(ex['t_end'])),
         'Параметри: K=%s, P=%s, FS=%s; еталонне вікно від t_a+%s до t_a+%s с (%s); ознак із достатнім числом відліків: %d' % (p['K'], p['P'], p['FS'], nfc(a, 1), nfc(b, 1), how, res['n_eval'])]
    if res['n_eval'] < MIN_EVAL: s.append('УВАГА: еталон ненадійний, відсутність сповіщень не підтверджує норму.')
    s.append(''); s.append('ПОРОГОВИЙ ШАР ВІД АРМ')
    for tx, dt, v, k, src in res.get('abs', []): s.append('  через %s с після АРМ%s (%s): %s (значення %s, %s; джерело порога: %s)' % (nfc(dt, 2), (', %s UTC' % fmt_utc(res.get('clock'), ex['t_a'] + dt)) if fmt_utc(res.get('clock'), ex['t_a'] + dt) else '', phase(dt, res['win'][1]), tx, nfc(v, 2), k, src))
    if not res.get('abs'): s.append('  жодна з умов не виконана')
    vp = [(n, v) for n, v in res.get('vparams', []) if v is not None]
    if vp: s.append('  параметри апарата в журналі: ' + '; '.join('%s = %g' % (n, v) for n, v in vp))
    s.append(''); s.append('СПОВІЩЕННЯ СТАТИСТИЧНОГО ШАРУ')
    for t, n, m, v, z in al[:12]: s.append('  %s с  %-22s еталон %s  значення %s  відхилення %s' % (nfc(t, 3), n, nfc(m, 4), nfc(v, 4), nfc(abs(z), 1)))
    if not al: s.append('  ознак несправності відносно еталона не знайдено')
    s.append(res['explain']); s.append(''); s.append('ПОДІЇ ВІД АРМ')
    for t, ty, tx, cls in res['timeline']: s.append('  %s с%s  %-6s %s' % (nfc(t, 3), (' (%s UTC)' % fmt_utc(res.get('clock'), t)) if fmt_utc(res.get('clock'), t) else '', ty, tx))
    eh = err_help(res)
    if eh:
        s.append(''); s.append('ПОЯСНЕННЯ ДО ЗАПИСІВ ERR')
        for dt, title, cause, where, check in eh:
            s.append('  через %s с: %s' % (nfc(dt, 2), title)); s.append('    Що означає: ' + cause); s.append('    Де дивитися: ' + where); s.append('    Що перевірити: ' + check)
        s.append('  Джерела (документація ArduPilot): ' + '; '.join('%s %s' % (n, u) for n, u in ERR_HELP_SRC))
    if res['checks']:
        s.append(''); s.append('РОЗШИРЕНІ ПЕРЕВІРКИ ЗА ДОКУМЕНТАЦІЄЮ ARDUPILOT')
        for c in res['checks']: s.append('  [%s] %s: %s' % (c['status'], c['name'], c['value']))
    head, par, areas, when = conclusion_text(res, p)
    s.append(''); s.append('ЗАГАЛЬНИЙ ВИСНОВОК'); s.append('  ' + head)
    for x in par: s.append('  ' + x)
    for name, t, src, att in areas: s.append('  - %s (%s): %s. %s' % (name, when(t) if t is not None else 'див. розширені перевірки', '; '.join(src), att))
    s.append('  Це перелік напрямів перевірки й гіпотези, а не встановлена причина.')
    s.append(''); s.append('МЕЖІ ЗАСТОСУВАННЯ')
    for x in limits_text(res, p): s.append('  - ' + x)
    s.append(''); s.append('УМОВНІ ПОЗНАЧЕННЯ (назви полів ArduPilot пояснює документація ArduPilot)')
    for k, v in legend_items(res, p): s.append('  %s: %s' % (k, v))
    return '\n'.join(s)


# ---------------------------------------------------------------- скорочений звіт (--short)
SHORT_MAX_ROWS = 20      # скільки рядків проблем показує скорочений звіт; решта в повному звіті
SHORT_MAX_ALERTS = 3     # скільки сповіщень статистичного шару показується
SHORT_ATT = {'vibe': 'Перевірити баланс і стан гвинтів, кріплення й демпфування польотного контролера, підшипники моторів.',
             'att': 'Перевірити мотори, регулятори ESC, гвинти, налаштування контурів керування.',
             'motor': 'Перевірити мотори, регулятори ESC, гвинти й проводку.',
             'ekf': 'Фільтр відхиляв вимірювання або перемикав ядро: шукати вібрацію, магнітні завади, проблеми GPS.',
             'gps': 'Перевірити антену GPS, екранування й радіозавади.',
             'mag': 'Перевірити відстань компаса до силових кабелів і моторів, повторити калібрування.',
             'batt': 'Перевірити стан і налаштування батареї та живлення польотного контролера.',
             'radio': 'Перевірити радіоканал і налаштування FS_THR_ENABLE, FS_GCS_ENABLE.',
             'sensor': 'Перевірити датчик, його живлення й кріплення.'}
SHORT_UNITS = 'Час у секундах після АРМ (увімкнення моторів). ТРИВОГА: перевищено критичну межу з документації ArduPilot; УВАГА: проміжна зона або подія без числового порога.'


def short_problems(res):
    """проблеми для скороченого звіту одним списком за часом: [(секунди після АРМ, джерело, що не так, значення)];
    лише відхилення: події порогового шару, сповіщення статистичного шару, ERR із ненульовим кодом і тривожні MSG;
    записи журналу, які повторюють подію порогового шару (той самий ERR або MSG), не дублюються"""
    ex = res['ex']; t_a = ex['t_a']; rows = []
    abs_keys = [(t_a + dt, k) for tx, dt, v, k, src in res.get('abs') or []]
    for tx, dt, v, k, src in res.get('abs') or []:
        val = '' if k.startswith('ERR.') else (('%s (%s)' % (nfc(v, 2), k)) if v == v else k)       # у записів ERR число є лише кодом, його вже названо в описі
        rows.append((dt, 'поріг', tx, val))
    for t, n, m, v, z in res['al'][:SHORT_MAX_ALERTS]:
        rows.append((t - t_a, 'статистика', n, 'значення %s, еталон %s, відхилення %s порога' % (nfc(v, 4), nfc(m, 4), nfc(abs(z), 1))))
    for t, ty, tx, cls in res.get('timeline') or []:
        if cls not in ('bad', 'warn') or t < t_a: continue
        m = re.search(r'\((\d+)\)', tx) if ty == 'ERR' else None
        if any(abs(t - ta) < 0.05 and (k == tx or (m and k == 'ERR.%s' % m.group(1))) for ta, k in abs_keys): continue
        rows.append((t - t_a, 'журнал', '%s: %s' % (ty, tx), ''))
    rows.sort(key=lambda r: r[0])
    return rows


def short_checks(res):
    """розширені перевірки зі статусом ТРИВОГА або УВАГА (без часу): [(назва, статус, значення)]"""
    return [(c['name'], c['status'], c['value']) for c in res.get('checks') or [] if c['status'].split()[0] in STATUS_BAD]


def short_directions(res, p):
    """напрями перевірки в порядку першої появи: [(напрям, секунди після АРМ або None, що перевірити)]"""
    head, par, areas, when = conclusion_text(res, p)
    key = {name: k for k, name, rx, att in AREAS}; out = []
    for name, t, src, att in areas:
        what = SHORT_ATT[key[name]]
        if att.startswith('Можливо'): what = 'Можливо, зліт, а не несправність (еталон скорочений). ' + what
        out.append((name, (t - res['ex']['t_a']) if t is not None else None, what))
    return head, out


def short_headline(res):
    """один рядок із ключовими числами: АРМ, перше сповіщення, критична подія, випередження"""
    ex = res['ex']; cl = res.get('clock'); u = fmt_utc(cl, ex['t_a']) if cl else ''
    parts = ['АРМ на %s с%s' % (nfc(ex['t_a']), (' (%s UTC)' % u) if u else '')]
    if res['al']: parts.append('перше сповіщення статистичного шару на %s с після АРМ' % nfc(res['td'] - ex['t_a']))
    if res['tc'] is not None: parts.append('критична подія на %s с після АРМ' % nfc(res['tc'] - ex['t_a']))
    if res['delta'] is not None: parts.append('випередження %s с' % nfc(res['delta'], 1))
    return '; '.join(parts) + '.'


def short_notes(res):
    """застереження, що змінюють довіру до висновку"""
    n = []
    if res['n_eval'] < MIN_EVAL: n.append('Еталон ненадійний (ознак із достатнім числом відліків: %d): відсутність сповіщень не підтверджує норму.' % res['n_eval'])
    if res['win'][2].startswith('скорочене'): n.append('Еталон узято зі скороченого вікна: перше сповіщення могло бути спричинене зльотом.')
    if not res.get('checks'): n.append('Розширені перевірки не виконувались.')
    return n


SHORT_FOOT = 'Це перелік напрямів перевірки й гіпотези, а не встановлена причина. Повний звіт (графіки, нормальні значення, межі застосування) створюється запуском без --short.'


def build_html_short(res, p):
    e = html.escape; cl = res.get('clock'); ex = res['ex']
    rows = short_problems(res); chk = short_checks(res); head, dirs = short_directions(res, p)
    h = ['<!DOCTYPE html><html lang="uk"><head><meta charset="utf-8"><title>Скорочений звіт діагностики</title><style>%s</style></head><body>' % CSS,
         '<h1>Скорочений звіт: лише проблеми</h1>',
         '<p class="gray">Файл: %s<br>Створено: %s, diagnose.py %s, режим --short</p>' % (e(os.path.basename(res['path'])), time.strftime('%d.%m.%Y %H:%M'), __version__)]
    h.append('<div class="box %s"><b>%s</b><br>%s</div>' % ('warn' if (rows or chk) else '', e(head), e(short_headline(res))))
    for x in short_notes(res): h.append('<div class="box warn">%s</div>' % e(x))
    if not (rows or chk):
        h.append('<p>Значень поза нормою, тривожних подій і сповіщень немає. Це не доказ справності апарата: програма не перевіряє частину причин (див. межі застосування в повному звіті).</p>')
    if rows:
        h.append('<h2>Проблеми за часом</h2><table><tr><th style="width:9%">Через, с</th><th style="width:9%">UTC</th><th style="width:11%">Джерело</th><th>Що не так</th><th style="width:26%">Значення</th></tr>')
        for dt, src, tx, val in rows[:SHORT_MAX_ROWS]:
            h.append('<tr class="%s"><td>%s</td><td>%s</td><td>%s</td><td>%s</td><td>%s</td></tr>' % ('bad' if src == 'журнал' else '', nfc(dt, 2), fmt_utc(cl, ex['t_a'] + dt), src, e(tx), e(val)))
        h.append('</table>')
        if len(rows) > SHORT_MAX_ROWS: h.append('<p class="gray">Показано %d з %d; решта в повному звіті.</p>' % (SHORT_MAX_ROWS, len(rows)))
    eh = err_help(res)
    if eh:
        h.append('<h2>Що перевірити за записами ERR</h2><table><tr><th style="width:9%">Через, с</th><th style="width:22%">Запис</th><th>Що перевірити</th></tr>')
        for dt, title, cause, where, check in eh: h.append('<tr><td>%s</td><td>%s</td><td class="gray">%s Дивитися: %s</td></tr>' % (nfc(dt, 2), e(title), e(check[0].upper() + check[1:] + '.'), e(where)))
        h.append('</table>')
    if chk:
        h.append('<h2>Розширені перевірки</h2><table><tr><th style="width:26%">Перевірка</th><th style="width:11%">Статус</th><th>Значення</th></tr>')
        for name, st, val in chk: h.append('<tr><td>%s</td><td class="st-%s">%s</td><td>%s</td></tr>' % (e(name), st.split()[0], e(st), e(add_utc(val, cl))))
        h.append('</table>')
    if dirs:
        h.append('<h2>Що перевірити</h2><table><tr><th style="width:22%">Напрям</th><th style="width:12%">Від, с</th><th>Що перевірити</th></tr>')
        for name, t, what in dirs: h.append('<tr><td>%s</td><td>%s</td><td class="gray">%s</td></tr>' % (e(name), nfc(t, 2) if t is not None else 'див. перевірки', e(what)))
        h.append('</table>')
    h.append('<p class="gray">%s<br>%s</p></body></html>' % (e(SHORT_UNITS), e(SHORT_FOOT)))
    return '\n'.join(h)


def build_txt_short(res, p):
    cl = res.get('clock'); ex = res['ex']
    rows = short_problems(res); chk = short_checks(res); head, dirs = short_directions(res, p)
    s = ['СКОРОЧЕНИЙ ЗВІТ: ЛИШЕ ПРОБЛЕМИ', 'Файл: %s' % os.path.basename(res['path']), 'diagnose.py %s, режим --short' % __version__, '', head, short_headline(res)]
    for x in short_notes(res): s.append('УВАГА: ' + x)
    if not (rows or chk): s += ['', 'Значень поза нормою, тривожних подій і сповіщень немає. Це не доказ справності апарата.']
    if rows:
        s += ['', 'ПРОБЛЕМИ ЗА ЧАСОМ (через, с після АРМ)']
        for dt, src, tx, val in rows[:SHORT_MAX_ROWS]:
            u = fmt_utc(cl, ex['t_a'] + dt)
            s.append('  %7s с%s  [%s] %s%s' % (nfc(dt, 2), (' (%s UTC)' % u) if u else '', src, tx, (': ' + val) if val else ''))
        if len(rows) > SHORT_MAX_ROWS: s.append('  Показано %d з %d; решта в повному звіті.' % (SHORT_MAX_ROWS, len(rows)))
    eh = err_help(res)
    if eh:
        s += ['', 'ЩО ПЕРЕВІРИТИ ЗА ЗАПИСАМИ ERR']
        for dt, title, cause, where, check in eh: s.append('  через %s с: %s. Перевірити: %s. Дивитися: %s' % (nfc(dt, 2), title, check, where))
    if chk:
        s += ['', 'РОЗШИРЕНІ ПЕРЕВІРКИ']
        for name, st, val in chk: s.append('  [%s] %s: %s' % (st, name, val))
    if dirs:
        s += ['', 'ЩО ПЕРЕВІРИТИ']
        for name, t, what in dirs: s.append('  - %s (від %s): %s' % (name, ('%s с' % nfc(t, 2)) if t is not None else 'див. перевірки', what))
    s += ['', SHORT_UNITS, SHORT_FOOT]
    return '\n'.join(s)


def is_short_report(path):
    """true, якщо файл звіту створено з --short (за заголовком сторінки); потрібно, щоб продовження запуску не змішувало режими"""
    try:
        with open(path, encoding='utf-8') as f: return 'Скорочений звіт' in f.read(600)
    except OSError: return False


def row_from(res, r, report):
    """рядок summary.csv за результатами одного аналізу"""
    ex = res['ex']; w = res['win']; al = res['al']
    fl = [c['name'] for c in res['checks'] if c['status'] in ('ТРИВОГА', 'УВАГА')]
    r.update({'type': res['type'], 't_a': nf(ex['t_a'], 3), 't_end': nf(ex['t_end'], 3), 'ref_from': nf(w[0], 2), 'ref_to': nf(w[1], 2), 'window_rule': w[2],
              'n_eval': res['n_eval'], 'n_alerts': len(al), 't_d': nf(res['td'], 3) if res['td'] is not None else '', 'feature': al[0][1] if al else '',
              'class': res['cls'][0] if res['cls'] else '', 't_c': nf(res['tc'], 3) if res['tc'] is not None else '', 'delta': nf(res['delta'], 3) if res['delta'] is not None else '',
              't_f': nf(ex['t_f'], 3) if ex['t_f'] is not None else '', 'tau': nf(res['tau'], 3) if res['tau'] is not None else '', 'outcome': res['outcome'],
              'ext_flags': '; '.join(fl), 'report': report, 'flight': ('%d/%d' % res['flight']) if res.get('flight') else '',
              'utc_arm': fmt_utc(res['clock'], ex['t_a'], True), 'utc_t_d': fmt_utc(res['clock'], res['td'], True) if res['td'] is not None else ''})
    return r


def has_crash(res):
    return any('Crash' in x[0] or 'Crash' in x[3] for x in res.get('abs', []))


def build_index(path, p, results, names):
    """сторінка-перелік для журналу з кількома польотами: короткий підсумок кожного польоту й посилання на звіти"""
    e = html.escape; ex0 = results[0]['ex']
    h = ['<!DOCTYPE html><html lang="uk"><head><meta charset="utf-8"><title>Звіт діагностики, кілька польотів</title><style>%s</style></head><body>' % CSS,
         '<h1>Звіт діагностики польотного журналу ArduPilot: кілька польотів</h1>',
         '<p class="gray">Файл: %s<br>Створено: %s, diagnose.py %s</p>' % (e(os.path.basename(results[0]['path'])), time.strftime('%d.%m.%Y %H:%M'), __version__),
         '<div class="box">У журналі знайдено %d польотів (пари АРМ і ДИЗАРМ). Кожен політ проаналізовано окремо: свій момент АРМ, свій еталон і своя межа кінця аналізу. Польоти, у яких зафіксовано запис Crash Check або критична подія, виділено кольором.</div>' % len(results),
         '<table><tr><th>Політ</th><th>АРМ, с</th><th>АРМ, UTC</th><th>Тривалість, с</th><th>Пороговий шар, подій</th><th>Статистичний шар</th><th>Критична подія, с</th><th>Crash Check</th><th>Звіт</th></tr>']
    for k, (rs, nm) in enumerate(zip(results, names), 1):
        ex = rs['ex']; cr = has_crash(rs); cl = rs.get('clock')
        cls = 'bad' if (cr or rs['tc'] is not None) else ('warn' if rs.get('abs') or rs['al'] else 'ok')
        h.append('<tr class="%s"><td>%d</td><td>%s</td><td>%s</td><td>%s</td><td>%d</td><td>%s</td><td>%s</td><td>%s</td><td><a href="%s">report_flight%d.html</a></td></tr>' % (
            cls, k, nfc(ex['t_a'], 2), fmt_utc(cl, ex['t_a']) or '-', nfc(ex['t_end'] - ex['t_a'], 1), len(rs.get('abs', [])),
            ('сповіщення на %s с' % nfc(rs['td'], 2)) if rs['td'] is not None else 'немає', nfc(rs['tc'], 2) if rs['tc'] is not None else '-', 'так' if cr else 'ні', e(nm), k))
    h.append('</table></body></html>')
    open(path, 'w', encoding='utf-8').write('\n'.join(h))


def load_params(pj):
    p = dict(DEFAULT_PARAMS)
    if pj and os.path.exists(pj): p.update(json.load(open(pj)))
    return p


def find_params(arg, out):
    if arg: return arg
    for d in (os.path.dirname(os.path.abspath(__file__)), os.getcwd(), os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results')):
        f = os.path.join(d, 'params.json')
        if os.path.exists(f): return f
    return None


SUMMARY_COLS = ['file', 'path', 'type', 't_a', 't_end', 'ref_from', 'ref_to', 'window_rule', 'n_eval', 'n_alerts', 't_d', 'feature', 'class', 't_c', 'delta', 't_f', 'tau', 'outcome', 'ext_flags', 'report', 'flight', 'utc_arm', 'utc_t_d', 'error']


def write_summary(out, rows):
    with open(os.path.join(out, 'summary.csv'), 'w', encoding='utf-8-sig', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=SUMMARY_COLS, delimiter=';', extrasaction='ignore'); w.writeheader(); w.writerows(rows)


LEGACY_MODES = ('basic', 'basic_noimu2', 'basic_fixed', 'groupb', 'groupb_sens', 'ml', 'own')


def run_experiment(a):
    """режими експериментів роботи (a: список аргументів, a[0] назва режиму)"""
    global EXCL
    if len(a) >= 3 and a[0] in ('basic', 'basic_noimu2'):
        if a[0] == 'basic_noimu2': EXCL = re.compile(r'^IMU\.(Acc|Gyr)[XYZ]\[0-1\]$')
        mode_basic(a[1], a[2])
    elif len(a) >= 4 and a[0] == 'basic_fixed': mode_basic_fixed(a[1], a[2], a[3])
    elif len(a) >= 4 and a[0] == 'groupb': mode_groupb(a[1], a[2], a[3], *(float(x) for x in a[4:6]))
    elif len(a) >= 3 and a[0] == 'ml': mode_ml(a[1], a[2], a[3] if len(a) > 3 else None)
    elif len(a) >= 4 and a[0] == 'groupb_sens': mode_groupb_sens(a[1], a[2], a[3])
    elif len(a) >= 5 and a[0] == 'own': mode_own(a[1], a[2], float(a[3]), float(a[4]))
    else: print(__doc__); return 2
    return 0


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if argv and argv[0] in LEGACY_MODES: return run_experiment(argv)
    ap = argparse.ArgumentParser(description='Діагностика польотних журналів ArduPilot (.bin)')
    ap.add_argument('src', help='файл .bin або папка з журналами')
    ap.add_argument('-o', '--out', default='diagnose_out', help='папка результатів')
    ap.add_argument('--params', help='params.json (K, P, REF0, REF1, FS); за замовчуванням 6, 3, 10, 15, 8')
    ap.add_argument('--ref', nargs=2, type=float, metavar=('A', 'B'), help='еталонне вікно від t_a+A до t_a+B, с')
    ap.add_argument('--no-ext', action='store_true', help='без розширеного блоку')
    ap.add_argument('--short', action='store_true', help='скорочений звіт: лише проблеми (відхилення, помилки, тривожні перевірки) і що перевірити; без графіків і нормальних значень; ті самі файли report.html і report.txt')
    ap.add_argument('--cache', help='папка кешу розбору журналів')
    ap.add_argument('--thresholds', help='JSON з порогами порогового шару (див. README); достатньо вказати лише змінювані ключі')
    ap.add_argument('--dump-thresholds', action='store_true', help='вивести пороги за замовчуванням у JSON і вийти')
    if '--dump-thresholds' in argv:
        print(json.dumps(THRESH_DEFAULT, ensure_ascii=False, indent=2)); return 0
    a = ap.parse_args(argv)
    mk_html, mk_txt = (build_html_short, build_txt_short) if a.short else (build_html, build_txt)
    if a.thresholds: load_thresholds(a.thresholds)
    if a.cache: os.makedirs(a.cache, exist_ok=True); os.environ['DET2_CACHE'] = os.path.abspath(a.cache)
    pj = find_params(a.params, a.out); p = load_params(pj)
    print('Параметри (%s): K=%s, P=%s, REF0=%s, REF1=%s, FS=%s' % (pj or 'за замовчуванням', p['K'], p['P'], p['REF0'], p['REF1'], p['FS']))
    files = [a.src] if os.path.isfile(a.src) else files_of(a.src)
    if not files: print('Журналів не знайдено: %s' % a.src); return 2
    os.makedirs(a.out, exist_ok=True); rows = []; done = {}
    sf = os.path.join(a.out, 'summary.csv')
    if os.path.exists(sf) and len(files) > 1:       # продовження перерваного запуску: уже оброблені журнали пропускаються
        for r0 in csv.DictReader(open(sf, encoding='utf-8-sig'), delimiter=';'):
            if not r0.get('error') and r0.get('report') and os.path.exists(os.path.join(a.out, r0['report'])) and is_short_report(os.path.join(a.out, r0['report'])) == a.short: done.setdefault(r0.get('path') or r0['file'], []).append(r0)
    root = os.path.dirname(os.path.abspath(a.src)) if os.path.isfile(a.src) else os.path.abspath(a.src)
    stems = [re.sub(r'[^\w.-]+', '_', os.path.splitext(os.path.basename(f))[0]) for f in files]
    cnt = {x: stems.count(x) for x in stems}
    for i, f in enumerate(files):
        rel = os.path.relpath(os.path.abspath(f), root).replace('\\', '/')
        base = stems[i]
        if cnt[base] > 1: base += '_' + hashlib.md5(rel.encode('utf-8')).hexdigest()[:6]   # однакові імена файлів у різних папках
        d = os.path.join(a.out, base)
        if rel in done: rows.extend(done[rel]); continue
        print('[%d/%d] %s' % (i + 1, len(files), rel), flush=True)
        r = {'file': os.path.basename(f), 'path': rel}
        try:
            clock = gps_clock(f); ext_all = None; fls = []
            if not a.no_ext:                                   # польоти за парами АРМ і ДИЗАРМ; з --no-ext журнал аналізується як один політ
                try:
                    ext_all = load_ext(f); at = E(ext_all, 'ATT', 0)
                    fls = flights_from_ev(ext_all, float(at['t'][-1]) if at is not None else 0.0)
                except Exception: ext_all = None; fls = []
            if len(fls) >= 2:
                os.makedirs(d, exist_ok=True); sub = []; names = []
                for k, (ta_, te_) in enumerate(fls, 1):
                    rs = analyze(f, p, a.ref, True, seg=(ta_, te_), ext=ext_all, t_next=(fls[k][0] - 0.5) if k < len(fls) else None)
                    rs['clock'] = clock; rs['flight'] = (k, len(fls)); sub.append(rs); names.append('report_flight%d.html' % k)
                    open(os.path.join(d, 'report_flight%d.html' % k), 'w', encoding='utf-8').write(mk_html(rs, p))
                    open(os.path.join(d, 'report_flight%d.txt' % k), 'w', encoding='utf-8-sig').write(mk_txt(rs, p))
                    rk = row_from(rs, {'file': os.path.basename(f), 'path': rel}, os.path.join(base, 'report_flight%d.html' % k)); rows.append(rk)
                    print('    політ %d з %d: АРМ %s с, дизарм %s с; ' % (k, len(fls), nfc(ta_, 1), nfc(te_, 1)) + (('сповіщення %s с, %s' % (nfc(rs['td'], 3), rs['al'][0][1])) if rs['al'] else 'сповіщень немає')
                          + '; подій порогового шару %d%s' % (len(rs.get('abs', [])), '; Crash Check' if has_crash(rs) else ''), flush=True)
                build_index(os.path.join(d, 'report.html'), p, sub, names)
                write_summary(a.out, rows); continue
            res = analyze(f, p, a.ref, not a.no_ext); res['clock'] = clock
            os.makedirs(d, exist_ok=True)
            open(os.path.join(d, 'report.html'), 'w', encoding='utf-8').write(mk_html(res, p))
            open(os.path.join(d, 'report.txt'), 'w', encoding='utf-8-sig').write(mk_txt(res, p))
            ex = res['ex']; w = res['win']; al = res['al']
            row_from(res, r, os.path.join(base, 'report.html'))
            print('    ' + (('сповіщення %s с, %s' % (nfc(res['td'], 3), al[0][1])) if al else 'ознак не знайдено') + '; вікно %s..%s' % (nfc(w[0], 1), nfc(w[1], 1)))
        except Exception as ex_:
            r['error'] = '%s: %s' % (type(ex_).__name__, ex_); print('    ПОМИЛКА: ' + r['error'])
        rows.append(r); write_summary(a.out, rows)
    print('Готово: %s' % os.path.abspath(a.out)); return 0


if __name__ == '__main__':
    sys.exit(main())
