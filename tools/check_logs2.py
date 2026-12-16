"""Друга перевірка .bin логів ArduPilot (BASiC).
Для кожного логу виводить: які саме EV (Id), які ERR (час, Subsys/ECode), режими польоту,
і першу критичну подію БЕЗ умови про активацію силової установки.
Запуск:  python check_logs2.py "ШЛЯХ_ДО_ПАПКИ" > result2.csv
Потрібно: pip install pymavlink
"""
import sys, glob, os
from collections import Counter
from pymavlink import mavutil

CRIT = {5, 6, 8, 9, 17, 23, 29, 12}  # Failsafe (5,6,8,9,17,23,29) і Crash Check (12)

def analyse(path):
    m = mavutil.mavlink_connection(path)
    ev = Counter()
    errs = []
    modes = []
    last = 0.0
    while True:
        msg = m.recv_match(type=["ERR", "EV", "MODE"])
        if msg is None:
            break
        t = getattr(msg, "TimeUS", 0) / 1e6
        last = max(last, t)
        k = msg.get_type()
        if k == "EV":
            ev[msg.Id] += 1
        elif k == "ERR":
            errs.append((t, msg.Subsys, msg.ECode))
        elif k == "MODE":
            modes.append((t, getattr(msg, "Mode", "?")))
    crit = next(((t, s, e) for t, s, e in errs if s in CRIT), None)
    return ev, errs, modes, last, crit

files = sorted(glob.glob(os.path.join(sys.argv[1], "**", "*.[bB][iI][nN]"), recursive=True))
print("file;last_event_s;EV_ids;n_ERR;ERR_list(t:Subsys/ECode);MODE_list(t:mode);first_critical")
for f in files:
    try:
        ev, errs, modes, last, crit = analyse(f)
        ev_s = " ".join("%sx%d" % (k, v) for k, v in sorted(ev.items()))
        err_s = " | ".join("%.1f:%d/%d" % x for x in errs[:12]) + (" ..." if len(errs) > 12 else "")
        mode_s = " | ".join("%.1f:%s" % x for x in modes[:8])
        crit_s = "" if crit is None else "%.1f:%d/%d" % crit
        print(";".join([os.path.basename(f), "%.1f" % last, ev_s, str(len(errs)), err_s, mode_s, crit_s]))
    except Exception as e:
        print(os.path.basename(f), "ERROR", e, sep=";")
