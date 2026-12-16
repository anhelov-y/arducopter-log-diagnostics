"""Перевірка .bin логів ArduPilot: чи є записи ERR, EV, MODE, MSG і де перша критична подія.
Запуск:  python check_logs.py ШЛЯХ_ДО_ПАПКИ_З_BIN  > result.csv
Потрібно: pip install pymavlink
"""
import sys, glob, os
from pymavlink import mavutil

FAILSAFE_SUBSYS = {5, 6, 8, 9, 17, 23, 29}
CRASH_SUBSYS = 12
EV_ARMED = 10  # EV Id 10 = ARMED

def analyse(path):
    m = mavutil.mavlink_connection(path)
    n = {"ERR": 0, "EV": 0, "MODE": 0, "MSG": 0}
    t_arm = None
    t_crit = None
    crit = ""
    while True:
        msg = m.recv_match(type=list(n))
        if msg is None:
            break
        t = getattr(msg, "TimeUS", 0) / 1e6
        k = msg.get_type()
        n[k] += 1
        if k == "EV" and msg.Id == EV_ARMED and t_arm is None:
            t_arm = t
        if k == "ERR" and t_arm is not None and t_crit is None:
            if msg.Subsys in FAILSAFE_SUBSYS or msg.Subsys == CRASH_SUBSYS:
                t_crit = t
                crit = "Subsys=%d ECode=%d" % (msg.Subsys, msg.ECode)
    return n, t_arm, t_crit, crit

files = sorted(glob.glob(os.path.join(sys.argv[1], "**", "*.[bB][iI][nN]"), recursive=True))
print("file;ERR;EV;MODE;MSG;t_armed_s;t_critical_s;critical")
for f in files:
    try:
        n, ta, tc, c = analyse(f)
        print(";".join(map(str, [os.path.basename(f), n["ERR"], n["EV"], n["MODE"], n["MSG"],
              "" if ta is None else round(ta, 1), "" if tc is None else round(tc, 1), c])))
    except Exception as e:
        print(os.path.basename(f), "ERROR", e, sep=";")
