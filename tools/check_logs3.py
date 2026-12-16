"""Третя перевірка .bin логів ArduPilot (BASiC): момент виникнення відмови за полями логу.
Для кожного логу записує в csv (роздільник ";", кодування UTF-8):
 - тип відмови з назви файлу;
 - t_first: час першого записа (с від початку відліку TimeUS);
 - t_EV10, t_EV15: перші EV ARMED (Id 10) та AUTO_ARMED (Id 15);
 - t_AH0, t_GH0: перший момент, коли IMU.AH (акселерометр) або IMU.GH (гіроскоп) змінюється з 1 на 0;
 - t_MAGH0, t_BAROH0: те саме для MAG.Health і BARO.Health (BARO.H);
 - t_GPS_loss: перший GPS.Status <= 1 після того, як статус був >= 3;
 - t_ERR2_2: перший ERR Subsys 2 ECode 2 (втрата радіо);
 - t_ERR_first, t_crit, crit: перший будь-який ERR; перший failsafe ERR (Subsys 5, 6, 8, 9, 17, 23, 29, 12) і його Subsys/ECode.
Запуск:  python check_logs3.py "ШЛЯХ_ДО_ПАПКИ"   (без знака >; другий аргумент необов'язковий, за замовчуванням result3_fields.csv)
Потрібно: pip install pymavlink
"""
import sys, glob, os, re
from pymavlink import mavutil

CRIT = {5, 6, 8, 9, 17, 23, 29, 12}
COLS = ["file", "type", "t_first", "t_EV10", "t_EV15", "t_AH0", "t_GH0", "t_MAGH0", "t_BAROH0",
        "t_GPS_loss", "t_ERR2_2", "t_ERR_first", "t_crit", "crit"]

def fmt(x):
    return "" if x is None else ("%.2f" % x if isinstance(x, float) else str(x))

def analyse(path):
    m = mavutil.mavlink_connection(path)
    r = dict.fromkeys(COLS)
    seen_ok = {}      # (тип, інстанс, поле) -> було значення 1
    gps_ok = {}       # інстанс -> був статус >= 3
    while True:
        msg = m.recv_match(type=["IMU", "MAG", "BARO", "GPS", "ERR", "EV"])
        if msg is None:
            break
        t = getattr(msg, "TimeUS", 0) / 1e6
        if r["t_first"] is None or t < r["t_first"]:
            r["t_first"] = t
        k = msg.get_type()
        inst = getattr(msg, "I", 0)
        if k == "EV":
            if msg.Id == 10 and r["t_EV10"] is None: r["t_EV10"] = t
            if msg.Id == 15 and r["t_EV15"] is None: r["t_EV15"] = t
        elif k == "ERR":
            if r["t_ERR_first"] is None: r["t_ERR_first"] = t
            if msg.Subsys == 2 and msg.ECode == 2 and r["t_ERR2_2"] is None: r["t_ERR2_2"] = t
            if msg.Subsys in CRIT and r["t_crit"] is None:
                r["t_crit"] = t; r["crit"] = "%d/%d" % (msg.Subsys, msg.ECode)
        elif k == "GPS":
            st = getattr(msg, "Status", None)
            if st is None: continue
            if st >= 3: gps_ok[inst] = True
            elif st <= 1 and gps_ok.get(inst) and r["t_GPS_loss"] is None: r["t_GPS_loss"] = t
        else:
            fields = {"IMU": [("AH", "t_AH0"), ("GH", "t_GH0")],
                      "MAG": [("Health", "t_MAGH0")],
                      "BARO": [("Health", "t_BAROH0"), ("H", "t_BAROH0")]}[k]
            for fname, col in fields:
                v = getattr(msg, fname, None)
                if v is None: continue
                key = (k, inst, fname)
                if v:
                    seen_ok[key] = True
                elif seen_ok.get(key) and (r[col] is None or t < r[col]):
                    r[col] = t
    return r

if __name__ == "__main__":
    files = sorted(glob.glob(os.path.join(sys.argv[1], "**", "*.[bB][iI][nN]"), recursive=True))
    outname = sys.argv[2] if len(sys.argv) > 2 else "result3_fields.csv"
    with open(outname, "w", encoding="utf-8-sig") as out:
        out.write(";".join(COLS) + "\n")
        for f in files:
            name = os.path.basename(f)
            try:
                r = analyse(f)
                r["file"] = name
                mt = re.search(r"\((.*?)\)", name)
                r["type"] = mt.group(1) if mt else ""
                out.write(";".join(fmt(r[c]) for c in COLS) + "\n")
            except Exception as e:
                out.write("%s;ERROR %s\n" % (name, e))
            out.flush()
            print(name, file=sys.stderr)
    print("Готово. Результат у файлі:", os.path.abspath(outname), file=sys.stderr)
