"""Четверта перевірка .bin логів BASiC: які записи є в журналах і чи видно момент введення відмови.
Запуск (без знака >):   python inspect_logs.py "C:\\magistr\\DataFlash Binary Logs"
Необов'язковий другий аргумент: папка для результатів (за замовчуванням поточна).
Потрібно: pip install pymavlink

Створює п'ять файлів (UTF-8 з BOM, роздільник ";"):
  types_summary.csv   тип запису; у скількох журналах є; загальна кількість; список полів
  types_by_file.csv   журнал; тип відмови; тип запису; кількість записів
  parm_changes.csv    зміни параметрів під час польоту: журнал; тип відмови; час, с; параметр; початкове значення; нове значення
                      (початкове порожнє, якщо параметр уперше записано пізніше за 30 с після першого PARM)
  file_summary.csv    по журналу: t_first, t_ERR24 (перший ERR Subsys 24), t_ERR_crit (перший failsafe ERR),
                      t_last_RCIN, rcin_after_crit (скільки записів RCIN після failsafe ERR), останні C1..C4 до і в кінці
  field_stats.csv     журнал; тип; запис; поле; мін.; макс.; середнє (для VIBE, IMU, ATT, BAT, RCOU, RCIN, NKF4, XKF4, CTUN)
"""
import sys, os, re, glob
from pymavlink import mavutil

CRIT = {5, 6, 8, 9, 17, 23, 29, 12}
STATS = {"VIBE", "IMU", "ATT", "BAT", "RCOU", "RCIN", "NKF4", "XKF4", "CTUN"}
SKIP_FIELDS = {"TimeUS", "I", "C", "Instance", "Id"}


def f(x):
    return "" if x is None else ("%.3f" % x if isinstance(x, float) else str(x))


def analyse(path):
    m = mavutil.mavlink_connection(path)
    counts, fields = {}, {}
    parm_first, parm_t0, changes = {}, None, []
    t_first = t_err24 = t_crit = None
    rcin = []                      # (t, C1, C2, C3, C4)
    stat = {}                      # (тип, поле) -> [мін, макс, сума, n]
    while True:
        msg = m.recv_match()
        if msg is None:
            break
        k = msg.get_type()
        if k in ("FMT", "FMTU", "UNIT", "MULT", "FMT_UNIT"):
            continue
        counts[k] = counts.get(k, 0) + 1
        if k not in fields:
            fields[k] = list(msg.get_fieldnames())
        t = getattr(msg, "TimeUS", None)
        t = t / 1e6 if t is not None else None
        if t is not None and (t_first is None or t < t_first):
            t_first = t
        if k == "PARM":
            if parm_t0 is None:
                parm_t0 = t
            name, val = msg.Name, msg.Value
            if name not in parm_first:
                parm_first[name] = val
                if t is not None and parm_t0 is not None and t - parm_t0 > 30:
                    changes.append((t, name, None, val))
            elif parm_first[name] != val:
                changes.append((t, name, parm_first[name], val))
                parm_first[name] = val
        elif k == "ERR":
            if msg.Subsys == 24 and t_err24 is None:
                t_err24 = t
            if msg.Subsys in CRIT and t_crit is None:
                t_crit = t
        elif k == "RCIN":
            rcin.append((t, getattr(msg, "C1", None), getattr(msg, "C2", None),
                         getattr(msg, "C3", None), getattr(msg, "C4", None)))
        if k in STATS:
            for fn in fields[k]:
                if fn in SKIP_FIELDS:
                    continue
                v = getattr(msg, fn, None)
                if isinstance(v, (int, float)):
                    s = stat.setdefault((k, fn), [v, v, 0.0, 0])
                    s[0] = min(s[0], v); s[1] = max(s[1], v); s[2] += v; s[3] += 1
    return counts, fields, changes, t_first, t_err24, t_crit, rcin, stat


if __name__ == "__main__":
    root = sys.argv[1]
    outdir = sys.argv[2] if len(sys.argv) > 2 else "."
    os.makedirs(outdir, exist_ok=True)
    files = sorted(glob.glob(os.path.join(root, "**", "*.[bB][iI][nN]"), recursive=True))
    print("Знайдено логів:", len(files))
    summ, summ_fields = {}, {}

    def op(n):
        return open(os.path.join(outdir, n), "w", encoding="utf-8-sig")

    with op("types_by_file.csv") as fb, op("parm_changes.csv") as fp, op("file_summary.csv") as fs, op("field_stats.csv") as ff:
        fb.write("file;type;msg;count\n")
        fp.write("file;type;t;param;initial;new\n")
        fs.write("file;type;t_first;t_ERR24;t_ERR_crit;t_last_RCIN;rcin_after_crit;"
                 "C1_before_crit;C2_before_crit;C3_before_crit;C4_before_crit;C1_last;C2_last;C3_last;C4_last\n")
        ff.write("file;type;msg;field;min;max;mean\n")
        for path in files:
            name = os.path.basename(path)
            mt = re.search(r"\((.*?)\)", name)
            ftype = mt.group(1) if mt else ""
            try:
                counts, fields, changes, t_first, t_err24, t_crit, rcin, stat = analyse(path)
            except Exception as e:
                print("ПОМИЛКА", name, e)
                continue
            for k, n in sorted(counts.items()):
                fb.write("%s;%s;%s;%d\n" % (name, ftype, k, n))
                s = summ.setdefault(k, [0, 0])
                s[0] += 1; s[1] += n
                summ_fields.setdefault(k, ",".join(fields[k]))
            for t, p, a, b in changes:
                fp.write("%s;%s;%s;%s;%s;%s\n" % (name, ftype, f(t), p, f(a), f(b)))
            after = [r for r in rcin if t_crit is not None and r[0] >= t_crit]
            before = [r for r in rcin if t_crit is not None and r[0] < t_crit]
            rb = before[-1] if before else (None,) * 5
            rl = rcin[-1] if rcin else (None,) * 5
            fs.write(";".join([name, ftype, f(t_first), f(t_err24), f(t_crit), f(rl[0]), str(len(after)) if t_crit is not None else "",
                               f(rb[1]), f(rb[2]), f(rb[3]), f(rb[4]), f(rl[1]), f(rl[2]), f(rl[3]), f(rl[4])]) + "\n")
            for (k, fn), (lo, hi, sm, n) in sorted(stat.items()):
                ff.write("%s;%s;%s;%s;%s;%s;%s\n" % (name, ftype, k, fn, f(lo), f(hi), f(sm / n)))
            for o in (fb, fp, fs, ff):
                o.flush()
            print(name)
    with op("types_summary.csv") as fo:
        fo.write("msg;files;total;fields\n")
        for k in sorted(summ):
            fo.write("%s;%d;%d;%s\n" % (k, summ[k][0], summ[k][1], summ_fields[k]))
    print("Готово. Файли в папці:", os.path.abspath(outdir))
