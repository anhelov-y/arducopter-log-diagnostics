"""Перевірка логів групи Б: чи це SITL чи реальний апарат, чи є ознаки атаки чи вітрового збурення.
Запуск: python check_physical.py "C:\\шлях\\до\\Physical Experiment" "C:\\magistr\\check_physical.txt"
Потрібно: pip install pymavlink. Результат: текстовий файл UTF-8 (його й надіслати)."""
import sys, os, glob, re
from pymavlink import mavutil
KEY = re.compile(r'attack|inject|recover|wind|noise|spoof|fuzz|rapid|guard|failsafe|crash|ekf|vibration|clip', re.I)
def one(path):
    m = mavutil.mavlink_connection(path)
    types = {}; msgs = []; parm_first = {}; parm_chg = {}; ev = []; mode = []; gps0 = None; fmt_board = None
    t0 = t1 = None
    while True:
        g = m.recv_match()
        if g is None: break
        ty = g.get_type(); types[ty] = types.get(ty, 0) + 1
        d = g.to_dict(); tu = d.get('TimeUS')
        if tu is not None:
            t = tu / 1e6; t0 = t if t0 is None else t0; t1 = t
        if ty == 'MSG': msgs.append((t, d.get('Message', '')))
        elif ty == 'PARM':
            n, v = d['Name'], d['Value']
            if n not in parm_first: parm_first[n] = v
            elif parm_first[n] != v: parm_chg.setdefault(n, []).append((round(t, 2), v))
        elif ty == 'EV': ev.append((round(t, 2), d['Id']))
        elif ty == 'MODE': mode.append((round(t, 2), d.get('ModeNum', d.get('Mode'))))
        elif ty == 'GPS' and gps0 is None and d.get('Status', 0) >= 3 and d.get('Lat'): gps0 = (d['Lat'], d['Lng'], d.get('NSats'))
    out = ['=== %s' % os.path.basename(path)]
    out.append('тривалість запису, с: %.1f' % ((t1 or 0) - (t0 or 0)))
    out.append('є записи SIM/SIM2 (ознака SITL): %s; MOTB: %s; типів записів: %d' % (('SIM' in types or 'SIM2' in types), 'MOTB' in types, len(types)))
    out.append('перше GPS (lat, lng, NSats): %s' % (gps0,))
    out.append('параметри SIM_* у PARM: %s' % sorted(n for n in parm_first if n.startswith('SIM_'))[:12])
    out.append('параметри з ключами WIND/ATK/RAPID/SI у PARM: %s' % sorted((n, parm_first[n]) for n in parm_first if re.search(r'WIND|ATK|RAPID|ATTACK|^SI_', n)))
    out.append('параметри, що змінювались під час запису (до 15): %s' % list(parm_chg.items())[:15])
    out.append('EV (час, Id), перші 12: %s' % ev[:12])
    out.append('MODE (час, номер), перші 12: %s' % mode[:12])
    out.append('перші 6 повідомлень MSG: %s' % [x[1] for x in msgs[:6]])
    out.append('MSG із ключовими словами (до 20): %s' % [(round(t, 1), s) for t, s in msgs if KEY.search(s)][:20])
    return '\n'.join(out)
src, outp = sys.argv[1], sys.argv[2]
files = [src] if os.path.isfile(src) else sorted(glob.glob(os.path.join(src, '**', '*.[bB][iI][nN]'), recursive=True))
if not files:
    sys.exit('ПОМИЛКА: у %r не знайдено жодного .BIN. Перевірте шлях (без \\ перед закриваючою лапкою).' % src)
print('знайдено файлів:', len(files), flush=True)
res = []
for f in files:
    print('розбір', f, flush=True)
    res.append(one(f))
txt = '\n\n'.join(res)
with open(outp, 'w', encoding='utf-8-sig') as fh:
    fh.write(txt)
print('записано', len(txt), 'символів у', outp)
