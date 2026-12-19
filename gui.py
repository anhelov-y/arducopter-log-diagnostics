#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Вікно для запуску diagnose.py: вибір журналу (або папки), папки результатів і порогів.

Файл лише викликає diagnose.main(); логіка детектора й порогового шару не змінюється.
Запуск: python gui.py
Порожнє поле порога означає значення за замовчуванням або значення з параметрів апарата в журналі
(для порогів батареї). Поля задають лише ті ключі, які користувач змінює; повний перелік ключів
наведено в README (розділ «Налаштування порогів») і в thresholds.example.json.
"""
import os, sys, io, json, tempfile, threading, queue, webbrowser, contextlib

import diagnose

# поля вікна: ключ порога, підпис, одиниця
FIELDS = [
    ('batt_low_volt', 'Низька напруга батареї (BATT_LOW_VOLT)', 'В'),
    ('batt_crt_volt', 'Критична напруга батареї (BATT_CRT_VOLT)', 'В'),
    ('batt_capacity_mah', 'Ємність батареї (BATT_CAPACITY)', 'мА·год'),
    ('batt_low_mah', 'Низький залишок ємності (BATT_LOW_MAH)', 'мА·год'),
    ('batt_crt_mah', 'Критичний залишок ємності (BATT_CRT_MAH)', 'мА·год'),
    ('vibe_warn', 'Вібрація, попередження', 'м/с²'),
    ('vibe_crit', 'Вібрація, критично', 'м/с²'),
    ('nsats_min', 'Мінімум супутників GPS', 'шт.'),
    ('hdop_bad', 'HDop, понад', ''),
    ('rcou_sat_us', 'Насичення виходу на мотор (RCOU)', 'мкс'),
]

# підказки для порожніх полів: ті самі значення, які діють у засобі
NONE_HINT = {
    'batt_low_volt': 'BATT_LOW_VOLT з параметрів апарата в журналі',
    'batt_crt_volt': 'BATT_CRT_VOLT з параметрів апарата в журналі',
    'batt_capacity_mah': 'BATT_CAPACITY з параметрів апарата в журналі',
    'batt_low_mah': 'BATT_LOW_MAH з параметрів апарата в журналі',
    'batt_crt_mah': 'BATT_CRT_MAH з параметрів апарата в журналі',
    'rcou_sat_us': 'перевірку вимкнено',
}

WARNING = ('Порожнє поле не вимикає перевірку. Для порожніх полів діє значення, показане праворуч від поля: '
           'значення за замовчуванням з документації ArduPilot або параметр апарата з журналу. '
           'Введене число замінює його лише для цього запуску.')


def num(v):
    """число для показу: десятковий роздільник кома, зайві нулі прибрано"""
    return ('%g' % v).replace('.', ',')


def default_text(key, unit=''):
    """що застосовується, якщо поле порога порожнє (береться з diagnose.THRESH_DEFAULT)"""
    v = diagnose.THRESH_DEFAULT[key]
    if v is None: return NONE_HINT[key]
    return ('%s %s' % (num(v), unit)).strip()


def other_values():
    """вихідні значення, яких немає серед полів вікна: [(розділ, [(назва, значення)])]; усе береться з diagnose"""
    T, D = diagnose.THRESH_DEFAULT, diagnose.DEFAULT_PARAMS
    names = diagnose.SUBSYS
    pr = [
        ('Приріст лічильника VIBE.Clip (кліпінг акселерометра)', 'будь-який' if T['clip_any'] else 'не перевіряється'),
        ('Crash Check: розходження кута', '%s °, не менше %s с' % (num(T['crash_angle_deg']), num(T['crash_hold_s']))),
        ('XKF4 (SV, SP, SH, SM): тест-коефіцієнт фільтра', '%s і більше' % num(T['ekf_ratio'])),
        ('Тривалість низької напруги батареї', 'BATT_LOW_TIMER з журналу, інакше 10 с'),
        ('Прапорці здоров\'я IMU, MAG, BARO', 'перевіряються' if T['health_flags'] else 'не перевіряються'),
        ('GPS: тип фіксації, не нижче', '%d (3D)' % T['gps_fix_min']),
        ('Розмах поля компаса', '%s %% увага, %s %% тривога' % (num(T['mag_span_warn']), num(T['mag_span_crit']))),
        ('Насичення виходу на мотор: тривалість', '%s с' % num(T['rcou_sat_hold_s'])),
        ('Підсистеми ERR у списку подій', ', '.join('%d %s' % (k, names.get(k, '?')) for k in T['err_subsys'])),
    ]
    st = [
        ('K: множник стандартного відхилення еталона', str(D['K'])),
        ('P: число відліків поспіль за межею', str(D['P'])),
        ('FS: множник мінімального відхилення (неперервні ознаки)', str(D['FS'])),
        ('Еталонне вікно після АРМ (REF0 до REF1)', 'від %s до %s с' % (num(D['REF0']), num(D['REF1']))),
        ('Початок аналізу після АРМ', '%s с (REF1)' % num(D['REF1'])),
        ('Короткий політ: межа повного еталона', '%s с' % num(diagnose.MIN_FULL)),
        ('Короткий політ: еталон', 'перші %s %% польоту після АРМ' % num(diagnose.SHORT_FRAC * 100)),
        ('Критична подія: підсистеми ERR', ', '.join('%d %s' % (k, names.get(k, '?')) for k in diagnose.CRIT_SUBSYS)),
    ]
    jr = [('Параметри апарата, що зчитуються з журналу', ', '.join(diagnose.VEHICLE_PARAMS))]
    return [('Пороговий шар (змінюється файлом порогів JSON)', pr),
            ('Статистичний шар (змінюється параметром --params у командному рядку)', st),
            ('З журналу автопілота', jr)]


def parse_number(text):
    """порожній рядок дає None; кома й крапка прийнятні як десятковий роздільник; помилка дає ValueError"""
    s = text.strip().replace(',', '.')
    if not s: return None
    v = float(s)
    return int(v) if v == int(v) and '.' not in s else v


def collect_thresholds(values):
    """values: {ключ: рядок з поля}; повертає словник лише заповнених порогів"""
    out = {}
    for key, text in values.items():
        v = parse_number(text)
        if v is not None: out[key] = v
    return out


def build_argv(src, out, thr_values, thr_file=None, no_ext=False, tmp_dir=None, short=False):
    """формує аргументи для diagnose.main(); якщо задано пороги у полях, вони записуються у тимчасовий JSON
    (поверх файлу порогів, якщо його вказано)"""
    argv = [src, '-o', out]
    user = {}
    if thr_file:
        with open(thr_file, encoding='utf-8') as f: user.update(json.load(f))
    user.update(collect_thresholds(thr_values))
    if user:
        fd, path = tempfile.mkstemp(suffix='.json', prefix='thr_', dir=tmp_dir)
        with os.fdopen(fd, 'w', encoding='utf-8') as f: json.dump(user, f, ensure_ascii=False, indent=2)
        argv += ['--thresholds', path]
    if no_ext: argv.append('--no-ext')
    if short: argv.append('--short')
    return argv


def reset_thresholds():
    """пороги в процесі повертаються до значень за замовчуванням перед кожним запуском"""
    diagnose.THRESH.clear(); diagnose.THRESH.update(diagnose.THRESH_DEFAULT)


def run_diagnose(argv):
    """запуск diagnose.main з перехопленням виводу; повертає (код, текст)"""
    reset_thresholds()
    buf = io.StringIO()
    try:
        with contextlib.redirect_stdout(buf):
            code = diagnose.main(argv)
    except SystemExit as e:
        code = e.code if isinstance(e.code, int) else 1
        if isinstance(e.code, str): buf.write(e.code + '\n')
    except Exception as e:
        code = 1; buf.write('ПОМИЛКА: %s: %s\n' % (type(e).__name__, e))
    return code, buf.getvalue()


def find_report(src, out):
    """шлях до report.html для одного журналу або до summary.csv для папки"""
    if os.path.isfile(src):
        stem = diagnose.re.sub(r'[^\w.-]+', '_', os.path.splitext(os.path.basename(src))[0])
        p = os.path.join(out, stem, 'report.html')
        if os.path.exists(p): return p
    s = os.path.join(out, 'summary.csv')
    return s if os.path.exists(s) else None


def main_window():
    import tkinter as tk
    from tkinter import ttk, filedialog, messagebox

    root = tk.Tk(); root.title('Діагностика польотних журналів ArduPilot')
    root.geometry('900x900')
    pad = {'padx': 6, 'pady': 3}
    frm = ttk.Frame(root); frm.pack(fill='both', expand=True, padx=8, pady=8)

    src = tk.StringVar(); out = tk.StringVar(value=os.path.abspath('diagnose_out')); thr_file = tk.StringVar()
    no_ext = tk.BooleanVar(value=False); short = tk.BooleanVar(value=False); vals = {k: tk.StringVar() for k, _, _ in FIELDS}
    state = {'report': None}

    def row(r, label, var, browse):
        ttk.Label(frm, text=label).grid(row=r, column=0, sticky='w', **pad)
        ttk.Entry(frm, textvariable=var, width=70).grid(row=r, column=1, sticky='we', **pad)
        ttk.Button(frm, text='Обрати', command=browse).grid(row=r, column=2, **pad)

    row(0, 'Журнал .bin', src, lambda: src.set(filedialog.askopenfilename(filetypes=[('ArduPilot log', '*.bin *.BIN'), ('Усі файли', '*.*')]) or src.get()))
    ttk.Button(frm, text='Папка', command=lambda: src.set(filedialog.askdirectory() or src.get())).grid(row=0, column=3, **pad)
    row(1, 'Папка результатів', out, lambda: out.set(filedialog.askdirectory() or out.get()))
    row(2, 'Файл порогів JSON (необов\'язково)', thr_file, lambda: thr_file.set(filedialog.askopenfilename(filetypes=[('JSON', '*.json')]) or thr_file.get()))

    ttk.Label(frm, text=WARNING, wraplength=860, foreground='#8a4b00', justify='left').grid(row=3, column=0, columnspan=4, sticky='we', **pad)
    box = ttk.LabelFrame(frm, text='Пороги (змінюються лише заповнені поля)')
    box.grid(row=4, column=0, columnspan=4, sticky='we', **pad)
    for i, (k, label, unit) in enumerate(FIELDS):
        ttk.Label(box, text=label).grid(row=i, column=0, sticky='w', **pad)
        ttk.Entry(box, textvariable=vals[k], width=12).grid(row=i, column=1, **pad)
        ttk.Label(box, text=unit).grid(row=i, column=2, sticky='w', **pad)
        hint = ttk.Label(box, foreground='#666666'); hint.grid(row=i, column=3, sticky='w', **pad)

        def refresh(*_, k=k, unit=unit, hint=hint, var=vals[k]):
            if var.get().strip(): hint.config(text='буде застосовано введене значення', foreground='#1a6b1a')
            else: hint.config(text='якщо порожньо: ' + default_text(k, unit), foreground='#666666')
        vals[k].trace_add('write', refresh); refresh()

    info = ttk.LabelFrame(frm, text='Інші вихідні значення, які використовує аналіз (лише для перегляду)')
    info.grid(row=5, column=0, columnspan=4, sticky='we', **pad)
    txt = tk.Text(info, height=11, wrap='word', background='#f4f4f4', relief='flat')
    sb = ttk.Scrollbar(info, command=txt.yview); txt.config(yscrollcommand=sb.set)
    txt.pack(side='left', fill='both', expand=True); sb.pack(side='right', fill='y')
    txt.tag_configure('h', font=('TkDefaultFont', 9, 'bold'))
    for title, rows in other_values():
        txt.insert('end', title + '\n', 'h')
        for name, value in rows: txt.insert('end', '  %s: %s\n' % (name, value))
    txt.config(state='disabled')

    ttk.Checkbutton(frm, text='Без розширеного блоку (--no-ext): не читати додаткові записи (ATT, батарея, ESC), менше перевірок', variable=no_ext).grid(row=6, column=0, columnspan=4, sticky='w', **pad)
    ttk.Checkbutton(frm, text='Скорочений звіт (--short): аналіз той самий, у звіті лише проблеми', variable=short).grid(row=7, column=0, columnspan=4, sticky='w', **pad)

    log = tk.Text(frm, height=10, wrap='word'); log.grid(row=9, column=0, columnspan=4, sticky='nsew', **pad)
    frm.rowconfigure(9, weight=1); frm.columnconfigure(1, weight=1)
    btn_run = ttk.Button(frm, text='Запустити'); btn_open = ttk.Button(frm, text='Відкрити звіт', state='disabled')
    btn_run.grid(row=8, column=0, **pad); btn_open.grid(row=8, column=1, sticky='w', **pad)
    q = queue.Queue()

    def work(argv, s, o):
        code, text = run_diagnose(argv); q.put((code, text, find_report(s, o)))

    def poll():
        try:
            code, text, rep = q.get_nowait()
        except queue.Empty:
            root.after(300, poll); return
        log.insert('end', text + ('\nЗавершено з кодом %s\n' % code)); log.see('end')
        btn_run.config(state='normal'); state['report'] = rep
        btn_open.config(state='normal' if rep else 'disabled')

    def start():
        s, o = src.get().strip(), out.get().strip()
        if not s or not os.path.exists(s): messagebox.showerror('Помилка', 'Вкажіть існуючий журнал .bin або папку з журналами'); return
        try:
            argv = build_argv(s, o, {k: v.get() for k, v in vals.items()}, thr_file.get().strip() or None, no_ext.get(), short=short.get())
        except (ValueError, OSError) as e:
            messagebox.showerror('Помилка в порогах', str(e)); return
        log.delete('1.0', 'end'); log.insert('end', 'Запуск: diagnose.py ' + ' '.join(argv) + '\n')
        btn_run.config(state='disabled'); btn_open.config(state='disabled')
        threading.Thread(target=work, args=(argv, s, o), daemon=True).start(); root.after(300, poll)

    btn_run.config(command=start)
    btn_open.config(command=lambda: state['report'] and webbrowser.open('file://' + os.path.abspath(state['report'])))
    root.mainloop()


if __name__ == '__main__':
    main_window()
