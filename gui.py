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


def build_argv(src, out, thr_values, thr_file=None, no_ext=False, tmp_dir=None):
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
    root.geometry('820x720')
    pad = {'padx': 6, 'pady': 3}
    frm = ttk.Frame(root); frm.pack(fill='both', expand=True, padx=8, pady=8)

    src = tk.StringVar(); out = tk.StringVar(value=os.path.abspath('diagnose_out')); thr_file = tk.StringVar()
    no_ext = tk.BooleanVar(value=False); vals = {k: tk.StringVar() for k, _, _ in FIELDS}
    state = {'report': None}

    def row(r, label, var, browse):
        ttk.Label(frm, text=label).grid(row=r, column=0, sticky='w', **pad)
        ttk.Entry(frm, textvariable=var, width=70).grid(row=r, column=1, sticky='we', **pad)
        ttk.Button(frm, text='Обрати', command=browse).grid(row=r, column=2, **pad)

    row(0, 'Журнал .bin', src, lambda: src.set(filedialog.askopenfilename(filetypes=[('ArduPilot log', '*.bin *.BIN'), ('Усі файли', '*.*')]) or src.get()))
    ttk.Button(frm, text='Папка', command=lambda: src.set(filedialog.askdirectory() or src.get())).grid(row=0, column=3, **pad)
    row(1, 'Папка результатів', out, lambda: out.set(filedialog.askdirectory() or out.get()))
    row(2, 'Файл порогів JSON (необов\'язково)', thr_file, lambda: thr_file.set(filedialog.askopenfilename(filetypes=[('JSON', '*.json')]) or thr_file.get()))

    box = ttk.LabelFrame(frm, text='Пороги (порожнє поле: значення за замовчуванням або з параметрів апарата в журналі)')
    box.grid(row=3, column=0, columnspan=4, sticky='we', **pad)
    for i, (k, label, unit) in enumerate(FIELDS):
        ttk.Label(box, text=label).grid(row=i, column=0, sticky='w', **pad)
        ttk.Entry(box, textvariable=vals[k], width=12).grid(row=i, column=1, **pad)
        ttk.Label(box, text=unit).grid(row=i, column=2, sticky='w', **pad)
    ttk.Checkbutton(frm, text='Без розширеного блоку (--no-ext)', variable=no_ext).grid(row=4, column=0, columnspan=2, sticky='w', **pad)

    log = tk.Text(frm, height=16, wrap='word'); log.grid(row=6, column=0, columnspan=4, sticky='nsew', **pad)
    frm.rowconfigure(6, weight=1); frm.columnconfigure(1, weight=1)
    btn_run = ttk.Button(frm, text='Запустити'); btn_open = ttk.Button(frm, text='Відкрити звіт', state='disabled')
    btn_run.grid(row=5, column=0, **pad); btn_open.grid(row=5, column=1, sticky='w', **pad)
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
            argv = build_argv(s, o, {k: v.get() for k, v in vals.items()}, thr_file.get().strip() or None, no_ext.get())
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
