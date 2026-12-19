"""Автоматичні тести порогового шару, файлу порогів і незмінності статистичного шару.
Запуск з кореня репозиторію: python -m pytest tests -q
Тести з реальним журналом пропускаються, якщо змінна середовища DIAG_TEST_LOG не вказує на файл .BIN."""
import os, sys, json, copy
import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import diagnose as d


@pytest.fixture(autouse=True)
def reset_thresholds():
    d.THRESH.clear(); d.THRESH.update(copy.deepcopy(d.THRESH_DEFAULT))
    yield
    d.THRESH.clear(); d.THRESH.update(copy.deepcopy(d.THRESH_DEFAULT))


def sig(t, v):
    return (np.array(t, float), np.array(v, float), 0.0)


def make_ex(signals=None, err=None, msg=None):
    return {'sig': signals or {}, 'err': err or [], 'msg': msg or []}


T = np.arange(0, 40, 0.5)


def labels(res):
    return [r[0] for r in res]


def test_vibe_two_levels():
    v = np.where(T > 20, 70, np.where(T > 10, 40, 5))
    res = d.abs_first(make_ex({'VIBE.Vibe[0]': sig(T, v)}), 0.0, 40.0, {})
    lab = labels(res)
    assert any('30' in x and 'можливі' in x for x in lab) and any('60' in x for x in lab)
    t30 = [r[1] for r in res if 'можливі' in r[0]][0]; t60 = [r[1] for r in res if 'майже' in r[0]][0]
    assert 10 < t30 < 11 and 20 < t60 < 21


def test_clip_any_increase_and_flat():
    flat = d.abs_first(make_ex({'VIBE.Clip[0]': sig(T, np.zeros(len(T)))}), 0.0, 40.0, {})
    assert not any('Clip' in x for x in labels(flat))
    inc = d.abs_first(make_ex({'VIBE.Clip[0]': sig(T, np.where(T > 12, 1, 0))}), 0.0, 40.0, {})
    assert any('Clip' in x for x in labels(inc))


def test_nsats_threshold_from_documentation_and_user_override():
    ex = make_ex({'GPS.NSats[0]': sig(T, np.full(len(T), 10))})
    res = d.abs_first(ex, 0.0, 40.0, {})
    assert any('12' in x and 'документація' in x for x in labels(res))
    d.THRESH['nsats_min'] = 8
    res2 = d.abs_first(ex, 0.0, 40.0, {})
    assert not any('супутників' in x for x in labels(res2))


def test_health_flags_and_gps_fix():
    ex = make_ex({'IMU.AH[0]': sig(T, np.where(T > 15, 0, 1)), 'MAG.Health[0]': sig(T, np.ones(len(T))), 'GPS.Status[0]': sig(T, np.where(T < 5, 2, 3))})
    res = d.abs_first(ex, 0.0, 40.0, {})
    lab = labels(res)
    assert any('акселерометр' in x for x in lab) and not any('Компас' in x for x in lab) and any('3D' in x for x in lab)
    d.THRESH['health_flags'] = False
    assert not d.abs_first(ex, 0.0, 40.0, {})


def test_ekf_ratio():
    ex = make_ex({'XKF4.SV[0]': sig(T, np.where(T > 8, 1.4, 0.2))})
    res = d.abs_first(ex, 0.0, 40.0, {})
    assert any('EKF' in x for x in labels(res))


def test_err_subsystems_and_caveat():
    ex = make_ex(err=[(5.0, 24, 1), (6.0, 11, 0), (7.0, 12, 1), (8.0, 15, 1)])
    res = d.abs_first(ex, 0.0, 40.0, {})
    lab = ' | '.join(labels(res))
    assert 'EKF Primary changed' in lab and 'не завжди відмова' in lab
    assert 'Crash Check' in lab
    assert 'GPS, код 0' not in lab            # нульовий код не береться
    assert 'Parachute' not in lab             # підсистему 15 вилучено з переліку


def test_msg_texts():
    ex = make_ex(msg=[(3.0, 'Crash: Disarming: AngErr=132>30, Accel=1.2<3.0'), (4.0, 'Potential Thrust Loss (3)'), (5.0, 'Yaw imbalance 40%')])
    lab = ' | '.join(labels(d.abs_first(ex, 0.0, 40.0, {})))
    assert 'втрату тяги' in lab and 'дисбаланс' in lab and 'аварію' in lab


def test_battery_voltage_needs_timer_and_uses_vehicle_params():
    tb = np.arange(0, 40, 0.5); volt = np.where((tb > 10) & (tb < 14), 9.0, 12.0)
    ext = {('BAT', 0): {'t': tb, 'Volt': volt, 'CurrTot': tb * 10.0}, ('_params', 0): {'BATT_LOW_VOLT': [(0.0, 10.5)], 'BATT_LOW_TIMER': [(0.0, 10.0)], 'BATT_CAPACITY': [(0.0, 3300.0)]}}
    ex = make_ex()
    assert not any('Напруга' in x for x in labels(d.abs_first(ex, 0.0, 40.0, ext)))        # просідання 4 с коротше за 10 с
    ext[('_params', 0)]['BATT_LOW_TIMER'] = [(0.0, 2.0)]
    assert any('Напруга' in x for x in labels(d.abs_first(ex, 0.0, 40.0, ext)))
    d.THRESH['batt_timer_s'] = 1.0
    assert any('Напруга' in x for x in labels(d.abs_first(ex, 0.0, 40.0, ext)))


def test_battery_zero_parameter_disables_check():
    tb = np.arange(0, 40, 0.5)
    ext = {('BAT', 0): {'t': tb, 'Volt': np.full(len(tb), 1.0), 'CurrTot': tb * 100.0}, ('_params', 0): {'BATT_LOW_VOLT': [(0.0, 0.0)], 'BATT_LOW_MAH': [(0.0, 0.0)], 'BATT_CAPACITY': [(0.0, 3300.0)]}}
    assert not any('батареї' in x for x in labels(d.abs_first(make_ex(), 0.0, 40.0, ext)))


def test_battery_capacity_remaining():
    tb = np.arange(0, 40, 0.5)
    ext = {('BAT', 0): {'t': tb, 'Volt': np.full(len(tb), 12.0), 'CurrTot': tb * 100.0}, ('_params', 0): {'BATT_LOW_MAH': [(0.0, 500.0)], 'BATT_CAPACITY': [(0.0, 3300.0)]}}
    res = d.abs_first(make_ex(), 0.0, 40.0, ext)
    r = [x for x in res if 'ємності' in x[0]]
    assert r and 28 < r[0][1] < 29            # залишок 3300 - 100 t < 500 при t > 28


def test_rcou_saturation_only_with_user_limit():
    tb = np.arange(0, 40, 0.5); ext = {('RCOU', 0): {'t': tb, 'C1': np.where(tb > 20, 1950, 1500)}}
    assert not any('насичення' in x for x in labels(d.abs_first(make_ex(), 0.0, 40.0, ext)))
    d.THRESH['rcou_sat_us'] = 1900
    res = d.abs_first(make_ex(), 0.0, 40.0, ext)
    assert any('насичення' in x for x in labels(res))


def test_t_stop_cuts_events():
    ex = make_ex({'VIBE.Vibe[0]': sig(T, np.where(T > 30, 90, 5))})
    assert not d.abs_first(ex, 0.0, 25.0, {})


def test_load_thresholds_file(tmp_path):
    f = tmp_path / 'th.json'; f.write_text(json.dumps({'vibe_warn': 20}), encoding='utf-8')
    d.load_thresholds(str(f)); assert d.THRESH['vibe_warn'] == 20 and d.thr_src('vibe_warn') == 'задано користувачем'
    bad = tmp_path / 'bad.json'; bad.write_text(json.dumps({'vibe_warnn': 20}), encoding='utf-8')
    with pytest.raises(SystemExit): d.load_thresholds(str(bad))


def test_phase_labels():
    assert 'до' in d.phase(5.0, 15.0) and 'після' in d.phase(20.0, 15.0)


def test_defaults_match_documentation_values():
    D = d.THRESH_DEFAULT
    assert (D['vibe_warn'], D['vibe_crit'], D['hdop_bad'], D['nsats_min'], D['crash_angle_deg'], D['crash_hold_s']) == (30.0, 60.0, 2.0, 12, 30.0, 2.0)
    assert 15 not in D['err_subsys']


LOG = os.environ.get('DIAG_TEST_LOG')


@pytest.mark.skipif(not LOG or not os.path.isfile(LOG or ''), reason='DIAG_TEST_LOG не задано')
def test_statistical_layer_on_real_log():
    """власний журнал 00000002.BIN: перше сповіщення через 79,503 с, скорочене вікно 0,0..3,3 с (результат розділу 3)"""
    res = d.analyze(LOG, d.load_params(None), None)
    assert res['al'], 'сповіщень немає'
    assert abs(res['al'][0][0] - 79.503) < 0.01
    assert res['win'][0] == 0.0 and abs(res['win'][1] - 3.32) < 0.05


@pytest.mark.skipif(not LOG or not os.path.isfile(LOG or ''), reason='DIAG_TEST_LOG не задано')
def test_threshold_layer_on_real_log():
    """власний журнал: пороговий шар бачить вібрацію, Clip і запис Crash Check; усі події впорядковані за часом"""
    res = d.analyze(LOG, d.load_params(None), None)
    lab = ' | '.join(x[0] for x in res['abs'])
    assert 'VIBE понад 60' in lab and 'Clip' in lab and 'Crash Check' in lab
    times = [x[1] for x in res['abs']]
    assert times == sorted(times)


# ---------------------------------------------------------------- астрономічний час, висновок, довідка
def _clock():
    import numpy as np
    wk, ms = 2423, 308137000          # тиждень і мілісекунди тижня GPS
    u = d.GPS_EPOCH_POSIX + wk * 604800 + ms / 1000.0 - d.GPS_LEAP_S
    return {'t': np.array([70.0, 80.0]), 'u': np.array([u - 5.0, u + 5.0])}, u


def test_fmt_utc_interpolates_and_applies_leap_seconds():
    c, u = _clock()
    # 75 с лежить посередині: u; 13:35:19 за GPS-часом мінус 18 с
    assert d.fmt_utc(c, 75.0) == '13:35:19.0'
    assert d.fmt_utc(c, 75.5) == '13:35:19.5'
    assert d.fmt_utc(None, 75.0) == ''
    assert d.fmt_utc(c, 500.0) == ''          # далі за 120 с від запису GPS


def test_add_utc_only_after_seconds_phrase():
    c, u = _clock()
    t = d.add_utc('максимум 97,9 м/с² на 75,00 с; середнє 5 с', c)
    assert '(13:35:19.0 UTC)' in t and t.count('UTC') == 1
    assert d.add_utc('на 75,00 с', None) == 'на 75,00 с'


def _res(**kw):
    r = {'ex': {'t_a': 10.0, 't_end': 40.0, 't_f': None}, 'al': [], 'tc': None, 'delta': None, 'checks': [], 'abs': [], 'cls': [],
         'timeline': [], 'win': (10.0, 15.0, 'за методом роботи'), 'clock': None}
    r.update(kw); return r


def test_conclusion_clean_log_says_not_proof_of_health():
    head, par, areas, when = d.conclusion_text(_res(), d.load_params(None))
    assert 'не виявлено' in head and areas == [] and 'не доказ справності' in par[0]


def test_conclusion_groups_events_by_area_in_time_order():
    r = _res(abs=[('VIBE понад 60 м/с² (майже завжди проблеми)', 20.0, 70.0, 'VIBE.VibeZ[0]', 'д'), ('GPS менше 12 супутників', 5.0, 8.0, 'GPS.NSats[0]', 'д')],
             checks=[{'name': 'Вібрація (VIBE)', 'status': 'ТРИВОГА', 'value': 'x', 'basis': 'y'}], tc=30.0, delta=4.0)
    head, par, areas, when = d.conclusion_text(r, d.load_params(None))
    names = [a[0] for a in areas]
    assert names == ['GPS', 'вібрація']                     # GPS з'явився раніше (5 с проти 20 с після АРМ)
    assert any('Критична подія' in x and 'випередило' in x for x in par)


def test_conclusion_warns_about_takeoff_when_short_window():
    r = _res(al=[(12.0, 'IMU.AccX[0-1]', 0.0, 3.0, 8.0)], win=(0.0, 3.3, 'скорочене: політ 16,6 с коротший за 25 с, еталон перші 20 % польоту після АРМ'))
    head, par, areas, when = d.conclusion_text(r, d.load_params(None))
    assert any('зліт' in x for x in par) and 'зльотом' in areas[0][3]


def test_legend_has_no_ardupilot_field_names_and_is_complete():
    keys = [k for k, v in d.legend_items(_res(), d.load_params(None))]
    for need in ('АРМ', 't_a', 't_d', 't_c', 'K', 'P', 'FS', 'UTC'): assert need in keys
    assert not any(k.startswith(('VIBE', 'GPS.', 'IMU.')) for k in keys)


# ---------------------------------------------------------------- кілька польотів в одному журналі
def _ext(events):
    return {('EV', 0): {'t': np.array([t for t, i in events], float), 'Id': np.array([i for t, i in events])}}


def test_flights_pairs_arm_disarm_and_merges_double_arm():
    ext = _ext([(10.0, 15), (40.0, 11), (50.0, 10), (51.0, 15), (90.0, 11)])
    assert d.flights_from_ev(ext, 100.0) == [(10.0, 40.0), (50.0, 90.0)]


def test_flight_without_disarm_lasts_to_log_end():
    assert d.flights_from_ev(_ext([(10.0, 15), (40.0, 11), (50.0, 10)]), 77.0) == [(10.0, 40.0), (50.0, 77.0)]
    assert d.flights_from_ev({}, 10.0) == []


def test_segment_keeps_only_errors_of_this_flight():
    ex = {'t_a': 10.0, 't_end': 40.0, 'err': [(20.0, 17, 1), (60.0, 12, 1)], 'msg': [], 'mode': []}
    s1 = d.segment_ex(ex, 10.0, 40.0); s2 = d.segment_ex(ex, 50.0, 70.0)
    assert d.first_crit(s1) == 20.0 and d.first_crit(s2) == 60.0
    assert ex['t_a'] == 10.0 and d.first_crit(ex) == 20.0       # вихідний розбір не змінюється


def test_conclusion_mentions_gps_spoofing_only_when_logged():
    base = dict(abs=[('GPS менше 12 супутників', 5.0, 8.0, 'GPS.NSats[0]', 'д')])
    r1 = _res(timeline=[(20.0, 'MSG', 'SRC=1/191:GPS Spoof detected', 'ok')], **base)
    r2 = _res(timeline=[(20.0, 'MSG', 'EKF variance', 'ok')], **base)
    assert 'spoofing' in d.conclusion_text(r1, d.load_params(None))[2][0][3]
    assert 'spoofing' not in d.conclusion_text(r2, d.load_params(None))[2][0][3]


def test_legend_is_footer_not_numbered_section():
    """умовні позначення стоять у підвалі звіту; нумерованих розділів сім (звіт збирається з журналу, тому перевіряється код)"""
    import inspect
    src = inspect.getsource(d.build_html)
    assert 'class="foot"' in src and '8. Умовні позначення' not in src and '.foot' in d.CSS
    assert src.index('7. Межі застосування') < src.index('class="foot"')


# ---------------------------------------------------------------- скорочений звіт (--short)
def _res_short(**kw):
    base = dict(path='x.bin', n_eval=20, explain='Е', td=None, tau=None,
                abs=[('GPS менше 12 супутників', 5.0, 8.0, 'GPS.NSats[0]', 'д'), ('ERR: EKF Failsafe, код 1', 10.0, 1.0, 'ERR.17', 'д')],
                checks=[{'name': 'GPS: кількість супутників', 'status': 'ТРИВОГА', 'value': 'мінімум 8', 'basis': 'д'},
                        {'name': 'Вібрація (VIBE)', 'status': 'норма', 'value': 'до 10', 'basis': 'д'}],
                timeline=[(20.0, 'ERR', 'EKF Failsafe (17), код 1: спрацювало', 'bad'), (21.0, 'режим', 'режим Loiter (Copter)', 'ok'),
                          (22.0, 'ERR', 'Radio Failsafe (5), код 0: усунено', 'ok'), (23.0, 'ERR', 'Radio Failsafe (5), код 1: спрацювало', 'bad')])
    base.update(kw); return _res(**base)


def test_short_problems_only_deviations_without_duplicates():
    rows = d.short_problems(_res_short())
    texts = [r[2] for r in rows]
    assert 'GPS менше 12 супутників' in texts and 'ERR: Radio Failsafe (5), код 1: спрацювало' in texts
    assert not any('Loiter' in x or 'код 0' in x for x in texts)                    # режим і відновлення (код 0) не показуються
    assert sum('EKF Failsafe' in x for x in texts) == 1                              # ERR 17 на 20 с повторює подію порогового шару на 20 с
    assert [r[0] for r in rows] == sorted(r[0] for r in rows)
    assert [c[0] for c in d.short_checks(_res_short())] == ['GPS: кількість супутників']       # норма не показується


def test_short_statistical_alerts_limited_and_with_numbers():
    al = [(20.0 + i, 'IMU.AccX[0-1]', 0.0, 3.0, 8.0) for i in range(6)]
    rows = d.short_problems(_res_short(abs=[], timeline=[], al=al))
    assert len(rows) == d.SHORT_MAX_ALERTS and 'значення 3,0000' in rows[0][3] and 'відхилення 8,0' in rows[0][3]


def test_short_html_and_txt_have_no_plots_legend_or_normal_values():
    r = _res_short(al=[(20.0, 'IMU.AccX[0-1]', 0.0, 3.0, 8.0)], td=20.0, cls=[list(d.GROUP_NAME)[0]], tc=30.0, delta=10.0)
    page = d.build_html_short(r, d.load_params(None)); txt = d.build_txt_short(r, d.load_params(None))
    assert '<svg' not in page and 'Умовні позначення' not in page and 'Межі застосування' not in page and 'Вібрація (VIBE)' not in page
    assert 'режим --short' in page and 'ПРОБЛЕМИ ЗА ЧАСОМ' in txt and 'ЩО ПЕРЕВІРИТИ' in txt and 'УМОВНІ ПОЗНАЧЕННЯ' not in txt


def test_short_clean_log_is_one_line_and_not_proof_of_health():
    r = _res_short(abs=[], checks=[], timeline=[])
    page = d.build_html_short(r, d.load_params(None)); txt = d.build_txt_short(r, d.load_params(None))
    assert 'тривожних подій і сповіщень немає' in page and 'не доказ справності' in page and '<table' not in page
    assert 'ПРОБЛЕМИ ЗА ЧАСОМ' not in txt


def test_short_notes_unreliable_reference_and_takeoff():
    r = _res_short(n_eval=2, win=(0.0, 3.3, 'скорочене: політ 16,6 с коротший за 25 с, еталон перші 20 % польоту після АРМ'))
    notes = ' '.join(d.short_notes(r))
    assert 'ненадійний' in notes and 'зльотом' in notes


def test_is_short_report_detects_mode(tmp_path):
    a = tmp_path / 'a.html'; b = tmp_path / 'b.html'
    a.write_text('<title>Скорочений звіт діагностики</title>', encoding='utf-8'); b.write_text('<title>Звіт діагностики</title>', encoding='utf-8')
    assert d.is_short_report(str(a)) and not d.is_short_report(str(b)) and not d.is_short_report(str(tmp_path / 'none.html'))


@pytest.mark.skipif(not LOG or not os.path.isfile(LOG or ''), reason='DIAG_TEST_LOG не задано')
def test_short_mode_same_detector_result_on_real_log(tmp_path):
    """--short змінює лише звіт: summary.csv (перше сповіщення, t_c, класи) той самий, що без --short; звіт у кілька разів коротший"""
    full, short = tmp_path / 'full', tmp_path / 'short'
    assert d.main([LOG, '-o', str(full)]) == 0 and d.main([LOG, '-o', str(short), '--short']) == 0
    assert (full / 'summary.csv').read_text(encoding='utf-8-sig') == (short / 'summary.csv').read_text(encoding='utf-8-sig')
    hs = next(short.glob('*/report.html')).read_text(encoding='utf-8'); hf = next(full.glob('*/report.html')).read_text(encoding='utf-8')
    assert '<svg' not in hs and '<svg' in hf and len(hs) < len(hf) / 8


# ---------------------------------------------------------------- пояснення до записів ERR
def _res_err(err):
    r = _res_short(abs=[], checks=[], timeline=[]); r['ex'] = {'t_a': 10.0, 't_end': 40.0, 't_f': None, 'err': err}; return r


def test_err_help_first_nonzero_per_subsystem_after_arm_in_time_order():
    r = _res_err([(5.0, 5, 1), (20.0, 5, 1), (21.0, 2, 2), (22.0, 5, 0), (23.0, 29, 1), (24.0, 99, 1), (25.0, 3, 0)])
    eh = d.err_help(r)
    titles = [x[1] for x in eh]
    assert len(eh) == 3                                                    # до АРМ (5 с), код 0 і невідома підсистема 99 не показуються
    assert titles[0].startswith('Radio Failsafe, код 1') and titles[1].startswith('Radio, код 2') and titles[2].startswith('Vibration Failsafe')
    assert [round(x[0], 1) for x in eh] == [10.0, 11.0, 13.0]                  # секунди після АРМ


def test_err_help_covers_every_subsystem_of_threshold_layer_with_three_parts():
    for sub in d.THRESH_DEFAULT['err_subsys']:
        assert sub in d.ERR_HELP, sub
        cause, where, check = d.ERR_HELP[sub]
        assert cause and where and check


def test_err_help_texts_have_no_dashes():
    for sub, parts in d.ERR_HELP.items():
        assert not any('—' in x or '–' in x for x in parts), sub


def test_err_help_radio_failsafe_names_parameters_from_documentation():
    cause, where, check = d.ERR_HELP[5]
    assert 'FS_THR_ENABLE' in check and 'FS_THR_VALUE' in check and 'FS_OPTIONS' in check and 'MODE' in where


def test_err_help_in_full_and_short_reports_without_double_period():
    r = _res_err([(20.0, 5, 1)]); p = d.load_params(None)
    short_page = d.build_html_short(r, p); short_txt = d.build_txt_short(r, p)
    assert 'Що перевірити за записами ERR' in short_page and 'FS_THR_VALUE' in short_page
    assert 'ЩО ПЕРЕВІРИТИ ЗА ЗАПИСАМИ ERR' in short_txt and '..' not in short_txt


def test_err_help_absent_when_no_known_err():
    r = _res_err([(20.0, 5, 0), (21.0, 99, 1)])
    assert d.err_help(r) == []
    assert 'за записами ERR' not in d.build_html_short(r, d.load_params(None))
