import os, sys, json
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import pytest
import gui, diagnose


def test_parse_number():
    assert gui.parse_number('') is None
    assert gui.parse_number(' 10,5 ') == 10.5
    assert gui.parse_number('3300') == 3300 and isinstance(gui.parse_number('3300'), int)
    with pytest.raises(ValueError): gui.parse_number('abc')


def test_collect_only_filled():
    assert gui.collect_thresholds({'batt_low_volt': '10,5', 'vibe_warn': '', 'nsats_min': '10'}) == {'batt_low_volt': 10.5, 'nsats_min': 10}


def test_build_argv_merges_file_and_fields(tmp_path):
    f = tmp_path / 'u.json'; f.write_text(json.dumps({'vibe_warn': 20, 'nsats_min': 8}))
    argv = gui.build_argv('a.bin', 'out', {'nsats_min': '10', 'vibe_crit': ''}, str(f), True, str(tmp_path))
    assert argv[:3] == ['a.bin', '-o', 'out'] and '--no-ext' in argv
    data = json.load(open(argv[argv.index('--thresholds') + 1]))
    assert data == {'vibe_warn': 20, 'nsats_min': 10}


def test_short_flag_only_when_checked():
    assert '--short' not in gui.build_argv('a.bin', 'out', {})
    assert gui.build_argv('a.bin', 'out', {}, short=True)[-1] == '--short'


def test_no_thresholds_no_flag():
    assert '--thresholds' not in gui.build_argv('a.bin', 'out', {'vibe_warn': ''})


def test_unknown_key_reported_and_thresholds_reset(tmp_path):
    f = tmp_path / 'bad.json'; f.write_text('{"vibe_warnn": 1}')
    code, text = gui.run_diagnose(['x.bin', '--thresholds', str(f)])
    assert code != 0 and 'Невідомі ключі' in text
    diagnose.THRESH['vibe_warn'] = 1.0
    gui.run_diagnose([str(tmp_path / 'missing')])
    assert diagnose.THRESH['vibe_warn'] == diagnose.THRESH_DEFAULT['vibe_warn']


def test_missing_source_code_2(tmp_path):
    code, text = gui.run_diagnose([str(tmp_path / 'none'), '-o', str(tmp_path / 'o')])
    assert code == 2 and 'не знайдено' in text


def test_default_hints_match_detector_defaults():
    """підказки в полях беруться з diagnose.THRESH_DEFAULT і не розходяться з тим, що діє"""
    for key, _, unit in gui.FIELDS:
        text = gui.default_text(key, unit)
        v = diagnose.THRESH_DEFAULT[key]
        if v is None:
            assert text == gui.NONE_HINT[key]
        else:
            assert gui.num(v) in text
    assert gui.default_text('nsats_min', 'шт.') == '12 шт.'
    assert gui.default_text('vibe_warn', 'м/с²') == '30 м/с²'


def test_other_values_cover_remaining_thresholds():
    """у блоці перегляду є всі пороги, яких немає серед полів вікна, і параметри статистичного шару"""
    text = ' '.join(n + ' ' + v for _, rows in gui.other_values() for n, v in rows)
    for token in ('VIBE.Clip', 'Crash Check', 'XKF4', 'BATT_LOW_TIMER', 'компаса', 'K:', 'P:', 'FS:', 'REF1', 'BATT_FS_LOW_ACT'):
        assert token in text
    assert 'від 10 до 15 с' in text
