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
