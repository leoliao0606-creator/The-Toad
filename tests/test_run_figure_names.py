"""Run figures named by start time in Eastern time (scripts/name_run_figures.py, TOAD_RUN_STAMP)."""
import importlib.util
import os
import subprocess
from datetime import datetime, timezone
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('name_run_figures_test', ROOT / 'scripts/name_run_figures.py')
names = importlib.util.module_from_spec(spec)
spec.loader.exec_module(names)


def utc(text):
    return datetime.strptime(text, '%Y%m%dT%H%M%SZ').replace(tzinfo=timezone.utc).timestamp()


def setup(tmp_path, *stamps):
    staged = tmp_path / 'pngs/.by_run'
    staged.mkdir(parents=True)
    for stamp in stamps:
        (staged / 'gh5-live-{}.jsonl.accel.png'.format(stamp)).write_bytes(b'png ' + stamp.encode())
    return tmp_path / 'pngs'


def test_a_laptop_stamped_run_keeps_its_time_in_eastern_time(tmp_path):
    pngs = setup(tmp_path, '20261116T221500Z')
    info = {'now': utc('20261105T231000Z'), 'boot': utc('20261105T223000Z'),
            'mtimes': {'gh5-live-20261116T221500Z.jsonl': utc('20261105T230000Z')}}  # the Nano's clock is 11 days behind
    assert names.name_all(pngs, info, utc('20261116T222000Z')) == [
        ('gh5-live-20261116T221500Z.jsonl.accel.png', '261116_1715.png', 'laptop')]
    assert (pngs / '261116_1715.png').read_bytes() == b'png 20261116T221500Z'
    assert os.path.samefile(str(pngs / '261116_1715.png'), str(pngs / '.by_run/gh5-live-20261116T221500Z.jsonl.accel.png'))


def test_a_nano_clock_run_of_this_boot_is_converted_with_the_clock_offset_and_older_ones_are_marked(tmp_path):
    pngs = setup(tmp_path, '20261105T224052Z', '20261103T120000Z')
    info = {'now': utc('20261105T231614Z'), 'boot': utc('20261105T223437Z'),
            'mtimes': {'gh5-live-20261105T224052Z.jsonl': utc('20261105T224402Z'),
                       'gh5-live-20261103T120000Z.jsonl': utc('20261103T121000Z')}}
    added = dict((a, (b, c)) for a, b, c in names.name_all(pngs, info, utc('20261116T222341Z')))
    assert added['gh5-live-20261105T224052Z.jsonl.accel.png'] == ('261116_1648.png', 'offset')  # 10 d 23:07:27 later
    assert added['gh5-live-20261103T120000Z.jsonl.accel.png'] == ('261103_0700_nanoclock.png', 'nanoclock')


def test_same_minute_runs_get_a_suffix_and_given_names_never_change(tmp_path):
    pngs = setup(tmp_path, '20261116T221500Z', '20261116T221530Z')
    info = {'now': utc('20261105T231000Z'), 'boot': utc('20261105T223000Z'), 'mtimes': {}}
    info['mtimes'] = {'gh5-live-20261116T221500Z.jsonl': utc('20261105T230000Z'),
                      'gh5-live-20261116T221530Z.jsonl': utc('20261105T230100Z')}
    first = names.name_all(pngs, info, utc('20261116T222000Z'))
    assert [n for _, n, _ in first] == ['261116_1715.png', '261116_1715-2.png']
    assert names.name_all(pngs, info, utc('20261116T230000Z')) == []  # nothing new, nothing renamed
    index = (pngs / '.names.tsv').read_text().splitlines()
    assert index == ['gh5-live-20261116T221500Z.jsonl.accel.png\t261116_1715.png\tlaptop',
                     'gh5-live-20261116T221530Z.jsonl.accel.png\t261116_1715-2.png\tlaptop']


def test_nano_info_parses_the_fetch_script_output():
    info = names.read_nano_info(['now 100', 'boot 50', 'mtime gh5-live-x.jsonl 75', 'junk', 'mtime bad'])
    assert info == {'now': 100., 'boot': 50., 'mtimes': {'gh5-live-x.jsonl': 75.}}


def test_start_script_takes_a_valid_laptop_stamp_and_nano_live_passes_one():
    start = (ROOT / 'deploy/jetson_nano/start_gh5_live.sh').read_text()
    assert 'run_stamp="$TOAD_RUN_STAMP"' in start and 'TOAD_RUN_STAMP must look like' in start
    assert 'export TOAD_RUN_STAMP=' in (ROOT / 'scripts/nano_live.sh').read_text()
    fetch = (ROOT / 'scripts/fetch_nano_runs.sh').read_text()
    assert 'name_run_figures.py' in fetch and '.by_run' in fetch


def test_start_script_rejects_a_malformed_stamp(tmp_path):
    env = {'PATH': os.environ['PATH'], 'TOAD_RUN_STAMP': '2026-11-16 22:00'}
    out = subprocess.run(['bash', str(ROOT / 'deploy/jetson_nano/start_gh5_live.sh')], env=env, cwd=str(tmp_path),
                         capture_output=True, text=True)
    assert out.returncode == 2 and 'TOAD_RUN_STAMP must look like' in out.stderr
