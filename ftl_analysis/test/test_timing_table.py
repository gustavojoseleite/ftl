"""
O ``timing.csv`` do ``analyze`` (pos-campanha, R4).

- ``report.run_timing(pasta)`` lê o ``run.yaml`` e o ``bag/metadata.yaml`` de uma execução e dá
  ``duration``, ``startup``, ``sim_time``, ``rtf`` (``nan`` quando o ``run.yaml`` não os tem) e
  ``bag_rtf``, a duração do bag sobre o ``duration`` (``nan`` sem o metadata);
- ``ros2 run ftl_analysis analyze`` grava ``timing.csv`` com ``label``, ``run``, ``seed`` e essas
  colunas, uma linha por execução analisada.
"""

import math
import subprocess

from ftl_analysis.report import run_timing
import pandas as pd
import pytest
from test_analyze import synthetic_run
import yaml


def metadata(folder, seconds):
    (folder / 'bag').mkdir(parents=True, exist_ok=True)
    (folder / 'bag' / 'metadata.yaml').write_text(yaml.safe_dump({
        'rosbag2_bagfile_information': {'duration': {'nanoseconds': int(seconds * 1e9)}}}))


def test_new_run_has_every_field(tmp_path):
    (tmp_path / 'run.yaml').write_text(yaml.safe_dump({
        'reason': 'done', 'duration': 600.0, 'startup': 20.0, 'sim_time': 450.0, 'rtf': 0.78,
        'seed': 1}))
    metadata(tmp_path, 480.0)
    timing = run_timing(tmp_path)
    assert timing['duration'] == pytest.approx(600.0)
    assert timing['startup'] == pytest.approx(20.0)
    assert timing['sim_time'] == pytest.approx(450.0)
    assert timing['rtf'] == pytest.approx(0.78)
    assert timing['bag_rtf'] == pytest.approx(0.8)


def test_old_run_has_only_the_bag_ratio(tmp_path):
    (tmp_path / 'run.yaml').write_text(yaml.safe_dump({'reason': 'done', 'duration': 1000.0,
                                                       'seed': 2}))
    metadata(tmp_path, 450.0)
    timing = run_timing(tmp_path)
    assert math.isnan(timing['rtf'])
    assert math.isnan(timing['startup'])
    assert timing['bag_rtf'] == pytest.approx(0.45)


def test_run_without_metadata(tmp_path):
    (tmp_path / 'run.yaml').write_text(yaml.safe_dump({'reason': 'done', 'duration': 10.0,
                                                       'seed': 3}))
    assert math.isnan(run_timing(tmp_path)['bag_rtf'])


def test_analyze_writes_the_timing_table(tmp_path):
    synthetic_run(tmp_path / 'camp' / 'single_120' / '1')
    synthetic_run(tmp_path / 'camp' / 'single_120' / '2')
    out = tmp_path / 'out'
    subprocess.run(['ros2', 'run', 'ftl_analysis', 'analyze', str(tmp_path / 'camp'),
                    '--out', str(out)], check=True, timeout=300)
    table = pd.read_csv(out / 'timing.csv')
    assert list(table.columns) == ['label', 'run', 'seed', 'duration', 'startup', 'sim_time',
                                   'rtf', 'bag_rtf']
    assert len(table) == 2
    assert set(table['label']) == {'single_120'}
    assert sorted(table['run']) == ['single_120/1', 'single_120/2']
