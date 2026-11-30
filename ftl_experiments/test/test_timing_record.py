"""
O registro do RTF de cada execução (pos-campanha, R2 e R3).

- ``Deadline.timing()``: ``startup`` (s de parede até o primeiro ``/clock``), ``sim_time`` (s
  simulados do primeiro ao último ``/clock``) e ``rtf`` (``sim_time`` sobre a parede do primeiro
  ``/clock`` ao último avanço); ``{}`` antes do primeiro ``/clock``;
- ``Deadline.samples``: ``(parede, simulado)`` a cada ``every`` s de parede (padrão 10);
- ``write_run(..., timing=...)`` grava ``startup``, ``sim_time`` e ``rtf`` depois de ``duration``;
- ``write_clock(path, samples)`` grava o ``clock.csv`` (``wall,sim``);
- ``run_line(path, reason, timing)`` é a linha impressa por execução, com ``rtf=`` quando há.
"""

import csv

from ftl_experiments.campaign import Deadline, read_run, run_line, write_clock, write_run
import pytest


def test_timing_is_empty_before_the_clock():
    deadline = Deadline(100.0)
    deadline.check(None, 5.0)
    assert deadline.timing() == {}


def test_timing_measures_from_the_first_clock():
    deadline = Deadline(1000.0)
    deadline.check(None, 0.0)
    deadline.check(None, 20.0)
    deadline.check(0.0, 30.0)  # primeiro /clock aos 30 s de parede
    deadline.check(37.5, 80.0)
    deadline.check(75.0, 130.0)  # último avanço: 75 s simulados em 100 s de parede
    deadline.check(75.0, 140.0)  # relógio parado não entra no RTF
    timing = deadline.timing()
    assert timing['startup'] == pytest.approx(30.0)
    assert timing['sim_time'] == pytest.approx(75.0)
    assert timing['rtf'] == pytest.approx(0.75)


def test_samples_every_ten_wall_seconds_by_default():
    deadline = Deadline(1000.0)
    for step in range(0, 51):  # de 0 a 25 s de parede, de 0,5 em 0,5 s
        wall = 0.5 * step
        deadline.check(0.8 * wall, wall)
    walls = [wall for wall, _ in deadline.samples]
    assert walls == pytest.approx([0.0, 10.0, 20.0])
    assert [sim for _, sim in deadline.samples] == pytest.approx([0.0, 8.0, 16.0])


def test_samples_follow_every():
    deadline = Deadline(1000.0, every=5.0)
    for wall in range(0, 21):
        deadline.check(float(wall), float(wall))
    assert [wall for wall, _ in deadline.samples] == pytest.approx([0.0, 5.0, 10.0, 15.0, 20.0])


def test_run_file_with_timing(tmp_path):
    timing = {'startup': 25.0, 'sim_time': 496.9, 'rtf': 0.8}
    write_run(tmp_path, 'done', 652.3, 1, {'ftl': 'abc'}, attempts=1, timing=timing)
    data = read_run(tmp_path)
    assert list(data) == ['reason', 'duration', 'startup', 'sim_time', 'rtf', 'seed', 'commits',
                          'attempts']
    assert data['rtf'] == pytest.approx(0.8)
    assert data['startup'] == pytest.approx(25.0)


def test_run_file_without_timing_is_unchanged(tmp_path):
    write_run(tmp_path, 'failed', 12.0, 7, {'ftl': 'abc123'})
    assert read_run(tmp_path) == {'reason': 'failed', 'duration': 12.0, 'seed': 7,
                                  'commits': {'ftl': 'abc123'}}


def test_clock_file(tmp_path):
    write_clock(tmp_path, [(0.0, 0.0), (10.0, 7.5), (20.0, 15.25)])
    with open(tmp_path / 'clock.csv', newline='') as handle:
        rows = list(csv.DictReader(handle))
    assert [float(r['wall']) for r in rows] == pytest.approx([0.0, 10.0, 20.0])
    assert [float(r['sim']) for r in rows] == pytest.approx([0.0, 7.5, 15.25])


def test_run_line():
    assert run_line('/x/e1/1', 'done', {'startup': 3.0, 'sim_time': 10.0, 'rtf': 0.76543}) == \
        '/x/e1/1 done rtf=0.765'
    assert run_line('/x/e1/1', 'failed', {}) == '/x/e1/1 failed'
