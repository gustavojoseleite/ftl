"""
O caminho da pickup e o desvio de cada trator em relação a ele.

viz-layout (R1, R2) e viz-ref-pickup (R1, R2, R5). Geometria de teste: retas em +x.
"""

from ftl_viz import replay
import numpy as np
import pytest


def test_reference_projection():
    ref = replay.Reference()
    for k in range(101):
        ref.add(float(k), 0.0, t=k * 0.1)
    assert ref.length == pytest.approx(100.0)
    s, d = ref.project(30.5, 0.3)
    assert s == pytest.approx(30.5) and d == pytest.approx(0.3)  # + à esquerda
    s, d = ref.project(30.5, -0.2, hint=30.0)
    assert d == pytest.approx(-0.2)
    s, _ = ref.project(-5.0, 0.1)
    assert s == pytest.approx(-5.0)  # atrás do começo: s negativo
    assert ref.s_at(5.0) == pytest.approx(50.0)
    assert ref.s_at(-1.0) is None


def test_reference_projection_stays_near_the_hint():
    ref = replay.Reference()  # ida em y=0 e volta em y=2: dois trechos próximos
    for k in range(51):
        ref.add(float(k), 0.0)
    for k in range(50, -1, -1):
        ref.add(float(k), 2.0)
    s, d = ref.project(10.0, 1.2, hint=10.0)
    assert s == pytest.approx(10.0, abs=0.5) and d == pytest.approx(1.2, abs=1e-6)
    s, d = ref.project(10.0, 1.2, hint=92.0)
    assert s > 80.0 and d == pytest.approx(0.8, abs=1e-6)


def test_deviation_series():
    ref = replay.Reference()
    for k in range(200):
        ref.add(float(k), 0.0, t=k)
    dev = replay.Deviation(step=0.5)
    for k in range(100):
        dev.add(k * 0.1, 20.0 + 0.3 * k, 0.3 if k < 50 else -0.1, ref)
    rows = dev.data()
    assert rows.shape[1] == 3
    assert np.all(np.diff(rows[:, 1]) >= 0.5 - 1e-9)
    d, rms, top = dev.at(4.0)
    assert d == pytest.approx(0.3) and rms == pytest.approx(0.3) and top == pytest.approx(0.3)
    d, rms, top = dev.at(100.0)
    assert d == pytest.approx(-0.1) and top == pytest.approx(0.3)
    assert 0.1 < rms < 0.3
    assert dev.at(-1.0) == (None, None, None)


def test_deviation_is_blank_behind_the_start_of_the_reference():
    ref = replay.Reference()
    for k in range(10, 60):
        ref.add(float(k), 0.0)
    dev = replay.Deviation(step=0.5)
    dev.add(0.0, 0.0, 0.5, ref)  # 10 m atrás do começo do caminho da pickup
    dev.add(1.0, 20.0, 0.5, ref)
    rows = dev.data()
    assert np.isnan(rows[0, 2]) and rows[1, 2] == pytest.approx(0.5)
    _, rms, top = dev.at(1.0)
    assert rms == pytest.approx(0.5) and top == pytest.approx(0.5)


def test_deviation_without_reference_is_blank():
    dev = replay.Deviation()
    dev.add(0.0, 1.0, 1.0, replay.Reference())
    assert dev.at(0.0) == (None, None, None)


def test_old_decomposition_is_gone():
    for name in ('TrailReplay', 'received', 'decompose', 'error_series', 'RECEIVED_WINDOW',
                 'Track', 'curve_window', 'frame_times', 'write_sidecar', 'read_sidecar'):
        assert not hasattr(replay, name), name
