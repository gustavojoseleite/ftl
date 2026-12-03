"""
Os dados do layout tirados das poses: trajetórias, caminho da pickup e desvio de cada trator.

viz-layout (R1, R2) e viz-ref-pickup (R1, R2, R5). Geometria de teste: retas em +x.
"""

from collections import namedtuple
import math
import types

from ftl_route_driver.routes import Route
from ftl_viz import layers, replay
import numpy as np
import pytest

Sample = namedtuple('Sample', 'time recorded message')


def _pose(t, x, y, yaw, odometry=False):
    position = types.SimpleNamespace(x=x, y=y, z=0.0)
    orientation = types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
    pose = types.SimpleNamespace(position=position, orientation=orientation)
    message = types.SimpleNamespace(pose=types.SimpleNamespace(pose=pose) if odometry else pose)
    return Sample(t, t, message)


def _straight(y, x0=0.0, speed=3.0, duration=40.0, rate=10.0, odometry=False):
    count = int(duration * rate)
    return [_pose(k / rate, x0 + speed * k / rate, y, 0.0, odometry) for k in range(count)]


def test_track_from_pose_and_odometry_samples():
    pose = replay.Track.from_samples(_straight(0.3), step=0.0)
    odom = replay.Track.from_samples(_straight(1.0, odometry=True), step=0.0)
    assert len(pose.t) == 400 and len(odom.t) == 400
    assert pose.y[0] == pytest.approx(0.3) and odom.y[-1] == pytest.approx(1.0)


def test_track_step_until_and_antenna():
    track = replay.Track.from_samples(_straight(0.0, speed=1.0), step=0.5)
    assert np.all(np.diff(track.x) >= 0.5 - 1e-9)
    full = replay.Track.from_samples(_straight(0.0), step=0.0)
    assert len(full.until(1.0).t) == 11
    assert full.antenna('tractor_1').x[0] == pytest.approx(layers.ANTENNA['tractor'])
    assert full.antenna('pickup').x[0] == pytest.approx(layers.ANTENNA['leader'])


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
    for name in ('TrailReplay', 'received', 'decompose', 'error_series', 'RECEIVED_WINDOW'):
        assert not hasattr(replay, name), name


def test_curve_window_and_frame_times():
    route = Route([('straight', 100.0), ('turn', 90.0, 30.0), ('straight', 150.0)],
                  (0.0, 0.0, 0.0))
    samples = []
    for k in range(1200):
        s = 3.0 * k / 10.0
        x, y, heading = route.at(min(s, route.length))
        samples.append(_pose(k / 10.0, x, y, heading))
    leader = replay.Track.from_samples(samples, step=0.0)
    t0, t1 = replay.curve_window(route, leader, 0, before=30.0, tail=60.0)
    assert t0 == pytest.approx(70.0 / 3.0, abs=0.2)
    assert t1 == pytest.approx((100.0 + math.pi / 2 * 30.0 + 60.0) / 3.0, abs=0.2)
    assert replay.curve_window(route, leader, 5) is None
    times = replay.frame_times(10.0, 20.0, 11)
    assert times[0] == 10.0 and times[-1] == 20.0 and len(times) == 11


def test_sidecar_round_trip(tmp_path):
    path = tmp_path / 'curve_0.yaml'
    replay.write_sidecar(path, 12.5, 80.25, 30, 'tractor_3')
    assert replay.read_sidecar(path) == {'t0': 12.5, 't1': 80.25, 'fps': 30,
                                         'target': 'tractor_3'}
