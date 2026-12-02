"""
Os dados do vídeo montado depois, tirados do bag (viz-layout, R1, R2 e R7).

Geometria de teste: uma rota reta de 200 m ao longo de +x, a partir da origem.
"""

from collections import namedtuple
import math
import types

from ftl_route_driver.routes import Route
from ftl_trajectory.ccma import Ccma
from ftl_trajectory.sampling import AdaptiveSampler
from ftl_viz import layers, replay
import numpy as np
import pytest

Sample = namedtuple('Sample', 'time recorded message')
NAMES = ['pickup', 'tractor_1', 'tractor_2']


def _pose(t, x, y, yaw, odometry=False):
    """Uma amostra do bag com ``PoseStamped`` (ou ``Odometry``) em ``(x, y, yaw)``."""
    position = types.SimpleNamespace(x=x, y=y, z=0.0)
    orientation = types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
    pose = types.SimpleNamespace(position=position, orientation=orientation)
    message = types.SimpleNamespace(pose=types.SimpleNamespace(pose=pose) if odometry else pose)
    return Sample(t, t, message)


def _straight(y, x0=0.0, speed=3.0, duration=40.0, rate=10.0, odometry=False):
    """Amostras andando em +x, na altura ``y``."""
    count = int(duration * rate)
    return [_pose(k / rate, x0 + speed * k / rate, y, 0.0, odometry) for k in range(count)]


def _route():
    return Route([('straight', 200.0)], (0.0, 0.0, 0.0))


def test_track_from_pose_and_odometry_samples():
    pose = replay.Track.from_samples(_straight(0.3), step=0.0)
    odom = replay.Track.from_samples(_straight(1.0, odometry=True), step=0.0)
    assert len(pose.t) == 400 and len(odom.t) == 400
    assert pose.y[0] == pytest.approx(0.3) and odom.y[-1] == pytest.approx(1.0)
    assert pose.yaw[0] == pytest.approx(0.0)


def test_track_step_drops_close_samples():
    track = replay.Track.from_samples(_straight(0.0, speed=1.0), step=0.5)
    assert np.all(np.diff(track.x) >= 0.5 - 1e-9)


def test_track_until_and_antenna():
    track = replay.Track.from_samples(_straight(0.0), step=0.0)
    part = track.until(1.0)
    assert part.t[-1] <= 1.0 and len(part.t) == 11
    moved = track.antenna('tractor_1')
    assert moved.x[0] == pytest.approx(layers.ANTENNA['tractor'])
    assert replay.Track.from_samples(_straight(0.0), step=0.0).antenna('pickup').x[0] == \
        pytest.approx(layers.ANTENNA['leader'])


def test_lateral_sign_and_gaps():
    route = _route()
    left = replay.lateral(route, replay.Track.from_samples(_straight(0.3), step=0.0))
    assert left.shape[1] == 3
    assert np.nanmean(left[:, 2]) == pytest.approx(0.3, abs=1e-6)
    samples = _straight(-0.2, duration=2.0) + _straight(-0.2, x0=100.0, duration=2.0)
    samples = [Sample(k * 0.1, k * 0.1, s.message) for k, s in enumerate(samples)]
    right = replay.lateral(route, replay.Track.from_samples(samples, step=0.0), gap=5.0)
    assert np.isnan(right[:, 1]).sum() == 1
    assert np.nanmax(right[:, 2]) == pytest.approx(-0.2, abs=1e-6)


def test_trail_replay_matches_sampler_and_ccma():
    samples = []
    for k in range(600):  # uma curva de raio 30 m, a 3 m/s
        a = 3.0 * k / 10.0 / 30.0
        samples.append(_pose(k / 10.0, 30 * math.sin(a), 30 * (1 - math.cos(a)), a,
                             odometry=True))
    track = replay.Track.from_samples(samples, step=0.0)
    sampler, ccma = AdaptiveSampler(1.0, 0.25, math.radians(3.0)), Ccma(5, 3)
    for x, y, yaw in zip(track.x, track.y, track.yaw):
        if sampler.offer(x, y, yaw):
            ccma.add(x, y)
    ccma.update()
    expected = ccma.smoothed + ccma.pending()
    trail = replay.TrailReplay(track)
    assert trail.at(10.0)  # chamadas em t crescente
    got = trail.at(track.t[-1])
    assert len(got) == len(expected)
    assert np.allclose(np.array(got), np.array(expected))


def test_received_b0_is_the_estimate_ahead_at_the_antenna():
    estimates = {'pickup': replay.Track.from_samples(_straight(1.0, odometry=True), step=0.0)}
    points = replay.received('tractor_1', 20.0, 'pure_pursuit', NAMES, estimates)
    assert points and all(abs(y - 1.0) < 1e-9 for _, y in points)
    last_base = estimates['pickup'].until(20.0).x[-1]
    assert points[-1][0] == pytest.approx(last_base + layers.ANTENNA['tractor'])
    assert points[-1][0] - points[0][0] <= replay.RECEIVED_WINDOW + 1.0


def test_received_e1_is_the_trail():
    leader = replay.Track.from_samples(_straight(1.0, odometry=True), step=0.0)
    trail = replay.TrailReplay(leader)
    points = replay.received('tractor_2', 20.0, 'trail', NAMES, {'pickup': leader}, trail)
    assert points and all(abs(y - 1.0) < 1e-6 for _, y in points)


def test_decompose_known_geometry():
    route = _route()
    received = [(float(x), 1.0) for x in range(0, 50)]
    ir, re, ie = replay.decompose(route, received, 30.0, 0.3)
    assert ir == pytest.approx(1.0, abs=1e-6)
    assert re == pytest.approx(0.7, abs=1e-6)
    assert ie == pytest.approx(0.3, abs=1e-6)
    assert replay.decompose(route, [], 30.0, 0.3) == (None, None, pytest.approx(0.3))


def test_error_series_and_rms():
    route = _route()
    real = {'pickup': replay.Track.from_samples(_straight(0.0, x0=30.0), step=0.0),
            'tractor_1': replay.Track.from_samples(_straight(0.3, x0=10.0), step=0.0),
            'tractor_2': replay.Track.from_samples(_straight(-0.4, x0=0.0), step=0.0)}
    estimates = {v: replay.Track.from_samples(_straight(1.0, x0=x0, odometry=True), step=0.0)
                 for v, x0 in (('pickup', 30.0), ('tractor_1', 10.0), ('tractor_2', 0.0))}
    series = replay.error_series(route, NAMES, real, estimates, 'pure_pursuit', step=0.5)
    assert set(series) == {'tractor_1', 'tractor_2'}
    now, rms = series['tractor_1'].at(30.0)
    assert now == pytest.approx((1.0, 0.7, 0.3), abs=1e-6)
    assert rms == pytest.approx((1.0, 0.7, 0.3), abs=1e-6)
    now, rms = series['tractor_2'].at(30.0)
    assert now[2] == pytest.approx(0.4, abs=1e-6)
    assert series['tractor_1'].at(-1.0) == (None, None)
    assert np.all(np.diff(series['tractor_1'].t) > 0)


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
    data = replay.read_sidecar(path)
    assert data == {'t0': 12.5, 't1': 80.25, 'fps': 30, 'target': 'tractor_3'}
