"""
A cena do layout montada ao vivo, mensagem a mensagem (viz-layout-live, R1, R2 e R5).

Mesma rota e mesmo comboio sintético do ``test_layout``: a ``LiveScene`` alimentada amostra a
amostra deve dar os mesmos dados que a ``layout.Scene`` montada de uma vez.
"""

from collections import namedtuple
import math
import types

from ftl_route_driver.routes import Route
from ftl_viz import layout, live, replay
import numpy as np
import pytest

Sample = namedtuple('Sample', 'time recorded message')
NAMES = ['pickup', 'tractor_1', 'tractor_2']
STARTS = {'pickup': 30.0, 'tractor_1': 20.0, 'tractor_2': 10.0}


def _route():
    return Route([('straight', 100.0), ('turn', 90.0, 30.0), ('straight', 150.0)],
                 (0.0, 0.0, 0.0))


def _rows(route, s0, offset, count=600):
    """``[(t, x, y, yaw)]`` andando a 3 m/s pela rota, deslocado ``offset`` à esquerda."""
    rows = []
    for k in range(count):
        s = min(s0 + 0.3 * k, route.length)
        x, y, heading = route.at(s)
        rows.append((k / 10.0, x - offset * math.sin(heading), y + offset * math.cos(heading),
                     heading))
    return rows


def _sample(t, x, y, yaw, odometry):
    position = types.SimpleNamespace(x=x, y=y, z=0.0)
    orientation = types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
    pose = types.SimpleNamespace(position=position, orientation=orientation)
    message = types.SimpleNamespace(pose=types.SimpleNamespace(pose=pose) if odometry else pose)
    return Sample(t, t, message)


def _data(route):
    real = {v: _rows(route, s0, 0.1 * k) for k, (v, s0) in enumerate(STARTS.items())}
    est = {v: _rows(route, s0, 0.5) for v, s0 in STARTS.items()}
    return real, est


def _live(route, real, est, follower='pure_pursuit'):
    scene = live.LiveScene(route, NAMES, follower, target='tractor_1', step=0.0)
    for k in range(len(real['pickup'])):
        for v in NAMES:  # a estimada chega antes da real do mesmo instante
            scene.add_estimate(v, *est[v][k])
        for v in NAMES:
            scene.add_truth(v, *real[v][k])
        if k % 50 == 0:
            scene.update()
    scene.update()
    return scene


def test_live_scene_matches_the_batch_scene():
    route = _route()
    real, est = _data(route)
    batch = layout.Scene.build(
        route, NAMES, 'pure_pursuit',
        {v: replay.Track.from_samples([_sample(*r, False) for r in rows], step=0.0)
         for v, rows in real.items()},
        {v: replay.Track.from_samples([_sample(*r, True) for r in rows], step=0.0)
         for v, rows in est.items()}, target='tractor_1')
    scene = _live(route, real, est)
    assert scene.now == pytest.approx(real['pickup'][-1][0])
    for v in NAMES:
        assert np.allclose(scene.lateral[v], batch.lateral[v], equal_nan=True)
    assert np.allclose(scene.sent_lateral, batch.sent_lateral, equal_nan=True)
    for tractor in NAMES[1:]:
        now_live, rms_live = scene.series[tractor].at(scene.now)
        now_batch, rms_batch = batch.series[tractor].at(scene.now)
        assert now_live == pytest.approx(now_batch, abs=1e-9)
        assert rms_live == pytest.approx(rms_batch, abs=1e-9)
    assert [c.index for c in scene.curves] == [0]
    assert scene.real['tractor_1'].x[-1] == pytest.approx(real['tractor_1'][-1][1])


def test_scales_only_grow():
    route = _route()
    real, est = _data(route)
    scene = live.LiveScene(route, NAMES, 'pure_pursuit', step=0.0)
    for k in range(50):
        for v in NAMES:
            scene.add_estimate(v, *est[v][k])
            scene.add_truth(v, *real[v][k])
    scene.update()
    first = (scene.scale_sent, scene.scale_exec)
    for k in range(50, 600):
        for v in NAMES:
            scene.add_estimate(v, *est[v][k])
            scene.add_truth(v, *real[v][k])
    scene.update()
    assert scene.scale_sent >= first[0] and scene.scale_exec >= first[1]
    assert scene.scale_exec >= 100 * layout.MIN_SCALE


def test_e1_uses_the_published_trail():
    route = _route()
    real, est = _data(route)
    scene = live.LiveScene(route, NAMES, 'trail', step=0.0)
    for k in range(300):
        for v in NAMES:
            scene.add_estimate(v, *est[v][k])
        if k % 5 == 0:  # o trilho publicado é a rota deslocada 1 m à esquerda
            scene.set_trail([(x - math.sin(h), y + math.cos(h))
                             for x, y, h in (route.at(0.5 * j) for j in range(int(k * 0.6) + 80))])
        for v in NAMES:
            scene.add_truth(v, *real[v][k])
    scene.update()
    now, _ = scene.series['tractor_1'].at(scene.now)
    assert now[0] == pytest.approx(1.0, abs=0.05)  # ideal>receb: o trilho está a 1 m


def test_renderer_draws_a_live_scene_with_a_given_figure():
    from matplotlib.figure import Figure
    route = _route()
    real, est = _data(route)
    scene = _live(route, real, est)
    figure = Figure(figsize=(9.6, 7.2), dpi=100)
    renderer = layout.Renderer(scene, width=960, height=720, figure=figure)
    assert renderer.figure is figure
    image = renderer.frame(scene.now)
    assert image.shape == (720, 960, 3) and image.std() > 10
