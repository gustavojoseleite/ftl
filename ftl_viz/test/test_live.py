"""
A cena do layout montada ao vivo, pose a pose (viz-layout-live; viz-ref-pickup R4).

A ``LiveScene`` alimentada amostra a amostra deve dar o mesmo desvio que a ``layout.Scene``.
"""

import math

from ftl_route_driver.routes import Route
from ftl_viz import layout, live, replay
import numpy as np
import pytest
from test_layout import _pose

NAMES = ['pickup', 'tractor_1', 'tractor_2']
STARTS = {'pickup': 30.0, 'tractor_1': 20.0, 'tractor_2': 10.0}
OFFSETS = {'pickup': 0.0, 'tractor_1': 0.2, 'tractor_2': -0.3}


def _route():
    return Route([('straight', 100.0), ('turn', 90.0, 30.0), ('straight', 150.0)],
                 (0.0, 0.0, 0.0))


def _rows(route, s0, offset, count=600):
    rows = []
    for k in range(count):
        s = min(s0 + 0.3 * k, route.length)
        x, y, heading = route.at(s)
        rows.append((k / 10.0, x - offset * math.sin(heading), y + offset * math.cos(heading),
                     heading))
    return rows


def _live(route, real):
    scene = live.LiveScene(route, NAMES, target='tractor_1', step=0.0)
    for k in range(len(real['pickup'])):
        for v in NAMES:
            scene.add_truth(v, *real[v][k])
        if k % 50 == 0:
            scene.update()
    scene.update()
    return scene


def test_live_scene_matches_the_batch_scene():
    route = _route()
    real = {v: _rows(route, s0, OFFSETS[v]) for v, s0 in STARTS.items()}
    batch = layout.Scene.build(
        route, NAMES, {v: replay.Track.from_samples([_pose(*r) for r in rows], step=0.0)
                       for v, rows in real.items()}, target='tractor_1')
    scene = _live(route, real)
    assert scene.now == pytest.approx(real['pickup'][-1][0])
    assert scene.offset == pytest.approx(batch.offset)
    for tractor in NAMES[1:]:
        # Na primeira pose o caminho ao vivo ainda tem um ponto só: as amostras sem desvio
        # (antes da partida) podem faltar; as com desvio são as mesmas.
        live_rows, batch_rows = scene.deviation[tractor].data(), batch.deviation[tractor].data()
        live_rows = live_rows[np.isfinite(live_rows[:, 2])]
        batch_rows = batch_rows[np.isfinite(batch_rows[:, 2])]
        assert len(live_rows) > 100
        assert np.allclose(live_rows, batch_rows, atol=1e-6)
        assert scene.deviation[tractor].at(scene.now) == pytest.approx(
            batch.deviation[tractor].at(scene.now), abs=1e-6)
    assert scene.real['tractor_1'].x[-1] == pytest.approx(real['tractor_1'][-1][1])


def test_scale_only_grows():
    route = _route()
    real = {v: _rows(route, s0, OFFSETS[v]) for v, s0 in STARTS.items()}
    scene = live.LiveScene(route, NAMES, step=0.0)
    first = scene.scale
    for k in range(600):
        for v in NAMES:
            scene.add_truth(v, *real[v][k])
    scene.update()
    assert scene.scale >= first >= 100 * layout.MIN_SCALE


def test_renderer_draws_a_live_scene_with_a_given_figure():
    from matplotlib.figure import Figure
    route = _route()
    scene = _live(route, {v: _rows(route, s0, OFFSETS[v]) for v, s0 in STARTS.items()})
    figure = Figure(figsize=(9.6, 7.2), dpi=100)
    renderer = layout.Renderer(scene, width=960, height=720, figure=figure)
    assert renderer.figure is figure
    image = renderer.frame(scene.now)
    assert image.shape == (720, 960, 3) and image.std() > 10
