"""
O quadro do layout: vista de cima, desvio de cada trator em relação à pickup e tabela.

viz-layout (R3, R4) e viz-ref-pickup (R3). Rota com uma curva e um comboio sintético nela.
"""

from collections import namedtuple
import math
import types

from ftl_route_driver.routes import Route
from ftl_viz import layout, replay
import numpy as np
import pytest

Sample = namedtuple('Sample', 'time recorded message')
NAMES = ['pickup', 'tractor_1', 'tractor_2']


def _pose(t, x, y, yaw):
    position = types.SimpleNamespace(x=x, y=y, z=0.0)
    orientation = types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
    return Sample(t, t, types.SimpleNamespace(pose=types.SimpleNamespace(
        position=position, orientation=orientation)))


def _route():
    return Route([('straight', 100.0), ('turn', 90.0, 30.0), ('straight', 150.0)],
                 (0.0, 0.0, 0.0))


def _drive(route, s0, offset):
    samples = []
    for k in range(900):
        s = min(s0 + 0.3 * k, route.length)
        x, y, heading = route.at(s)
        samples.append(_pose(k / 10.0, x - offset * math.sin(heading),
                             y + offset * math.cos(heading), heading))
    return replay.Track.from_samples(samples, step=0.0)


def _scene():
    route = _route()
    starts = {'pickup': 30.0, 'tractor_1': 20.0, 'tractor_2': 10.0}
    offsets = {'pickup': 0.0, 'tractor_1': 0.2, 'tractor_2': -0.3}
    real = {v: _drive(route, s0, offsets[v]) for v, s0 in starts.items()}
    return layout.Scene.build(route, NAMES, real, target='tractor_1')


def test_scene_measures_each_tractor_against_the_pickup():
    scene = _scene()
    assert set(scene.deviation) == {'tractor_1', 'tractor_2'}
    d1, rms1, _ = scene.deviation['tractor_1'].at(80.0)
    d2, _, _ = scene.deviation['tractor_2'].at(80.0)
    assert d1 == pytest.approx(0.2, abs=0.02) and rms1 == pytest.approx(0.2, abs=0.02)
    assert d2 == pytest.approx(-0.3, abs=0.02)
    # o caminho da pickup começa (na antena) a ~31,5 m da rota: o eixo x fica em s da rota
    assert scene.offset == pytest.approx(30.0 + 1.545, abs=0.1)
    assert [c.index for c in scene.curves] == [0]
    for gone in ('sent', 'sent_lateral', 'series', 'lateral'):
        assert not hasattr(scene, gone), gone


def test_frame_has_the_requested_size_and_is_not_blank():
    renderer = layout.Renderer(_scene(), width=960, height=720)
    image = renderer.frame(50.0)
    assert image.shape == (720, 960, 3) and image.dtype == np.uint8
    assert image.std() > 10
    again = renderer.frame(60.0)
    assert again.shape == image.shape and not np.array_equal(again, image)


def test_table_is_monospaced_with_now_rms_and_max():
    text = layout.table_text([('tractor_1', (0.034, 0.02, 0.10)),
                              ('tractor_2', (None, None, None))])
    lines = text.splitlines()
    assert 'pickup' in lines[0]
    for key in ('agora', 'RMS', 'max'):
        assert key in text, key
    for gone in ('ideal', 'receb'):
        assert gone not in text, gone
    t1 = next(line for line in lines if line.startswith('T1'))
    assert '+0.03' in t1 and '0.02' in t1 and '0.10' in t1
    t2 = next(line for line in lines if line.startswith('T2'))
    assert '-' in t2
    rows = [line for line in lines if line.startswith('T')]
    assert len({len(line) for line in rows}) == 1
    assert text.isascii()


def test_compose_scales_the_left_image_to_the_right_height():
    left = np.full((850, 544, 3), 200, np.uint8)
    right = np.zeros((1080, 1376, 3), np.uint8)
    both = layout.compose(left, right)
    assert both.shape[0] == 1080 and both.shape[1] % 2 == 0
    assert abs(both.shape[1] - (1376 + 544 * 1080 / 850)) <= 2
    assert both[:, :10].mean() > 150 and both[:, -10:].mean() < 5
    assert layout.compose(None, right).shape == right.shape
