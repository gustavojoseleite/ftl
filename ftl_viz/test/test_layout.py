"""
O quadro do vídeo montado depois: vista de cima, erro lateral ao longo da rota e tabela.

viz-layout, R3, R4 e R7. Usa uma rota com uma curva e um comboio sintético andando nela.
"""

from collections import namedtuple
import math
import types

from ftl_route_driver.routes import Route
from ftl_viz import layout, replay
import numpy as np

Sample = namedtuple('Sample', 'time recorded message')
NAMES = ['pickup', 'tractor_1', 'tractor_2']


def _pose(t, x, y, yaw, odometry=False):
    position = types.SimpleNamespace(x=x, y=y, z=0.0)
    orientation = types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
    pose = types.SimpleNamespace(position=position, orientation=orientation)
    message = types.SimpleNamespace(pose=types.SimpleNamespace(pose=pose) if odometry else pose)
    return Sample(t, t, message)


def _route():
    return Route([('straight', 100.0), ('turn', 90.0, 30.0), ('straight', 150.0)],
                 (0.0, 0.0, 0.0))


def _drive(route, s0, offset, odometry=False):
    """O veículo anda a 3 m/s pela rota, a partir de ``s0``, deslocado ``offset`` à esquerda."""
    samples = []
    for k in range(900):
        s = min(s0 + 0.3 * k, route.length)
        x, y, heading = route.at(s)
        samples.append(_pose(k / 10.0, x - offset * math.sin(heading),
                             y + offset * math.cos(heading), heading, odometry))
    return replay.Track.from_samples(samples, step=0.0)


def _scene():
    route = _route()
    starts = {'pickup': 30.0, 'tractor_1': 20.0, 'tractor_2': 10.0}
    real = {v: _drive(route, s0, 0.1 * k) for k, (v, s0) in enumerate(starts.items())}
    estimates = {v: _drive(route, s0, 0.5, odometry=True) for v, s0 in starts.items()}
    return layout.Scene.build(route, NAMES, 'pure_pursuit', real, estimates,
                              target='tractor_1')


def test_scene_holds_laterals_series_and_curves():
    scene = _scene()
    assert set(scene.lateral) == set(NAMES)
    assert scene.sent_lateral.shape[1] == 3
    assert set(scene.series) == {'tractor_1', 'tractor_2'}
    assert len(scene.curves) == 1
    curve = scene.curves[0]
    assert curve.s0 == 100.0 and curve.s1 > curve.s0


def test_frame_has_the_requested_size_and_is_not_blank():
    renderer = layout.Renderer(_scene(), width=960, height=720)
    image = renderer.frame(50.0)
    assert image.shape == (720, 960, 3)
    assert image.dtype == np.uint8
    assert image.std() > 10
    again = renderer.frame(60.0)  # o mesmo desenhador serve para quadros seguidos
    assert again.shape == image.shape
    assert not np.array_equal(again, image)


def test_table_is_monospaced_with_the_three_columns():
    text = layout.table_text([('tractor_1', (0.84, 0.93, 0.09), (0.5, 0.97, 0.08)),
                              ('tractor_2', (None, None, None), (None, None, None))])
    lines = text.splitlines()
    for key in ('ideal>', 'receb>', 'RMS'):
        assert key in text, key
    t1 = next(line for line in lines if line.startswith('T1'))
    assert '0.84' in t1 and '0.93' in t1 and '0.09' in t1
    t2 = next(line for line in lines if line.startswith('T2'))
    assert '-' in t2
    rows = [line for line in lines if line.startswith('T')]
    assert len({len(line) for line in rows}) == 1  # colunas alinhadas
    assert text.isascii()


def test_compose_scales_the_left_image_to_the_right_height():
    left = np.full((850, 544, 3), 200, np.uint8)
    right = np.zeros((1080, 1376, 3), np.uint8)
    both = layout.compose(left, right)
    assert both.shape[0] == 1080
    assert both.shape[1] % 2 == 0
    assert abs(both.shape[1] - (1376 + 544 * 1080 / 850)) <= 2
    assert both[:, :10].mean() > 150 and both[:, -10:].mean() < 5


def test_compose_without_left_returns_the_right():
    right = np.zeros((720, 960, 3), np.uint8)
    assert layout.compose(None, right).shape == (720, 960, 3)
