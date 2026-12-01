"""
Funções puras das camadas do ``convoy_viz`` (ftl-viz, R2, R3).

Amostragem por distância, divisão em pedaços, tracejado, ponto mais próximo, cores, escolha da
trajetória recebida pela configuração (B0 × E1) e o texto das distâncias.
"""

import math

from ftl_viz import layers
import pytest


def test_polyline_adds_only_after_step():
    line = layers.Polyline(step=0.15)
    assert line.add(0.0, 0.0)
    assert not line.add(0.1, 0.0)
    assert line.add(0.2, 0.0)
    assert line.points == [(0.0, 0.0), (0.2, 0.0)]


def test_polyline_chunks_share_the_joint_point():
    line = layers.Polyline(step=0.1, chunk=4)
    for k in range(10):
        line.add(float(k), 0.0)
    chunks = line.chunks()
    assert [len(c) for c in chunks] == [4, 4, 4]
    assert chunks[0][-1] == chunks[1][0]
    assert chunks[1][-1] == chunks[2][0]
    assert chunks[-1][-1] == (9.0, 0.0)
    assert line.open_chunk() == len(chunks) - 1


def test_dashes_alternate_dash_and_gap():
    segments = layers.dashes([(0.0, 0.0), (4.0, 0.0)], length=1.0)
    assert segments == [((0.0, 0.0), (1.0, 0.0)), ((2.0, 0.0), (3.0, 0.0))]
    assert layers.dashes([(0.0, 0.0)], length=1.0) == []


def test_nearest_projects_on_the_segments():
    distance, point = layers.nearest([(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)], 5.0, 2.0)
    assert distance == pytest.approx(2.0)
    assert point == pytest.approx((5.0, 0.0))
    distance, point = layers.nearest([(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)], 12.0, 5.0)
    assert distance == pytest.approx(2.0)
    assert point == pytest.approx((10.0, 5.0))
    assert layers.nearest([], 0.0, 0.0) is None


def test_colors_follow_the_figures():
    assert layers.TRACTORS == ['#6da7ec', '#3987e5', '#1c5cab', '#0d366b']
    assert layers.rgba('#ff8000') == pytest.approx((1.0, 128 / 255, 0.0, 1.0))
    assert layers.rgba('#ff8000', 0.5)[3] == 0.5
    assert layers.color_of('tractor_1') == layers.TRACTORS[0]
    assert layers.color_of('tractor_6') == layers.TRACTORS[1]
    assert layers.color_of('pickup') == layers.LEADER


def test_received_sources_e1_share_the_trail():
    sources = layers.received_sources('pickup', 3, 'trail')
    assert sources == {'tractor_1': ('trail', '/tractor_1/ftl/trail'),
                       'tractor_2': ('trail', '/tractor_1/ftl/trail'),
                       'tractor_3': ('trail', '/tractor_1/ftl/trail')}


def test_received_sources_b0_use_the_vehicle_ahead():
    sources = layers.received_sources('pickup', 3, 'pure_pursuit')
    assert sources == {'tractor_1': ('state', '/pickup/ftl/state'),
                       'tractor_2': ('state', '/tractor_1/ftl/state'),
                       'tractor_3': ('state', '/tractor_2/ftl/state')}
    with pytest.raises(ValueError):
        layers.received_sources('pickup', 3, 'other')


def test_vehicles_and_yaw():
    assert layers.vehicles('pickup', 2) == ['pickup', 'tractor_1', 'tractor_2']
    half = math.sqrt(0.5)
    assert layers.yaw(0.0, 0.0, half, half) == pytest.approx(math.pi / 2)


def test_amplify_scales_the_offset_from_the_received_line():
    received = [(0.0, 0.0), (10.0, 0.0)]
    assert layers.amplify(received, 5.0, 0.1, 1.0) == pytest.approx((5.0, 0.1))
    assert layers.amplify(received, 5.0, 0.1, 20.0) == pytest.approx((5.0, 2.0))
    assert layers.amplify(received, 5.0, -0.05, 20.0) == pytest.approx((5.0, -1.0))
    assert layers.amplify([], 5.0, 0.1, 20.0) is None


def test_amplify_searches_only_the_last_window_points():
    # O ponto (1, 0.1) está perto do começo da linha, mas a janela só tem o fim dela.
    received = [(float(k), 0.0) for k in range(11)] + [(10.0, float(k)) for k in range(1, 11)]
    x, y = layers.amplify(received, 1.0, 0.1, 1.0, window=5)
    assert (x, y) == pytest.approx((1.0, 0.1))
    q = layers.nearest(received[-5:], 1.0, 0.1)[1]
    assert layers.amplify(received, 1.0, 0.1, 2.0, window=5) == pytest.approx(
        (q[0] + 2.0 * (1.0 - q[0]), q[1] + 2.0 * (0.1 - q[1])))


def test_panel_text_is_ascii_with_every_tractor():
    text = layers.panel_text([('tractor_1', 0.071, 0.052), ('tractor_2', None, None)], 20.0)
    assert all(ord(c) < 128 for c in text), text
    lines = text.splitlines()
    assert 'x20' in lines[0]
    assert 'T1' in lines[1] and '0.07' in lines[1] and '0.05' in lines[1]
    assert 'real-receb' in lines[1] and 'receb-ideal' in lines[1]
    assert 'T2' in lines[2] and 'sem dados' in lines[2]
    assert not hasattr(layers, 'distance_text')


def test_markers():
    line = layers.line_marker('real/pickup', 2, [(0.0, 0.0), (1.0, 0.0)], '#ff8000', 0.2,
                              'world', 0.1)
    assert (line.ns, line.id, line.type, line.header.frame_id) == ('real/pickup', 2,
                                                                   line.LINE_STRIP, 'world')
    assert len(line.points) == 2 and line.points[1].x == 1.0 and line.points[0].z == 0.1
    assert line.scale.x == 0.2
    dash = layers.dash_marker('received/trail', 0, [((0.0, 0.0), (1.0, 0.0))], '#6da7ec', 0.3,
                              'world', 0.2)
    assert dash.type == dash.LINE_LIST and len(dash.points) == 2
    box = layers.box_marker('vehicles', 1, 'tractor_1', 1.0, 2.0, 0.0, 'world')
    assert box.type == box.CUBE and box.pose.position.x == 1.0
    assert box.scale.x > box.scale.y > 0.0
    text = layers.text_marker('distance', 0, 'abc', 1.0, 2.0, 'world')
    assert text.type == text.TEXT_VIEW_FACING and text.text == 'abc'
