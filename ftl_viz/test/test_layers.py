"""
Funções puras das camadas do ``convoy_viz`` (ftl-viz, R2, R3; viz-referencia, R1, R3, R5).

Amostragem por distância, divisão em pedaços, tracejado, ponto mais próximo, cores, escolha da
trajetória recebida pela configuração (B0 × E1), a antena, o RMS e o texto do painel.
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


def test_colors_are_distinct_per_vehicle():
    colors = [layers.color_of(v) for v in ('pickup', 'tractor_1', 'tractor_2', 'tractor_3',
                                           'tractor_4')]
    assert len(set(colors)) == 5
    assert layers.SENT not in colors
    assert layers.color_of('pickup') == layers.LEADER
    assert layers.color_of('tractor_5') == layers.color_of('tractor_1')
    assert layers.rgba('#ff8000') == pytest.approx((1.0, 128 / 255, 0.0, 1.0))
    assert layers.rgba('#ff8000', 0.5)[3] == 0.5


def test_antenna_matches_the_analysis():
    from ftl_analysis.geometry import ANTENNA
    assert layers.ANTENNA['tractor'] == ANTENNA['autonomous_tractor']
    assert layers.ANTENNA['leader'] == ANTENNA['pickup']
    assert layers.antenna('tractor_2', 1.0, 2.0, 0.0) == pytest.approx((2.075, 2.0))
    assert layers.antenna('pickup', 0.0, 0.0, math.pi / 2) == pytest.approx((0.0, 1.545))


def test_shift_forward_moves_along_the_line():
    shifted = layers.shift_forward([(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)], 0.5)
    assert shifted == pytest.approx([(0.5, 0.0), (1.0, 0.5), (1.0, 1.5)])
    assert layers.shift_forward([(3.0, 4.0)], 1.0) == [(3.0, 4.0)]
    assert layers.shift_forward([], 1.0) == []


def test_rms_accumulates():
    rms = layers.Rms()
    assert rms.value() is None
    rms.add(3.0)
    rms.add(4.0)
    rms.add(None)
    assert rms.value() == pytest.approx(math.sqrt((9.0 + 16.0) / 2))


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


def test_panel_text_is_ascii_with_the_three_errors():
    rows = [('tractor_1', (0.861, 1.024, 1.412), (0.5, 0.6, 0.7)),
            ('tractor_2', (None, None, None), (None, None, None))]
    text = layers.panel_text(rows)
    assert all(ord(c) < 128 for c in text), text
    for k in ('ideal>receb', 'receb>exec', 'ideal>exec', 'RMS', 'T1', 'T2', '0.86', '1.02',
              '1.41', '0.70', 'pickup'):
        assert k in text, k
    assert 'sem dados' in text
    assert not hasattr(layers, 'amplify')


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
    assert box.type == box.CUBE
    # O corpo do trator tem 3,60 m e o centro 0,95 m à frente da base (eixo traseiro).
    assert (box.pose.position.x, box.pose.position.y) == pytest.approx((1.95, 2.0))
    assert box.scale.x == pytest.approx(3.60)
    pickup = layers.box_marker('vehicles', 0, 'pickup', 0.0, 0.0, math.pi / 2, 'world')
    assert (pickup.pose.position.x, pickup.pose.position.y) == pytest.approx((0.0, 1.545))
    assert pickup.scale.x == pytest.approx(5.33)
    text = layers.text_marker('distance', 0, 'abc', 1.0, 2.0, 'world')
    assert text.type == text.TEXT_VIEW_FACING and text.text == 'abc'


def test_before_start():
    line = [(10.0, 0.0), (11.0, 0.0), (12.0, 0.0)]
    assert layers.before_start(line, 5.0, 0.3)  # atrás do primeiro ponto
    assert not layers.before_start(line, 10.5, 0.3)
    assert not layers.before_start(line, 30.0, 0.3)  # à frente do fim é erro, não partida
    assert layers.before_start([(10.0, 0.0)], 11.0, 0.0)  # sem rumo
    assert layers.before_start([], 11.0, 0.0)
