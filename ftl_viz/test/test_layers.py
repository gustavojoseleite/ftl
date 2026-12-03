"""
Funções puras das camadas do RViz (ftl-viz, R2, R3; viz-limpeza, R2).

Amostragem por distância, divisão em pedaços, cores, a antena e os marcadores.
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


def test_vehicles_and_yaw():
    assert layers.vehicles('pickup', 2) == ['pickup', 'tractor_1', 'tractor_2']
    half = math.sqrt(0.5)
    assert layers.yaw(0.0, 0.0, half, half) == pytest.approx(math.pi / 2)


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


def test_convoy_viz_helpers_are_gone():
    for name in ('dashes', 'nearest', 'shift_forward', 'Rms', 'received_sources', 'panel_text',
                 'before_start', 'ROUTE'):
        assert not hasattr(layers, name), name
