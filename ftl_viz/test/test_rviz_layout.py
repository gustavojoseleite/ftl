"""
O layout no RViz: quadro do comboio, gráfico, tabela e marcadores (viz-layout-rviz).

R1 a R4 e R7; viz-limpeza, R1 e R8. Usa a cena sintética do ``synthetic``.
"""

import math

from ftl_viz import layers, layout, rviz_layout
import numpy as np
import pytest
from synthetic import poses, scene as _scene
from visualization_msgs.msg import Marker


def test_frame_pose_centers_and_turns_to_the_chord():
    names = ['pickup', 'tractor_1', 'tractor_2']
    where = {'pickup': (0.0, 20.0), 'tractor_1': (0.0, 10.0), 'tractor_2': (0.0, 0.0)}
    cx, cy, heading = rviz_layout.frame_pose(where, names)
    assert (cx, cy) == pytest.approx((0.0, 10.0))
    assert heading == pytest.approx(math.pi / 2)  # do último trator à pickup
    # com o anterior, o rumo anda só uma fração e pelo lado curto (sem dar a volta)
    _, _, smooth = rviz_layout.frame_pose(where, names, previous=math.pi / 2 - 0.2, smooth=0.5)
    assert smooth == pytest.approx(math.pi / 2 - 0.1)
    _, _, wrap = rviz_layout.frame_pose({'pickup': (-10.0, 0.1), 'tractor_2': (0.0, 0.0)},
                                        names, previous=-math.pi + 0.05, smooth=0.5)
    assert abs(abs(wrap) - math.pi) < 0.06
    assert rviz_layout.frame_pose({}, names) is None
    _, _, alone = rviz_layout.frame_pose({'pickup': (3.0, 4.0)}, names, previous=0.7)
    assert alone == pytest.approx(0.7)  # sem corda, fica o rumo anterior


def test_chart_point_maps_the_corners_and_clamps():
    left, bottom, width, height = rviz_layout.CHART
    window, yhalf = (100.0, 220.0), 40
    assert rviz_layout.chart_point(100.0, 40.0, window, yhalf) == pytest.approx(
        (left, bottom + height))
    assert rviz_layout.chart_point(220.0, -40.0, window, yhalf) == pytest.approx(
        (left + width, bottom))
    assert rviz_layout.chart_point(160.0, 0.0, window, yhalf) == pytest.approx(
        (left + width / 2, bottom + height / 2))
    # fora da escala fica na borda
    assert rviz_layout.chart_point(160.0, 300.0, window, yhalf)[1] == pytest.approx(
        bottom + height)
    assert rviz_layout.chart_point(160.0, -300.0, window, yhalf)[1] == pytest.approx(bottom)


def test_chart_sits_below_the_convoy_and_the_table_beside_it():
    left, bottom, width, height = rviz_layout.CHART
    assert bottom + height < -rviz_layout.CONVOY  # abaixo da faixa do comboio
    assert rviz_layout.TABLE[0] > left + width  # à direita do gráfico


def test_s_ticks_are_round_and_inside():
    ticks = rviz_layout.s_ticks(103.0, 251.0)
    assert 3 <= len(ticks) <= 8
    assert all(103.0 <= s <= 251.0 for s in ticks)
    step = ticks[1] - ticks[0]
    assert step in (5, 10, 20, 25, 50, 100, 200, 250, 500)
    assert all(s % step == 0 for s in ticks)


def test_strip_window_visible_and_scale():
    scene = _scene()
    first, last, lead = layout.strip_window(scene, 50.0)
    assert last == pytest.approx(lead + layout.AHEAD)
    assert last - first >= layout.MIN_WIDTH - 1e-9
    s, cm = layout.visible(scene, 'tractor_1', 50.0, first)
    assert len(s) == len(cm) > 10 and np.all(s >= first - 5.0)
    assert np.nanmedian(cm) == pytest.approx(20.0, abs=2.0)
    hold = layout.ScaleHold()
    assert hold.update(30.0, 50.0) == 40
    assert hold.update(5.0, 51.0) == 40  # ainda não encolhe
    assert hold.update(5.0, 51.0 + layout.SHRINK) == 10
    assert hold.update(60.0, 52.0 + layout.SHRINK) == 75


def test_nice_scale_rounds_up_with_margin():
    assert layout.nice_scale(0.0) == 5
    assert layout.nice_scale(3.0) == 5
    assert layout.nice_scale(4.5) == 10  # 1,25 × 4,5 = 5,6
    assert layout.nice_scale(30.0) == 40
    assert layout.nice_scale(-55.0) == 75
    assert layout.nice_scale(1e6) == layout.NICE[-1]


def test_matplotlib_is_gone():
    for name in ('Renderer', 'Scene', 'compose', 'table_text', 'scale_of'):
        assert not hasattr(layout, name), name
    with open(layout.__file__) as source:
        assert 'matplotlib' not in source.read()


def test_table_cells_one_text_per_cell_in_the_tractor_color():
    cells = rviz_layout.table_cells([('tractor_1', (0.123, 0.05, 0.2)),
                                     ('tractor_2', (None, None, None))])
    texts = {(c.row, c.column): c for c in cells}
    assert texts[(1, 0)].text == 'T1' and texts[(1, 1)].text == '+0.12'
    assert texts[(1, 2)].text == '0.05' and texts[(1, 3)].text == '0.20'
    assert texts[(1, 0)].color == layers.color_of('tractor_1')
    assert texts[(2, 1)].text == '-' and texts[(2, 0)].text == 'T2'
    header = [c.text for c in cells if c.row == 0]
    assert header == ['', 'agora', 'RMS', 'max']


def _markers():
    scene = _scene()
    built = rviz_layout.LayoutMarkers(scene)
    for k, (t, v, x, y, heading) in enumerate(poses()):
        if t <= 50.0 and k % 5 == 0:
            built.add_pose(v, x, y, heading)
    return built, built.build(50.0, full=True)


def test_markers_split_between_world_and_the_convoy_frame():
    built, markers = _markers()
    frames = {m.ns.split('/')[0]: m.header.frame_id for m in markers}
    assert frames['real'] == 'world' and frames['vehicles'] == 'world'
    assert frames['chart'] == rviz_layout.FRAME and frames['table'] == rviz_layout.FRAME
    reference = [m for m in markers if m.ns == 'real/pickup']
    assert reference and reference[0].color.r == pytest.approx(layers.rgba(layers.SENT)[0])
    boxes = [m for m in markers if m.ns == 'vehicles' and m.type == Marker.CUBE]
    assert len(boxes) == 3
    # o fundo do gráfico fica acima das linhas do mundo e abaixo das do gráfico
    background = next(m for m in markers if m.ns == 'chart' and m.type == Marker.CUBE)
    curve = next(m for m in markers if m.ns == 'chart/tractor_1')
    assert background.pose.position.z > max(rviz_layout.Z_WORLD.values())
    assert curve.points and curve.points[0].z > background.pose.position.z
    left, bottom, width, height = rviz_layout.CHART
    assert all(left - 1e-6 <= p.x <= left + width + 1e-6 and
               bottom - 1e-6 <= p.y <= bottom + height + 1e-6 for p in curve.points)
    cells = [m for m in markers if m.ns == 'table']
    assert any(m.text == 'T1' for m in cells)


def test_lines_are_republished_only_when_they_grow():
    built, _ = _markers()
    again = built.build(50.0)
    assert not [m for m in again if m.ns.startswith('real/')]
    built.add_pose('pickup', 500.0, 500.0, 0.0)
    grown = built.build(50.0)
    assert [m.ns for m in grown if m.ns.startswith('real/')] == ['real/pickup']
