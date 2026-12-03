"""Os marcadores do mundo seguem o quadro do comboio a cada quadro do RViz (frame_locked)."""

from ftl_viz import rviz_layout
from test_rviz_layout import _markers


def test_world_markers_are_frame_locked():
    built, markers = _markers()
    world = [m for m in markers if m.header.frame_id == 'world']
    assert world and all(m.frame_locked for m in world)
    built.add_pose('pickup', 500.0, 500.0, 0.0)
    grown = [m for m in built.build(50.0) if m.ns.startswith('real/')]
    assert grown and all(m.frame_locked for m in grown)
    chart = [m for m in markers if m.header.frame_id == rviz_layout.FRAME]
    assert chart and not any(m.frame_locked for m in chart)
