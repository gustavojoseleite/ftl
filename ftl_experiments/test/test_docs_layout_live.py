"""O layout ao vivo fica no gazebo-gui.sh e documentado (viz-layout-live, R4 e R6)."""

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DOCS = ROOT / 'docs' / 'experimentos'


def test_gui_script_has_the_layout_view():
    text = (DOCS / 'gazebo-gui.sh').read_text()
    assert 'layout)' in text or '|layout' in text or 'layout|' in text
    assert 'ros2 run ftl_viz layout_live' in text
    assert 'use_sim_time:=true' in text


def test_docs_point_to_the_live_layout():
    readme = (ROOT / 'README.md').read_text()
    section = readme.split('## ftl_viz', 1)[1].split('\n## ', 1)[0]
    assert 'VIEW=layout' in section and 'layout_live' in section
    assert 'VIEW=layout' in (DOCS / 'comparativa.md').read_text()
