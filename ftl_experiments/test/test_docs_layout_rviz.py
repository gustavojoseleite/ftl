"""O layout ao vivo abre no RViz pelo gazebo-gui.sh e está documentado (viz-layout-rviz)."""

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DOCS = ROOT / 'docs' / 'experimentos'


def test_gui_script_opens_the_layout_in_rviz():
    text = (DOCS / 'gazebo-gui.sh').read_text()
    assert 'layout-mpl' in text
    assert 'ros2 run ftl_viz layout_rviz' in text
    assert 'layout.rviz' in text and 'rviz2' in text
    assert 'ros2 run ftl_viz layout_live' in text  # o layout-mpl continua


def test_rviz_config_uses_the_convoy_frame():
    config = (ROOT / 'ftl_viz' / 'config' / 'layout.rviz').read_text()
    assert 'Fixed Frame: ftl_layout' in config
    assert '/ftl_viz/layout' in config
    assert 'TopDownOrtho' in config


def test_docs_point_to_the_rviz_layout():
    readme = (ROOT / 'README.md').read_text()
    section = readme.split('## ftl_viz', 1)[1].split('\n## ', 1)[0]
    assert 'layout_rviz' in section and 'VIEW=layout-mpl' in section
    comparativa = (DOCS / 'comparativa.md').read_text()
    assert 'layout_rviz' in comparativa and 'VIEW=layout-mpl' in comparativa
