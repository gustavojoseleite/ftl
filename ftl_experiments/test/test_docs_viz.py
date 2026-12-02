"""
O ``ftl_viz`` fica documentado e ligado ao ``gazebo-gui.sh`` (ftl-viz, R6, R8; viz-referencia, R6).

- ``gazebo-gui.sh`` aceita ``VIEW=gazebo|rviz|ambos``;
- o README do ``ftl`` tem a seção do ``ftl_viz``, com os dois modos e as camadas;
- o ``comparativa.md`` aponta para ela.
"""

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DOCS = ROOT / 'docs' / 'experimentos'


def test_gui_script_has_the_view_option():
    text = (DOCS / 'gazebo-gui.sh').read_text()
    assert '${VIEW:-gazebo}' in text
    for k in ('rviz', 'ambos', 'ftl_viz', 'live:=true'):
        assert k in text, k


def test_readme_documents_ftl_viz():
    text = (ROOT / 'README.md').read_text()
    assert '## ftl_viz' in text
    section = text.split('## ftl_viz', 1)[1]
    for k in ('viz.launch.py run:=', 'live:=true', 'received', 'real', 'distance',
              'toggle_paused', 'trail_publisher', 'campanha'):
        assert k in section, k


def test_comparativa_points_to_ftl_viz():
    assert 'ftl_viz' in (DOCS / 'comparativa.md').read_text()


def test_readme_documents_the_antenna_lines_and_panel():
    section = (ROOT / 'README.md').read_text().split('## ftl_viz', 1)[1]
    for k in ('antena', 'sent/pickup', 'ideal>receb', 'receb>exec', 'ideal>exec', 'RMS',
              'route:=true'):
        assert k in section, k
    assert 'gain:=' not in section
