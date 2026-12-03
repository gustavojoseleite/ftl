"""
A visualização fica só no RViz, com o layout do ``layout_rviz`` (viz-limpeza, R1 a R7).

- ``gazebo-gui.sh`` aceita ``VIEW=gazebo|rviz|ambos`` (e ``layout`` como ``rviz``) e abre o
  RViz pelo ``viz.launch.py live:=true``;
- o matplotlib, o OBS e o ``convoy_viz`` saíram dos arquivos e da documentação;
- o vídeo do Gazebo a partir do bag fica, sem depender do ``ftl_viz``.
"""

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DOCS = ROOT / 'docs' / 'experimentos'
GONE = ('layout_live', 'layout_video', 'layout-video.sh', 'layout-mpl', 'convoy_viz',
        'convoy.rviz', 'obs.md', 'obs_record')


def _section():
    return (ROOT / 'README.md').read_text().split('## ftl_viz', 1)[1].split('\n## ', 1)[0]


def test_gui_script_opens_the_layout_in_rviz():
    text = (DOCS / 'gazebo-gui.sh').read_text()
    assert '${VIEW:-gazebo}' in text
    assert 'gazebo|ambos) gui=true' in text and 'rviz|layout) gui=false' in text
    assert 'viz.launch.py live:=true' in text
    for k in GONE:
        assert k not in text, k


def test_removed_files_are_gone():
    for path in (DOCS / 'layout-video.sh', DOCS / 'obs.md', DOCS / 'obs',
                 ROOT / 'ftl_viz' / 'ftl_viz' / 'layout_live.py',
                 ROOT / 'ftl_viz' / 'ftl_viz' / 'layout_video.py',
                 ROOT / 'ftl_viz' / 'ftl_viz' / 'node.py',
                 ROOT / 'ftl_viz' / 'config' / 'convoy.rviz'):
        assert not path.exists(), path
    setup = (ROOT / 'ftl_viz' / 'setup.py').read_text()
    assert 'layout_rviz = ftl_viz.layout_rviz:main' in setup
    for k in ('convoy_viz', 'layout_video', 'layout_live'):
        assert k not in setup, k
    assert 'matplotlib' not in (ROOT / 'ftl_viz' / 'package.xml').read_text()


def test_launch_opens_the_layout():
    text = (ROOT / 'ftl_viz' / 'launch' / 'viz.launch.py').read_text()
    assert "executable='layout_rviz'" in text and 'layout.rviz' in text
    assert 'trail_publisher' not in text and 'convoy_viz' not in text


def test_readme_documents_only_rviz():
    section = _section()
    for k in ('viz.launch.py run:=', 'live:=true', 'layout_rviz', 'layout.rviz', 'ftl_layout',
              'toggle_paused', 'VIEW=rviz', 'campanha'):
        assert k in section, k
    for k in GONE + ('ideal>receb', 'matplotlib'):
        assert k not in section, k


def test_comparativa_keeps_a_note_on_obs_and_points_to_rviz():
    text = (DOCS / 'comparativa.md').read_text()
    assert 'ftl_viz' in text and 'VIEW=rviz' in text
    assert 'OBS' in text and 'RTF' in text
    for k in GONE:
        assert k not in text, k


def test_gazebo_replay_video_stays_without_ftl_viz():
    text = (DOCS / 'gazebo-replay-video.py').read_text()
    assert 'ftl_viz' not in text.split('"""', 2)[2]  # fora da docstring
    assert 'layout_video' not in text and 'sidecar' not in text
