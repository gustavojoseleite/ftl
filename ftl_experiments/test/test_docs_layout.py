"""
O vídeo montado depois e o registro do OBS ficam documentados (viz-layout, R1, R5, R6 e R8).

- o replay do Gazebo grava o instante de cada curva ao lado do vídeo (``write_sidecar``);
- ``layout-video.sh <execução> <pasta>`` faz o replay e depois o ``layout_video``;
- ``obs.md`` conta o que se fez com o OBS e traz a tabela do RTF; os scripts ficam em ``obs/``;
- o README e o ``comparativa.md`` apontam o ``layout_video``.
"""

import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DOCS = ROOT / 'docs' / 'experimentos'


def test_replay_writes_the_sidecar():
    text = (DOCS / 'gazebo-replay-video.py').read_text()
    assert 'write_sidecar' in text
    assert 'from ftl_viz' in text


def test_layout_script():
    script = DOCS / 'layout-video.sh'
    assert script.exists() and os.access(script, os.X_OK)
    text = script.read_text()
    assert '${1:?' in text and '${2:?' in text
    assert 'gazebo-replay-video.sh' in text
    assert 'ros2 run ftl_viz layout_video' in text
    assert '--gazebo' in text


def test_obs_doc_has_the_rtf_table_and_the_pitfalls():
    text = (DOCS / 'obs.md').read_text()
    for value in ('0,557', '0,495', '0,456', '0,486', '0,643', '0,577', '0,511', '0,554'):
        assert value in text, value
    for key in ('NVENC', 'x264', 'xshm', 'xcomposite', 'global.ini', '[OBSWebSocket]',
                'obs-websocket', '4455', 'layout_video'):
        assert key in text, key


def test_obs_scripts_are_kept():
    for name in ('obs_record.py', 'rtf_probe.py', 'run_case.sh'):
        assert (DOCS / 'obs' / name).exists(), name


def test_readme_and_comparativa_point_to_the_layout():
    readme = (ROOT / 'README.md').read_text()
    section = readme.split('## ftl_viz', 1)[1].split('\n## ', 1)[0]
    assert 'layout_video' in section and 'layout-video.sh' in section
    comparativa = (DOCS / 'comparativa.md').read_text()
    assert 'layout-video.sh' in comparativa
    assert 'obs.md' in comparativa
