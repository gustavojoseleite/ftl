"""
O Gazebo não desenha mais faixas no chão; elas ficam só no RViz (ftl-viz, R10).
"""

from pathlib import Path
import py_compile

DOCS = Path(__file__).resolve().parents[2] / 'docs' / 'experimentos'


def test_replay_and_live_video_draw_no_trails():
    for name in ('gazebo-replay-video.py', 'b0-gazebo-video.py'):
        path = DOCS / name
        py_compile.compile(str(path), doraise=True)
        text = path.read_text()
        for k in ('Trails', 'create_multiple', 'markers.', 'strip('):
            assert k not in text, (name, k)
