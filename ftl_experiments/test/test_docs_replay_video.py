"""
O vídeo por reprodução do bag fica no repositório e documentado (pos-campanha, R6).

- ``docs/experimentos/gazebo-replay-video.sh <execução> <pasta> [args do .py]``: os dois
  primeiros argumentos são posicionais, relativos ao workspace; não há mais ``RUN`` nem ``OUT``;
- o ``comparativa.md`` explica o vídeo por reprodução e dá o comando.
"""

from pathlib import Path
import py_compile

DOCS = Path(__file__).resolve().parents[2] / 'docs' / 'experimentos'
SCRIPT = DOCS / 'gazebo-replay-video.sh'
COMMAND = 'gazebo-replay-video.sh experiments/comparativa_v4/e1_p90_c0/1'


def test_scripts_exist_and_compile():
    assert SCRIPT.exists()
    py_compile.compile(str(DOCS / 'gazebo-replay-video.py'), doraise=True)


def test_script_takes_positional_arguments():
    text = SCRIPT.read_text()
    assert '${1:?' in text and '${2:?' in text
    assert 'RUN:?' not in text and 'OUT:?' not in text
    assert 'shift 2' in text


def test_comparativa_documents_the_replay():
    text = (DOCS / 'comparativa.md').read_text()
    assert COMMAND in text
    assert 'set_pose_vector' in text
    assert 'experiments/videos_v4' in text
    assert 'rodas' in text
