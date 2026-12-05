"""
O caso aberto ao vivo pelo ``gazebo-gui.sh`` (experimentos-versoes, R3; viz-limpeza, R5).

- ``gazebo-gui.sh <método> <mundo> <condição> [semente] [alvo]`` (metodos-m0-m1: m0 ou m1,
  sensores_ideais ou sensores_campo) abre o caso com o cliente
  gráfico, grava em ``experiments/tmp`` e põe a câmera seguindo o alvo;
- o passo a passo do OBS saiu do ``comparativa.md`` (viz-limpeza); ``test_docs_viz`` cobre a
  nota que ficou.
"""

import os
from pathlib import Path

DOCS = Path(__file__).resolve().parents[2] / 'docs' / 'experimentos'
SCRIPT = DOCS / 'gazebo-gui.sh'


def test_gui_script_exists_and_is_executable():
    assert SCRIPT.exists()
    assert os.access(SCRIPT, os.X_OK)


def test_gui_script_arguments_and_camera():
    text = SCRIPT.read_text()
    for k in ('${1:?', '${2:?', '${3:?', '${4:-1}', '${5:-tractor_3}'):
        assert k in text, k
    assert 'gui=true' in text
    assert '/workspace/experiments/tmp/' in text
    assert '/gui/follow' in text and '/gui/follow/offset' in text
    assert 'none' in text


def test_gui_script_uses_campaign_parameters():
    text = SCRIPT.read_text()
    for k in ('route.cruise_kmh=10.8', 'convoy.followers=4', 'ftl.method=${method}',
              'sensors.condition=${cond}'):
        assert k in text, k
    assert 'ftl.follower' not in text
