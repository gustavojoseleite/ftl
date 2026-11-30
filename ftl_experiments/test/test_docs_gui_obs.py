"""
A GUI ao vivo e o passo a passo do OBS ficam documentados (experimentos-versoes, R3 e R4).

- ``gazebo-gui.sh <caso> <mundo> <condição> [semente] [alvo]`` abre o caso com o cliente
  gráfico, grava em ``experiments/tmp`` e põe a câmera seguindo o alvo;
- o ``comparativa.md`` tem a seção "Vídeo com o OBS".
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
    for k in ('route.cruise_kmh=10.8', 'convoy.followers=4', 'ftl.follower=trail',
              'ftl.follower=pure_pursuit', 'degradation.odometry=field'):
        assert k in text, k


def test_comparativa_has_obs_steps():
    text = (DOCS / 'comparativa.md').read_text()
    assert '### Vídeo com o OBS' in text
    obs = text.split('### Vídeo com o OBS', 1)[1]
    for k in ('obs-studio', 'NVENC', '30 FPS', 'gazebo-gui.sh e1 90 c0', 'Xcomposite',
              'docker stop sim-gui', 'RTF', 'reprodução'):
        assert k in obs, k
