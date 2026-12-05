"""
Os nomes novos nos scripts e no README (metodos-m0-m1, R6 e R7).

- ``gazebo-gui.sh`` recebe ``m0``/``m1`` e ``sensores_ideais``/``sensores_campo`` e passa
  ``ftl.method`` e ``sensors.condition``; os casos b0 e e1 saíram.
- ``metodos.sh`` é a campanha m0 × m1: exige ``CAMPAIGN``, roda os métodos ``m0 m1`` e as condições
  ``sensores_ideais sensores_campo`` por padrão e rotula ``<método>_p<ângulo>_<condição>``.
- O README tem a seção "Nomes", com os nomes novos e o que eram B0, E1, c0 e field.
"""

import os
from pathlib import Path
import re

REPO = Path(__file__).resolve().parents[2]
DOCS = REPO / 'docs' / 'experimentos'


def test_gui_script_takes_method_and_condition():
    text = (DOCS / 'gazebo-gui.sh').read_text()
    assert 'method=${1:?' in text and 'cond=${3:?' in text
    for word in ('m0', 'm1', 'sensores_ideais', 'sensores_campo'):
        assert word in text, word
    assert not re.search(r'^\s*(b0|e1)\)', text, re.M)
    assert 'gui_${method}_p${world}_${cond}' in text


def test_campaign_script():
    script = DOCS / 'metodos.sh'
    assert script.exists() and os.access(script, os.X_OK)
    text = script.read_text()
    assert '${CAMPAIGN:?' in text
    assert '${METHODS:-m0 m1}' in text
    assert '${CONDS:-sensores_ideais sensores_campo}' in text
    assert '${method}_p${w}_${cond}' in text or '${1}_p${2}_${3}' in text
    assert 'ftl.method=' in text and 'sensors.condition=' in text
    assert 'ftl.follower' not in text and 'pose_estimator' not in text


def test_readme_names_section():
    text = (REPO / 'README.md').read_text()
    assert '## Nomes' in text
    section = text.split('## Nomes', 1)[1].split('\n## ', 1)[0]
    for word in ('m0', 'm1', 'sensores_ideais', 'sensores_campo', 'e1', 'e2', 'B0', 'E1', 'c0',
                 'field', 'robot_localization', 'gnss/fix'):
        assert word in section, word


def test_readme_documents_the_trail_sources():
    text = (REPO / 'README.md').read_text()
    for word in ('source', 'smooth', 'min_spacing', 'ahead_stale_after', 'ftl.method',
                 'sensors.condition'):
        assert word in text, word
