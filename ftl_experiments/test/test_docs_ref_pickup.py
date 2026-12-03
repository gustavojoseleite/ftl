"""A documentação do layout fala do desvio em relação à pickup (viz-ref-pickup, R6)."""

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def test_readme_layout_uses_the_pickup_path():
    readme = (ROOT / 'README.md').read_text()
    section = readme.split('### Vídeo do comboio montado depois', 1)[1].split('\n## ', 1)[0]
    assert 'caminho da pickup' in section
    for gone in ('C1', 'ideal>receb', 'TrailReplay', 'enviada pela pickup'):
        assert gone not in section, gone


def test_comparativa_layout_uses_the_pickup_path():
    text = (ROOT / 'docs' / 'experimentos' / 'comparativa.md').read_text()
    section = text.split('### Vídeo do comboio com o erro', 1)[1].split('\n### ', 1)[0]
    assert 'caminho da pickup' in section
