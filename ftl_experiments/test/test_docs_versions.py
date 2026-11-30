"""
Os documentos e scripts de ``docs/experimentos`` usam as pastas por versão (experimentos-versoes).

- R1: só ``experiments/v1``, ``v2`` e ``v3``; nenhum nome antigo de pasta;
- R2: ``comparativa.sh`` e ``b0-problema.sh`` exigem ``CAMPAIGN``; o ``b0-gazebo-video.sh``
  grava em ``experiments/tmp`` por padrão.
"""

from pathlib import Path

DOCS = Path(__file__).resolve().parents[2] / 'docs' / 'experimentos'
OLD = ['experiments/b0_problema', 'b0_problema/', 'experiments/b0_video', 'comparativa_v4',
       'videos_v4', 'experiments/comparativa']


def _files():
    return [p for p in sorted(DOCS.iterdir()) if p.suffix in ('.md', '.sh', '.py')]


def test_no_old_folder_names():
    for path in _files():
        text = path.read_text()
        for old in OLD:
            assert old not in text, f'{path.name} still cites {old}'


def test_documents_cite_the_versions():
    assert 'experiments/v1' in (DOCS / 'b0-problema.md').read_text()
    text = (DOCS / 'comparativa.md').read_text()
    assert 'experiments/v2' in text and 'experiments/v3' in text
    assert 'experiments/README.md' in text


def test_campaign_scripts_require_the_version():
    for name in ('comparativa.sh', 'b0-problema.sh'):
        text = (DOCS / name).read_text()
        assert '${CAMPAIGN:?' in text, name
        assert 'CAMPAIGN=v4' in text, name
        assert '--campaign b0_problema' not in text, name


def test_live_video_defaults_to_tmp():
    assert '${NAME:-tmp/b0_video}' in (DOCS / 'b0-gazebo-video.sh').read_text()
