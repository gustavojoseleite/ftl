"""O README registra a CPU do `gnss_odometry` em Python e em C++, e o script da medida existe."""

from pathlib import Path
import re

PACKAGE = Path(__file__).resolve().parents[1]
README = PACKAGE.parent / 'README.md'
SCRIPT = PACKAGE / 'scripts' / 'measure_gnss_cpu.py'


def section():
    text = README.read_text()
    start = text.index('## ftl_localization')
    end = text.index('\n## ', start + 1)
    return text[start:end]


def test_measurement_script_exists_and_is_documented():
    assert SCRIPT.is_file()
    assert 'measure_gnss_cpu.py' in section()


def test_table_has_python_and_cpp_rows():
    rows = [line for line in section().splitlines() if line.startswith('|')]
    assert any(re.search(r'\bPython\b', r) for r in rows)
    assert any(re.search(r'\bC\+\+', r) for r in rows)
