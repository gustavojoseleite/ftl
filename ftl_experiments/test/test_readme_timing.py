"""
O README documenta o RTF e os instantes repetidos do ``cmd_vel`` (pos-campanha, R5).

A seção do ``ftl_experiments`` lista os campos novos do ``run.yaml`` e o ``clock.csv``; a do
``ftl_analysis``, o ``timing.csv`` e o tratamento dos instantes repetidos.
"""

from pathlib import Path

README = Path(__file__).resolve().parents[2] / 'README.md'


def section(title):
    text = README.read_text()
    start = text.index(title)
    end = text.find('\n## ', start + 1)
    return text[start:end if end > 0 else len(text)]


def test_runner_section_lists_the_timing_fields():
    body = section('## ftl_experiments: o executor de experimentos')
    for field in ('`startup`', '`sim_time`', '`rtf`', '`clock.csv`', 'rtf='):
        assert field in body, field


def test_analysis_section_lists_the_timing_table():
    body = section('## ftl_analysis: as métricas de uma campanha')
    assert '`timing.csv`' in body
    assert '`bag_rtf`' in body


def test_analysis_section_explains_repeated_instants():
    body = section('## ftl_analysis: as métricas de uma campanha')
    assert 'mesmo instante' in body
