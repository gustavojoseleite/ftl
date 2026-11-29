"""
O README registra o desempenho do comboio numa corrida E1, antes e depois das mudanças.

A seção traz a CPU por processo e o RTF, com os nós que mais pesavam no começo.
"""

from pathlib import Path

README = Path(__file__).resolve().parents[2] / 'README.md'


def section():
    text = README.read_text()
    start = text.index('## Desempenho da simulação')
    end = text.find('\n## ', start + 1)
    return text[start:end if end > 0 else len(text)]


def test_section_names_the_executor_and_the_rtf():
    body = section()
    assert 'EventsExecutor' in body
    assert 'RTF' in body


def test_table_lists_the_heavy_processes_before_and_after():
    rows = [line for line in section().splitlines() if line.startswith('|')]
    names = ' '.join(rows)
    for process in ('sensors', 'gz sim', 'camera_distortion', 'trail_follower', 'gnss_odometry',
                    'cmd_vel_limiter'):
        assert process in names, process
    header = rows[0]
    assert 'antes' in header and 'depois' in header


def test_section_says_road_follow_stays_out_with_a_route():
    body = section()
    assert 'road_follow:=false' in body
    assert 'route_driver' in body
    assert 'nunca dirigiu' in body
