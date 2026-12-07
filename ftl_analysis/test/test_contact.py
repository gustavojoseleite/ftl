"""Testes da aproximação crítica entre vizinhos (``contact``), sem ROS."""
from ftl_analysis.contact import closest_approach, CONTACT_DISTANCE, summary
import pytest


def _line(x0, speed, t0=0.0, t1=10.0, dt=0.1, y=0.0):
    n = int(round((t1 - t0) / dt)) + 1
    return [(t0 + k * dt, x0 + speed * k * dt, y) for k in range(n)]


def test_closest_approach_per_neighbour():
    # Líder parado em 20 m; T1 vem de 0 a 2 m/s e chega a 0 m dele em t=10 s; T2 fica 8 m atrás.
    tracks = {'pickup': _line(20.0, 0.0), 'tractor_1': _line(0.0, 2.0),
              'tractor_2': _line(-8.0, 2.0)}
    closest = closest_approach(tracks, ['pickup', 'tractor_1', 'tractor_2'])
    assert closest['tractor_1'] == pytest.approx((0.0, 10.0))
    assert closest['tractor_2'][0] == pytest.approx(8.0)


def test_closest_approach_matches_the_nearest_time():
    # Amostras do da frente em outros instantes: vale a mais próxima no tempo.
    tracks = {'a': [(0.0, 10.0, 0.0), (1.0, 11.0, 0.0)], 'b': [(0.9, 7.0, 3.0)]}
    assert closest_approach(tracks, ['a', 'b'])['b'] == pytest.approx((5.0, 0.9))


def test_missing_vehicle_is_skipped():
    assert closest_approach({'a': [(0.0, 0.0, 0.0)]}, ['a', 'b']) == {}


def test_summary_marks_contact_below_the_threshold():
    block = summary({'tractor_3': (CONTACT_DISTANCE + 1.0, 30.0), 'tractor_4': (0.4, 32.5)},
                    start=2.0)
    assert block['contact'] == ['tractor_4']
    assert block['vehicles']['tractor_4'] == {'distance': 0.4, 'time': 30.5}
    assert block['threshold'] == CONTACT_DISTANCE
