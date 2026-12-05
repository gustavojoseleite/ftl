"""
O GNSS cru como fonte do caminho e do veículo da frente (metodos-m0-m1, R2 e R4).

``ftl_trajectory.gnss`` é Python puro:

- ``fix_point(frame, lat, lon)``: o fix em metros no ``ftl_map`` (a ``LocalFrame`` do ``datum``);
- ``antenna_point(x, y, roll, pitch, yaw, lever)``: a antena de um veículo projetada no plano, a
  partir da base e do braço ``(frente, esquerda, cima)`` girado pela atitude;
- ``chord_yaw(a, b)``: o rumo da corda de ``a`` para ``b``;
- ``FixHistory``: os dois últimos fixes de um veículo; ``speed`` pela distância entre eles e
  ``age(t)`` desde o último;
- ``RawTrail(min_spacing)``: os fixes crus do caminho do m0; um fix a menos de ``min_spacing`` do
  último fica de fora.
"""
import math

from ftl_follower_pure_pursuit.geo import LocalFrame
from ftl_trajectory.gnss import antenna_point, chord_yaw, fix_point, FixHistory, RawTrail
from ftl_trajectory.path import SharedPath
from ftl_trajectory.trail_follower import command, TrailFollower
import pytest

DATUM = (-20.9494, -48.4794)


def test_fix_point_matches_the_local_frame():
    frame = LocalFrame(*DATUM)
    assert fix_point(frame, *DATUM) == pytest.approx((0.0, 0.0))
    x, y = fix_point(frame, DATUM[0] + 0.001, DATUM[1] + 0.001)
    assert (x, y) == pytest.approx(frame.to_enu(DATUM[0] + 0.001, DATUM[1] + 0.001))
    assert x > 100.0 and y > 100.0


def test_antenna_point_level_and_tilted():
    lever = (1.075, 0.0, 2.0)
    # Nivelado, rumo leste: a antena fica 1,075 m à frente da base.
    assert antenna_point(10.0, 5.0, 0.0, 0.0, 0.0, lever) == pytest.approx((11.075, 5.0))
    # Rumo norte.
    assert antenna_point(10.0, 5.0, 0.0, 0.0, math.pi / 2, lever) == pytest.approx((10.0, 6.075))
    # Rolagem para a direita (roll > 0 levanta o lado esquerdo): o topo do mastro vai para a
    # direita do veículo, que, com rumo leste, é -y.
    x, y = antenna_point(0.0, 0.0, math.radians(5.0), 0.0, 0.0, lever)
    assert x == pytest.approx(1.075)
    assert y == pytest.approx(-2.0 * math.sin(math.radians(5.0)))
    # Arfagem com o nariz para baixo (pitch > 0): o mastro inclina para a frente.
    x, _ = antenna_point(0.0, 0.0, 0.0, math.radians(5.0), 0.0, lever)
    assert x == pytest.approx(1.075 * math.cos(math.radians(5.0))
                              + 2.0 * math.sin(math.radians(5.0)))


def test_chord_yaw():
    assert chord_yaw((0.0, 0.0), (1.0, 1.0)) == pytest.approx(math.pi / 4)
    assert chord_yaw((0.0, 0.0), (-1.0, 0.0)) == pytest.approx(math.pi)


def test_fix_history_speed_and_age():
    history = FixHistory()
    assert history.last is None and history.speed == 0.0
    history.add(10.0, 0.0, 0.0)
    assert history.speed == 0.0
    history.add(11.0, 3.0, 0.0)
    assert history.last == (11.0, 3.0, 0.0)
    assert history.speed == pytest.approx(3.0)
    assert history.age(11.4) == pytest.approx(0.4)
    # Um fix repetido no mesmo instante não zera a velocidade.
    history.add(11.0, 3.0, 0.0)
    assert history.speed == pytest.approx(3.0)


def test_raw_trail_keeps_every_fix_apart_from_the_spacing():
    trail = RawTrail(0.3)
    assert trail.offer(0.0, 0.0)
    assert not trail.offer(0.02, 0.01)  # parado: o ruído do fix não entra
    assert trail.offer(3.0, 0.0)
    assert trail.offer(6.0, 0.1)
    assert trail.points == [(0.0, 0.0), (3.0, 0.0), (6.0, 0.1)]


def test_command_advances_the_vehicle_ahead_by_its_age():
    path = SharedPath([(float(k), 0.0) for k in range(100)])
    params = dict(TrailFollower.DEFAULTS)
    # Fix de 0,5 s atrás, a 2 m/s: o veículo da frente está 1 m adiante do fix.
    _, _, gap, _ = command(path, (20.0, 0.0, 0.0, 2.0), (29.0, 0.0, 0.0, 2.0), {}, params, 2.0,
                           0.05, ahead_age=0.5)
    assert gap == pytest.approx(10.0)
    _, _, gap, _ = command(path, (20.0, 0.0, 0.0, 2.0), (29.0, 0.0, 0.0, 2.0), {}, params, 2.0,
                           0.05)
    assert gap == pytest.approx(9.0)


def test_chord_heading_ignores_the_jitter_of_a_vehicle_standing_still():
    from ftl_trajectory.gnss import ChordHeading
    heading = ChordHeading(0.5)
    assert heading.update(0.0, 0.0) is None
    assert heading.update(0.02, -0.01) is None  # ruído parado: ainda sem rumo
    assert heading.update(-0.01, 0.015) is None
    assert heading.update(-3.0, 0.0) == pytest.approx(math.pi)  # arrancou para oeste
    assert heading.update(-3.2, 0.0) == pytest.approx(math.pi)  # corda curta: mantém
    assert heading.update(-3.0, 3.0) == pytest.approx(math.atan2(3.0, 0.0))


def test_pure_pursuit_with_the_reference_ahead_of_the_rear_axle():
    from ftl_trajectory.gnss import pure_pursuit_curvature
    # Sem offset, é o clássico: alvo a 4 m adiante e 1 m à esquerda, κ = 2·1 / 17.
    assert pure_pursuit_curvature(0.0, 0.0, 0.0, 4.0, 1.0) == pytest.approx(2.0 / 17.0)
    # Com a antena d = 1,075 m à frente do eixo traseiro, num giro de raio R = 15 m: o centro de
    # giro fica em (−d, R) e a antena descreve um círculo de raio sqrt(R² + d²). Um alvo nesse
    # círculo dá κ = 1/R.
    d, radius = 1.075, 15.0
    r_a = math.hypot(radius, d)
    start = math.atan2(0.0 - radius, 0.0 + d)  # ângulo da antena visto do centro de giro
    angle = start + 0.4
    tx, ty = -d + r_a * math.cos(angle), radius + r_a * math.sin(angle)
    assert pure_pursuit_curvature(0.0, 0.0, 0.0, tx, ty, d) == pytest.approx(1.0 / radius)
    # E a clássica, calculada da antena, esterça demais.
    assert pure_pursuit_curvature(0.0, 0.0, 0.0, tx, ty) > 1.0 / radius
