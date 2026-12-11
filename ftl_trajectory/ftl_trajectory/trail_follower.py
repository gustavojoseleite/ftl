"""
Segue o caminho do comboio, a uma distância fixa atrás do veículo da frente.

    ros2 run ftl_trajectory trail_follower --ros-args -r __ns:=/tractor_2
        -p ahead:=/tractor_1 -p trail:=/tractor_1/ftl/trail

É o seguidor dos dois métodos: o mesmo *pure pursuit* e a mesma lei de velocidade da B0
(``ftl_follower_pure_pursuit.control``), com os mesmos parâmetros. O que muda entre eles é a
mira (``aim``), que depende de haver ou não um caminho:

- ``fix`` (m0): não há caminho. O alvo é o último fix do veículo da frente, e o espaçamento é a
  distância em linha reta até ele. ``trail`` não é usado.
- ``next_point`` (m1): o caminho único que o primeiro trator monta do GNSS do líder é seguido ponto
  a ponto. O alvo é o primeiro ponto do caminho mais de ``reach`` (0,5 m, a tolerância) adiante
  da projeção do trator; mais perto que isso, o ponto conta como alcançado. Sem a tolerância,
  o *pure pursuit* pediria um esterço enorme nos últimos centímetros antes de cada ponto
  (κ = 2y/L² com L → 0).
- ``lookahead`` (a regra até a campanha v6, nos dois métodos): o alvo é o ponto do caminho a uma
  distância de visada adiante, ``lookahead_min + lookahead_gain·v``.

- **Onde ele está: a antena, a referência do trator.** A base vem do ``ftl/state`` (o UKF do
  ``ftl_localization``); o braço da antena, do TF ``base_footprint → gnss_link``, lido uma vez;
  a rolagem e a arfagem, do ``imu/data``. ``gnss.antenna_point`` dá a antena projetada no plano,
  o mesmo ponto que formou o caminho no veículo da frente.
- **Rumo, pelo alvo, com o pure pursuit na antena.** A fórmula clássica do *pure pursuit* vale
  para o eixo traseiro; com a referência na antena, ``d`` à frente dele, ela ganha um termo:
  ``κ = 2·y / (L² + 2·d·x)`` (``gnss.pure_pursuit_curvature``). Sem esse termo o trator
  esterçava demais e cortava ~0,12 m a mais nas curvas.
- **Distância, pelo GNSS do veículo da frente.** O último fix dele, projetado no caminho e
  avançado pela velocidade entre os dois últimos fixes durante a idade do fix
  (``gnss.FixHistory``), menos a projeção da antena deste trator; sem caminho (``fix``), a
  distância em linha reta até o fix, avançada do mesmo jeito. O fix
  chega a 1 Hz; passados ``ahead_stale_after`` (2,5 s) sem fix, o trator para. Antes do começo e
  depois do fim do caminho, a projeção segue o trecho da ponta.
- **Teto de frenagem.** A lei P manda até ``v_max`` quando o trator está muito atrás, e a rampa
  freia a ``accel`` (1 m/s²): a 11 m/s são ~60 m para parar. Na partida das campanhas v4 e v5 o
  T4 chegava assim no T3 parado na curva e batia. O comando fica abaixo de ``braking_speed``, a
  maior velocidade da qual ainda dá para parar antes de ``min_gap`` freando na própria rampa.
- **Rampa sem acúmulo (anti-windup).** O comando nunca passa da velocidade medida mais
  ``max_lead`` (1 m/s), e a rampa parte desse teto quando o comando anterior está acima dele.
  Sem a trava, com o veículo parado (o controlador de tração do T4 subiu 36 s atrasado numa volta
  do E1), o comando chegava a 11,1 m/s e o trator arrancava a 40 km/h quando o controlador
  voltava.

Para sem caminho (menos de dois pontos, exceto em ``fix``), sem o braço da antena, sem IMU ou com
um dos dados obsoleto. Publica ``cmd_vel``, ``ftl/gap`` (m) e, quando há caminho,
``ftl/cross_track`` (m fora do caminho, positivo à esquerda).
"""

import math

from ftl_follower_pure_pursuit.control import clamp_curvature, gap_speed, lookahead, ramp
from ftl_follower_pure_pursuit.geo import LocalFrame
from ftl_trajectory.gnss import antenna_point, fix_point, FixHistory, pure_pursuit_curvature
from ftl_trajectory.path import SharedPath
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import Float64
from tf2_ros import Buffer, TransformListener


def _state(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return p.x, p.y, yaw, msg.twist.twist.linear.x


def _roll_pitch(q):
    roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
    return roll, pitch


def braking_speed(v_ahead, gap, min_gap, decel):
    """
    Maior velocidade da qual o trator ainda para antes de ``min_gap`` freando na rampa.

    Se os dois frearem a ``decel`` até parar, o de trás percorre ``v²/(2·decel)`` e o da frente
    ``v_ahead²/(2·decel)``; a condição ``v²/(2·decel) <= gap - min_gap + v_ahead²/(2·decel)`` dá
    ``v <= √(v_ahead² + 2·decel·(gap - min_gap))``. Com os dois na rampa, a condição se mantém
    enquanto o de trás segue esse teto. Em regime (perto do espaçamento alvo) o teto fica acima da
    lei P e não muda nada; ele só age quando o trator vem de longe, rápido demais para frear.
    """
    v_ahead = max(0.0, v_ahead)
    return math.sqrt(v_ahead * v_ahead + 2.0 * decel * max(0.0, gap - min_gap))


AIMS = ('lookahead', 'next_point', 'fix')


def command(path, me, ahead, hints, params, v_now, dt, ahead_age=0.0, offset=0.0):
    """
    Calcula o comando de um ciclo do seguidor.

    Args:
        path: O trilho (``SharedPath``), com pelo menos dois pontos; ignorado com a mira ``fix``.
        me: ``(x, y, rumo, v)`` deste veículo.
        ahead: ``(x, y, rumo, v)`` do veículo da frente.
        hints: ``{'me': s, 'ahead': s}`` das projeções anteriores; atualizado aqui.
        params: Dicionário com ``gap``, ``min_gap``, ``k_gap``, ``v_max``, ``accel``,
            ``lookahead_min``, ``lookahead_gain``, ``lookahead_max``, ``min_radius``,
            ``max_lead`` (quanto o comando pode passar da velocidade medida, em m/s), ``aim``
            (um de ``AIMS``) e ``reach`` (a tolerância da mira ``next_point``, em m).
        v_now: Velocidade comandada no ciclo anterior, em m/s.
        dt: Período do ciclo, em s.
        ahead_age: Idade, em s, da posição do veículo da frente; ela é avançada ao longo do
            trilho pela velocidade dele durante esse tempo.
        offset: Distância, em m, do eixo traseiro à frente até o ponto de referência ``me`` (a
            antena); entra no *pure pursuit* (``gnss.pure_pursuit_curvature``).

    Returns:
        ``(v, ômega, gap, lateral)``: velocidade e velocidade angular comandadas, o espaçamento
        (ao longo do trilho, ou em linha reta com ``fix``) e a distância deste veículo ao trilho
        (``nan`` com ``fix``).

    Raises:
        ValueError: Se ``aim`` não for um de ``AIMS``.
    """
    x, y, yaw, v_meas = me
    aim = params['aim']
    if aim not in AIMS:
        raise ValueError(f'aim: {aim!r} is not one of {AIMS}')
    if aim == 'fix':
        s, lateral = None, math.nan
        gap = math.dist((x, y), ahead[:2]) + ahead[3] * ahead_age
    else:
        s, lateral = path.project(x, y, hints.get('me'))
        s_ahead, _ = path.project(ahead[0], ahead[1], hints.get('ahead'))
        hints['me'], hints['ahead'] = s, s_ahead
        gap = s_ahead + ahead[3] * ahead_age - s
    target = gap_speed(ahead[3], gap, params['gap'], params['k_gap'], params['v_max'],
                       params['min_gap'])
    target = min(target, braking_speed(ahead[3], gap, params['min_gap'], params['accel']))
    ceiling = max(0.0, v_meas) + params['max_lead']
    v = 0.0 if target == 0.0 else min(ceiling, ramp(min(v_now, ceiling), target,
                                                    params['accel'], dt))
    if aim == 'fix':
        tx, ty = ahead[0], ahead[1]
    elif aim == 'next_point':
        tx, ty = path.next_point(s, params['reach'])
    else:
        tx, ty = path.point_at(s + lookahead(v, params['lookahead_min'],
                                             params['lookahead_gain'], params['lookahead_max']))
    kappa = clamp_curvature(pure_pursuit_curvature(x, y, yaw, tx, ty, offset),
                            params['min_radius'])
    return v, v * kappa, gap, lateral


class TrailFollower(Node):
    """Segue o trilho único e guarda a distância do veículo da frente."""

    DEFAULTS = {'gap': 10.0, 'min_gap': 5.0, 'k_gap': 0.4, 'v_max': 4.0, 'accel': 1.0,
                'lookahead_min': 4.0, 'lookahead_gain': 1.0, 'lookahead_max': 10.0,
                'min_radius': 3.2, 'max_lead': 1.0, 'aim': 'lookahead', 'reach': 0.5}

    def __init__(self):
        """Lê os parâmetros e liga os tópicos."""
        super().__init__('follower')
        ahead = self.declare_parameter('ahead', '').value
        trail = self.declare_parameter('trail', '').value
        self.params = {k: self.declare_parameter(k, v).value for k, v in self.DEFAULTS.items()}
        self.aim = self.params['aim']
        if self.aim not in AIMS:
            raise SystemExit(f'trail_follower: aim {self.aim!r} não é um de {AIMS}')
        if not ahead or (not trail and self.aim != 'fix'):
            raise SystemExit("trail_follower: os parâmetros 'ahead' e 'trail' são obrigatórios")
        self.stale_after = self.declare_parameter('stale_after', 1.0).value
        self.ahead_stale_after = self.declare_parameter('ahead_stale_after', 2.5).value
        self.local = LocalFrame(self.declare_parameter('datum_lat', -20.9494).value,
                                self.declare_parameter('datum_lon', -48.4794).value)
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.gnss_frame = self.declare_parameter('gnss_frame', 'gnss_link').value
        self.dt = 1.0 / self.declare_parameter('rate', 20.0).value
        self.path = None
        self.me = None
        self.me_t = self.imu_t = None
        self.attitude = (0.0, 0.0)
        self.lever = None
        self.fixes = FixHistory()
        self.hints = {}
        self.v = 0.0
        self.last_log = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.gap_pub = self.create_publisher(Float64, 'ftl/gap', 10)
        self.xte_pub = self.create_publisher(Float64, 'ftl/cross_track', 10)
        self.create_subscription(Odometry, 'ftl/state', self._on_me, 10)
        self.create_subscription(Imu, 'imu/data', self._on_imu, 50)
        self.create_subscription(NavSatFix, f"{ahead.rstrip('/')}/gnss/fix", self._on_ahead, 10)
        if self.aim != 'fix':
            self.create_subscription(Path, trail, self._on_trail, 10)
        self.create_timer(self.dt, self._tick)
        self.create_timer(0.5, self._lookup_lever)
        what = 'o último fix' if self.aim == 'fix' else f'o caminho {trail} ({self.aim})'
        self.get_logger().info(f'seguindo {what}, {self.params["gap"]:.1f} m atrás '
                               f'do GNSS de {ahead}')

    def _lookup_lever(self):
        if self.lever is not None:
            return
        try:
            tf = self.tf_buffer.lookup_transform(self.base_frame, self.gnss_frame, Time())
        except Exception:  # noqa: BLE001 — o TF ainda não chegou
            return
        t = tf.transform.translation
        self.lever = (t.x, t.y, t.z)
        self.get_logger().info(f'antena GNSS a ({t.x:.3f}, {t.y:.3f}, {t.z:.3f}) m da base')

    def _on_me(self, msg):
        self.me, self.me_t = _state(msg), self.get_clock().now()

    def _on_imu(self, msg):
        self.attitude, self.imu_t = _roll_pitch(msg.orientation), self.get_clock().now()

    def _on_ahead(self, msg):
        if not (math.isfinite(msg.latitude) and math.isfinite(msg.longitude)):
            return
        stamp = Time.from_msg(msg.header.stamp)
        if stamp.nanoseconds == 0:
            stamp = self.get_clock().now()
        self.fixes.add(stamp.nanoseconds * 1e-9, *fix_point(self.local, msg.latitude,
                                                            msg.longitude))

    def _on_trail(self, msg):
        path = SharedPath((p.pose.position.x, p.pose.position.y) for p in msg.poses)
        if len(path) >= 2:
            self.path = path

    def _fresh(self, t, now, limit):
        return t is not None and (now - t).nanoseconds * 1e-9 < limit

    def _ahead_age(self, now):
        return None if self.fixes.last is None else self.fixes.age(now.nanoseconds * 1e-9)

    def _tick(self):
        now = self.get_clock().now()
        age = self._ahead_age(now)
        ready = ((self.path is not None or self.aim == 'fix') and self.lever is not None
                 and self._fresh(self.me_t, now, self.stale_after)
                 and self._fresh(self.imu_t, now, self.stale_after)
                 and age is not None and age < self.ahead_stale_after
                 and all(math.isfinite(v) for v in self.me[:3]))
        if not ready:
            if self.v != 0.0 or self.me is not None:
                self.v = 0.0
                self.cmd.publish(Twist())
            return
        x, y, yaw, speed = self.me
        me = (*antenna_point(x, y, *self.attitude, yaw, self.lever), yaw, speed)
        _, ax, ay = self.fixes.last
        ahead = (ax, ay, 0.0, self.fixes.speed)
        self.v, omega, gap, lateral = command(self.path, me, ahead, self.hints, self.params,
                                              self.v, self.dt, ahead_age=max(0.0, age),
                                              offset=self.lever[0])
        out = Twist()
        out.linear.x, out.angular.z = self.v, omega
        self.cmd.publish(out)
        self.gap_pub.publish(Float64(data=gap))
        if math.isfinite(lateral):
            self.xte_pub.publish(Float64(data=lateral))
        if self.last_log is None or (now - self.last_log).nanoseconds > 5e9:
            self.last_log = now
            self.get_logger().info(f'espaçamento {gap:5.1f} m  v {self.v:4.2f} m/s  '
                                   f'fora do caminho {lateral:+.2f} m')


def main():
    """Roda o nó."""
    rclpy.init()
    node = TrailFollower()
    try:
        # O executor padrão refaz o conjunto de espera a cada acordada; com tempo
        # simulado o nó acordaria a cada /clock.
        rclpy.spin(node, executor=EventsExecutor())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
