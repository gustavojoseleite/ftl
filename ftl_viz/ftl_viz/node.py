"""
Publica o comboio para o RViz: a trajetória que o líder envia e a executada por cada veículo.

    ros2 run ftl_viz convoy_viz --ros-args -p follower:=trail -p world:=citrus_farm_90

Assina, de cada veículo, a pose real (``/ground_truth/<v>/pose``) e a estimada
(``/<v>/ftl/state``) e, no E1, o trilho (``/<tractor_1>/ftl/trail``); publica em
``/ftl_viz/markers`` (``MarkerArray``), uma camada por ``ns``:

- ``sent/<líder>``: a trajetória que o líder envia (a estimada dele), preta e tracejada;
- ``real/<v>``: a trajetória executada de cada veículo, na cor da caixinha dele;
- ``vehicles``: uma caixinha do tamanho de cada veículo, sobre o corpo, com o nome;
- ``distance``: um painel ao lado do ``target`` (``panel_x``, ``panel_y``), com a legenda e o erro
  decomposto de cada trator, no instante e em RMS desde o início: ``ideal>receb`` (da recebida à
  rota ideal), ``receb>exec`` (da executada à recebida) e ``ideal>exec`` (da executada à rota);
  enquanto o trator ainda está atrás do começo da recebida (na partida), os dois primeiros ficam
  em branco e não entram no RMS (``layers.before_start``);
- ``route``: a rota ideal, só com ``route:=true``;
- ``estimate/<v>``: a trajetória estimada, só com ``estimate:=true``.

Todo ponto é a antena GNSS projetada no chão, como no ``ftl_analysis``: a pose da base andada
para a frente ``layers.ANTENNA``. A recebida de cada trator (E1: o trilho; B0: a estimada do
veículo da frente) é um caminho da base, então é levada à antena do trator pelo
``layers.shift_forward``. Publica também no ``/tf`` a pose real da base de cada veículo
(``frame`` → ``<v>``), para a câmera do RViz seguir um deles.

As linhas só são publicadas de novo no pedaço que mudou, a ``rate`` Hz de relógio de parede; a
cada ``refresh`` s tudo é publicado de novo, para um RViz aberto depois ver o que já passou.

Parâmetros: ``leader`` (``pickup``), ``followers`` (4), ``follower`` (``trail`` ou
``pure_pursuit``), ``world`` (``citrus_farm_90``), ``route`` (false), ``frame`` (``world``),
``step`` (0,15 m), ``rate`` (10 Hz), ``refresh`` (5 s), ``estimate`` (false), ``target``
(``tractor_3``), ``panel_x`` e ``panel_y`` (posição do painel em relação ao ``target``, em m).
"""

from ftl_viz import layers
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import MarkerArray

DASH = 0.5  # traço e vão da trajetória enviada, em m
WINDOW = 400  # pontos finais da recebida em que se busca o mais próximo (~60 m)
# Altura e largura de cada camada, em m; as de cima não somem sob as de baixo.
Z = {'route': 0.02, 'real': 0.10, 'estimate': 0.14, 'sent': 0.20}
WIDTH = {'route': 0.4, 'real': 0.12, 'estimate': 0.05, 'sent': 0.15}


class ConvoyViz(Node):
    """Guarda as trajetórias e publica os marcadores e o ``/tf``."""

    def __init__(self, **kwargs):
        """Lê os parâmetros e liga os tópicos."""
        super().__init__('convoy_viz', **kwargs)

        def param(name, default):
            return self.declare_parameter(name, default).value

        leader, followers = param('leader', 'pickup'), param('followers', 4)
        self.follower = param('follower', 'trail')
        self.world = param('world', 'citrus_farm_90')
        self.show_route = param('route', False)
        self.frame = param('frame', 'world')
        step = param('step', 0.15)
        rate = param('rate', 10.0)
        self.refresh = param('refresh', 5.0)
        self.estimate = param('estimate', False)
        self.target = param('target', 'tractor_3')
        self.panel = (float(param('panel_x', 0.0)), float(param('panel_y', 13.0)))

        self.names = layers.vehicles(leader, followers)
        self.leader = leader
        self.sources = layers.received_sources(leader, followers, self.follower)
        self.real = {v: layers.Polyline(step) for v in self.names}  # na antena
        self.est = {v: layers.Polyline(step) for v in self.names}  # na base
        self.est_antenna = {v: layers.Polyline(step) for v in self.names}
        self.rms = {v: [layers.Rms() for _ in range(3)] for v in self.names[1:]}
        self.counted = {}  # trator -> pontos da linha real já usados no RMS
        self.pose = {}
        self.trail = []
        self.sent = {}  # (ns) -> número de pontos já publicados
        self.route = self.route_points = None
        self.last_full = None

        for v in self.names:
            self.create_subscription(PoseStamped, f'/ground_truth/{v}/pose',
                                     lambda m, v=v: self._on_truth(v, m), 10)
            self.create_subscription(Odometry, f'/{v}/ftl/state',
                                     lambda m, v=v: self._on_state(v, m), 10)
        if self.follower == 'trail':
            self.create_subscription(Path, self.sources[self.names[1]][1], self._on_trail, 10)
        self.markers = self.create_publisher(MarkerArray, '/ftl_viz/markers', 10)
        self.tf = TransformBroadcaster(self)
        self.wall = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0 / rate, self._tick, clock=self.wall)
        self.get_logger().info(f'drawing {len(self.names)} vehicles, follower {self.follower}')

    def _on_truth(self, vehicle, msg):
        p, q = msg.pose.position, msg.pose.orientation
        heading = layers.yaw(q.x, q.y, q.z, q.w)
        self.pose[vehicle] = (p.x, p.y, heading, msg.header.stamp)
        self.real[vehicle].add(*layers.antenna(vehicle, p.x, p.y, heading))

    def _on_state(self, vehicle, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.est[vehicle].add(p.x, p.y)
        self.est_antenna[vehicle].add(
            *layers.antenna(vehicle, p.x, p.y, layers.yaw(q.x, q.y, q.z, q.w)))

    def _on_trail(self, msg):
        self.trail = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def _load_route(self):
        if self.route is not None:
            return
        try:
            from ftl_route_driver.routes import route
            self.route = route(self.world)
        except Exception as error:  # sem rota: o painel fica sem as colunas da ideal
            self.get_logger().warn(f'no route for {self.world}: {error}')
            self.route = False
            return
        self.route_points = [self.route.at(float(s))[:2]
                             for s in range(0, int(self.route.length) + 1)]

    def _lines(self, out, full):
        """As linhas que cresceram (ou todas, com ``full``)."""
        groups = [(f'real/{v}', self.real[v], layers.color_of(v), WIDTH['real'], Z['real'], 1.0,
                   False) for v in self.names]
        groups.append((f'sent/{self.leader}', self.est_antenna[self.leader], layers.SENT,
                       WIDTH['sent'], Z['sent'], 0.9, True))
        if self.estimate:
            groups += [(f'estimate/{v}', self.est_antenna[v], layers.color_of(v),
                        WIDTH['estimate'], Z['estimate'], 0.5, False) for v in self.names]
        for ns, line, color, width, z, alpha, dashed in groups:
            count = len(line.points)
            before = self.sent.get(ns)
            if count < 2 or (before == count and not full):
                continue
            chunks = line.chunks()
            # O pedaço que tinha o último ponto já publicado é o primeiro que mudou.
            first = 0 if full or before is None else min(
                len(chunks) - 1, max(0, (before - 1) // (line.chunk - 1)))
            for k in range(first, len(chunks)):
                if dashed:
                    out.markers.append(layers.dash_marker(ns, k, layers.dashes(chunks[k], DASH),
                                                          color, width, self.frame, z, alpha))
                else:
                    out.markers.append(layers.line_marker(ns, k, chunks[k], color, width,
                                                          self.frame, z, alpha))
            self.sent[ns] = count

    def _received(self, tractor):
        """Dá a recebida do trator (os últimos ``WINDOW`` pontos), levada à antena dele."""
        if self.follower == 'trail':
            base = self.trail[-WINDOW:]
        else:
            base = self.est[self.sources[tractor][1].split('/')[1]].points[-WINDOW:]
        return layers.shift_forward(base, layers.ANTENNA[layers.kind(tractor)])

    def _ideal(self, x, y):
        return abs(self.route.project(x, y)[1]) if self.route else None

    def _errors(self, tractor):
        """``(ideal>receb, receb>exec, ideal>exec)`` do trator agora; ``None`` sem dados."""
        line = self.real[tractor].points
        if not line:
            return None, None, None
        x, y = line[-1]
        received = self._received(tractor)
        found = layers.nearest(received, x, y)
        if found is None or layers.before_start(received, x, y):
            # Na partida o trator ainda está atrás da recebida: não é erro de seguimento.
            return None, None, self._ideal(x, y)
        return self._ideal(*found[1]), found[0], self._ideal(x, y)

    def _distance(self, out):
        """O painel com o erro decomposto de cada trator, preso ao ``target``."""
        rows = []
        for tractor in self.names[1:]:
            now = self._errors(tractor)
            count = len(self.real[tractor].points)
            if count > self.counted.get(tractor, 0):  # só quando o trator andou
                self.counted[tractor] = count
                for rms, value in zip(self.rms[tractor], now):
                    rms.add(value)
            rows.append((tractor, now, tuple(r.value() for r in self.rms[tractor])))
        pose = self.pose.get(self.target)
        if pose is None:
            return
        x, y = pose[:2]
        out.markers.append(layers.text_marker('distance', 0, layers.panel_text(rows),
                                              x + self.panel[0], y + self.panel[1], self.frame,
                                              z=7.0, size=0.6))

    def _vehicles(self, out):
        transforms = []
        now = self.get_clock().now().to_msg()
        for k, v in enumerate(self.names):
            if v not in self.pose:
                continue
            x, y, heading, stamp = self.pose[v]
            box = layers.box_marker('vehicles', 2 * k, v, x, y, heading, self.frame)
            out.markers.append(box)
            out.markers.append(layers.text_marker('vehicles', 2 * k + 1, v, box.pose.position.x,
                                                  box.pose.position.y, self.frame, z=4.0,
                                                  size=1.2))
            t = TransformStamped()
            t.header.stamp = stamp if (stamp.sec or stamp.nanosec) else now
            t.header.frame_id, t.child_frame_id = self.frame, v
            t.transform.translation.x, t.transform.translation.y = x, y
            t.transform.rotation.z, t.transform.rotation.w = (box.pose.orientation.z,
                                                              box.pose.orientation.w)
            transforms.append(t)
        if transforms:
            self.tf.sendTransform(transforms)

    def _tick(self):
        self._load_route()
        now = self.wall.now().nanoseconds * 1e-9
        full = self.last_full is None or now - self.last_full >= self.refresh
        out = MarkerArray()
        if full:
            self.last_full = now
            if self.show_route and self.route_points:
                out.markers.append(layers.line_marker('route', 0, self.route_points,
                                                      layers.ROUTE, WIDTH['route'], self.frame,
                                                      Z['route']))
        self._lines(out, full)
        self._vehicles(out)
        self._distance(out)
        if out.markers:
            self.markers.publish(out)


def main():
    """Roda o nó."""
    rclpy.init()
    node = ConvoyViz()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
