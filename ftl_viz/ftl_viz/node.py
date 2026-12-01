"""
Publica o comboio para o RViz: rota ideal, trajetória recebida e trajetória real de cada veículo.

    ros2 run ftl_viz convoy_viz --ros-args -p follower:=trail -p world:=citrus_farm_90

Assina, de cada veículo, a pose real (``/ground_truth/<v>/pose``) e a estimada
(``/<v>/ftl/state``) e, no E1, o trilho (``/<tractor_1>/ftl/trail``); publica em
``/ftl_viz/markers`` (``MarkerArray``), uma camada por ``ns``:

- ``route``: a rota ideal do mundo;
- ``real/<v>``: a trajetória real de cada veículo;
- ``received/trail`` (E1) ou ``received/<trator>`` (B0): a trajetória recebida, tracejada. No E1 é
  o trilho único; na B0, a estimativa do veículo da frente, que é a entrada do ``follower``;
- ``estimate/<v>``: a trajetória estimada, com ``estimate:=true``;
- ``vehicles``: um bloco e o nome de cada veículo na pose real;
- ``distance``: para o ``target``, a distância real × recebida e a recebida × ideal.

Publica também no ``/tf`` a pose real de cada veículo (``frame`` → ``<v>``), para a câmera do RViz
seguir um deles. Todas as poses (real e estimada) estão nas mesmas coordenadas do mundo, então são
desenhadas no mesmo ``frame`` sem transformação. O ponto desenhado é a base do veículo.

As linhas só são publicadas de novo no pedaço que mudou, a ``rate`` Hz de relógio de parede; a
cada ``refresh`` s tudo é publicado de novo, para um RViz aberto depois ver o que já passou.

Parâmetros: ``leader`` (``pickup``), ``followers`` (4), ``follower`` (``trail`` ou
``pure_pursuit``), ``world`` (``citrus_farm_90``), ``route`` (true), ``frame`` (``world``),
``step`` (0,15 m), ``rate`` (10 Hz), ``refresh`` (5 s), ``estimate`` (false), ``target``
(``tractor_3``).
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

TRAIL = '#e8743b'  # o trilho único do E1, que é de todos os tratores
DASH = 0.5  # traço e vão da trajetória recebida, em m
# Altura de cada camada, em m, para as de cima não sumirem sob as de baixo.
Z = {'route': 0.02, 'real': 0.10, 'estimate': 0.14, 'received': 0.20}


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
        self.show_route = param('route', True)
        self.frame = param('frame', 'world')
        step = param('step', 0.15)
        rate = param('rate', 10.0)
        self.refresh = param('refresh', 5.0)
        self.estimate = param('estimate', False)
        self.target = param('target', 'tractor_3')

        self.names = layers.vehicles(leader, followers)
        self.sources = layers.received_sources(leader, followers, self.follower)
        self.real = {v: layers.Polyline(step) for v in self.names}
        self.est = {v: layers.Polyline(step) for v in self.names}
        self.pose = {}
        self.trail, self.trail_new = [], False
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
        self.pose[vehicle] = (p.x, p.y, layers.yaw(q.x, q.y, q.z, q.w), msg.header.stamp)
        self.real[vehicle].add(p.x, p.y)

    def _on_state(self, vehicle, msg):
        p = msg.pose.pose.position
        self.est[vehicle].add(p.x, p.y)

    def _on_trail(self, msg):
        self.trail = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.trail_new = True

    def _load_route(self):
        if self.route is not None or not self.show_route:
            return
        from ftl_route_driver.routes import route
        self.route = route(self.world)
        self.route_points = [self.route.at(float(s))[:2]
                             for s in range(0, int(self.route.length) + 1)]

    def _lines(self, out, full):
        """As linhas que cresceram (ou todas, com ``full``)."""
        groups = [(f'real/{v}', self.real[v], layers.color_of(v), 0.25, Z['real'], 1.0, False)
                  for v in self.names]
        if self.estimate:
            groups += [(f'estimate/{v}', self.est[v], layers.color_of(v), 0.10, Z['estimate'],
                        0.5, False) for v in self.names]
        if self.follower == 'pure_pursuit':
            groups += [(f'received/{t}', self.est[ahead], layers.color_of(t), 0.35,
                        Z['received'], 0.9, True)
                       for ahead, t in zip(self.names, self.names[1:])]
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

    def _received_line(self, tractor):
        if self.follower == 'trail':
            return self.trail
        return self.est[self.sources[tractor][1].split('/')[1]].points

    def _distance(self, out):
        pose = self.pose.get(self.target)
        if pose is None:
            return
        x, y = pose[:2]
        found = layers.nearest(self._received_line(self.target), x, y)
        real_received = received_ideal = None
        if found is not None:
            real_received = found[0]
            if self.route is not None:
                received_ideal = abs(self.route.project(*found[1])[1])
        text = layers.distance_text(self.target, real_received, received_ideal)
        out.markers.append(layers.text_marker('distance', 0, text, x + 4.0, y, self.frame,
                                              z=7.0, size=1.4))

    def _vehicles(self, out):
        transforms = []
        now = self.get_clock().now().to_msg()
        for k, v in enumerate(self.names):
            if v not in self.pose:
                continue
            x, y, heading, stamp = self.pose[v]
            out.markers.append(layers.box_marker('vehicles', 2 * k, v, x, y, heading,
                                                 self.frame))
            out.markers.append(layers.text_marker('vehicles', 2 * k + 1, v, x, y, self.frame,
                                                  z=4.0, size=1.2))
            t = TransformStamped()
            t.header.stamp = stamp if (stamp.sec or stamp.nanosec) else now
            t.header.frame_id, t.child_frame_id = self.frame, v
            t.transform.translation.x, t.transform.translation.y = x, y
            q = out.markers[-2].pose.orientation
            t.transform.rotation.z, t.transform.rotation.w = q.z, q.w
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
            if self.route_points:
                out.markers.append(layers.line_marker('route', 0, self.route_points,
                                                      layers.ROUTE, 0.6, self.frame,
                                                      Z['route']))
        self._lines(out, full)
        if self.follower == 'trail' and len(self.trail) > 1 and (self.trail_new or full):
            out.markers.append(layers.dash_marker('received/trail', 0,
                                                  layers.dashes(self.trail, DASH), TRAIL, 0.35,
                                                  self.frame, Z['received'], 0.9))
            self.trail_new = False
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
