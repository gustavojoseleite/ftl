"""
Mostra o layout ao vivo no RViz: vista de cima, desvio de cada trator e tabela, numa janela só.

    ros2 run ftl_viz layout_rviz --ros-args -p world:=citrus_farm_90 -p use_sim_time:=true
    rviz2 -d $(ros2 pkg prefix ftl_viz)/share/ftl_viz/config/layout.rviz

Assina só a pose real de cada veículo (``/ground_truth/<v>/pose``) e monta a ``live.LiveScene``
(o caminho da pickup e o desvio de cada trator em relação a ele). A ``rate`` Hz de relógio de
parede publica no ``/tf`` o quadro ``ftl_layout`` (filho de ``frame``), no centro do comboio e
girado na corda do último trator à pickup, e em ``/ftl_viz/layout`` (``MarkerArray``) os
marcadores do ``rviz_layout``. O RViz desenha na placa de vídeo, então o nó fica leve: sem
figura para redesenhar. A cada ``refresh`` s as linhas são publicadas inteiras de novo, para um
RViz aberto depois ver o que já passou.

Parâmetros: ``leader`` (``pickup``), ``followers`` (4), ``world`` (``citrus_farm_90``),
``frame`` (``world``), ``rate`` (10 Hz), ``refresh`` (5 s) e ``every`` (0,05 s simulados entre
duas poses usadas de cada veículo).
"""

import math
import struct

from ftl_viz import layers, live, rviz_layout
from geometry_msgs.msg import PoseStamped, TransformStamped
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import MarkerArray


def _stamp(header, clock):
    stamp = header.stamp
    if stamp.sec or stamp.nanosec:
        return stamp.sec + stamp.nanosec * 1e-9
    return clock.now().nanoseconds * 1e-9  # só sem carimbo: consultar o relógio custa


def _raw_stamp(data):
    """O carimbo de um ``PoseStamped`` serializado (CDR), em s, sem decodificar o resto."""
    if len(data) < 12 or data[1] != 1:  # só little-endian; senão decodifica tudo
        return None
    sec, nanosec = struct.unpack_from('<iI', data, 4)
    return sec + nanosec * 1e-9 if (sec or nanosec) else None


class LayoutRviz(Node):
    """Junta as poses na cena e publica os marcadores e o quadro do comboio."""

    def __init__(self, **kwargs):
        """Lê os parâmetros e liga os tópicos e o timer."""
        super().__init__('layout_rviz', **kwargs)

        def param(name, default):
            return self.declare_parameter(name, default).value

        leader, followers = param('leader', 'pickup'), param('followers', 4)
        world = param('world', 'citrus_farm_90')
        self.frame = param('frame', 'world')
        rate = float(param('rate', 10.0))
        self.refresh = float(param('refresh', 5.0))

        from ftl_route_driver.routes import route
        names = layers.vehicles(leader, followers)
        self.scene = live.LiveScene(route(world), names)
        self.layout = rviz_layout.LayoutMarkers(self.scene, self.frame)
        self.heading = None
        self.last_full = None
        self.every = float(param('every', 0.05))
        self.taken = {}
        # As poses chegam a ~230 Hz por veículo: recebe os bytes e só decodifica uma a cada
        # ``every`` s simulados, que é o que pesa no Python.
        for v in names:
            self.create_subscription(PoseStamped, f'/ground_truth/{v}/pose',
                                     lambda m, v=v: self._on_raw(v, m), 10, raw=True)
        self.markers = self.create_publisher(MarkerArray, '/ftl_viz/layout', 10)
        self.tf = TransformBroadcaster(self)
        self.wall = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0 / max(rate, 0.1), self.tick, clock=self.wall)
        self.get_logger().info(f'layout no RViz de {len(names)} veículos')

    def _on_raw(self, vehicle, data):
        t = _raw_stamp(data)
        if t is not None and t - self.taken.get(vehicle, -1e9) < self.every:
            return
        self._on_truth(vehicle, deserialize_message(data, PoseStamped))

    def _on_truth(self, vehicle, msg):
        p, q = msg.pose.position, msg.pose.orientation
        heading = layers.yaw(q.x, q.y, q.z, q.w)
        t = _stamp(msg.header, self.get_clock())
        self.taken[vehicle] = t
        self.scene.add_truth(vehicle, t, p.x, p.y, heading)
        self.layout.add_pose(vehicle, p.x, p.y, heading)

    def tick(self):
        """Publica o quadro do comboio e os marcadores do último instante recebido."""
        pose = rviz_layout.frame_pose(self.layout.positions(), self.scene.names, self.heading)
        if pose is None or self.scene.now <= 0.0:
            return
        x, y, self.heading = pose
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = self.frame, rviz_layout.FRAME
        t.transform.translation.x, t.transform.translation.y = float(x), float(y)
        t.transform.rotation.z = math.sin(self.heading / 2.0)
        t.transform.rotation.w = math.cos(self.heading / 2.0)
        self.tf.sendTransform(t)
        now = self.wall.now().nanoseconds * 1e-9
        full = self.last_full is None or now - self.last_full >= self.refresh
        if full:
            self.last_full = now
        out = MarkerArray()
        out.markers = self.layout.build(self.scene.now, full)
        self.markers.publish(out)


def main():
    """Roda o nó."""
    rclpy.init()
    node = LayoutRviz()
    # O EventsExecutor (em C++) gasta bem menos por mensagem que o executor padrão do rclpy;
    # com ~1000 poses por segundo, é a maior parte da CPU do nó.
    from rclpy.experimental import EventsExecutor
    executor = EventsExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
