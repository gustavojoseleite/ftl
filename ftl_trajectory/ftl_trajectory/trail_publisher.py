"""
Monta o caminho do comboio a partir do GNSS cru de um veículo e o publica.

    ros2 run ftl_trajectory trail_publisher --ros-args -r __ns:=/tractor_1 -p source:=/pickup

Lê o ``gnss/fix`` do veículo ``source`` (``sensor_msgs/NavSatFix``), converte cada fix para metros
no ``ftl_map`` (``gnss.fix_point``, o mesmo ``datum`` do ``gnss_odometry``), na antena, e publica
``ftl/trail`` (``nav_msgs/Path``) a ``rate`` Hz. Nada é estimado: o caminho é o que o GNSS do
veículo mediu.

- **m0, ``smooth: false``.** Roda em cada trator, com ``source`` = o veículo da frente: o caminho
  são os fixes crus (``gnss.RawTrail``), menos os que ficam a menos de ``min_spacing`` (0,3 m) do
  último, para o ruído de um veículo parado não virar caminho.
- **m1, ``smooth: true``.** Roda só no primeiro trator, com ``source`` = o líder: os fixes passam
  pela amostragem adaptativa (``AdaptiveSampler``) e pelo CCMA (``Ccma``), uma vez só (D9), e
  todos os tratores seguem esse caminho. O rumo da amostragem é o da corda entre fixes a
  ``min_chord`` (0,5 m) ou mais um do outro (``gnss.ChordHeading``); parado, o ruído do fix não
  dá rumo. Enquanto o líder não andou ``min_chord`` desde o primeiro fix (parado na partida, ou
  depois de o caminho recomeçar), nenhum fix entra: o caminho começa com o líder já em movimento,
  e o primeiro trecho, que os tratores atrás dele prolongam para se medir, aponta para onde ele
  foi, não para onde o ruído do GNSS parado apontou. O trilho publicado são os pontos corrigidos
  finais seguidos dos pontos amostrados que ainda não têm correção final; os finais nunca mudam.

No m1, um salto maior que ``max_jump`` (10 m) entre dois fixes recomeça o caminho, e um fix mais
de ``max_back`` (0,5 m) atrás do último aceito, no rumo que o líder vinha tendo, fica de fora: o
líder não anda de ré. Enquanto o rumo não é conhecido, nenhum fix é tido como recuo.

Parâmetros: ``source`` (namespace do veículo, obrigatório), ``smooth`` (``true``),
``min_spacing`` (0,3 m), ``min_chord`` (0,5 m), ``datum_lat`` e ``datum_lon``, ``map_frame``
(``ftl_map``), ``d_base`` (1,0 m), ``d_min`` (0,25 m), ``dpsi_max_deg`` (3,0°), ``w_ma``
(5 pontos), ``w_cc`` (3 pontos), ``max_jump`` (10 m), ``max_back`` (0,5 m) e ``rate`` (5 Hz).
"""

import math

from ftl_follower_pure_pursuit.geo import LocalFrame
from ftl_trajectory.ccma import Ccma
from ftl_trajectory.gnss import ChordHeading, fix_point, RawTrail
from ftl_trajectory.sampling import AdaptiveSampler, behind
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix


class TrailPublisher(Node):
    """Monta o caminho com o GNSS de um veículo e o publica."""

    def __init__(self):
        """Lê os parâmetros e liga os tópicos."""
        super().__init__('trail_publisher')

        def param(name, default):
            return self.declare_parameter(name, default).value

        source = param('source', '')
        if not source:
            raise SystemExit("trail_publisher: o parâmetro 'source' é obrigatório")
        self.smooth = param('smooth', True)
        self.min_spacing = param('min_spacing', 0.3)
        self.local = LocalFrame(param('datum_lat', -20.9494), param('datum_lon', -48.4794))
        self.frame = param('map_frame', 'ftl_map')
        sampling = (param('d_base', 1.0), param('d_min', 0.25),
                    math.radians(param('dpsi_max_deg', 3.0)))
        windows = (param('w_ma', 5), param('w_cc', 3))
        self.make_sampler = lambda: AdaptiveSampler(*sampling)  # noqa: E731
        self.make_filter = lambda: Ccma(*windows)  # noqa: E731
        self.sampler, self.filter = self.make_sampler(), self.make_filter()
        self.raw = RawTrail(self.min_spacing)
        self.max_jump = param('max_jump', 10.0)
        self.max_back = param('max_back', 0.5)
        self.last = self.anchor = None
        self.heading = ChordHeading(param('min_chord', 0.5))
        self.publisher = self.create_publisher(Path, 'ftl/trail', 10)
        self.create_subscription(NavSatFix, f"{source.rstrip('/')}/gnss/fix", self._on_fix, 10)
        self.create_timer(1.0 / param('rate', 5.0), self._publish)
        mode = 'amostrado e suavizado' if self.smooth else 'cru'
        self.get_logger().info(f'caminho {mode} a partir do GNSS de {source}')

    def _on_fix(self, msg):
        if not (math.isfinite(msg.latitude) and math.isfinite(msg.longitude)):
            return
        here = fix_point(self.local, msg.latitude, msg.longitude)
        if not self.smooth:
            self.raw.offer(*here)
            return
        if self.last is not None and math.dist(self.last, here) > self.max_jump:
            self.get_logger().warn(f'o GNSS saltou {math.dist(self.last, here):.1f} m; '
                                   'o caminho recomeça')
            self.sampler, self.filter = self.make_sampler(), self.make_filter()
            self.anchor = None
            self.heading = ChordHeading(self.heading.min_chord)
        # O recuo é medido no rumo que o líder vinha tendo, antes deste fix; sem rumo conhecido
        # (parado na partida), não há como dizer o que é recuo.
        yaw = self.heading.yaw
        if (self.anchor is not None and yaw is not None
                and behind(self.anchor, *here, yaw, self.max_back)):
            self.get_logger().warn('fix atrás do último aceito; ficou fora do caminho',
                                   throttle_duration_sec=5.0)
            return
        self.last = self.anchor = here
        yaw = self.heading.update(*here)
        if yaw is None:  # ainda parado: o fix só oscila no lugar
            return
        if self.sampler.offer(*here, yaw):
            self.filter.add(*here)

    def _points(self):
        if not self.smooth:
            return self.raw.points
        self.filter.update()
        return self.filter.smoothed + self.filter.pending()

    def _publish(self):
        points = self._points()
        if not points:
            return
        out = Path()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.frame
        for x, y in points:
            pose = PoseStamped()
            pose.header = out.header
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.w = 1.0
            out.poses.append(pose)
        self.publisher.publish(out)


def main():
    """Roda o nó."""
    rclpy.init()
    node = TrailPublisher()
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
