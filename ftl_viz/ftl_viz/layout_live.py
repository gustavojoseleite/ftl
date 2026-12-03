r"""
Mostra o layout do vídeo numa janela, ao vivo, ao lado do Gazebo.

    ros2 run ftl_viz layout_live --ros-args -p follower:=trail -p world:=citrus_farm_90 \\
        -p use_sim_time:=true

Assina, de cada veículo, a pose real (``/ground_truth/<v>/pose``) e a estimada
(``/<v>/ftl/state``) e, no E1, o trilho (``/<tractor_1>/ftl/trail``); monta a
``live.LiveScene`` e, a ``rate`` Hz de relógio, redesenha com o ``layout.Renderer`` o mesmo
quadro do ``layout_video``: vista de cima, desvio lateral ao longo da rota (C1 e C2) e a tabela
do erro decomposto, no último instante simulado recebido.

Parâmetros: ``leader`` (``pickup``), ``followers`` (4), ``follower`` (``trail`` ou
``pure_pursuit``), ``world`` (``citrus_farm_90``), ``target`` (``tractor_3``), ``rate`` (2 Hz),
``width`` e ``height`` (1376 × 1080 pixels) e ``show`` (true; false não abre janela, para os
testes). O desenho custa CPU e deixa a simulação mais lenta: é para assistir, nunca numa campanha.
"""

import time

from ftl_viz import layers, layout, live
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node


def _stamp(header, fallback):
    stamp = header.stamp
    return stamp.sec + stamp.nanosec * 1e-9 if (stamp.sec or stamp.nanosec) else fallback


class LayoutLive(Node):
    """Junta as mensagens na cena e desenha a janela."""

    def __init__(self, **kwargs):
        """Lê os parâmetros, liga os tópicos e, com ``show``, abre a janela."""
        super().__init__('layout_live', **kwargs)

        def param(name, default):
            return self.declare_parameter(name, default).value

        leader, followers = param('leader', 'pickup'), param('followers', 4)
        follower = param('follower', 'trail')
        world = param('world', 'citrus_farm_90')
        target = param('target', 'tractor_3')
        self.rate = float(param('rate', 2.0))
        self.size = (int(param('width', 1376)), int(param('height', 1080)))
        show = bool(param('show', True))

        from ftl_route_driver.routes import route
        names = layers.vehicles(leader, followers)
        self.scene = live.LiveScene(route(world), names, follower, target)
        for v in names:
            self.create_subscription(PoseStamped, f'/ground_truth/{v}/pose',
                                     lambda m, v=v: self._on_truth(v, m), 10)
            self.create_subscription(Odometry, f'/{v}/ftl/state',
                                     lambda m, v=v: self._on_state(v, m), 10)
        if follower == 'trail':
            self.create_subscription(Path, f'/{names[1]}/ftl/trail', self._on_trail, 10)
        self.window = self.renderer = None
        if show:
            import matplotlib
            matplotlib.use('QtAgg')
            import matplotlib.pyplot as plt
            figure = plt.figure(figsize=(self.size[0] / 100, self.size[1] / 100), dpi=100,
                                facecolor='white')
            figure.canvas.manager.set_window_title('ftl_viz: layout ao vivo')
            self.window = plt
            self.renderer = layout.Renderer(self.scene, figure=figure)
            plt.show(block=False)
        self.get_logger().info(f'layout ao vivo de {len(names)} veículos, follower {follower}')

    def _time(self, header):
        return _stamp(header, self.get_clock().now().nanoseconds * 1e-9)

    def _on_truth(self, vehicle, msg):
        p, q = msg.pose.position, msg.pose.orientation
        self.scene.add_truth(vehicle, self._time(msg.header), p.x, p.y,
                             layers.yaw(q.x, q.y, q.z, q.w))

    def _on_state(self, vehicle, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.scene.add_estimate(vehicle, self._time(msg.header), p.x, p.y,
                                layers.yaw(q.x, q.y, q.z, q.w))

    def _on_trail(self, msg):
        self.scene.set_trail([(p.pose.position.x, p.pose.position.y) for p in msg.poses])

    def tick(self):
        """Refaz os dados da cena com o que chegou."""
        self.scene.update()

    def draw(self):
        """Desenha o quadro do último instante; devolve a imagem, ou ``None`` sem dados."""
        if self.scene.now <= 0.0:
            return None
        if self.renderer is None:
            self.renderer = layout.Renderer(self.scene, *self.size)
        frame = self.renderer.frame(self.scene.now)
        if self.window is not None:
            self.renderer.canvas.flush_events()
        return frame

    def closed(self):
        """Diz se a janela foi fechada."""
        return self.window is not None and not self.window.fignum_exists(
            self.renderer.figure.number)


def main():
    """Roda o nó: recebe as mensagens e redesenha a ``rate`` Hz até a janela fechar."""
    rclpy.init()
    node = LayoutLive()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    period = 1.0 / max(node.rate, 0.1)
    try:
        next_draw = time.monotonic()
        while rclpy.ok() and not node.closed():
            executor.spin_once(timeout_sec=0.01)
            if node.window is not None:
                node.renderer.canvas.flush_events()  # a janela responde entre os quadros
            if time.monotonic() >= next_draw:
                node.tick()
                node.draw()
                next_draw = time.monotonic() + period
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
