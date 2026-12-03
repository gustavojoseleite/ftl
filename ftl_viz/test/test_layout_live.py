"""O nó ``layout_live`` sem janela recebe as mensagens e monta a cena (viz-layout-live, R3)."""

import time

from ftl_viz.layout_live import LayoutLive
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter

VEHICLES = ['pickup', 'tractor_1', 'tractor_2']


def test_node_builds_the_scene_without_a_window():
    rclpy.init()
    try:
        node = LayoutLive(parameter_overrides=[
            Parameter('leader', value='pickup'), Parameter('followers', value=2),
            Parameter('follower', value='pure_pursuit'),
            Parameter('world', value='citrus_farm_90'), Parameter('show', value=False),
            Parameter('rate', value=10.0)])
        assert node.renderer is None or node.window is None
        feeder = rclpy.create_node('feeder')
        truth = {v: feeder.create_publisher(PoseStamped, f'/ground_truth/{v}/pose', 10)
                 for v in VEHICLES}
        state = {v: feeder.create_publisher(Odometry, f'/{v}/ftl/state', 10) for v in VEHICLES}
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(feeder)
        end, k = time.monotonic() + 3.0, 0
        while time.monotonic() < end:
            k += 1
            for i, v in enumerate(VEHICLES):
                p = PoseStamped()
                p.header.stamp.sec, p.header.stamp.nanosec = k // 10, (k % 10) * 100_000_000
                p.pose.position.x, p.pose.position.y = -205.0, -30.0 + 0.5 * k - 10.0 * i
                p.pose.orientation.z, p.pose.orientation.w = 0.7071068, 0.7071068
                truth[v].publish(p)
                o = Odometry()
                o.header.stamp = p.header.stamp
                o.pose.pose = p.pose
                state[v].publish(o)
            executor.spin_once(timeout_sec=0.02)
        node.tick()
        assert node.scene.now > 0.0
        assert len(node.scene.lateral['tractor_1']) > 5
        assert 'tractor_2' in node.scene.series
        frame = node.draw()
        assert frame is not None and frame.ndim == 3
        executor.shutdown()
        node.destroy_node()
        feeder.destroy_node()
    finally:
        rclpy.try_shutdown()
