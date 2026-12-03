"""O nó ``layout_rviz`` recebe as poses e publica os marcadores e o ``/tf`` (viz-layout-rviz)."""

import time

from ftl_viz import rviz_layout
from ftl_viz.layout_rviz import LayoutRviz
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray

VEHICLES = ['pickup', 'tractor_1', 'tractor_2']


def test_node_publishes_markers_and_the_convoy_frame():
    rclpy.init()
    try:
        node = LayoutRviz(parameter_overrides=[
            Parameter('leader', value='pickup'), Parameter('followers', value=2),
            Parameter('world', value='citrus_farm_90'), Parameter('rate', value=20.0)])
        feeder = rclpy.create_node('feeder')
        truth = {v: feeder.create_publisher(PoseStamped, f'/ground_truth/{v}/pose', 10)
                 for v in VEHICLES}
        got = {'markers': [], 'tf': []}
        feeder.create_subscription(MarkerArray, '/ftl_viz/layout',
                                   lambda m: got['markers'].extend(m.markers), 10)
        feeder.create_subscription(TFMessage, '/tf', lambda m: got['tf'].extend(m.transforms),
                                   10)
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
            executor.spin_once(timeout_sec=0.02)
        for _ in range(20):
            executor.spin_once(timeout_sec=0.02)
        assert node.scene.now > 0.0
        assert len(node.scene.deviation['tractor_1'].data()) > 5
        spaces = {m.ns.split('/')[0] for m in got['markers']}
        assert {'real', 'vehicles', 'chart', 'table'} <= spaces
        frames = [t for t in got['tf'] if t.child_frame_id == rviz_layout.FRAME]
        assert frames and frames[-1].header.frame_id == 'world'
        assert frames[-1].transform.rotation.z > 0.5  # o comboio anda para +y: rumo ~90°
        executor.shutdown()
        node.destroy_node()
        feeder.destroy_node()
    finally:
        rclpy.try_shutdown()
