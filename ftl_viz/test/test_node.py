"""
O ``convoy_viz`` publica as camadas a partir de mensagens sintéticas (ftl-viz R2, R4; viz-erro).

Um nó de teste publica a pose real e a estimada de cada veículo e, no E1, o trilho; o
``convoy_viz`` deve publicar, em ``/ftl_viz/markers``, os ``ns`` das camadas e, no ``/tf``, a
pose de cada veículo.
"""

import time

from ftl_viz.node import ConvoyViz
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray

VEHICLES = ['pickup', 'tractor_1', 'tractor_2']


def _run(follower, estimate=False, offset=True):
    rclpy.init()
    try:
        viz = ConvoyViz(parameter_overrides=[
            Parameter('leader', value='pickup'), Parameter('followers', value=2),
            Parameter('follower', value=follower), Parameter('world', value='citrus_farm_90'),
            Parameter('estimate', value=estimate), Parameter('target', value='tractor_2'),
            Parameter('offset', value=offset), Parameter('rate', value=20.0)])
        feeder = rclpy.create_node('feeder')
        truth = {v: feeder.create_publisher(PoseStamped, f'/ground_truth/{v}/pose', 10)
                 for v in VEHICLES}
        state = {v: feeder.create_publisher(Odometry, f'/{v}/ftl/state', 10) for v in VEHICLES}
        trail = feeder.create_publisher(Path, '/tractor_1/ftl/trail', 10)
        seen, frames, widths, texts = set(), set(), {}, []

        def on_markers(m):
            for k in m.markers:
                seen.add(k.ns)
                widths[k.ns] = k.scale.x
                if k.ns == 'distance':
                    texts.append(k.text)
        feeder.create_subscription(MarkerArray, '/ftl_viz/markers', on_markers, 10)
        feeder.create_subscription(
            TFMessage, '/tf', lambda m: frames.update(t.child_frame_id for t in m.transforms), 10)
        executor = SingleThreadedExecutor()
        executor.add_node(viz)
        executor.add_node(feeder)
        end = time.monotonic() + 4.0
        k = 0
        while time.monotonic() < end:
            k += 1
            for i, v in enumerate(VEHICLES):
                x, y = -205.0 + 0.0, -30.0 + 0.5 * k - 10.0 * i
                p = PoseStamped()
                p.header.frame_id = 'citrus_farm_90'
                p.pose.position.x, p.pose.position.y = x, y
                p.pose.orientation.w = 1.0
                truth[v].publish(p)
                o = Odometry()
                o.header.frame_id = 'ftl_map'
                o.pose.pose.position.x, o.pose.pose.position.y = x + 0.1, y
                o.pose.pose.orientation.w = 1.0
                state[v].publish(o)
            path = Path()
            path.header.frame_id = 'ftl_map'
            for j in range(k):
                q = PoseStamped()
                q.pose.position.x, q.pose.position.y = -205.0, -30.0 + 0.5 * j
                path.poses.append(q)
            trail.publish(path)
            executor.spin_once(timeout_sec=0.02)
        executor.shutdown()
        viz.destroy_node()
        feeder.destroy_node()
        return seen, frames, widths, texts
    finally:
        rclpy.try_shutdown()


def test_e1_layers_and_tf():
    seen, frames, _, _ = _run('trail')
    for ns in ('route', 'vehicles', 'real/pickup', 'real/tractor_1', 'real/tractor_2',
               'received/trail', 'distance', 'offset/tractor_1', 'offset/tractor_2'):
        assert ns in seen, (ns, seen)
    assert not any(ns.startswith('estimate/') for ns in seen)
    assert set(VEHICLES) <= frames


def test_b0_layers_with_estimate():
    seen, _, _, _ = _run('pure_pursuit', estimate=True)
    for ns in ('received/tractor_1', 'received/tractor_2', 'estimate/pickup',
               'estimate/tractor_2', 'distance', 'offset/tractor_1', 'offset/tractor_2'):
        assert ns in seen, (ns, seen)
    assert 'received/trail' not in seen


def test_offset_can_be_hidden():
    seen, _, _, _ = _run('trail', offset=False)
    assert 'real/tractor_1' in seen
    assert not any(ns.startswith('offset/') for ns in seen), seen


def test_thin_lines_and_ascii_panel_with_every_tractor():
    _, _, widths, texts = _run('trail')
    assert widths['real/tractor_1'] <= 0.1
    assert widths['received/trail'] <= 0.2
    assert texts
    last = texts[-1]
    assert all(ord(c) < 128 for c in last), last
    assert 'x20' in last and 'T1' in last and 'T2' in last
