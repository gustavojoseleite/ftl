"""
O ``convoy_viz`` publica as camadas a partir de mensagens sintéticas (ftl-viz; viz-referencia).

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


def _run(follower, estimate=False, route=False):
    rclpy.init()
    try:
        viz = ConvoyViz(parameter_overrides=[
            Parameter('leader', value='pickup'), Parameter('followers', value=2),
            Parameter('follower', value=follower), Parameter('world', value='citrus_farm_90'),
            Parameter('estimate', value=estimate), Parameter('target', value='tractor_2'),
            Parameter('route', value=route), Parameter('rate', value=20.0)])
        feeder = rclpy.create_node('feeder')
        truth = {v: feeder.create_publisher(PoseStamped, f'/ground_truth/{v}/pose', 10)
                 for v in VEHICLES}
        state = {v: feeder.create_publisher(Odometry, f'/{v}/ftl/state', 10) for v in VEHICLES}
        trail = feeder.create_publisher(Path, '/tractor_1/ftl/trail', 10)
        seen, frames, last, texts = set(), set(), {}, []

        def on_markers(m):
            for k in m.markers:
                seen.add(k.ns)
                last[k.ns] = k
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
        return seen, frames, last, texts
    finally:
        rclpy.try_shutdown()


def test_e1_layers_and_tf():
    seen, frames, _, _ = _run('trail')
    for ns in ('vehicles', 'sent/pickup', 'real/pickup', 'real/tractor_1', 'real/tractor_2',
               'distance'):
        assert ns in seen, (ns, seen)
    for ns in seen:
        assert not ns.startswith(('received/', 'offset/', 'estimate/')), ns
    assert 'route' not in seen
    assert set(VEHICLES) <= frames


def test_b0_layers_with_estimate_and_route():
    seen, _, _, _ = _run('pure_pursuit', estimate=True, route=True)
    for ns in ('sent/pickup', 'real/tractor_2', 'estimate/pickup', 'estimate/tractor_2',
               'distance', 'route'):
        assert ns in seen, (ns, seen)
    assert not any(ns.startswith(('received/', 'offset/')) for ns in seen), seen


def test_real_line_is_drawn_at_the_antenna():
    # A pose real tem rumo 0 (orientação w=1) e x = -205: a antena do trator fica 1,075 m adiante.
    _, _, last, _ = _run('trail')
    xs = {round(p.x, 3) for p in last['real/tractor_1'].points}
    assert xs == {-205.0 + 1.075}, xs
    xs = {round(p.x, 3) for p in last['real/pickup'].points}
    assert xs == {-205.0 + 1.545}, xs


def test_panel_has_the_three_errors_in_ascii():
    _, _, _, texts = _run('trail')
    assert texts
    text = texts[-1]
    assert all(ord(c) < 128 for c in text), text
    for k in ('ideal>receb', 'receb>exec', 'ideal>exec', 'RMS', 'T1', 'T2'):
        assert k in text, k


def test_errors_are_blank_while_the_tractor_is_behind_the_received_line():
    rclpy.init()
    try:
        viz = ConvoyViz(parameter_overrides=[
            Parameter('leader', value='pickup'), Parameter('followers', value=2),
            Parameter('follower', value='pure_pursuit'),
            Parameter('world', value='citrus_farm_90')])
        viz._load_route()
        # A pickup (recebida do tractor_1, na B0) anda de y=0 a 10 m; o trator está em y=-15.
        for k in range(21):
            viz.est['pickup'].add(-205.0, 0.5 * k)
        viz.real['tractor_1'].add(-205.0, -15.0)
        ir, re, ie = viz._errors('tractor_1')
        assert ir is None and re is None and ie is not None
        # Depois de passar o começo da recebida, os três voltam.
        viz.real['tractor_1'].add(-205.0, 5.0)
        assert all(v is not None for v in viz._errors('tractor_1'))
        viz.destroy_node()
    finally:
        rclpy.try_shutdown()
