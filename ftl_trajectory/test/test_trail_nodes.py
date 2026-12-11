"""
Os nós do caminho com o GNSS cru (metodos-m0-m1, R2 a R4), rodando de verdade.

- ``trail_publisher`` com ``source:=/pickup`` lê ``/pickup/gnss/fix`` e publica ``ftl/trail`` no
  namespace dele, em ``ftl_map``. Com ``smooth:=false`` são os fixes crus, sem os que ficam a menos
  de 0,3 m do último; com ``smooth:=true`` passam pela amostragem e pelo CCMA.
- ``trail_follower`` compara a própria antena (``ftl/state`` + TF ``base_footprint → gnss_link`` +
  ``imu/data``) com o caminho e lê o veículo da frente do ``gnss/fix`` dele: atrás do caminho e a
  mais de ``gap`` do veículo da frente, ele anda.
"""
import math
import os
import random
import signal
import subprocess
import time

from ftl_follower_pure_pursuit.geo import LocalFrame
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry, Path
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Imu, NavSatFix
from tf2_msgs.msg import TFMessage

DATUM = (-20.9494, -48.4794)
FRAME = LocalFrame(*DATUM)


def _latlon(x, y):
    return DATUM[0] + y / FRAME.per_lat, DATUM[1] + x / FRAME.per_lon


def _fix(x, y):
    msg = NavSatFix()
    msg.latitude, msg.longitude = _latlon(x, y)
    msg.altitude = 500.0
    return msg


@pytest.fixture
def domain():
    value = str(random.randint(100, 200))
    os.environ['ROS_DOMAIN_ID'] = value
    rclpy.init()
    yield value
    rclpy.shutdown()


def _start(executable, namespace, params, domain):
    args = ['ros2', 'run', 'ftl_trajectory', executable, '--ros-args', '-r',
            f'__ns:={namespace}', '-r', '/tf:=tf', '-r', '/tf_static:=tf_static']
    for name, value in params.items():
        args += ['-p', f'{name}:={value}']
    return subprocess.Popen(args, env=dict(os.environ, ROS_DOMAIN_ID=domain),
                            start_new_session=True)


def _stop(process):
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=10)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)


def _spin(node, seconds, until=lambda: False):
    end = time.monotonic() + seconds
    while time.monotonic() < end and not until():
        rclpy.spin_once(node, timeout_sec=0.05)


def _trail(domain, smooth, points):
    process = _start('trail_publisher', '/tractor_1', {'source': '/pickup', 'smooth': smooth,
                                                       'rate': 10.0}, domain)
    node = rclpy.create_node('probe')
    paths = []
    node.create_subscription(Path, '/tractor_1/ftl/trail', paths.append, 10)
    fixes = node.create_publisher(NavSatFix, '/pickup/gnss/fix', 10)
    try:
        _spin(node, 15.0, lambda: fixes.get_subscription_count() > 0)
        for x, y in points:
            fixes.publish(_fix(x, y))
            _spin(node, 0.1)
        _spin(node, 1.0)
    finally:
        node.destroy_node()
        _stop(process)
    assert paths, 'nenhum ftl/trail publicado'
    assert paths[-1].header.frame_id == 'ftl_map'
    return [(p.pose.position.x, p.pose.position.y) for p in paths[-1].poses]


def test_smoothed_trail_starts_once_the_leader_moves(domain):
    # Parado na origem, o fix oscila até 0,4 m; depois o líder anda para +y.
    still = [(0.0, 0.0), (0.3, 0.1), (-0.2, 0.3), (0.1, -0.3), (0.35, 0.0)]
    got = _trail(domain, 'true', still + [(0.0, float(k)) for k in range(1, 12)])
    assert got[0][1] >= 0.5, got  # o primeiro ponto já é do líder andando
    assert all(abs(x) < 0.05 for x, _ in got[:3]), got


def test_raw_trail_from_the_gnss(domain):
    points = [(0.0, 0.0), (0.02, 0.01), (3.0, 0.0), (6.0, 0.0), (9.0, 0.5)]
    got = _trail(domain, 'false', points)
    expected = [(0.0, 0.0), (3.0, 0.0), (6.0, 0.0), (9.0, 0.5)]
    assert len(got) == len(expected), got
    for (gx, gy), (ex, ey) in zip(got, expected):
        assert gx == pytest.approx(ex, abs=0.01) and gy == pytest.approx(ey, abs=0.01)


def test_smoothed_trail_from_the_gnss(domain):
    points = [(3.0 * k, 0.0) for k in range(20)]
    got = _trail(domain, 'true', points)
    assert len(got) >= 10, got
    assert all(abs(y) < 0.05 for _, y in got)
    assert got[-1][0] > 40.0


def test_follower_moves_on_the_gnss_trail(domain):
    process = _start('trail_follower', '/tractor_2',
                     {'ahead': '/tractor_1', 'trail': '/tractor_2/ftl/trail'}, domain)
    node = rclpy.create_node('probe')
    commands = []
    node.create_subscription(Twist, '/tractor_2/cmd_vel', commands.append, 10)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    tf_static = node.create_publisher(TFMessage, '/tractor_2/tf_static', latched)
    state = node.create_publisher(Odometry, '/tractor_2/ftl/state', 10)
    imu = node.create_publisher(Imu, '/tractor_2/imu/data', 10)
    ahead = node.create_publisher(NavSatFix, '/tractor_1/gnss/fix', 10)
    trail = node.create_publisher(Path, '/tractor_2/ftl/trail', 10)
    lever = TransformStamped()
    lever.header.frame_id, lever.child_frame_id = 'base_footprint', 'gnss_link'
    lever.transform.translation.x, lever.transform.translation.z = 1.075, 2.0
    lever.transform.rotation.w = 1.0
    tf_static.publish(TFMessage(transforms=[lever]))
    path = Path()
    path.header.frame_id = 'ftl_map'
    for k in range(100):
        pose = PoseStamped()
        pose.pose.position.x = float(k)
        pose.pose.orientation.w = 1.0
        path.poses.append(pose)
    try:
        _spin(node, 15.0, lambda: state.get_subscription_count() > 0)
        end = time.monotonic() + 8.0
        k = 0
        while time.monotonic() < end:
            me = Odometry()
            me.header.frame_id = 'ftl_map'
            me.pose.pose.position.x = 20.0 - 1.075  # a antena cai em x = 20 m
            me.pose.pose.orientation.w = 1.0
            state.publish(me)
            level = Imu()
            level.orientation.w = 1.0
            imu.publish(level)
            trail.publish(path)
            if k % 10 == 0:
                ahead.publish(_fix(40.0 + 0.1 * k, 0.0))  # 20 m à frente, andando
            k += 1
            _spin(node, 0.05)
    finally:
        node.destroy_node()
        _stop(process)
    moving = [c for c in commands if c.linear.x > 0.1]
    assert moving, 'o seguidor não andou'
    assert all(abs(c.angular.z) < 0.05 for c in moving), 'esterçou fora de um caminho reto'
    assert math.isfinite(moving[-1].linear.x)


def test_smoothed_trail_survives_jitter_before_moving_west(domain):
    # Parado, o fix oscila; depois o líder arranca para oeste. O caminho tem de crescer para
    # oeste em vez de recusar tudo como recuo (o rumo da oscilação apontava para qualquer lado).
    points = [(0.02, 0.0), (0.0, 0.01), (0.03, -0.01), (0.0, 0.0)]
    points += [(-3.0 * k, 0.0) for k in range(1, 16)]
    got = _trail(domain, 'true', points)
    assert got[-1][0] < -30.0, got
