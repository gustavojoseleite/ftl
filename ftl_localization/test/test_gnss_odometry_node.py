"""
O `gnss_odometry` (C++) visto de fora: fix, IMU e TF na entrada; odometria, reset e estado.

O nó roda como processo, pelo `ros2 run`, em `/veh` e num domínio aleatório, com o relógio real.
O teste faz o papel do veículo e do UKF: TF estático com a antena 1,075 m à frente, IMU com rumo
leste, fixes e a saída do filtro (`ftl/state_filter`).
"""
import math
import os
from pathlib import Path
import random
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from tf2_msgs.msg import TFMessage

DATUM = (-20.9494, -48.4794)
ANTENNA = 1.075


def metres_per_degree(lat_deg):
    phi = math.radians(lat_deg)
    return (111132.92 - 559.82 * math.cos(2 * phi) + 1.175 * math.cos(4 * phi),
            111412.84 * math.cos(phi) - 93.5 * math.cos(3 * phi))


def fix_at(east, north):
    per_lat, per_lon = metres_per_degree(DATUM[0])
    return DATUM[0] + north / per_lat, DATUM[1] + east / per_lon


class Rig:
    """O nó num processo e o veículo sintético no mesmo domínio."""

    def __init__(self):
        domain = random.randint(1, 200)
        self.process = subprocess.Popen(
            ['ros2', 'run', 'ftl_localization', 'gnss_odometry', '--ros-args',
             '-r', '__ns:=/veh', '-r', '/tf:=/veh/tf', '-r', '/tf_static:=/veh/tf_static',
             '-p', f'datum_lat:={DATUM[0]}', '-p', f'datum_lon:={DATUM[1]}'],
            env=dict(os.environ, ROS_DOMAIN_ID=str(domain)), start_new_session=True)
        self.context = rclpy.Context()
        rclpy.init(context=self.context, domain_id=domain)
        self.node = rclpy.create_node('vehicle', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        static = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tf_static = self.node.create_publisher(TFMessage, '/veh/tf_static', static)
        self.imu = self.node.create_publisher(Imu, '/veh/imu/data', 10)
        self.fix = self.node.create_publisher(NavSatFix, '/veh/gnss/fix', 10)
        self.filter = self.node.create_publisher(Odometry, '/veh/ftl/state_filter', 20)
        self.gps, self.resets, self.states = [], [], []
        self.node.create_subscription(Odometry, '/veh/odometry/gps', self.gps.append, 10)
        self.node.create_subscription(PoseWithCovarianceStamped, '/veh/set_pose',
                                      self.resets.append, 10)
        self.node.create_subscription(Odometry, '/veh/ftl/state', self.states.append, 20)
        tf = TransformStamped()
        tf.header.stamp = self.node.get_clock().now().to_msg()
        tf.header.frame_id, tf.child_frame_id = 'base_footprint', 'gnss_link'
        tf.transform.translation.x = ANTENNA
        tf.transform.rotation.w = 1.0
        self.tf_static.publish(TFMessage(transforms=[tf]))
        self.wait_for(lambda: self.fix.get_subscription_count() > 0, 20.0)
        self.spin(1.5)  # a descoberta e o braço de alavanca (lido a cada 0,5 s)

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.01)

    def wait_for(self, condition, timeout=5.0):
        end = time.monotonic() + timeout
        while not condition() and time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.02)
        return condition()

    def send_imu(self):
        msg = Imu()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.orientation.w = 1.0  # rumo leste
        self.imu.publish(msg)

    def send_fix(self, east, north, status=NavSatStatus.STATUS_FIX, cov=None):
        msg = NavSatFix()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.status.status = status
        msg.latitude, msg.longitude = fix_at(east, north)
        if cov is not None:
            msg.position_covariance = cov
            msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self.fix.publish(msg)

    def send_state(self, x, y, t):
        msg = Odometry()
        msg.header.stamp.sec = int(t)
        msg.header.stamp.nanosec = int(round((t % 1.0) * 1e9)) % 1_000_000_000
        msg.header.frame_id = 'ftl_map'
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.w = 1.0
        self.filter.publish(msg)

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)
        os.killpg(self.process.pid, 2)
        try:
            self.process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(self.process.pid, 9)


@pytest.fixture
def rig():
    made = Rig()
    yield made
    made.close()


def test_executable_is_native():
    path = Path(get_package_prefix('ftl_localization')) / 'lib' / 'ftl_localization' / \
        'gnss_odometry'
    with open(path, 'rb') as f:
        assert f.read(4) == b'\x7fELF', 'o gnss_odometry deve ser o binário C++'


def test_component_is_registered():
    index = Path(get_package_prefix('ftl_localization')) / 'share' / 'ament_index' / \
        'resource_index' / 'rclcpp_components' / 'ftl_localization'
    assert 'ftl_localization::GnssOdometry' in index.read_text()


def test_base_position_and_covariance(rig):
    rig.send_imu()
    rig.spin(0.2)
    rig.send_fix(10.0 + ANTENNA, 5.0, cov=[0.01, 0, 0, 0, 0.02, 0, 0, 0, 0.03])
    assert rig.wait_for(lambda: rig.gps), 'sem odometry/gps'
    out = rig.gps[-1]
    assert out.header.frame_id == 'ftl_map' and out.child_frame_id == 'base_footprint'
    assert out.pose.pose.position.x == pytest.approx(10.0, abs=1e-3)
    assert out.pose.pose.position.y == pytest.approx(5.0, abs=1e-3)
    cov = out.pose.covariance
    assert (cov[0], cov[7], cov[14]) == pytest.approx((0.01, 0.02, 0.03))
    assert (cov[21], cov[28], cov[35]) == pytest.approx((1e6, 1e6, 1e6))


def test_invalid_fix_and_missing_imu_are_ignored(rig):
    rig.send_fix(3.0, 0.0)  # sem IMU ainda
    rig.spin(0.5)
    assert rig.gps == []
    rig.send_imu()
    rig.spin(0.2)
    rig.send_fix(3.0, 0.0, status=NavSatStatus.STATUS_NO_FIX)
    rig.spin(0.5)
    assert rig.gps == []


def test_reset_until_the_filter_reaches_the_gnss_then_state_flows(rig):
    rig.send_imu()
    rig.spin(0.2)
    # O filtro ainda na origem do mapa, longe do GNSS: o fix vira set_pose, nada sai no estado.
    rig.send_state(0.0, 0.0, 1.0)
    rig.spin(0.2)
    rig.send_fix(20.0 + ANTENNA, 0.0)
    assert rig.wait_for(lambda: rig.resets), 'sem set_pose com o filtro longe'
    reset = rig.resets[-1].pose.pose
    assert reset.position.x == pytest.approx(20.0, abs=1e-3)
    assert reset.orientation.w == pytest.approx(1.0, abs=1e-6)  # rumo leste da IMU
    rig.send_state(0.1, 0.0, 1.1)
    rig.spin(0.3)
    assert rig.states == [], 'o estado só sai depois que o filtro chega ao GNSS'
    # O filtro chega perto: o próximo fix não reinicia, e o estado passa a sair.
    count = len(rig.resets)
    rig.send_state(20.05, 0.0, 2.0)
    rig.spin(0.2)
    rig.send_fix(20.0 + ANTENNA, 0.0)
    rig.spin(0.5)
    assert len(rig.resets) == count
    rig.send_state(20.10, 0.0, 2.05)
    assert rig.wait_for(lambda: rig.states), 'o estado não saiu depois de pronto'
    # Um salto isolado de 19 m em 0,05 s é descartado; o passo normal seguinte sai.
    before = len(rig.states)
    rig.send_state(20.15, -19.0, 2.10)
    rig.spin(0.3)
    assert len(rig.states) == before
    rig.send_state(20.20, 0.0, 2.15)
    assert rig.wait_for(lambda: len(rig.states) == before + 1)
