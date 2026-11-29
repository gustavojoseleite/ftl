#!/usr/bin/env python3
"""
Mede a CPU do ``gnss_odometry`` sob uma carga fixa, em núcleos.

O script sobe o executável instalado do ``gnss_odometry`` com ``use_sim_time:=true`` e faz o
papel do resto do veículo: TF estático ``base_footprint -> gnss_link``, ``/clock`` a 300 Hz,
IMU a 100 Hz, ``ftl/state_filter`` a 30 Hz e o fix a 5 Hz (tempo simulado de 1/300 s por
passo do relógio, rodando em tempo real). No fim imprime ``utime + stime`` do processo do nó
(``/proc/<pid>/stat``) dividido pelo tempo de relógio decorrido.

Uso, dentro do container e com o pacote instalado e carregado no ambiente::

    python3 ftl_localization/scripts/measure_gnss_cpu.py --seconds 60
"""

import argparse
import os
from pathlib import Path
import random
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from tf2_msgs.msg import TFMessage

CLOCK_HZ = 300
DATUM = (-20.9494, -48.4794)
METRES_PER_DEGREE = (110_800.0, 104_000.0)


def cpu_seconds(pid):
    """Devolve ``utime + stime`` do processo, em segundos."""
    fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
    return (int(fields[11]) + int(fields[12])) / os.sysconf('SC_CLK_TCK')


def measure(seconds, warmup=3.0):
    """Roda a carga por ``seconds`` e devolve a CPU do nó, em núcleos."""
    domain = random.randint(1, 200)
    os.environ['ROS_DOMAIN_ID'] = str(domain)
    executable = Path(get_package_prefix('ftl_localization')) / 'lib' / 'ftl_localization' / \
        'gnss_odometry'
    process = subprocess.Popen(
        [str(executable), '--ros-args', '-p', 'use_sim_time:=true'], start_new_session=True)
    rclpy.init(domain_id=domain)
    node = rclpy.create_node('gnss_cpu_load')
    try:
        static = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        tf_pub = node.create_publisher(TFMessage, '/tf_static', static)
        clock_pub = node.create_publisher(Clock, '/clock', 10)
        imu_pub = node.create_publisher(Imu, 'imu/data', 10)
        fix_pub = node.create_publisher(NavSatFix, 'gnss/fix', 10)
        state_pub = node.create_publisher(Odometry, 'ftl/state_filter', 20)
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = 'base_footprint', 'gnss_link'
        tf.transform.translation.x = 1.075
        tf.transform.rotation.w = 1.0
        tf_pub.publish(TFMessage(transforms=[tf]))

        step = 0
        marks = {}
        total = int((seconds + warmup) * CLOCK_HZ)
        start = time.monotonic()
        while step < total:
            step += 1
            sim = step / CLOCK_HZ
            stamp = Time(nanoseconds=step * 1_000_000_000 // CLOCK_HZ).to_msg()
            clock_pub.publish(Clock(clock=stamp))
            east = 2.0 * sim
            if step % 3 == 0:
                imu = Imu()
                imu.header.stamp = stamp
                imu.orientation.w = 1.0
                imu_pub.publish(imu)
            if step % 10 == 0:
                state = Odometry()
                state.header.stamp = stamp
                state.header.frame_id = 'ftl_map'
                state.pose.pose.position.x = east
                state.pose.pose.orientation.w = 1.0
                state_pub.publish(state)
            if step % 60 == 0:
                fix = NavSatFix()
                fix.header.stamp = stamp
                fix.status.status = NavSatStatus.STATUS_FIX
                fix.latitude = DATUM[0]
                fix.longitude = DATUM[1] + (east - 1.075) / METRES_PER_DEGREE[1]
                fix_pub.publish(fix)
            if step == int(warmup * CLOCK_HZ):
                marks['cpu'] = cpu_seconds(process.pid)
                marks['wall'] = time.monotonic()
            deadline = start + step / CLOCK_HZ
            rclpy.spin_once(node, timeout_sec=max(0.0, deadline - time.monotonic()))
        used = cpu_seconds(process.pid) - marks['cpu']
        return used / (time.monotonic() - marks['wall'])
    finally:
        node.destroy_node()
        rclpy.shutdown()
        os.killpg(process.pid, signal.SIGINT)
        process.wait(timeout=10)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('--seconds', type=float, default=60.0)
    args = parser.parse_args()
    print(f'cpu_cores={measure(args.seconds):.4f}')


if __name__ == '__main__':
    main()
