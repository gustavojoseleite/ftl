"""
Os métodos m0 e m1 e as condições de sensores no cenário e no launch (metodos-m0-m1, R1, R3, R5).

- ``ftl.method``: ``m0`` (padrão) ou ``m1``; ``ftl.localization`` passa a ter ``ukf`` como padrão;
  ``ftl.follower`` sai do esquema.
- ``sensors.condition``: ``sensores_ideais`` (padrão) ou ``sensores_campo``; a de campo liga
  ``degradation.imu=mems`` e ``degradation.odometry=field`` quando elas não foram dadas.
- ``ftl_arguments`` passa ``method`` e ``localization`` ao ``ftl.launch.py``.
- ``ftl_bringup.methods.plan(method, leader, followers)`` diz quem monta cada caminho e quem
  segue qual: ``publishers`` é a lista ``(namespace, source, smooth)`` e ``followers`` a lista
  ``(namespace, ahead, trail)``.
- m0: um ``trail_publisher`` em cada trator e um ``follower`` em cada trator; m1: o
  ``trail_publisher`` só no T1. Nos dois, ``ukf`` e ``gnss_odometry`` em todo veículo e nenhum
  ``pose_estimator``.
"""
import os
import random
import signal
import subprocess
import time

from ftl_bringup.methods import plan
from ftl_bringup.scenario import ftl_arguments, keys, resolve, ScenarioError
import pytest
import rclpy


def test_method_key():
    assert resolve('single_120')['ftl']['method'] == 'm0'
    assert resolve('single_120', {'ftl.method': 'm1'})['ftl']['method'] == 'm1'
    with pytest.raises(ScenarioError, match='ftl.method'):
        resolve('single_120', {'ftl.method': 'b0'})
    assert 'ftl.follower' not in keys()


def test_localization_defaults_to_the_ukf():
    assert resolve('single_120')['ftl']['localization'] == 'ukf'


def test_sensor_condition():
    ideal = resolve('single_120')
    assert ideal['sensors']['condition'] == 'sensores_ideais'
    assert ideal['degradation']['imu'] == '' and ideal['degradation']['odometry'] == ''
    field = resolve('single_120', {'sensors.condition': 'sensores_campo'})
    assert field['degradation']['imu'] == 'mems'
    assert field['degradation']['odometry'] == 'field'
    with pytest.raises(ScenarioError, match='sensors.condition'):
        resolve('single_120', {'sensors.condition': 'field'})


def test_ftl_arguments():
    config = resolve('single_120', {'convoy.followers': 2, 'ftl.method': 'm1'})
    assert ftl_arguments(config) == {'use_sim_time': 'true', 'leader': 'pickup',
                                     'followers': '2', 'localization': 'ukf',
                                     'method': 'm1', 'road_follow': 'true'}


def test_plan_m0_is_a_cascade():
    got = plan('m0', 'pickup', ['tractor_1', 'tractor_2', 'tractor_3'])
    assert got['publishers'] == [('tractor_1', '/pickup', False),
                                 ('tractor_2', '/tractor_1', False),
                                 ('tractor_3', '/tractor_2', False)]
    assert got['followers'] == [('tractor_1', '/pickup', '/tractor_1/ftl/trail'),
                                ('tractor_2', '/tractor_1', '/tractor_2/ftl/trail'),
                                ('tractor_3', '/tractor_2', '/tractor_3/ftl/trail')]


def test_plan_m1_is_one_path():
    got = plan('m1', 'pickup', ['tractor_1', 'tractor_2', 'tractor_3'])
    assert got['publishers'] == [('tractor_1', '/pickup', True)]
    assert got['followers'] == [('tractor_1', '/pickup', '/tractor_1/ftl/trail'),
                                ('tractor_2', '/tractor_1', '/tractor_1/ftl/trail'),
                                ('tractor_3', '/tractor_2', '/tractor_1/ftl/trail')]
    with pytest.raises(ValueError, match='b0'):
        plan('b0', 'pickup', ['tractor_1'])


def _nodes(arguments, seconds=15.0):
    domain = str(random.randint(30, 99))
    os.environ['ROS_DOMAIN_ID'] = domain
    launch = subprocess.Popen(['ros2', 'launch', 'ftl_bringup', 'ftl.launch.py',
                               'road_follow:=false', *arguments],
                              env=dict(os.environ, ROS_DOMAIN_ID=domain),
                              start_new_session=True)
    rclpy.init()
    try:
        probe = rclpy.create_node('probe')
        found = set()
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(probe, timeout_sec=0.2)
            found |= {f'{ns.rstrip("/")}/{name}'
                      for name, ns in probe.get_node_names_and_namespaces()}
        probe.destroy_node()
        return found
    finally:
        rclpy.shutdown()
        os.killpg(launch.pid, signal.SIGINT)
        try:
            launch.wait(timeout=20)
        except subprocess.TimeoutExpired:
            os.killpg(launch.pid, signal.SIGKILL)


def _common(found, followers):
    for vehicle in ('pickup', *followers):
        assert f'/{vehicle}/ukf' in found, found
        assert f'/{vehicle}/gnss_odometry' in found, found
        assert f'/{vehicle}/pose_estimator' not in found, found
    for vehicle in followers:
        assert f'/{vehicle}/follower' in found, found


def test_launch_m0_builds_a_path_in_every_tractor():
    found = _nodes(['method:=m0', 'followers:=2'])
    _common(found, ('tractor_1', 'tractor_2'))
    assert '/tractor_1/trail_publisher' in found and '/tractor_2/trail_publisher' in found, found


def test_launch_m1_builds_one_path_in_the_first_tractor():
    found = _nodes(['method:=m1', 'followers:=2'])
    _common(found, ('tractor_1', 'tractor_2'))
    assert '/tractor_1/trail_publisher' in found, found
    assert '/tractor_2/trail_publisher' not in found, found
