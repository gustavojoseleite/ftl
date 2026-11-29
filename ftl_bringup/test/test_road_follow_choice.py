"""O `road_follow` fica de fora quando outro nó dirige o líder (R1, R2).

Nos experimentos com rota, o `route_driver` dirige o líder; o `road_follow` só esperava a
odometria, gastava CPU e publicava no mesmo `cmd_vel`. O teste do launch roda o `launch_setup`
com os padrões dos argumentos, sem subir nada.
"""
import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch_ros.actions import Node

from ftl_bringup.scenario import ftl_arguments, resolve


def _executables(**overrides):
    path = Path(get_package_share_directory('ftl_bringup')) / 'launch' / 'ftl.launch.py'
    spec = importlib.util.spec_from_file_location('ftl_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    for argument in module.generate_launch_description().get_launch_arguments():
        context.launch_configurations[argument.name] = ''.join(
            s.perform(context) for s in argument.default_value)
    context.launch_configurations.update(overrides)
    return [a.node_executable for a in module.launch_setup(context) if isinstance(a, Node)]


def test_road_follow_is_on_by_default():
    assert 'road_follow' in _executables()


def test_road_follow_false_leaves_it_out():
    default = _executables()
    without = _executables(road_follow='false')
    assert 'road_follow' not in without
    assert sorted(without) == sorted(e for e in default if e != 'road_follow')


def test_a_route_turns_road_follow_off():
    config = resolve('single_120', {'route.enabled': True, 'world': 'citrus_farm_90.sdf'})
    assert ftl_arguments(config)['road_follow'] == 'false'


def test_no_route_keeps_road_follow():
    assert ftl_arguments(resolve('single_120'))['road_follow'] == 'true'
