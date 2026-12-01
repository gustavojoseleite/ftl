"""
Abre o RViz com o comboio, a partir de um bag ou de uma simulação que já está rodando.

Pelo bag (o ``trail_publisher`` refaz o trilho do E1, que não é gravado)::

    ros2 launch ftl_viz viz.launch.py run:=experiments/v3/e1_p90_c0/1 [rate:=1.0] [start:=0]

Ao vivo, no mesmo ``ROS_DOMAIN_ID`` da simulação::

    ros2 launch ftl_viz viz.launch.py live:=true follower:=trail world:=citrus_farm_90

Outros argumentos: ``estimate`` (false), ``target`` (``tractor_3``), ``rviz`` (true),
``leader`` (``pickup``) e ``followers`` (4), estes dois só ao vivo, ``offset`` (true),
``gain`` (20), ``panel_x`` (0) e ``panel_y`` (15), a posição do painel em relação ao
``target``. Um ``run`` relativo é procurado a partir de ``/workspace``. A pausa é pelo
serviço do player:
``ros2 service call /rosbag2_player/toggle_paused rosbag2_interfaces/srv/TogglePaused``.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from ftl_viz.launch_plan import bag_plan, live_plan
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    estimate, target = arg('estimate').lower() == 'true', arg('target')
    if arg('live').lower() == 'true':
        plan = live_plan(arg('leader'), int(arg('followers')), arg('world'), arg('follower'),
                         True, estimate, target)
    else:
        run = Path(arg('run'))
        if not arg('run'):
            raise ValueError('viz.launch.py: give run:=<run folder> or live:=true')
        if not run.is_absolute() and not run.exists():
            run = Path('/workspace') / run
        default = str(Path(get_package_share_directory('ftl_bringup')) / 'config' / 'ftl.yaml')
        plan = bag_plan(run, float(arg('rate')), float(arg('start')), estimate, target, default)
    extra = {'offset': arg('offset').lower() == 'true', 'gain': float(arg('gain')),
             'panel_x': float(arg('panel_x')), 'panel_y': float(arg('panel_y'))}
    actions = [Node(package='ftl_viz', executable='convoy_viz', name='convoy_viz',
                    parameters=[plan['params'], extra], output='screen')]
    if plan['bag']:
        actions.append(ExecuteProcess(cmd=plan['bag'], output='screen'))
    trail = plan['trail_publisher']
    if trail:
        actions.append(Node(package='ftl_trajectory', executable='trail_publisher',
                            name='trail_publisher', namespace=trail['namespace'],
                            parameters=[trail['params_file'],
                                        {'use_sim_time': True, 'leader': trail['leader']}],
                            output='screen'))
    if arg('rviz').lower() == 'true':
        config = str(Path(get_package_share_directory('ftl_viz')) / 'config' / 'convoy.rviz')
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2',
                            arguments=['-d', config], parameters=[{'use_sim_time': True}],
                            output='log'))
    return actions


def generate_launch_description():
    """Declara os argumentos; o resto depende deles e sai do ``launch_plan``."""
    defaults = {'run': '', 'live': 'false', 'rate': '1.0', 'start': '0.0', 'estimate': 'false',
                'target': 'tractor_3', 'rviz': 'true', 'leader': 'pickup', 'followers': '4',
                'world': 'citrus_farm_90', 'follower': 'trail', 'offset': 'true', 'gain': '20.0',
                'panel_x': '0.0', 'panel_y': '15.0'}
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
        + [OpaqueFunction(function=_setup)])
