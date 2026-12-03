"""
Abre o layout no RViz, a partir de um bag ou de uma simulação que já está rodando.

Pelo bag::

    ros2 launch ftl_viz viz.launch.py run:=experiments/v3/e1_p90_c0/1 [rate:=1.0] [start:=0]

Ao vivo, no mesmo ``ROS_DOMAIN_ID`` da simulação::

    ros2 launch ftl_viz viz.launch.py live:=true world:=citrus_farm_90

Sobe o ``layout_rviz`` (que só lê ``/ground_truth/<v>/pose``) e o RViz com o
``config/layout.rviz``; com ``run``, também o ``ros2 bag play --clock``. Outros argumentos:
``rviz`` (true), ``leader`` (``pickup``) e ``followers`` (4), estes dois só ao vivo (pelo bag
vêm do ``config.yaml``). Um ``run`` relativo é procurado a partir de ``/workspace``. A pausa é
pelo serviço do player:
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

    if arg('live').lower() == 'true':
        plan = live_plan(arg('leader'), int(arg('followers')), arg('world'))
    else:
        if not arg('run'):
            raise ValueError('viz.launch.py: give run:=<run folder> or live:=true')
        run = Path(arg('run'))
        if not run.is_absolute() and not run.exists():
            run = Path('/workspace') / run
        plan = bag_plan(run, float(arg('rate')), float(arg('start')))
    actions = [Node(package='ftl_viz', executable='layout_rviz', name='layout_rviz',
                    parameters=[plan['params']], output='screen')]
    if plan['bag']:
        actions.append(ExecuteProcess(cmd=plan['bag'], output='screen'))
    if arg('rviz').lower() == 'true':
        config = str(Path(get_package_share_directory('ftl_viz')) / 'config' / 'layout.rviz')
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2',
                            arguments=['-d', config], parameters=[{'use_sim_time': True}],
                            output='log'))
    return actions


def generate_launch_description():
    """Declara os argumentos; o resto depende deles e sai do ``launch_plan``."""
    defaults = {'run': '', 'live': 'false', 'rate': '1.0', 'start': '0.0', 'rviz': 'true',
                'leader': 'pickup', 'followers': '4', 'world': 'citrus_farm_90'}
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
        + [OpaqueFunction(function=_setup)])
