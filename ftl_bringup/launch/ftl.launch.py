"""Os nós do FTL, com simulador ou sem.

    ros2 launch ftl_bringup ftl.launch.py                       # máquinas reais
    ros2 launch ftl_bringup ftl.launch.py use_sim_time:=true    # contra o Gazebo
    ros2 launch ftl_bringup ftl.launch.py followers:=4 params_file:=/path/exp.yaml
    ros2 launch ftl_bringup ftl.launch.py method:=m1             # caminho único (padrão: m0)
    ros2 launch ftl_bringup ftl.launch.py localization:=pose_estimator   # o estimador da B0

O que roda:

    todo veículo       ukf + gnss_odometry (ftl_localization): GNSS + IMU + odometria ->
                       ftl/state, no referencial comum `ftl_map` (com
                       `localization:=pose_estimator`, o estimador da B0 no lugar)
    o líder            road_follow      dirige pelos carreadores usando a câmera
                       (com `road_follow:=false` fica de fora, como nos experimentos com rota,
                       em que o route_driver dirige o líder)
    m0, cada trator    follower         trail_follower mirando o último gnss/fix do veículo da
                                        frente, sem caminho (aim fix)
    m1, o T1           trail_publisher  caminho único do gnss/fix do líder, amostrado e com CCMA
    m1, cada trator    follower         trail_follower no ftl/trail do T1, ponto a ponto
                                        (aim next_point)

Nos dois métodos o seguidor é o mesmo nó (ftl_trajectory/trail_follower) e mede o espaçamento
pelo gnss/fix do veículo imediatamente à frente; quem monta qual caminho e a mira de cada um vêm
de `ftl_bringup.methods.plan`.

A fila é líder, <prefixo>_1, <prefixo>_2, ... e cada seguidor segue o que vai à
sua frente: tractor_1 segue a pickup, tractor_2 segue tractor_1. Esses nomes são
os namespaces dos veículos, os mesmos que o comboio cria.

Nada aqui cria um veículo nem sabe que existe um simulador. Cada nó fala com um
veículo só pelos tópicos do namespace dele (cmd_vel, odom, imu/data, gnss/fix,
camera_front/*) e pelo seu TF, então o mesmo launch conduz um comboio no Gazebo
(o ftl_gz o sobe) ou na fazenda. `use_sim_time` é o único interruptor.

TF: cada veículo mantém sua árvore no próprio namespace (ver o módulo vehicles do
agri_gz_bringup), então um nó que lê TF recebe os mesmos dois remaps.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from ftl_bringup.methods import plan
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

TF_REMAPS = [("/tf", "tf"), ("/tf_static", "tf_static")]


def launch_setup(context, *args, **kwargs):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    leader = arg("leader").strip("/")
    followers = [f"{arg('follower_prefix')}_{n + 1}" for n in range(int(arg("followers")))]
    common = [arg("params_file"), {"use_sim_time": arg("use_sim_time").lower() == "true"}]

    nodes = []
    if arg("road_follow").lower() == "true":
        nodes.append(Node(package="road_follow", executable="road_follow", name="road_follow",
                          namespace=leader, parameters=common, remappings=TF_REMAPS,
                          output="screen"))
    localization = arg("localization")
    if localization not in ("pose_estimator", "ukf"):
        raise ValueError(f"localization: {localization!r} is not pose_estimator or ukf")
    for ns in [leader, *followers]:
        if localization == "ukf":
            source = Path(get_package_share_directory("ftl_localization")) / "launch" / \
                "localization.launch.py"
            nodes.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(source)),
                launch_arguments={"namespace": ns,
                                  "use_sim_time": arg("use_sim_time").lower()}.items()))
        else:
            nodes.append(Node(package="ftl_follower_pure_pursuit", executable="pose_estimator",
                              name="pose_estimator", namespace=ns, parameters=common,
                              remappings=TF_REMAPS, output="screen"))
    roles = plan(arg("method"), leader, followers)
    for ns, source, smooth in roles["publishers"]:
        nodes.append(Node(package="ftl_trajectory", executable="trail_publisher",
                          name="trail_publisher", namespace=ns,
                          parameters=[*common, {"source": source, "smooth": smooth}],
                          remappings=TF_REMAPS, output="screen"))
    for ns, ahead, trail, aim in roles["followers"]:
        nodes.append(Node(package="ftl_trajectory", executable="trail_follower",
                          name="follower", namespace=ns,
                          parameters=[*common, {"ahead": ahead, "trail": trail, "aim": aim}],
                          remappings=TF_REMAPS, output="screen"))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("leader", default_value="pickup",
                              description="Namespace of the leader (its name in the convoy)."),
        DeclareLaunchArgument("followers", default_value="2",
                              description="How many followers, named <follower_prefix>_1.._n."),
        DeclareLaunchArgument("follower_prefix", default_value="tractor",
                              description="Followers' namespaces are <prefix>_1, <prefix>_2, ..."),
        DeclareLaunchArgument("use_sim_time", default_value="false",
                              description="true when the clock comes from the simulator."),
        DeclareLaunchArgument(
            "params_file",
            default_value=PathJoinSubstitution([FindPackageShare("ftl_bringup"), "config", "ftl.yaml"]),
            description="Parameters of the FTL nodes for this experiment.",
        ),
        DeclareLaunchArgument("localization", default_value="ukf",
                              description="ukf (ftl_localization) or pose_estimator (B0)."),
        DeclareLaunchArgument("method", default_value="m0",
                              description="m0 (cascade, aims at the last GNSS fix of the vehicle "
                                          "ahead) or m1 (single path built by the first tractor, "
                                          "followed point by point)."),
        DeclareLaunchArgument("road_follow", default_value="true",
                              description="false when another node drives the leader "
                                          "(the route_driver of the experiments)."),
        OpaqueFunction(function=launch_setup),
    ])
