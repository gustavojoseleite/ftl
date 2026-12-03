#!/bin/bash
# Abre um caso da campanha comparativa com o cliente gráfico do Gazebo, para assistir ou gravar a
# tela (com o OBS, por exemplo; passo a passo em comparativa.md). É uma execução à parte: não
# grava bag, não entra na análise, e o cliente gráfico deixa a simulação mais lenta, sem mudar o
# comportamento, porque o controle anda no tempo simulado.
# Uso, na raiz do workspace e com tela:
#   docker/run.sh --name sim-gui bash -lc "/workspace/src/ftl/docs/experimentos/gazebo-gui.sh \
#     <caso> <mundo> <condição> [semente] [alvo]"
# por exemplo `gazebo-gui.sh e1 90 c0`: caso b0 ou e1, mundo 90, 60 ou 30, condição c0 ou field,
# semente 1 (padrão), alvo da câmera tractor_3 (padrão; `none` deixa a câmera livre).
# VIEW escolhe as janelas: gazebo (padrão), rviz (o Gazebo sem janela e o RViz do ftl_viz, com a
# trajetória enviada pela pickup e a executada de cada veículo), ambos (Gazebo e RViz), layout
# (o Gazebo sem janela e o layout ao vivo no RViz, pelo layout_rviz: vista de cima, desvio de cada
# trator em relação ao caminho da pickup e tabela; sem o cliente gráfico do Gazebo, que é o que
# mais pesa no RTF) ou layout-mpl (o mesmo layout na janela matplotlib do layout_live, mais pesada
# e menos fluida); por exemplo
#   docker/run.sh --name sim-gui bash -lc "VIEW=ambos /workspace/src/ftl/docs/experimentos/\
#     gazebo-gui.sh e1 90 c0"
# VIZ_ARGS vai direto para o viz.launch.py, por exemplo VIZ_ARGS="route:=true" (desenha também a
# rota ideal).
# Para fechar: docker stop sim-gui (fechar só a janela não para a simulação).
source /opt/ros/jazzy/setup.bash; source /workspace/install/setup.bash
set -uo pipefail
case=${1:?caso: b0 ou e1}; world=${2:?mundo: 90, 60 ou 30}; cond=${3:?condição: c0 ou field}
seed=${4:-1}; target=${5:-tractor_3}
view=${VIEW:-gazebo}
case $view in gazebo|ambos) gui=true ;; rviz|layout|layout-mpl) gui=false ;;
  *) echo "VIEW desconhecida: $view (gazebo, rviz, ambos, layout ou layout-mpl)" >&2; exit 2 ;;
esac
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} GZ_PARTITION=gui_$RANDOM
# Os mesmos parâmetros do comparativa.sh.
set="world=citrus_farm_${world}.sdf convoy.followers=4 route.enabled=true route.cruise_kmh=10.8"
set+=" sensors.camera_mount=single sensors.profile=nominal degradation.seed=${seed} gui=${gui}"
[[ $cond == field ]] && set+=' degradation.imu=mems degradation.odometry=field'
case $case in
  b0) set+=' ftl.localization=pose_estimator ftl.follower=pure_pursuit'; follower=pure_pursuit ;;
  e1) set+=' ftl.localization=ukf ftl.follower=trail'; follower=trail ;;
  *) echo "caso desconhecido: $case" >&2; exit 2 ;;
esac
out=/workspace/experiments/tmp/gui_${case}_p${world}_${cond}
mkdir -p "$out"
ros2 launch ftl_bringup experiment.launch.py scenario:=single_120 output:="$out" set:="$set" &
launch=$!
until gz model --list 2>/dev/null | grep -q tractor_4; do sleep 2; done
sleep 5
if [[ $view == layout ]]; then
  # O layout ao vivo no RViz: o layout_rviz publica os marcadores e o quadro ftl_layout, que o
  # layout.rviz usa como quadro fixo (o comboio fica parado e horizontal na tela).
  ros2 run ftl_viz layout_rviz --ros-args -p world:=citrus_farm_${world} \
    -p use_sim_time:=true > "$out/layout_rviz.log" 2>&1 &
  rviz2 -d "$(ros2 pkg prefix ftl_viz)/share/ftl_viz/config/layout.rviz" \
    --ros-args -p use_sim_time:=true > "$out/rviz.log" 2>&1 &
elif [[ $view == layout-mpl ]]; then
  # A janela matplotlib do layout ao vivo (ros2 run ftl_viz layout_live).
  ros2 run ftl_viz layout_live --ros-args -p world:=citrus_farm_${world} \
    -p use_sim_time:=true > "$out/layout_live.log" 2>&1 &
elif [[ $view != gazebo ]]; then
  # O RViz do ftl_viz, ligado a esta simulação (live:=true); a câmera dele segue o alvo.
  viz_target=$target; [[ $viz_target == none ]] && viz_target=tractor_3
  ros2 launch ftl_viz viz.launch.py live:=true follower:=$follower \
    world:=citrus_farm_${world} target:=$viz_target ${VIZ_ARGS:-} > "$out/viz.log" 2>&1 &
fi
if [[ $target != none && $gui == true ]]; then
  # A câmera segue o alvo de cima, a 26 m, como nos vídeos por reprodução.
  gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean \
    --timeout 5000 --req "data: \"$target\"" > /dev/null
  gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d --reptype gz.msgs.Boolean \
    --timeout 5000 --req 'x: -0.5, y: 0.0, z: 26.0' > /dev/null
  echo "câmera seguindo $target"
fi
wait "$launch"
