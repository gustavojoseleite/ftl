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
# Para fechar: docker stop sim-gui (fechar só a janela não para a simulação).
source /opt/ros/jazzy/setup.bash; source /workspace/install/setup.bash
set -uo pipefail
case=${1:?caso: b0 ou e1}; world=${2:?mundo: 90, 60 ou 30}; cond=${3:?condição: c0 ou field}
seed=${4:-1}; target=${5:-tractor_3}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} GZ_PARTITION=gui_$RANDOM
# Os mesmos parâmetros do comparativa.sh.
set="world=citrus_farm_${world}.sdf convoy.followers=4 route.enabled=true route.cruise_kmh=10.8"
set+=" sensors.camera_mount=single sensors.profile=nominal degradation.seed=${seed} gui=true"
[[ $cond == field ]] && set+=' degradation.imu=mems degradation.odometry=field'
case $case in
  b0) set+=' ftl.localization=pose_estimator ftl.follower=pure_pursuit' ;;
  e1) set+=' ftl.localization=ukf ftl.follower=trail' ;;
  *) echo "caso desconhecido: $case" >&2; exit 2 ;;
esac
out=/workspace/experiments/tmp/gui_${case}_p${world}_${cond}
mkdir -p "$out"
ros2 launch ftl_bringup experiment.launch.py scenario:=single_120 output:="$out" set:="$set" &
launch=$!
if [[ $target != none ]]; then
  until gz model --list 2>/dev/null | grep -q tractor_4; do sleep 2; done
  sleep 5
  # A câmera segue o alvo de cima, a 26 m, como nos vídeos por reprodução.
  gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean \
    --timeout 5000 --req "data: \"$target\"" > /dev/null
  gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d --reptype gz.msgs.Boolean \
    --timeout 5000 --req 'x: -0.5, y: 0.0, z: 26.0' > /dev/null
  echo "câmera seguindo $target"
fi
wait "$launch"
