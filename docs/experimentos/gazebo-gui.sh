#!/bin/bash
# Abre um caso (método, mundo, condição dos sensores) para assistir, com o cliente gráfico do
# Gazebo e/ou o RViz.
# É uma execução à parte: não grava bag, não entra na análise, e as janelas deixam a simulação
# mais lenta, sem mudar o comportamento, porque o controle anda no tempo simulado.
# Uso, na raiz do workspace e com tela:
#   docker/run.sh --name sim-gui bash -lc "/workspace/src/ftl/docs/experimentos/gazebo-gui.sh \
#     <método> <mundo> <condição> [semente] [alvo]"
# por exemplo `gazebo-gui.sh m1 90 sensores_ideais`: método m0 (cascata) ou m1 (caminho único),
# mundo 90, 60 ou 30, condição sensores_ideais ou sensores_campo, semente 1 (padrão), alvo da
# câmera tractor_3 (padrão; `none` deixa a câmera livre). Os nomes estão no README, seção "Nomes".
# VIEW escolhe as janelas: gazebo (padrão), rviz (o Gazebo sem janela e o RViz com o layout do
# ftl_viz: vista de cima, desvio de cada trator em relação ao caminho da pickup e tabela; sem o
# cliente gráfico do Gazebo, que é o que mais pesa no RTF) ou ambos (Gazebo e RViz); layout vale
# como rviz. Por exemplo
#   docker/run.sh --name sim-gui bash -lc "VIEW=rviz /workspace/src/ftl/docs/experimentos/\
#     gazebo-gui.sh m1 90 sensores_ideais"
# VIZ_ARGS vai direto para o viz.launch.py, por exemplo VIZ_ARGS="rviz:=false" (só o nó).
# Para fechar: docker stop sim-gui (fechar só a janela não para a simulação).
source /opt/ros/jazzy/setup.bash; source /workspace/install/setup.bash
set -uo pipefail
method=${1:?método: m0 ou m1}; world=${2:?mundo: 90, 60 ou 30}
cond=${3:?condição: sensores_ideais ou sensores_campo}
seed=${4:-1}; target=${5:-tractor_3}
view=${VIEW:-gazebo}
case $view in gazebo|ambos) gui=true ;; rviz|layout) gui=false ;;
  *) echo "VIEW desconhecida: $view (gazebo, rviz, ambos ou layout)" >&2; exit 2 ;; esac
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} GZ_PARTITION=gui_$RANDOM
case $method in m0|m1) ;; *) echo "método desconhecido: $method (m0 ou m1)" >&2; exit 2 ;; esac
case $cond in sensores_ideais|sensores_campo) ;;
  *) echo "condição desconhecida: $cond (sensores_ideais ou sensores_campo)" >&2; exit 2 ;; esac
# Os mesmos parâmetros do metodos.sh.
set="world=citrus_farm_${world}.sdf convoy.followers=4 route.enabled=true route.cruise_kmh=10.8"
set+=" sensors.camera_mount=single sensors.profile=nominal degradation.seed=${seed} gui=${gui}"
set+=" ftl.method=${method} sensors.condition=${cond}"
out=/workspace/experiments/tmp/gui_${method}_p${world}_${cond}
mkdir -p "$out"
ros2 launch ftl_bringup experiment.launch.py scenario:=single_120 output:="$out" set:="$set" &
launch=$!
until gz model --list 2>/dev/null | grep -q tractor_4; do sleep 2; done
sleep 5
if [[ $view != gazebo ]]; then
  # O layout no RViz (layout_rviz e layout.rviz), ligado a esta simulação.
  ros2 launch ftl_viz viz.launch.py live:=true world:=citrus_farm_${world} ${VIZ_ARGS:-} \
    > "$out/viz.log" 2>&1 &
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
