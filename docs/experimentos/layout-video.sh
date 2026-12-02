#!/bin/bash
# Monta o vídeo do comboio de uma execução já terminada, só a partir do bag: o Gazebo reproduzido
# (gazebo-replay-video.sh) à esquerda e, à direita, a vista de cima, o erro lateral ao longo da
# rota e a tabela do erro decomposto (ros2 run ftl_viz layout_video).
# Uso, na raiz do workspace, com tela e sem campanha rodando:
#   docker/run.sh --name layout-video bash -lc "/workspace/src/ftl/docs/experimentos/\
#     layout-video.sh experiments/v3/b0_p90_field/1 experiments/tmp/layout/b0_p90_field"
# A execução e a pasta de saída são relativas ao workspace. Opções: --curves 0,1 (padrão) e
# --target tractor_3 (padrão), que valem para as duas etapas, e --height 45 (padrão), a altura
# da câmera do Gazebo sobre o alvo, em m, alta o bastante para o comboio inteiro caber.
# Saída: <pasta>/gazebo/curve_<n>.{mp4,yaml}, <pasta>/layout_<n>.mp4 e <pasta>/layout.mp4.
source /opt/ros/jazzy/setup.bash; source /workspace/install/setup.bash
set -uo pipefail
here=/workspace/src/ftl/docs/experimentos
run=${1:?o primeiro argumento é a pasta da execução, relativa ao workspace}
out=${2:?o segundo argumento é a pasta de saída, relativa ao workspace}
shift 2
curves=0,1
target=tractor_3
height=45
while [ $# -gt 0 ]; do
  case "$1" in
    --curves) curves=$2; shift 2 ;;
    --target) target=$2; shift 2 ;;
    --height) height=$2; shift 2 ;;
    *) echo "opção desconhecida: $1" >&2; exit 2 ;;
  esac
done
"$here/gazebo-replay-video.sh" "$run" "$out/gazebo" --curves "$curves" --target "$target" \
  --height "$height"
ros2 run ftl_viz layout_video "/workspace/$run" --gazebo "/workspace/$out/gazebo" \
  --out "/workspace/$out" --curves "$curves" --target "$target"
