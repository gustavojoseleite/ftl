#!/bin/bash
# Grava o vídeo das curvas de uma execução já terminada, reproduzindo o bag num Gazebo à parte.
# Uso, na raiz do workspace e com tela, depois da campanha (nada mais rodando):
#   docker/run.sh --name replay-video bash -lc "/workspace/src/ftl/docs/experimentos/\
#     gazebo-replay-video.sh <execução> <pasta> [--curves 0,1]"
# A execução e a pasta dos vídeos são relativas ao workspace (por exemplo,
# experiments/comparativa_v4/e1_p90_c0/1 e experiments/videos_v4/e1_p90_c0); os argumentos
# seguintes vão para o gazebo-replay-video.py. Eles vêm na linha de comando porque o
# docker/run.sh não repassa variáveis de ambiente ao contêiner.
# Sobe o mesmo comboio da execução (os argumentos saem do config.yaml dela), com o servidor sem
# tela, abre o cliente gráfico e põe os veículos, quadro a quadro, nas poses gravadas. A física
# fica pausada: a execução medida não é refeita nem tocada.
source /opt/ros/jazzy/setup.bash; source /workspace/install/setup.bash
for _ in 1 2 3; do
  pip install -q --no-cache-dir --break-system-packages --user imageio-ffmpeg==0.8.1 \
    python-xlib==0.33 && break
done
set -uo pipefail
here=/workspace/src/ftl/docs/experimentos
run=/workspace/${1:?o primeiro argumento é a pasta da execução, relativa ao workspace}
out=/workspace/${2:?o segundo argumento é a pasta dos vídeos, relativa ao workspace}
shift 2
mkdir -p "$out"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-76} GZ_PARTITION=replay_$RANDOM
args=$(python3 - "$run/config.yaml" <<'PY'
import sys, yaml
from ftl_bringup.scenario import convoy_arguments
config = yaml.safe_load(open(sys.argv[1]))
config['gui'] = False
print(' '.join(f'{k}:={v}' for k, v in convoy_arguments(config).items()))
PY
)
echo "convoy: $args" | tee "$out/replay.log"
(unset DISPLAY; setsid ros2 launch agri_gz_bringup convoy.launch.py $args) \
  >> "$out/replay.log" 2>&1 &
convoy=$!
last=tractor_$(python3 -c "import yaml, sys
print(yaml.safe_load(open(sys.argv[1]))['convoy']['followers'])" "$run/config.yaml")
until gz model --list 2>/dev/null | grep -q "$last"; do sleep 2; done
sleep 5
gz sim -g --gui-config "$here/b0-gazebo-gui.config" > "$out/gui.log" 2>&1 &
gui=$!
python3 "$here/gazebo-replay-video.py" "$run" --out "$out" "$@"
kill -INT "$gui" 2>/dev/null; kill -INT -"$convoy" 2>/dev/null; sleep 10
kill -KILL -"$convoy" 2>/dev/null; pkill -KILL -f "gz sim" 2>/dev/null
ls -la "$out"
