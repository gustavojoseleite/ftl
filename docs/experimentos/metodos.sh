#!/usr/bin/env bash
# Campanha m0 × m1 (README, seção "Nomes"): os dois métodos no experimento base, a curva de 90 graus
# com quina viva (citrus_farm_90_reto, raio 0, a pickup reduz a ~2,2 m/s na quina), a 10,8 km/h, com
# 4 tratores, nas condições sensores_ideais e sensores_campo, sementes 1, 2 e 3.
# A semente fixa também o ruído do GNSS do Gazebo, então m0 e m1 recebem os mesmos erros de sensor.
#   m0: sem caminho; cada trator mira o último gnss/fix do veículo da frente (cascata, aim fix)
#   m1: o T1 monta o caminho único do gnss/fix cru da pickup (amostragem + CCMA); todos o seguem
#       ponto a ponto, com tolerância de 0,5 m (aim next_point)
# Nos dois: robot_localization em todo veículo, GNSS a 1 Hz e o mesmo trail_follower. Até a v6, os
# dois seguiam um caminho com visada de 4 m + 1 s·v (aim lookahead), e o m0 montava um caminho
# com os fixes do veículo da frente.
# Rótulos: <método>_p<ângulo>_<condição>, por exemplo m1_p90_sensores_campo. Uma execução que
# termina em `failed` (falha na partida da simulação) é guardada em <campanha>_falhas e refeita
# até 3 vezes. A versão vem em CAMPAIGN, sem padrão, para não cair numa pasta antiga:
#   CAMPAIGN=v4 metodos.sh  (os resultados ficam em experiments/v4)
# METHODS, CONDS, WORLDS e SEEDS mudam a campanha, por exemplo METHODS=m1 WORLDS='90 60 30' para as
# curvas arredondadas (raios de 24, 26 e 30 m).
source /opt/ros/jazzy/setup.bash; source /workspace/install/setup.bash
set -uo pipefail
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-74} GZ_PARTITION=metodos
unset DISPLAY
campaign=${CAMPAIGN:?defina CAMPAIGN, a versão da campanha; por exemplo CAMPAIGN=v4}
root=/workspace/experiments
base='convoy.followers=4 route.enabled=true route.cruise_kmh=10.8'
base+=' sensors.camera_mount=single sensors.profile=nominal'

run() {  # run <método> <mundo> <condição> <sementes>
  local method=$1 w=$2 cond=$3
  ros2 run ftl_experiments run --campaign "$campaign" --root "$root" \
    --set "world=citrus_farm_${w}.sdf ${base} ftl.method=${method} sensors.condition=${cond}" \
    --seeds "$4" --label "${method}_p${w}_${cond}"
}

for w in ${WORLDS:-90_reto}; do
  for cond in ${CONDS:-sensores_ideais sensores_campo}; do
    for method in ${METHODS:-m0 m1}; do
      run "$method" "$w" "$cond" "${SEEDS:-1,2,3}"
    done
  done
done

for attempt in 1 2 3; do
  failed=$(grep -l '^reason: failed' "$root/$campaign"/*/*/run.yaml 2>/dev/null)
  [[ -z $failed ]] && break
  for file in $failed; do
    dir=$(dirname "$file"); seed=$(basename "$dir"); label=$(basename "$(dirname "$dir")")
    mkdir -p "$root/${campaign}_falhas/$label"
    mv "$dir" "$root/${campaign}_falhas/$label/${seed}_$(date +%H%M%S)"
    # <método>_p<ângulo>_<condição>: a condição também tem `_`, então separa pelos dois primeiros.
    method=${label%%_*}; rest=${label#*_}; w=${rest%%_*}; w=${w#p}; cond=${rest#*_}
    echo "refazendo $label/$seed (tentativa $attempt)"
    run "$method" "$w" "$cond" "$seed"
  done
done
