# Roda um caso com Gazebo e RViz e mede o RTF nas curvas: run_case.sh <caso> <rótulo>
# (o gravador, se houver, é ligado à parte). Para o contêiner ao fim.
set -u
case=$1; label=$2
cd /home/gustavo/dev/ros2
mkdir -p experiments/tmp/rtf
rm -f experiments/tmp/rtf/${case}_${label}_probe.log
docker/run.sh --name sim-gui bash -lc "VIEW=ambos /workspace/src/ftl/docs/experimentos/gazebo-gui.sh $case 90 field" > experiments/tmp/rtf/${case}_${label}_sim.log 2>&1 &
until docker ps --format '{{.Names}}' | grep -q '^sim-gui$'; do sleep 2; done
docker exec sim-gui bash -lc "source /workspace/install/setup.bash; python3 /workspace/experiments/tmp/rtf_probe.py /workspace/experiments/tmp/rtf/${case}_${label}.yaml 0,1" 2>&1 | tee experiments/tmp/rtf/${case}_${label}_probe.log
docker stop sim-gui > /dev/null
until ! docker ps -a --format '{{.Names}}' | grep -q '^sim-gui$'; do sleep 2; done
