"""
Grava, pela GUI do Gazebo, o vídeo das curvas de uma execução já terminada, a partir do bag.

Diferente do ``b0-gazebo-video.py``, nada aqui roda ao lado da simulação que é medida. A execução
da campanha termina e grava o bag; depois, um Gazebo à parte (o ``gazebo-replay-video.sh`` sobe o
mesmo comboio, com a física pausada) recebe, quadro a quadro, a pose real de cada veículo gravada
em ``/ground_truth/<veículo>/pose``, pelo serviço ``set_pose_vector``. A física nunca anda: os
veículos só são postos onde estavam. Por isso o vídeo não interfere nos resultados, mostra a mesma
execução que as métricas medem e anda no tempo real da simulação, seja qual for o RTF com que ela
rodou. As rodas não giram nem esterçam: só a pose do chassi é reproduzida.

O Gazebo não desenha faixas no chão: a rota ideal e as trajetórias ficam no RViz (``ftl_viz``),
que lê o mesmo bag, ou no vídeo do layout (``layout_video``). Ao lado de cada ``curve_<n>.mp4``
fica um ``curve_<n>.yaml`` com o instante simulado do começo e do fim (``t0``, ``t1``), para o
``layout_video`` casar cada quadro com o mesmo instante. Criar os modelos das faixas durante a gravação congelava o vídeo a cada
segundo. A câmera segue o ``--target`` de cima.

Uso, no contêiner com GUI, com o servidor e o cliente já de pé (o ``.sh`` cuida disso):
``python3 gazebo-replay-video.py <execução> --out <pasta> [--curves 0,1] [--speed 1]``.
"""

import argparse
import bisect
import importlib.util
from pathlib import Path
import time

from ftl_analysis import bag
from ftl_analysis.segments import segments
from ftl_route_driver.routes import route as load_route
from ftl_viz.replay import write_sidecar
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.world_control_pb2 import WorldControl
from gz.transport13 import Node as GzNode
import yaml

HERE = Path(__file__).resolve().parent
BEFORE = 30.0  # o trecho começa com o líder a esta distância da entrada da curva, em m
FPS = 30.0  # quadros por segundo de relógio em que as poses são postas


def _live():
    """O módulo do ``b0-gazebo-video.py``, de onde vêm a janela, a câmera e a gravação."""
    spec = importlib.util.spec_from_file_location('live_video', HERE / 'b0-gazebo-video.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Track:
    """A pose de um veículo ao longo do tempo simulado, interpolada entre as amostras."""

    def __init__(self, samples):
        """Guarda tempo, posição e guinada; as amostras vêm do bag em ordem de tempo."""
        self.t, self.pose = [], []
        for sample in samples:
            p, q = sample.message.pose.position, sample.message.pose.orientation
            self.t.append(sample.time)
            self.pose.append((p.x, p.y, p.z, q.x, q.y, q.z, q.w))

    def at(self, t):
        """A pose no instante ``t``: posição interpolada, orientação da amostra mais próxima."""
        k = bisect.bisect_left(self.t, t)
        if k <= 0:
            return self.pose[0]
        if k >= len(self.t):
            return self.pose[-1]
        t0, t1 = self.t[k - 1], self.t[k]
        a, b = self.pose[k - 1], self.pose[k]
        w = 0.0 if t1 <= t0 else (t - t0) / (t1 - t0)
        position = tuple(a[i] + (b[i] - a[i]) * w for i in range(3))
        return position + (a[3:] if w < 0.5 else b[3:])


def _progress(track, route):
    """``[(t, s)]``: a posição do líder projetada na rota."""
    return [(t, route.project(p[0], p[1])[0]) for t, p in zip(track.t, track.pose)]


def _time_at(progress, s):
    """O primeiro instante em que o líder está entre ``s`` e ``s + 20`` m, ou ``None``.

    A janela evita um salto da projeção, onde a rota passa perto de si mesma.
    """
    for t, value in progress:
        if s <= value < s + 20.0:
            return t
    return None


def main(argv=None):
    """Reproduz as curvas pedidas e grava uma por arquivo, ``curve_<n>.mp4``."""
    parser = argparse.ArgumentParser(description='Replay a finished run in Gazebo and record it.')
    parser.add_argument('run', help='run folder, with config.yaml and bag/')
    parser.add_argument('--out', required=True, help='output folder')
    parser.add_argument('--curves', default='0,1', help='curve indexes; default 0,1')
    parser.add_argument('--target', default='tractor_3', help='model the camera follows')
    parser.add_argument('--height', type=float, default=26.0,
                        help='camera height above the target, in m')
    parser.add_argument('--tail', type=float, default=60.0,
                        help='leader distance past the curve exit when recording stops, in m')
    parser.add_argument('--speed', type=float, default=1.0,
                        help='simulated seconds per wall second; 1 is real time')
    args = parser.parse_args(argv)
    live = _live()
    run = Path(args.run).resolve()
    config = yaml.safe_load((run / 'config.yaml').read_text())
    world = Path(config['world']).stem
    leader = config['convoy']['leader']
    tractors = [f'tractor_{k + 1}' for k in range(config['convoy']['followers'])]
    vehicles = [leader, *tractors]
    out = Path(args.out).resolve()
    out.mkdir(parents=True, exist_ok=True)

    samples = bag.read(run, [f'/ground_truth/{v}/pose' for v in vehicles])
    tracks = {v: Track(sorted(samples[f'/ground_truth/{v}/pose'], key=lambda x: x.time))
              for v in vehicles}
    route = load_route(world)
    progress = _progress(tracks[leader], route)
    parts = [p for p in segments(route) if p.kind == 'curve']

    node = GzNode()
    pause = WorldControl()
    pause.pause = True
    node.request(f'/world/{world}/control', pause, WorldControl, Boolean, 5000)
    window = None
    while window is None:
        window = live._window()
        time.sleep(1.0)

    for index in (int(c) for c in args.curves.split(',')):
        part = parts[index]
        start = _time_at(progress, part.s0 - BEFORE)
        end = _time_at(progress, part.s1 + args.tail)
        if start is None or end is None:
            print(f'curve {index}: the run does not reach it, skipped')
            continue
        _place(node, world, tracks, start)
        time.sleep(1.0)  # a GUI chega à primeira pose antes de a gravação começar
        live._service('/gui/follow', 'gz.msgs.StringMsg', f'data: "{args.target}"')
        live._service('/gui/follow/offset', 'gz.msgs.Vector3d',
                      f'x: -0.5, y: 0.0, z: {args.height}')
        time.sleep(1.0)
        path = out / f'curve_{index}.mp4'
        recorder = live._record(window, path, int(FPS))
        wall0 = time.monotonic()
        t = start
        while t < end:
            t = start + (time.monotonic() - wall0) * args.speed
            _place(node, world, tracks, t)
            time.sleep(max(0.0, 1.0 / FPS - (time.monotonic() - wall0) % (1.0 / FPS)))
        recorder.communicate(b'q')
        # O instante simulado do começo e do fim, para o layout_video casar cada quadro.
        write_sidecar(path.with_suffix('.yaml'), start, t, FPS, args.target)
        print(f'curve {index}: {t - start:.1f} s simulated, saved {path}')


def _place(node, world, tracks, t):
    """Põe todos os veículos na pose do instante ``t``, num pedido só."""
    request = Pose_V()
    for name, track in tracks.items():
        x, y, z, qx, qy, qz, qw = track.at(t)
        pose = request.pose.add()
        pose.name = name
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        pose.orientation.x, pose.orientation.y = qx, qy
        pose.orientation.z, pose.orientation.w = qz, qw
    node.request(f'/world/{world}/set_pose_vector', request, Pose_V, Boolean, 1000)


if __name__ == '__main__':
    main()
