r"""
Monta o vídeo do comboio de uma execução já terminada, só a partir do bag.

    ros2 run ftl_viz layout_video <execução> --gazebo <pasta do replay> --out <pasta> \\
        [--curves 0,1] [--target tractor_3]

Para cada curva, junta o quadro do Gazebo (``curve_<n>.mp4`` do ``gazebo-replay-video.py``,
recortado numa faixa central de ``GAZEBO_ASPECT`` de largura por altura,
com o instante simulado do começo e do fim no ``curve_<n>.yaml``) e o desenho do ``layout``
(vista de cima, erro lateral ao longo da rota e tabela) do mesmo instante, e grava
``layout_<n>.mp4``; no fim, ``layout.mp4`` com as curvas em sequência. Sem ``--gazebo``, o vídeo
é só o desenho, no trecho de cada curva tirado do bag. Nada disto roda ao lado da simulação.
"""

import argparse
from pathlib import Path
import subprocess

from ftl_viz import layers, layout, replay
import yaml


def _ffmpeg():
    import imageio_ffmpeg
    return imageio_ffmpeg


def load_scene(run, target, step=0.2):
    """
    Lê o bag de uma execução e monta a ``layout.Scene``.

    Args:
        run: A pasta da execução, com ``config.yaml`` e ``bag/``.
        target: O veículo que a câmera do Gazebo segue.
        step: Distância mínima, em m, entre dois pontos guardados de cada trajetória.

    Returns:
        ``(scene, route, leader_track)``.
    """
    from ftl_analysis import bag
    from ftl_route_driver.routes import route as load_route
    run = Path(run)
    config = yaml.safe_load((run / 'config.yaml').read_text())
    convoy = config['convoy']
    follower = config.get('ftl', {}).get('follower', 'pure_pursuit')
    names = layers.vehicles(convoy['leader'], convoy['followers'])
    topics = [f'/ground_truth/{v}/pose' for v in names] + [f'/{v}/ftl/state' for v in names]
    samples = bag.read(run, topics)
    real = {v: replay.Track.from_samples(samples.get(f'/ground_truth/{v}/pose', []), step)
            for v in names}
    estimates = {v: replay.Track.from_samples(samples.get(f'/{v}/ftl/state', []), step=0.0)
                 for v in names}
    route = load_route(Path(config['world']).stem)
    scene = layout.Scene.build(route, names, follower, real, estimates, target)
    return scene, route, real[names[0]]


GAZEBO_ASPECT = 0.8  # largura ÷ altura da faixa central do Gazebo que entra no quadro


def _frames(path, height):
    """Os quadros do Gazebo na altura pedida, recortados no centro (``GAZEBO_ASPECT``)."""
    import numpy as np
    width = 2 * round(height * GAZEBO_ASPECT / 2)
    reader = _ffmpeg().read_frames(
        str(path), output_params=['-vf', f'scale=-2:{height},crop={width}:{height}'])
    meta = next(reader)
    width, rows = meta['size'][0], meta['size'][1]
    for data in reader:
        yield np.frombuffer(data, np.uint8).reshape(rows, width, 3)


def _count(path):
    """Quantos quadros o vídeo tem."""
    count, _ = _ffmpeg().count_frames_and_secs(str(path))
    return count


def render_curve(scene, out, times, gazebo=None, width=1376, height=1080, fps=30):
    """
    Grava o vídeo de uma curva.

    Args:
        scene: A ``layout.Scene``.
        out: O arquivo ``.mp4``.
        times: O instante simulado de cada quadro.
        gazebo: O ``curve_<n>.mp4`` do replay, com um quadro por instante, ou ``None``.
        width: Largura do desenho, em pixels.
        height: Altura do quadro, em pixels.
        fps: Quadros por segundo do vídeo.
    """
    renderer = layout.Renderer(scene, width=width, height=height)
    left = _frames(gazebo, height) if gazebo else None
    writer = None
    for t in times:
        frame = layout.compose(next(left, None) if left else None, renderer.frame(float(t)))
        if writer is None:
            writer = _ffmpeg().write_frames(
                str(out), (frame.shape[1], frame.shape[0]), fps=fps, codec='libx264',
                quality=None, bitrate=None, macro_block_size=2,
                output_params=['-crf', '20', '-preset', 'veryfast'])
            writer.send(None)
        writer.send(frame.tobytes())
    if writer is not None:
        writer.close()


def main(argv=None):
    """Grava ``layout_<n>.mp4`` por curva e ``layout.mp4`` com todas."""
    parser = argparse.ArgumentParser(description='Compose the convoy video from a run bag.')
    parser.add_argument('run', help='run folder, with config.yaml and bag/')
    parser.add_argument('--out', required=True, help='output folder')
    parser.add_argument('--gazebo', default='', help='folder with curve_<n>.mp4 and .yaml')
    parser.add_argument('--curves', default='0,1', help='curve indexes; default 0,1')
    parser.add_argument('--target', default='tractor_3', help='vehicle the Gazebo camera follows')
    parser.add_argument('--fps', type=int, default=30, help='frames per second without Gazebo')
    args = parser.parse_args(argv)
    out = Path(args.out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    print(f'reading {args.run}', flush=True)
    scene, route, leader = load_scene(args.run, args.target)
    made = []
    for index in (int(c) for c in args.curves.split(',')):
        gazebo = Path(args.gazebo) / f'curve_{index}.mp4' if args.gazebo else None
        if gazebo is not None and gazebo.exists():
            side = replay.read_sidecar(gazebo.with_suffix('.yaml'))
            times, fps = replay.frame_times(side['t0'], side['t1'], _count(gazebo)), side['fps']
        else:
            window = replay.curve_window(route, leader, index)
            if window is None:
                print(f'curve {index}: the run does not reach it, skipped', flush=True)
                continue
            gazebo, fps = None, args.fps
            times = replay.frame_times(*window, round((window[1] - window[0]) * fps) + 1)
        path = out / f'layout_{index}.mp4'
        render_curve(scene, path, times, gazebo, fps=fps)
        made.append(path)
        print(f'curve {index}: {len(times)} frames, saved {path}', flush=True)
    if made:
        listing = out / 'layout.txt'
        listing.write_text(''.join(f"file '{p}'\n" for p in made))
        subprocess.run([_ffmpeg().get_ffmpeg_exe(), '-y', '-loglevel', 'error', '-f', 'concat',
                        '-safe', '0', '-i', str(listing), '-c', 'copy', str(out / 'layout.mp4')],
                       check=True)
        listing.unlink()
        print(f'saved {out / "layout.mp4"}', flush=True)


if __name__ == '__main__':
    main()
