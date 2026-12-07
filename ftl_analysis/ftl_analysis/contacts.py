"""
Marca no ``run.yaml`` a aproximação crítica entre vizinhos de cada execução (``contact``).

    ros2 run ftl_analysis contacts <pasta da campanha ou da execução> [...]

Lê o ``ftl/state`` de cada veículo no bag e grava o bloco ``closest``: a menor distância de cada
trator ao da frente, o instante e a lista ``contact`` dos que passaram abaixo de
``CONTACT_DISTANCE``. O executor de campanhas (``ftl_experiments run``) já grava esse bloco ao fim
de cada execução; este comando serve para as campanhas antigas.
"""

import argparse
from pathlib import Path

from ftl_analysis.bag import read
from ftl_analysis.contact import closest_approach, summary
import yaml


def vehicles(config):
    """O líder e os tratores do ``config.yaml``, em ordem."""
    convoy = config['convoy']
    return [convoy['leader']] + [f'tractor_{i + 1}' for i in range(convoy['followers'])]


def measure(folder):
    """Devolve o bloco ``closest`` de uma execução, lido do bag."""
    folder = Path(folder)
    order = vehicles(yaml.safe_load((folder / 'config.yaml').read_text(encoding='utf-8')))
    data = read(folder, [f'/{v}/ftl/state' for v in order])
    tracks = {}
    for v in order:
        samples = data.get(f'/{v}/ftl/state', [])
        tracks[v] = [(s.time, s.message.pose.pose.position.x, s.message.pose.pose.position.y)
                     for s in samples]
    start = min((t[0][0] for t in tracks.values() if t), default=0.0)
    return summary(closest_approach(tracks, order), start)


def record(folder):
    """Grava o bloco ``closest`` no ``run.yaml`` da execução e o devolve."""
    folder = Path(folder)
    run = folder / 'run.yaml'
    data = yaml.safe_load(run.read_text(encoding='utf-8'))
    data['closest'] = measure(folder)
    run.write_text(yaml.safe_dump(data, sort_keys=False), encoding='utf-8')
    return data['closest']


def main(argv=None):
    """Grava o bloco ``closest`` em cada execução das pastas dadas."""
    parser = argparse.ArgumentParser(description='Record the closest approach between neighbours.')
    parser.add_argument('folders', nargs='+', help='campaign or run folders')
    args = parser.parse_args(argv)
    for folder in map(Path, args.folders):
        runs = [folder] if (folder / 'run.yaml').exists() else sorted(
            p.parent for p in folder.glob('*/*/run.yaml'))
        for run in runs:
            if not (run / 'bag').exists():
                continue
            closest = record(run)
            mark = ' '.join(closest['contact']) or '-'
            dist = ' '.join(f"{v['distance']:.1f}" for v in closest['vehicles'].values())
            print(f'{run} contato: {mark}  menores distâncias: {dist}', flush=True)


if __name__ == '__main__':
    main()
