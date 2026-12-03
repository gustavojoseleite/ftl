"""
O que o ``viz.launch.py`` sobe, sem ``launch``: os parâmetros do ``layout_rviz`` e o bag.

``bag_plan`` lê o ``config.yaml`` de uma execução gravada pelo ``ftl_experiments``;
``live_plan`` recebe a configuração nos argumentos, para uma simulação que já está rodando.
"""

from pathlib import Path

import yaml


def _params(leader, followers, world):
    return {'leader': leader, 'followers': int(followers), 'world': Path(world).stem,
            'use_sim_time': True}


def bag_plan(run, rate=1.0, start=0.0):
    """
    Planeja a reprodução de uma execução.

    Args:
        run: Pasta da execução, com ``config.yaml`` e ``bag/``.
        rate: Velocidade do ``ros2 bag play``.
        start: Segundos do bag pulados no começo.

    Returns:
        ``{'params': dict, 'bag': [comando]}``: os parâmetros do ``layout_rviz`` (líder, número
        de tratores e mundo da execução) e o ``ros2 bag play --clock``.

    Raises:
        FileNotFoundError: Se a pasta não tem ``config.yaml``.
    """
    run = Path(run)
    config = yaml.safe_load((run / 'config.yaml').read_text())
    convoy = config['convoy']
    bag = ['ros2', 'bag', 'play', str(run / 'bag'), '--clock', '--rate', str(float(rate)),
           '--start-offset', str(float(start))]
    return {'params': _params(convoy['leader'], convoy['followers'], config['world']),
            'bag': bag}


def live_plan(leader='pickup', followers=4, world='citrus_farm_90'):
    """Planeja a visualização de uma simulação que já está rodando: só o nó, sem bag."""
    return {'params': _params(leader, followers, world), 'bag': None}
