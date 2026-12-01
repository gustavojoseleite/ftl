"""
O que o ``viz.launch.py`` sobe, sem ``launch``: o nó, o ``ros2 bag play`` e o trilho do E1.

``bag_plan`` lê o ``config.yaml`` de uma execução gravada pelo ``ftl_experiments``;
``live_plan`` recebe a configuração nos argumentos, para uma simulação que já está rodando.
"""

from pathlib import Path

import yaml


def _params(leader, followers, world, follower, route, estimate, target):
    return {'leader': leader, 'followers': int(followers), 'world': Path(world).stem,
            'follower': follower, 'route': bool(route), 'estimate': bool(estimate),
            'target': target, 'use_sim_time': True}


def bag_plan(run, rate=1.0, start=0.0, estimate=False, target='tractor_3', default_params=''):
    """
    Planeja a reprodução de uma execução.

    Args:
        run: Pasta da execução, com ``config.yaml`` e ``bag/``.
        rate: Velocidade do ``ros2 bag play``.
        start: Segundos do bag pulados no começo.
        estimate: Se desenha a trajetória estimada.
        target: Trator da camada ``distance``.
        default_params: Arquivo de parâmetros do FTL quando a execução não deu um.

    Returns:
        ``{'params': dict, 'bag': [comando], 'trail_publisher': dict ou None}``. O
        ``trail_publisher`` (só no E1) tem ``namespace``, ``leader`` e ``params_file``.

    Raises:
        FileNotFoundError: Se a pasta não tem ``config.yaml``.
    """
    run = Path(run)
    config = yaml.safe_load((run / 'config.yaml').read_text())
    convoy, ftl = config['convoy'], config.get('ftl', {})
    follower = ftl.get('follower', 'pure_pursuit')
    params = _params(convoy['leader'], convoy['followers'], config['world'], follower,
                     config.get('route', {}).get('enabled', False), estimate, target)
    bag = ['ros2', 'bag', 'play', str(run / 'bag'), '--clock', '--rate', str(float(rate)),
           '--start-offset', str(float(start))]
    trail = None
    if follower == 'trail':
        trail = {'namespace': 'tractor_1', 'leader': f"/{convoy['leader']}",
                 'params_file': ftl.get('params_file') or default_params}
    return {'params': params, 'bag': bag, 'trail_publisher': trail}


def live_plan(leader='pickup', followers=4, world='citrus_farm_90', follower='trail',
              route=True, estimate=False, target='tractor_3'):
    """Planeja a visualização de uma simulação que já está rodando: só o nó, sem bag."""
    return {'params': _params(leader, followers, world, follower, route, estimate, target),
            'bag': None, 'trail_publisher': None}
