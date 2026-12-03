"""
Um comboio sintético numa rota com uma curva, para os testes do layout no RViz.

A pickup começa em ``s`` = 30 m da rota, o ``tractor_1`` em 20 m (0,2 m à esquerda) e o
``tractor_2`` em 10 m (0,3 m à direita), todos a 3 m/s, com uma pose a cada 0,1 s.
"""

import math

from ftl_route_driver.routes import Route
from ftl_viz import live

NAMES = ['pickup', 'tractor_1', 'tractor_2']
STARTS = {'pickup': 30.0, 'tractor_1': 20.0, 'tractor_2': 10.0}
OFFSETS = {'pickup': 0.0, 'tractor_1': 0.2, 'tractor_2': -0.3}


def route():
    """Dá a rota: reta de 100 m, curva de 90° com raio de 30 m e reta de 150 m."""
    return Route([('straight', 100.0), ('turn', 90.0, 30.0), ('straight', 150.0)],
                 (0.0, 0.0, 0.0))


def poses(path=None, count=900):
    """Dá as poses da base, ``[(t, veículo, x, y, rumo)]``, em ordem de tempo."""
    path = path or route()
    result = []
    for k in range(count):
        for v in NAMES:
            s = min(STARTS[v] + 0.3 * k, path.length)
            x, y, heading = path.at(s)
            offset = OFFSETS[v]
            result.append((k / 10.0, v, x - offset * math.sin(heading),
                           y + offset * math.cos(heading), heading))
    return result


def scene():
    """Monta a ``live.LiveScene`` com todas as poses."""
    path = route()
    built = live.LiveScene(path, NAMES)
    for t, v, x, y, heading in poses(path):
        built.add_truth(v, t, x, y, heading)
    return built
