"""
As camadas do ``convoy_viz``: geometria, cores e marcadores, sem nó.

As cores são as das figuras do artigo (``comparativa-figuras.py``): a rota ideal em cinza claro,
o líder em cinza escuro e os tratores na rampa de azuis, do T1 (claro) ao T4 (escuro).
"""

import math

from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker

ROUTE = '#bdbcb6'
LEADER = '#52514e'
TRACTORS = ['#6da7ec', '#3987e5', '#1c5cab', '#0d366b']
# Tamanho de cada tipo de veículo, (comprimento, largura, altura) em m; o líder é a pickup.
SIZES = {'leader': (5.3, 2.0, 1.8), 'tractor': (4.3, 2.2, 2.6)}


class Polyline:
    """Uma trajetória que cresce: guarda um ponto novo a cada ``step`` metros andados."""

    def __init__(self, step=0.15, chunk=500):
        """Guarda o passo, em m, e o tamanho dos pedaços, em pontos."""
        self.step = step
        self.chunk = chunk
        self.points = []

    def add(self, x, y):
        """Acrescenta ``(x, y)`` se ele está a ``step`` ou mais do último; diz se acrescentou."""
        if self.points and math.dist(self.points[-1], (x, y)) < self.step:
            return False
        self.points.append((x, y))
        return True

    def chunks(self):
        """Divide os pontos em pedaços de até ``chunk`` pontos, que dividem a junta."""
        size = self.chunk - 1
        result = []
        start = 0
        while start < len(self.points) - 1 or not result:
            result.append(self.points[start:start + self.chunk])
            start += size
            if start >= len(self.points) - 1:
                break
        return result

    def open_chunk(self):
        """O índice do último pedaço, o único que ainda muda."""
        return max(0, len(self.chunks()) - 1)


def dashes(points, length=0.5):
    """
    Tracejado de uma linha: traços e vãos alternados de ``length`` metros.

    Args:
        points: A linha, ``[(x, y)]``.
        length: O tamanho do traço e do vão, em m.

    Returns:
        Os traços, ``[((x0, y0), (x1, y1))]``, para um ``LINE_LIST``.
    """
    result = []
    if len(points) < 2:
        return result
    drawing, remain, start = True, length, points[0]
    for a, b in zip(points, points[1:]):
        size, pos = math.dist(a, b), 0.0
        while size - pos >= remain - 1e-9 and size > 0.0:
            pos += remain
            point = (a[0] + (b[0] - a[0]) * pos / size, a[1] + (b[1] - a[1]) * pos / size)
            if drawing:
                result.append((start, point))
            start, drawing, remain = point, not drawing, length
        remain -= size - pos
    if drawing and remain < length - 1e-9:
        result.append((start, points[-1]))
    return result


def nearest(points, x, y):
    """
    O ponto de uma linha mais próximo de ``(x, y)``.

    Args:
        points: A linha, ``[(x, y)]``.
        x: Posição em X, em m.
        y: Posição em Y, em m.

    Returns:
        ``(distância, (px, py))``, ou ``None`` com a linha vazia.
    """
    if not points:
        return None
    if len(points) == 1:
        return math.dist(points[0], (x, y)), points[0]
    best = None
    for (ax, ay), (bx, by) in zip(points, points[1:]):
        dx, dy = bx - ax, by - ay
        length2 = dx * dx + dy * dy
        t = 0.0 if length2 == 0.0 else min(max(((x - ax) * dx + (y - ay) * dy) / length2, 0.0),
                                           1.0)
        point = (ax + t * dx, ay + t * dy)
        distance = math.dist(point, (x, y))
        if best is None or distance < best[0]:
            best = (distance, point)
    return best


def rgba(color, alpha=1.0):
    """``'#rrggbb'`` em ``(r, g, b, a)``, de 0 a 1."""
    return (int(color[1:3], 16) / 255, int(color[3:5], 16) / 255, int(color[5:7], 16) / 255,
            alpha)


def color_of(vehicle):
    """Dá a cor de um veículo: a rampa de azuis para ``tractor_<n>``, cinza escuro para o líder."""
    if vehicle.startswith('tractor_'):
        return TRACTORS[(int(vehicle.split('_')[1]) - 1) % len(TRACTORS)]
    return LEADER


def vehicles(leader, followers):
    """Os veículos do comboio, do líder ao último trator."""
    return [leader] + [f'tractor_{k + 1}' for k in range(followers)]


def received_sources(leader, followers, follower):
    """
    De onde vem a trajetória recebida por cada trator.

    Args:
        leader: Nome do líder.
        followers: Número de tratores.
        follower: ``trail`` (E1) ou ``pure_pursuit`` (B0).

    Returns:
        ``{trator: (tipo, tópico)}``: no E1, ``('trail', '/tractor_1/ftl/trail')`` para todos;
        na B0, ``('state', '/<veículo da frente>/ftl/state')``.

    Raises:
        ValueError: Se ``follower`` não é ``trail`` nem ``pure_pursuit``.
    """
    names = vehicles(leader, followers)
    if follower == 'trail':
        return {t: ('trail', f'/{names[1]}/ftl/trail') for t in names[1:]}
    if follower == 'pure_pursuit':
        return {t: ('state', f'/{ahead}/ftl/state') for ahead, t in zip(names, names[1:])}
    raise ValueError(f'follower: {follower!r} is not trail or pure_pursuit')


def yaw(x, y, z, w):
    """O rumo de um quatérnio, em rad."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def amplify(received, x, y, gain, window=400):
    """
    O ponto real ``(x, y)`` com o afastamento da recebida multiplicado por ``gain``.

    Args:
        received: A trajetória recebida, ``[(x, y)]``.
        x: Posição real em X, em m.
        y: Posição real em Y, em m.
        gain: O ganho do afastamento; 1 devolve o próprio ponto.
        window: Quantos dos últimos pontos da recebida entram na busca do mais próximo.

    Returns:
        ``q + gain·(p − q)``, com ``q`` o ponto mais próximo da recebida, ou ``None`` sem ela.
    """
    found = nearest(received[-window:], x, y)
    if found is None:
        return None
    qx, qy = found[1]
    return qx + gain * (x - qx), qy + gain * (y - qy)


def panel_text(rows, gain):
    """
    O texto do painel das distâncias, só com ASCII (a fonte do RViz não tem o resto).

    Args:
        rows: ``[(trator, real_recebida, recebida_ideal)]``, em m; ``None`` é sem dados.
        gain: O ganho da camada ``offset``, que vai na primeira linha.

    Returns:
        Uma linha de título e uma por trator, ``T<n>  real-receb 0.07 m  receb-ideal 0.05 m``.
    """
    lines = [f'offset x{gain:g}']
    for tractor, real_received, received_ideal in rows:
        name = 'T' + tractor.split('_')[-1] if tractor.startswith('tractor_') else tractor
        if real_received is None or received_ideal is None:
            lines.append(f'{name}  sem dados')
        else:
            lines.append(f'{name}  real-receb {real_received:.2f} m  '
                         f'receb-ideal {received_ideal:.2f} m')
    return '\n'.join(lines)


def _marker(ns, ident, kind, color, frame, alpha=1.0):
    marker = Marker()
    marker.header.frame_id = frame
    marker.ns, marker.id, marker.type, marker.action = ns, ident, kind, Marker.ADD
    marker.pose.orientation.w = 1.0
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = rgba(color, alpha)
    return marker


def _point(x, y, z):
    point = Point()
    point.x, point.y, point.z = float(x), float(y), float(z)
    return point


def line_marker(ns, ident, points, color, width, frame, z=0.0, alpha=1.0):
    """Um ``LINE_STRIP`` pelos ``points``, à altura ``z``."""
    marker = _marker(ns, ident, Marker.LINE_STRIP, color, frame, alpha)
    marker.scale.x = float(width)
    marker.points = [_point(x, y, z) for x, y in points]
    return marker


def dash_marker(ns, ident, segments, color, width, frame, z=0.0, alpha=1.0):
    """Um ``LINE_LIST`` com os traços de ``dashes``."""
    marker = _marker(ns, ident, Marker.LINE_LIST, color, frame, alpha)
    marker.scale.x = float(width)
    for a, b in segments:
        marker.points += [_point(*a, z), _point(*b, z)]
    return marker


def box_marker(ns, ident, vehicle, x, y, heading, frame, alpha=0.8):
    """Um ``CUBE`` do tamanho do veículo, na pose ``(x, y, heading)``."""
    length, width, height = SIZES['tractor' if vehicle.startswith('tractor_') else 'leader']
    marker = _marker(ns, ident, Marker.CUBE, color_of(vehicle), frame, alpha)
    marker.pose.position.x, marker.pose.position.y = float(x), float(y)
    marker.pose.position.z = height / 2.0
    marker.pose.orientation.z = math.sin(heading / 2.0)
    marker.pose.orientation.w = math.cos(heading / 2.0)
    marker.scale.x, marker.scale.y, marker.scale.z = length, width, height
    return marker


def text_marker(ns, ident, text, x, y, frame, z=5.0, size=1.6, color='#1f1f1f'):
    """Um texto que sempre olha para a câmera, em ``(x, y, z)``."""
    marker = _marker(ns, ident, Marker.TEXT_VIEW_FACING, color, frame)
    marker.pose.position.x, marker.pose.position.y = float(x), float(y)
    marker.pose.position.z = float(z)
    marker.scale.z = float(size)
    marker.text = text
    return marker
