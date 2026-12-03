"""
As camadas do ``convoy_viz``: geometria, cores e marcadores, sem nó.

Cada veículo tem uma cor própria, a mesma na caixinha e na linha executada: o líder em cinza e os
tratores em cores bem distintas (laranja, verde, roxo, azul). A trajetória que o líder envia é
preta e tracejada. Todo ponto desenhado é a antena GNSS projetada no chão, como no
``ftl_analysis`` (``geometry.ANTENNA``).
"""

import math

from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker

ROUTE = '#bdbcb6'
LEADER = '#7a7974'
SENT = '#1f1f1f'
TRACTORS = ['#e8743b', '#2a9d4b', '#8a4fbf', '#1f6fd1']
# Tamanho de cada tipo de veículo, (comprimento, largura, altura) em m; o líder é a pickup.
SIZES = {'leader': (5.33, 2.0, 1.8), 'tractor': (3.60, 2.2, 2.6)}
# Centro do corpo à frente da base (o centro do eixo traseiro), em m: metade do comprimento menos
# o balanço traseiro (robot_description, params.xacro).
BODY = {'leader': 5.33 / 2 - 1.12, 'tractor': 3.60 / 2 - 0.85}
# A antena à frente da base, em m; os mesmos valores de ftl_analysis.geometry.ANTENNA.
ANTENNA = {'leader': 1.545, 'tractor': 1.075}


def kind(vehicle):
    """O tipo do veículo: ``tractor`` para ``tractor_<n>``, ``leader`` para o resto."""
    return 'tractor' if vehicle.startswith('tractor_') else 'leader'


def ahead(vehicle, x, y, yaw, distance):
    """O ponto ``distance`` m à frente de ``(x, y)`` no rumo ``yaw``."""
    return x + distance * math.cos(yaw), y + distance * math.sin(yaw)


def antenna(vehicle, x, y, yaw):
    """Dá a antena projetada no chão, a partir da pose da base."""
    return ahead(vehicle, x, y, yaw, ANTENNA[kind(vehicle)])


def shift_forward(points, distance):
    """
    Anda cada ponto de uma linha ``distance`` m no rumo dela.

    O rumo de cada ponto é o do segmento que sai dele (o último usa o que chega). Serve para levar
    um caminho da base à antena: se a base segue o caminho, a antena segue o caminho deslocado.

    Args:
        points: A linha, ``[(x, y)]``.
        distance: Quanto andar, em m.

    Returns:
        A linha deslocada; com menos de dois pontos, a própria linha.
    """
    if len(points) < 2:
        return list(points)
    result = []
    for k, (x, y) in enumerate(points):
        a, b = (points[k], points[k + 1]) if k + 1 < len(points) else (points[k - 1], points[k])
        heading = math.atan2(b[1] - a[1], b[0] - a[0])
        result.append((x + distance * math.cos(heading), y + distance * math.sin(heading)))
    return result


class Rms:
    """A raiz da média dos quadrados de uma série; ``None`` não entra."""

    def __init__(self):
        """Começa vazio."""
        self.total, self.count = 0.0, 0

    def add(self, value):
        """Acrescenta um valor, se não é ``None``."""
        if value is not None:
            self.total += value * value
            self.count += 1

    def value(self):
        """O RMS até aqui, ou ``None`` sem valores."""
        return math.sqrt(self.total / self.count) if self.count else None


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


def before_start(points, x, y):
    """
    Diz se o trator em ``(x, y)`` ainda não chegou à linha recebida.

    Vale quando a linha tem menos de dois pontos (sem rumo) ou quando ``(x, y)`` fica atrás do
    primeiro ponto, no rumo do primeiro segmento, como na partida. Aí a distância até a ponta
    não é erro de seguimento: ``ideal>receb`` e ``receb>exec`` ficam em branco e fora do RMS.
    """
    if len(points) < 2:
        return True
    (ax, ay), (bx, by) = points[0], points[1]
    return (x - ax) * (bx - ax) + (y - ay) * (by - ay) < 0.0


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
    """Dá a cor de um veículo: uma por ``tractor_<n>``, cinza para o líder."""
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


def _cell(value):
    return '  -  ' if value is None else f'{value:.2f}'


def panel_text(rows):
    """
    O texto do painel: legenda e o erro decomposto de cada trator, só com ASCII.

    Args:
        rows: ``[(trator, agora, rms)]``; ``agora`` e ``rms`` são ``(ideal_receb, receb_exec,
            ideal_exec)`` em m, com ``None`` sem dados.

    Returns:
        A legenda, a tabela do instante e a do RMS desde o início.
    """
    head = 'ideal>receb   receb>exec   ideal>exec'
    lines = ['- - - enviada pela pickup     ____ executada (cor do veiculo)',
             f'erro (m) agora    {head}']
    for label, column in (('agora', 1), ('RMS', 2)):
        if label == 'RMS':
            lines.append(f'RMS desde o inicio  {head}')
        for row in rows:
            tractor, values = row[0], row[column]
            name = 'T' + tractor.split('_')[-1] if tractor.startswith('tractor_') else tractor
            if all(v is None for v in values):
                lines.append(f'{name}   sem dados')
            else:
                lines.append(f'{name}   ' + '        '.join(_cell(v) for v in values))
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
    """Um ``CUBE`` do tamanho do veículo, sobre o corpo, com a base em ``(x, y, heading)``."""
    length, width, height = SIZES[kind(vehicle)]
    cx, cy = ahead(vehicle, x, y, heading, BODY[kind(vehicle)])
    marker = _marker(ns, ident, Marker.CUBE, color_of(vehicle), frame, alpha)
    marker.pose.position.x, marker.pose.position.y = float(cx), float(cy)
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
