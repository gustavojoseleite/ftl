"""
As peças do layout no RViz: geometria, cores e marcadores, sem nó.

Cada veículo tem uma cor própria, a mesma na caixa, no rastro e no gráfico: o líder em cinza e os
tratores em cores bem distintas (laranja, verde, roxo, azul); o caminho da pickup é preto. Todo
ponto desenhado é a antena GNSS projetada no chão, como no ``ftl_analysis``
(``geometry.ANTENNA``).
"""

import math

from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker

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


def yaw(x, y, z, w):
    """O rumo de um quatérnio, em rad."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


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
    """Um ``LINE_LIST`` com os segmentos ``[((x0, y0), (x1, y1))]``."""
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
