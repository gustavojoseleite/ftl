"""
O GNSS cru como fonte do caminho e da posição do veículo da frente, sem ``rclpy``.

Nos dois métodos (m0 e m1) o caminho e o veículo da frente vêm do ``gnss/fix`` cru, sem
estimador: o fix vira metros no ``ftl_map`` pela mesma ``LocalFrame`` do ``gnss_odometry``, na
antena. O seguidor, então, compara a própria antena com o caminho: a base que o UKF dá, mais o
braço da antena girado pela atitude (``antenna_point``), que é o ponto que o GNSS dele mesmo
mediria.

- ``fix_point``: o fix em metros;
- ``antenna_point``: a antena projetada no plano, a partir da base e da atitude;
- ``chord_yaw``: o rumo da corda entre dois fixes, que é o rumo que o GNSS sozinho dá;
- ``FixHistory``: os dois últimos fixes de um veículo, para a velocidade e a idade do último;
- ``RawTrail``: o caminho do m0, os fixes como chegam, sem os que repetem o último parado;
- ``ChordHeading``: o rumo pela corda entre fixes afastados, desconhecido até haver uma;
- ``to_base_path``: o caminho de antenas recuado até a base do seguidor, para o *pure pursuit*.
"""

import math


def fix_point(frame, lat, lon):
    """
    Dá um fix em metros no referencial comum.

    Args:
        frame: A ``LocalFrame`` do ``datum`` (``ftl_follower_pure_pursuit.geo``).
        lat: Latitude, em graus.
        lon: Longitude, em graus.

    Returns:
        ``(x, y)``: leste e norte do ``datum``, em m.
    """
    x, y = frame.to_enu(lat, lon)
    return float(x), float(y)


def antenna_point(x, y, roll, pitch, yaw, lever):
    """
    Dá a antena de um veículo projetada no plano.

    O braço é girado por ``Rz(yaw)·Ry(pitch)·Rx(roll)`` (convenção do ROS), e só a parte
    horizontal é somada à base: num terreno inclinado, a antena alta se desloca para o lado, e é
    esse o ponto que o GNSS mede.

    Args:
        x: Posição da base em X, em m.
        y: Posição da base em Y, em m.
        roll: Rolagem, em rad.
        pitch: Arfagem, em rad.
        yaw: Rumo, em rad.
        lever: ``(frente, esquerda, cima)`` da antena em relação à base, em m.

    Returns:
        ``(x, y)`` da antena, em m.
    """
    fx, fy, fz = lever
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    # Rx(roll)
    y1 = cr * fy - sr * fz
    z1 = sr * fy + cr * fz
    # Ry(pitch)
    x2 = cp * fx + sp * z1
    # Rz(yaw)
    return x + cy * x2 - sy * y1, y + sy * x2 + cy * y1


def chord_yaw(a, b):
    """Dá o rumo, em rad, da corda do ponto ``a`` ao ponto ``b``."""
    return math.atan2(b[1] - a[1], b[0] - a[0])


class FixHistory:
    """Os dois últimos fixes de um veículo: a velocidade entre eles e a idade do último."""

    def __init__(self):
        """Começa sem fix."""
        self.last = None
        self.speed = 0.0

    def add(self, t, x, y):
        """
        Acrescenta um fix.

        Um fix no mesmo instante do último o substitui sem mexer na velocidade.

        Args:
            t: Instante do fix, em s.
            x: Posição em X, em m.
            y: Posição em Y, em m.
        """
        if self.last is not None and t > self.last[0]:
            lt, lx, ly = self.last
            self.speed = math.hypot(x - lx, y - ly) / (t - lt)
        self.last = (t, x, y)

    def age(self, t):
        """Dá quanto tempo, em s, passou do último fix até ``t``."""
        return t - self.last[0]


class RawTrail:
    """O caminho cru do m0: cada fix, menos os que ficam perto demais do último."""

    def __init__(self, min_spacing=0.3):
        """Guarda a distância mínima entre dois pontos, em m."""
        self.min_spacing = min_spacing
        self.points = []

    def offer(self, x, y):
        """Oferece um fix; devolve ``True`` se ele entrou no caminho."""
        if self.points and math.dist(self.points[-1], (x, y)) < self.min_spacing:
            return False
        self.points.append((float(x), float(y)))
        return True


class ChordHeading:
    """
    O rumo de um veículo pela corda entre fixes, só quando a corda é longa o bastante.

    Parado, o fix oscila alguns centímetros, e a corda entre dois desses fixes aponta para
    qualquer lado. O rumo só passa a valer quando o veículo andou ``min_chord`` desde o fix de
    referência; até lá ``yaw`` é ``None``.
    """

    def __init__(self, min_chord=0.5):
        """Guarda o comprimento mínimo da corda, em m."""
        self.min_chord = min_chord
        self.reference = None
        self.yaw = None

    def update(self, x, y):
        """Recebe um fix e devolve o rumo, em rad, ou ``None`` enquanto ele não é conhecido."""
        if self.reference is None:
            self.reference = (x, y)
        elif math.dist(self.reference, (x, y)) >= self.min_chord:
            self.yaw = chord_yaw(self.reference, (x, y))
            self.reference = (x, y)
        return self.yaw


def _curvature(a, b, c):
    """Dá a curvatura com sinal (positiva à esquerda) do círculo por três pontos (Menger)."""
    cross = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    product = math.dist(a, b) * math.dist(b, c) * math.dist(a, c)
    return 0.0 if product < 1e-12 else 2.0 * cross / product


def to_base_path(points, forward, left=0.0):
    """
    Leva um caminho de antenas ao caminho por onde a base de quem o segue tem de passar.

    O *pure pursuit* supõe que o ponto que segue o caminho é o que gira em torno do eixo traseiro,
    a base; o caminho, porém, é de posições de antena. Numa curva de raio ``R`` (curvatura ``κ``),
    um trator com a antena ``d`` à frente da base e a antena sobre o caminho tem a base num raio
    menor, ``√(R² − d²)``, e o rumo dele faz um ângulo ``β`` com a tangente do caminho
    (``sen β = d·κ``). A base fica, então, em

        B = A − d·cos β·t + d·sen β·n

    com ``t`` a tangente e ``n`` a normal à esquerda do caminho em ``A``. Numa reta, é só recuar
    ``d``. A parte lateral do braço (``left``) recua pela normal.

    Args:
        points: Os pontos ``(x, y)`` do caminho de antenas, em m.
        forward: Quanto a antena está à frente da base, em m.
        left: Quanto a antena está à esquerda da base, em m.

    Returns:
        A lista de pontos do caminho da base.
    """
    out = []
    n = len(points)
    for k, (x, y) in enumerate(points):
        a, c = points[max(0, k - 1)], points[min(n - 1, k + 1)]
        length = math.dist(a, c)
        if length < 1e-9:
            out.append((x, y))
            continue
        tx, ty = (c[0] - a[0]) / length, (c[1] - a[1]) / length
        nx, ny = -ty, tx
        kappa = _curvature(a, (x, y), c) if 0 < k < n - 1 else 0.0
        sin_b = max(-1.0, min(1.0, forward * kappa))
        cos_b = math.sqrt(1.0 - sin_b * sin_b)
        bx = x - forward * cos_b * tx + forward * sin_b * nx - left * nx
        by = y - forward * cos_b * ty + forward * sin_b * ny - left * ny
        out.append((bx, by))
    return out
