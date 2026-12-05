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
- ``pure_pursuit_curvature``: o *pure pursuit* com o ponto de referência na antena.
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


def pure_pursuit_curvature(x, y, yaw, tx, ty, offset=0.0):
    """
    Dá a curvatura do *pure pursuit* com o ponto de referência à frente do eixo traseiro.

    O *pure pursuit* clássico é escrito para o centro do eixo traseiro, o único ponto que anda no
    rumo do veículo. Aqui o ponto de referência é a antena, ``offset`` metros à frente dele. Nos
    eixos do veículo, com a origem na antena e o alvo em ``(xl, yl)``, o centro de giro fica na
    linha do eixo traseiro, em ``(−d, R)``, e o alvo tem de estar no círculo que a antena descreve:

        (xl + d)² + (yl − R)² = d² + R²   →   κ = 1/R = 2·yl / (L² + 2·d·xl)

    com ``L² = xl² + yl²``. Com ``d = 0`` é a fórmula clássica, ``κ = 2·yl / L²``.

    Args:
        x: Posição do ponto de referência (a antena) em X, em m.
        y: Posição do ponto de referência em Y, em m.
        yaw: Rumo do veículo, em rad.
        tx: Alvo em X, em m.
        ty: Alvo em Y, em m.
        offset: Distância do eixo traseiro ao ponto de referência, à frente, em m.

    Returns:
        A curvatura do eixo traseiro, em 1/m, positiva à esquerda.
    """
    dx, dy = tx - x, ty - y
    xl = math.cos(yaw) * dx + math.sin(yaw) * dy
    yl = -math.sin(yaw) * dx + math.cos(yaw) * dy
    denominator = xl * xl + yl * yl + 2.0 * offset * xl
    if denominator < 1e-6:
        return 0.0
    return 2.0 * yl / denominator
