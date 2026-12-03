"""
Os dados do layout tirados das poses dos veículos, sem ``rclpy``.

A referência é o caminho que a pickup executou (a pose real dela, na antena GNSS): ela é quem gera
a rota. Para cada trator, o desvio lateral da antena dele em relação a esse caminho:

- ``Track``: a trajetória de um veículo (do bag ou ao vivo) e a mesma na antena;
- ``Reference``: o caminho da pickup, com comprimento de arco, que só cresce;
- ``Deviation``: o desvio de um trator ao longo do caminho, a cada ``step`` m andados, com o RMS e
  o máximo desde o início;
- ``curve_window``, ``frame_times``, ``write_sidecar`` e ``read_sidecar``: o trecho de cada curva
  e o instante de cada quadro do vídeo.
"""

import bisect
import math
from pathlib import Path

from ftl_viz import layers
import numpy as np
import yaml

WINDOW = 40.0  # meia janela, em m, em volta da projeção anterior em que se busca a próxima


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Track:
    """A trajetória de um veículo: tempo, posição e rumo, em vetores numpy."""

    def __init__(self, t, x, y, yaw):
        """Guarda os vetores, já em ordem de tempo."""
        self.t, self.x, self.y, self.yaw = (np.asarray(v, dtype=float) for v in (t, x, y, yaw))

    @classmethod
    def from_samples(cls, samples, step=0.2):
        """
        Monta a trajetória a partir das amostras do bag.

        Args:
            samples: ``Sample`` do ``ftl_analysis.bag`` com ``PoseStamped`` ou ``Odometry``.
            step: Distância mínima, em m, de um ponto ao anterior guardado; 0 guarda todos.

        Returns:
            A ``Track``, em ordem de tempo.
        """
        rows = []
        for sample in sorted(samples, key=lambda s: s.time):
            pose = sample.message.pose
            pose = getattr(pose, 'pose', pose)  # Odometry tem pose.pose
            p = pose.position
            if not (math.isfinite(p.x) and math.isfinite(p.y)):
                continue
            if rows and step > 0.0 and math.hypot(p.x - rows[-1][1], p.y - rows[-1][2]) < step:
                continue
            rows.append((sample.time, p.x, p.y, _yaw(pose.orientation)))
        columns = list(zip(*rows)) if rows else ([], [], [], [])
        return cls(*columns)

    def __len__(self):
        """Quantas amostras a trajetória tem."""
        return len(self.t)

    def until(self, t):
        """Dá a trajetória até o instante ``t``, inclusive."""
        k = bisect.bisect_right(self.t.tolist(), t)
        return Track(self.t[:k], self.x[:k], self.y[:k], self.yaw[:k])

    def index(self, t):
        """Dá o índice da última amostra até ``t``; -1 antes da primeira."""
        return int(np.searchsorted(self.t, t, side='right')) - 1

    def antenna(self, vehicle):
        """Dá a mesma trajetória levada à antena GNSS do veículo (``layers.ANTENNA``)."""
        d = layers.ANTENNA[layers.kind(vehicle)]
        return Track(self.t, self.x + d * np.cos(self.yaw), self.y + d * np.sin(self.yaw),
                     self.yaw)

    def points(self):
        """Dá a trajetória como ``[(x, y)]``."""
        return list(zip(self.x.tolist(), self.y.tolist()))


class Reference:
    """O caminho da pickup: pontos ``(x, y)``, o comprimento de arco e o instante de cada um."""

    def __init__(self):
        """Começa vazio; ``add`` acrescenta pontos no fim."""
        self.points, self.s, self.t = [], [], []
        self._timed, self._timed_s = [], []  # instantes conhecidos e o s de cada um

    @property
    def length(self):
        """O comprimento do caminho, em m."""
        return self.s[-1] if self.s else 0.0

    def add(self, x, y, t=None):
        """Acrescenta um ponto (repetidos são descartados)."""
        if self.points and math.dist(self.points[-1], (x, y)) < 1e-6:
            return
        self.s.append(self.s[-1] + math.dist(self.points[-1], (x, y)) if self.s else 0.0)
        self.points.append((float(x), float(y)))
        self.t.append(t)
        if t is not None:
            self._timed.append(t)
            self._timed_s.append(self.s[-1])

    def s_at(self, t):
        """Dá o comprimento de arco do último ponto até ``t``; ``None`` antes do primeiro."""
        k = bisect.bisect_right(self._timed, t) - 1
        return self._timed_s[k] if k >= 0 else None

    def project(self, x, y, hint=None, window=WINDOW):
        """
        Projeta um ponto no caminho.

        Args:
            x: Posição em X, em m.
            y: Posição em Y, em m.
            hint: Comprimento de arco da projeção anterior; ``None`` busca no caminho todo.
            window: Meia janela da busca em volta de ``hint``, em m.

        Returns:
            ``(s, d)``: o comprimento de arco da projeção (negativo atrás do começo) e o desvio
            lateral, positivo à esquerda, em m; ``None`` com menos de dois pontos.
        """
        if len(self.points) < 2:
            return None
        lo, hi = 0, len(self.points) - 1
        if hint is not None:
            lo = max(0, bisect.bisect_left(self.s, hint - window) - 1)
            hi = min(len(self.points) - 1, max(lo + 1, bisect.bisect_right(self.s, hint + window)))
        best = None
        for k in range(lo, hi):
            (ax, ay), (bx, by) = self.points[k], self.points[k + 1]
            dx, dy = bx - ax, by - ay
            length = math.hypot(dx, dy)
            u = ((x - ax) * dx + (y - ay) * dy) / (length * length)
            # Só a ponta de trás se estende: atrás do começo, s fica negativo.
            u = max(u, 0.0) if k > 0 else u
            u = min(u, 1.0)
            px, py = ax + u * dx, ay + u * dy
            distance = math.hypot(x - px, y - py)
            if best is None or distance < best[0]:
                side = (dx * (y - ay) - dy * (x - ax)) / length
                best = (distance, self.s[k] + u * length, math.copysign(distance, side))
        return best[1], best[2]


class Deviation:
    """O desvio de um trator em relação ao caminho da pickup, ao longo do tempo."""

    def __init__(self, step=0.25):
        """Guarda a distância, em m, que o trator anda entre duas amostras."""
        self.step = step
        self.rows = []  # (t, s, d)
        self._times = []  # o instante de cada linha, para a busca
        self._array = None  # ``data()`` guardado até chegar outra linha
        self.stats = []  # (rms, máximo) acumulados até a linha
        self._squares = self._count = 0
        self._top = 0.0
        self._last = self._hint = None

    def add(self, t, x, y, reference):
        """Mede a antena do trator em ``(x, y)`` no instante ``t``, se ele andou ``step`` m."""
        if self._last is not None and math.hypot(x - self._last[0],
                                                 y - self._last[1]) < self.step:
            return
        found = reference.project(x, y, self._hint)
        if found is None:
            return
        self._last = (x, y)
        s, d = found
        if s < 0.0:  # atrás do começo do caminho da pickup: ainda não há desvio
            d = math.nan
        else:
            self._hint = s
            self._squares += d * d
            self._count += 1
            self._top = max(self._top, abs(d))
        self.rows.append((t, s, d))
        self._times.append(t)
        self._array = None
        self.stats.append((math.sqrt(self._squares / self._count) if self._count else math.nan,
                           self._top if self._count else math.nan))

    def data(self):
        """As amostras, matriz ``(n, 3)`` de ``(t, s, d)``; guardada até chegar outra."""
        if self._array is None:
            self._array = np.array(self.rows, dtype=float).reshape(-1, 3)
        return self._array

    def at(self, t):
        """``(d, rms, máximo)`` da última amostra até ``t``, em m; ``None`` onde não há."""
        k = bisect.bisect_right(self._times, t) - 1
        if k < 0:
            return None, None, None

        def value(v):
            return None if math.isnan(v) else float(v)

        return value(self.rows[k][2]), value(self.stats[k][0]), value(self.stats[k][1])


def curve_window(route, leader, index, before=30.0, tail=60.0):
    """
    Dá o trecho de tempo de uma curva, como o ``gazebo-replay-video.py``.

    Args:
        route: A ``Route``.
        leader: A ``Track`` real do líder.
        index: O índice da curva, desde 0.
        before: Distância do líder à entrada da curva quando o trecho começa, em m.
        tail: Distância do líder depois da saída quando o trecho acaba, em m.

    Returns:
        ``(t0, t1)`` em s simulados, ou ``None`` se a execução não chega lá.
    """
    from ftl_analysis.segments import segments
    parts = [p for p in segments(route) if p.kind == 'curve']
    if index >= len(parts):
        return None
    progress = [(t, route.project(float(x), float(y))[0])
                for t, x, y in zip(leader.t, leader.x, leader.y)]

    def time_at(s):
        # A janela de 20 m evita um salto da projeção onde a rota passa perto de si mesma.
        for t, value in progress:
            if s <= value < s + 20.0:
                return t
        return None

    t0, t1 = time_at(parts[index].s0 - before), time_at(parts[index].s1 + tail)
    return None if t0 is None or t1 is None else (t0, t1)


def frame_times(t0, t1, count):
    """Dá o instante simulado de cada um dos ``count`` quadros de ``t0`` a ``t1``."""
    if count <= 1:
        return np.array([t0], dtype=float)
    return t0 + (t1 - t0) * np.arange(count) / (count - 1)


def write_sidecar(path, t0, t1, fps, target):
    """Grava, ao lado do vídeo de uma curva, o instante simulado do começo e do fim."""
    Path(path).write_text(yaml.safe_dump({'t0': float(t0), 't1': float(t1), 'fps': int(fps),
                                          'target': str(target)}, sort_keys=False))


def read_sidecar(path):
    """Lê o que o ``write_sidecar`` gravou."""
    return yaml.safe_load(Path(path).read_text())
