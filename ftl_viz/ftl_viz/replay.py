"""
O caminho da pickup e o desvio de cada trator em relação a ele, sem ``rclpy``.

A referência é o caminho que a pickup executou (a pose real dela, na antena GNSS): ela é quem gera
a rota. Para cada trator, o desvio lateral da antena dele em relação a esse caminho:

- ``Reference``: o caminho da pickup, com comprimento de arco, que só cresce;
- ``Deviation``: o desvio de um trator ao longo do caminho, a cada ``step`` m andados, com o RMS e
  o máximo desde o início.
"""

import bisect
import math

import numpy as np

WINDOW = 40.0  # meia janela, em m, em volta da projeção anterior em que se busca a próxima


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
