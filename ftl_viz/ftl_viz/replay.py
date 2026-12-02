"""
Os dados do vídeo montado depois, tirados do bag de uma execução, sem ``rclpy``.

O vídeo do layout (``layout_video``) não grava nada durante a simulação: tudo sai do bag. Este
módulo monta, das amostras lidas pelo ``ftl_analysis.bag``:

- a trajetória de cada veículo (``Track``), real (``/ground_truth/<v>/pose``) ou estimada
  (``/<v>/ftl/state``), e a mesma trajetória na antena GNSS (``Track.antenna``);
- o desvio lateral em relação à rota ideal ao longo dela (``lateral``);
- a trajetória recebida por cada trator (``received``), como no ``convoy_viz``: no B0 a estimada
  do veículo da frente; no E1 o trilho, que não é gravado e é refeito pelo ``TrailReplay`` com o
  mesmo amostrador e o mesmo filtro do ``trail_publisher``;
- o erro decomposto de cada trator ao longo do tempo e o RMS desde o início
  (``error_series``);
- o trecho de cada curva (``curve_window``) e o instante de cada quadro (``frame_times``,
  ``write_sidecar``, ``read_sidecar``).
"""

import bisect
import math
from pathlib import Path

from ftl_trajectory.ccma import Ccma
from ftl_trajectory.sampling import AdaptiveSampler, behind
from ftl_viz import layers
import numpy as np
import yaml

# Comprimento final da recebida em que se busca o ponto mais próximo, em m. Cobre o comboio
# esticado (no E1 os tratores partem atrasados) sem chegar à volta anterior da rota.
RECEIVED_WINDOW = 300.0
TRAIL = {'d_base': 1.0, 'd_min': 0.25, 'dpsi_max_deg': 3.0, 'w_ma': 5, 'w_cc': 3,
         'max_jump': 10.0, 'max_back': 0.5}  # os padrões do trail_publisher
GAP = 5.0  # um salto de s maior que isto, em m, quebra a linha do desvio lateral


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


def lateral(route, track, gap=GAP):
    """
    Projeta uma trajetória na rota ideal.

    Args:
        route: A ``Route`` do ``ftl_route_driver``.
        track: A ``Track``.
        gap: Salto de ``s``, em m, a partir do qual a linha é quebrada.

    Returns:
        Matriz ``(n, 3)`` de ``(t, s, d)``, com ``d`` positivo à esquerda, e uma linha com ``s`` e
        ``d`` em ``nan`` entre dois pontos cujo ``s`` salta mais que ``gap`` (a volta na rota
        fechada, por exemplo).
    """
    rows = [(t, *route.project(float(x), float(y)))
            for t, x, y in zip(track.t, track.x, track.y)]
    data = np.array(rows, dtype=float).reshape(-1, 3)
    if len(data) > 1:
        jumps = np.flatnonzero(np.abs(np.diff(data[:, 1])) > gap) + 1
        data = np.insert(data, jumps, np.nan, axis=0)
        gaps = jumps + np.arange(len(jumps))
        data[gaps, 0] = data[gaps + 1, 0]  # o tempo fica, para cortar a linha por instante
    return data


class TrailReplay:
    """Refaz o trilho do E1 a partir da estimada do líder, como o ``trail_publisher``."""

    def __init__(self, track, **params):
        """Guarda a estimada do líder (na base) e os parâmetros, com os padrões do nó."""
        self.params = {**TRAIL, **params}
        self.track = track
        self.next = 0
        self.last = self.anchor = None
        self._restart()

    def _restart(self):
        p = self.params
        self.sampler = AdaptiveSampler(p['d_base'], p['d_min'], math.radians(p['dpsi_max_deg']))
        self.filter = Ccma(p['w_ma'], p['w_cc'])
        self.anchor = None

    def _offer(self, x, y, yaw):
        here = (x, y)
        if self.last is not None and math.dist(self.last, here) > self.params['max_jump']:
            self._restart()  # a localização se acertou: o trilho recomeça dali
        self.last = here
        if self.anchor is not None and behind(self.anchor, x, y, yaw, self.params['max_back']):
            return  # a estimativa recuou: fica fora do trilho
        self.anchor = here
        if self.sampler.offer(x, y, yaw):
            self.filter.add(x, y)

    def at(self, t):
        """
        Dá o trilho no instante ``t``: os pontos corrigidos seguidos dos ainda sem correção.

        Os instantes pedidos têm de crescer, porque o trilho só anda para a frente.
        """
        track = self.track
        while self.next < len(track) and track.t[self.next] <= t:
            k = self.next
            self._offer(float(track.x[k]), float(track.y[k]), float(track.yaw[k]))
            self.next += 1
        self.filter.update()
        return self.filter.smoothed + self.filter.pending()


def _tail(points, length):
    """Dá o fim da linha com até ``length`` m."""
    total, k = 0.0, len(points) - 1
    while k > 0 and total < length:
        total += math.dist(points[k], points[k - 1])
        k -= 1
    return points[max(k, 0):]


def received(tractor, t, follower, names, estimates, trail=None):
    """
    Dá a trajetória recebida pelo trator no instante ``t``, levada à antena dele.

    Args:
        tractor: O trator.
        t: O instante simulado, em s.
        follower: ``trail`` (E1) ou ``pure_pursuit`` (B0).
        names: Os veículos, do líder ao último trator.
        estimates: ``{veículo: Track}`` das estimadas, na base.
        trail: O ``TrailReplay`` do E1.

    Returns:
        Os últimos ``RECEIVED_WINDOW`` m da recebida, ``[(x, y)]``.
    """
    if follower == 'trail':
        base = trail.at(t) if trail is not None else []
    else:
        ahead = names[names.index(tractor) - 1]
        base = estimates[ahead].until(t).points() if ahead in estimates else []
    base = _tail(base, RECEIVED_WINDOW)
    return layers.shift_forward(base, layers.ANTENNA[layers.kind(tractor)])


def _before_start(points, x, y):
    """Diz se ``(x, y)`` fica atrás do primeiro ponto da linha, no rumo dela, ou se não há rumo."""
    if len(points) < 2:
        return True
    (ax, ay), (bx, by) = points[0], points[1]
    return (x - ax) * (bx - ax) + (y - ay) * (by - ay) < 0.0


def decompose(route, received_points, x, y):
    """
    Decompõe o erro do trator com a antena em ``(x, y)``.

    Returns:
        ``(ideal>receb, receb>exec, ideal>exec)``, em m, como no ``convoy_viz``: da recebida
        (o ponto dela mais próximo do trator) à rota ideal, do trator à recebida e do trator à
        rota. Sem recebida (menos de dois pontos), ou com o trator ainda atrás do começo dela (a
        projeção cai antes do primeiro ponto, como na partida), os dois primeiros são ``None``:
        a distância até a ponta não é erro de seguimento.
    """
    ideal_exec = abs(route.project(x, y)[1])
    found = layers.nearest(received_points, x, y)
    if found is None or _before_start(received_points, x, y):
        return None, None, ideal_exec
    return abs(route.project(*found[1])[1]), found[0], ideal_exec


class Series:
    """O erro decomposto de um trator ao longo do tempo e o RMS acumulado desde o início."""

    def __init__(self, t, now):
        """Guarda os instantes e os erros ``(n, 3)``; o RMS é acumulado aqui."""
        self.t = np.asarray(t, dtype=float)
        self.now = np.asarray(now, dtype=float).reshape(-1, 3)
        squares = np.where(np.isnan(self.now), 0.0, self.now ** 2)
        counts = np.cumsum(~np.isnan(self.now), axis=0)
        with np.errstate(invalid='ignore', divide='ignore'):
            self.rms = np.sqrt(np.cumsum(squares, axis=0) / counts)
        self.rms[counts == 0] = np.nan

    def at(self, t):
        """Dá ``(agora, rms)`` da última amostra até ``t``; ``(None, None)`` antes da primeira."""
        k = int(np.searchsorted(self.t, t, side='right')) - 1
        if k < 0:
            return None, None

        def row(values):
            return tuple(None if np.isnan(v) else float(v) for v in values)

        return row(self.now[k]), row(self.rms[k])


def error_series(route, names, real, estimates, follower, trail=None, step=0.5):
    """
    Calcula o erro decomposto de cada trator ao longo da execução.

    Args:
        route: A ``Route``.
        names: Os veículos, do líder ao último trator.
        real: ``{veículo: Track}`` das trajetórias reais, na base.
        estimates: ``{veículo: Track}`` das estimadas, na base.
        follower: ``trail`` (E1) ou ``pure_pursuit`` (B0).
        trail: O ``TrailReplay`` do E1; sem ele, é montado das estimadas do líder.
        step: Distância andada, em m, entre duas amostras: o RMS fica ponderado pela distância.

    Returns:
        ``{trator: Series}``.
    """
    if follower == 'trail' and trail is None and names[0] in estimates:
        trail = TrailReplay(estimates[names[0]])
    picks = {}
    for tractor in names[1:]:
        if tractor not in real or not len(real[tractor]):
            continue
        antenna = real[tractor].antenna(tractor)
        keep, last = [], None
        for k, (x, y) in enumerate(zip(antenna.x, antenna.y)):
            if last is None or math.hypot(x - last[0], y - last[1]) >= step:
                keep.append(k)
                last = (x, y)
        picks[tractor] = (antenna, keep)
    # Todos os tratores em ordem de tempo, porque o trilho do E1 só anda para a frente.
    events = sorted((float(a.t[k]), tractor, k) for tractor, (a, ks) in picks.items()
                    for k in ks)
    rows = {tractor: ([], []) for tractor in picks}
    for t, tractor, k in events:
        antenna = picks[tractor][0]
        points = received(tractor, t, follower, names, estimates, trail)
        values = decompose(route, points, float(antenna.x[k]), float(antenna.y[k]))
        rows[tractor][0].append(t)
        rows[tractor][1].append([np.nan if v is None else v for v in values])
    return {tractor: Series(t, now) for tractor, (t, now) in rows.items()}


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
