"""
A cena do layout montada ao vivo, mensagem a mensagem, sem ``rclpy``.

Guarda os mesmos dados da ``layout.Scene`` (que monta tudo de uma vez a partir do bag), mas
cresce a cada pose recebida, para o ``layout_live`` desenhar a simulação enquanto ela roda:

- ``add_truth`` e ``add_estimate`` recebem a pose real e a estimada de cada veículo (na base);
- ``set_trail`` recebe o trilho publicado do E1 (``/tractor_1/ftl/trail``), que é a recebida dos
  tratores; no B0 a recebida é a estimada do veículo da frente;
- o desvio lateral de cada ponto é calculado quando ele chega; o erro decomposto, quando o trator
  anda ``error_step`` m desde a última amostra;
- ``update`` refaz os vetores que o ``layout.Renderer`` lê. As escalas de C1 e C2 só crescem, para
  os eixos não pularem.
"""

import math

from ftl_viz import layers, layout, replay
import numpy as np


class _Line:
    """Uma trajetória crescendo: amostras ``(t, x, y, yaw)`` e o desvio lateral ``(t, s, d)``."""

    def __init__(self, route, vehicle, step):
        self.route, self.vehicle, self.step = route, vehicle, step
        self.rows, self.lateral = [], []

    def add(self, t, x, y, yaw):
        """Guarda a amostra; devolve ``False`` se ficou perto demais da anterior."""
        if self.rows and self.step > 0.0 and math.hypot(
                x - self.rows[-1][1], y - self.rows[-1][2]) < self.step:
            return False
        self.rows.append((t, x, y, yaw))
        d = layers.ANTENNA[layers.kind(self.vehicle)]
        s, lateral = self.route.project(x + d * math.cos(yaw), y + d * math.sin(yaw))
        if self.lateral:
            previous = next((r[1] for r in reversed(self.lateral) if not math.isnan(r[1])), None)
            if previous is not None and abs(s - previous) > replay.GAP:
                self.lateral.append((t, math.nan, math.nan))
        self.lateral.append((t, s, lateral))
        return True

    def track(self):
        columns = list(zip(*self.rows)) if self.rows else ([], [], [], [])
        return replay.Track(*columns)

    def laterals(self):
        return np.array(self.lateral, dtype=float).reshape(-1, 3)


class LiveScene:
    """Os dados do ``layout.Renderer``, atualizados a cada mensagem."""

    def __init__(self, route, names, follower, target='tractor_3', step=0.2, error_step=0.5):
        """
        Prepara a cena vazia.

        Args:
            route: A ``Route`` do mundo.
            names: Os veículos, do líder ao último trator.
            follower: ``trail`` (E1) ou ``pure_pursuit`` (B0).
            target: O veículo que a câmera do Gazebo segue (a vista de cima mostra o comboio).
            step: Distância mínima, em m, entre dois pontos guardados da trajetória real.
            error_step: Distância andada, em m, entre duas amostras do erro decomposto.
        """
        from ftl_analysis.segments import segments
        self.route, self.names, self.follower, self.target = route, list(names), follower, target
        self.error_step = error_step
        self._real = {v: _Line(route, v, step) for v in names}
        self._est = {v: _Line(route, v, 0.0) for v in names}
        self._trail = []
        self._errors = {v: ([], []) for v in names[1:]}
        self._last = {}  # trator -> antena da última amostra do erro
        self.now = 0.0
        self.curves = [p for p in segments(route) if p.kind == 'curve']
        self.scale_sent = self.scale_exec = 100.0 * layout.MIN_SCALE
        self.update()

    def add_truth(self, vehicle, t, x, y, yaw):
        """Recebe a pose real (na base) de um veículo no instante ``t``."""
        if vehicle not in self._real:
            return
        self.now = max(self.now, t)
        if not self._real[vehicle].add(t, x, y, yaw) or vehicle not in self._errors:
            return
        ax, ay = layers.antenna(vehicle, x, y, yaw)
        last = self._last.get(vehicle)
        if last is not None and math.hypot(ax - last[0], ay - last[1]) < self.error_step:
            return
        self._last[vehicle] = (ax, ay)
        values = replay.decompose(self.route, self._received(vehicle), ax, ay)
        self._errors[vehicle][0].append(t)
        self._errors[vehicle][1].append([math.nan if v is None else v for v in values])

    def add_estimate(self, vehicle, t, x, y, yaw):
        """Recebe a pose estimada (na base) de um veículo no instante ``t``."""
        if vehicle in self._est:
            self._est[vehicle].add(t, x, y, yaw)

    def set_trail(self, points):
        """Recebe o trilho publicado do E1, ``[(x, y)]`` na base."""
        self._trail = list(points)

    def _received(self, tractor):
        """Dá a recebida do trator agora, como no ``replay.received``."""
        if self.follower == 'trail':
            base = self._trail
        else:
            ahead = self.names[self.names.index(tractor) - 1]
            base = [(r[1], r[2]) for r in self._est[ahead].rows]
        base = replay._tail(base, replay.RECEIVED_WINDOW)
        return layers.shift_forward(base, layers.ANTENNA[layers.kind(tractor)])

    def update(self):
        """Refaz os vetores lidos pelo ``layout.Renderer`` com o que chegou até agora."""
        leader = self.names[0]
        self.real = {v: line.track() for v, line in self._real.items()}
        self.antenna = {v: track.antenna(v) for v, track in self.real.items()}
        self.lateral = {v: line.laterals() for v, line in self._real.items()}
        self.sent = self._est[leader].track().antenna(leader)
        self.sent_lateral = self._est[leader].laterals()
        self.series = {v: replay.Series(t, values) for v, (t, values) in self._errors.items()}
        self.scale_sent = max(self.scale_sent, layout._scale(
            [self.sent_lateral, self.lateral[leader]]))
        self.scale_exec = max(self.scale_exec, layout._scale(
            [self.lateral[v] for v in self.names[1:]]))
