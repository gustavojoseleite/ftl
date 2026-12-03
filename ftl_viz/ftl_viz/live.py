"""
A cena do layout montada ao vivo, pose a pose, sem ``rclpy``.

Guarda os mesmos dados da ``layout.Scene`` (que monta tudo de uma vez a partir do bag), mas
cresce a cada pose real recebida, para o ``layout_live`` desenhar a simulação enquanto ela roda:
o caminho da pickup (``replay.Reference``) cresce com a antena dela, e o desvio de cada trator
(``replay.Deviation``) é medido quando a pose dele chega, contra o caminho até ali. A pickup está
à frente, então é o mesmo resultado do bag. ``update`` refaz os vetores que o ``layout.Renderer``
lê; a escala de (C) só cresce, para o eixo não pular.
"""

import math

from ftl_viz import layers, layout, replay


class LiveScene:
    """Os dados do ``layout.Renderer``, atualizados a cada pose."""

    def __init__(self, route, names, target='tractor_3', step=0.2, deviation_step=0.25):
        """
        Prepara a cena vazia.

        Args:
            route: A ``Route`` do mundo, para as curvas sombreadas.
            names: Os veículos, do líder ao último trator.
            target: O veículo que a câmera do Gazebo segue (a vista de cima mostra o comboio).
            step: Distância mínima, em m, entre dois pontos guardados de cada trajetória.
            deviation_step: Distância andada, em m, entre duas amostras do desvio.
        """
        from ftl_analysis.segments import segments
        self.route, self.names, self.target = route, list(names), target
        self.step = step
        self._rows = {v: [] for v in names}
        self.reference = replay.Reference()
        self.deviation = {v: replay.Deviation(deviation_step) for v in names[1:]}
        self.offset = 0.0
        self.now = 0.0
        self.curves = [p for p in segments(route) if p.kind == 'curve']
        self.scale = 100.0 * layout.MIN_SCALE
        self.update()

    def add_truth(self, vehicle, t, x, y, yaw):
        """Recebe a pose real (na base) de um veículo no instante ``t``."""
        rows = self._rows.get(vehicle)
        if rows is None:
            return
        self.now = max(self.now, t)
        if rows and self.step > 0.0 and math.hypot(x - rows[-1][1], y - rows[-1][2]) < self.step:
            return
        rows.append((t, x, y, yaw))
        ax, ay = layers.antenna(vehicle, x, y, yaw)
        if vehicle == self.names[0]:
            if not self.reference.points:
                self.offset = self.route.project(ax, ay)[0]
            self.reference.add(ax, ay, t)
        else:
            self.deviation[vehicle].add(t, ax, ay, self.reference)

    def update(self):
        """Refaz os vetores lidos pelo ``layout.Renderer`` com o que chegou até agora."""
        self.real = {}
        for v, rows in self._rows.items():
            columns = list(zip(*rows)) if rows else ([], [], [], [])
            self.real[v] = replay.Track(*columns)
        self.antenna = {v: track.antenna(v) for v, track in self.real.items()}
        self.scale = max(self.scale, layout.scale_of(self.deviation.values()))
