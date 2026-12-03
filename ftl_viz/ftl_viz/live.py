"""
A cena do layout montada ao vivo, pose a pose, sem ``rclpy``.

O caminho da pickup (``replay.Reference``) cresce com a antena dela, e o desvio de cada trator
(``replay.Deviation``) é medido quando a pose dele chega, contra o caminho até ali; a pickup está
à frente, então é o mesmo resultado de medir depois. O ``rviz_layout`` lê a cena: o caminho, os
desvios, onde o caminho começa na rota (``offset``) e as curvas.
"""

import math

from ftl_viz import layers, replay


class LiveScene:
    """O caminho da pickup e o desvio de cada trator, atualizados a cada pose."""

    def __init__(self, route, names, step=0.2, deviation_step=0.25):
        """
        Prepara a cena vazia.

        Args:
            route: A ``Route`` do mundo, para as curvas sombreadas e o ``s`` do gráfico.
            names: Os veículos, do líder ao último trator.
            step: Distância mínima, em m, entre duas poses usadas de cada veículo.
            deviation_step: Distância andada, em m, entre duas amostras do desvio.
        """
        from ftl_analysis.segments import segments
        self.route, self.names = route, list(names)
        self.step = step
        self._last = {}
        self.reference = replay.Reference()
        self.deviation = {v: replay.Deviation(deviation_step) for v in names[1:]}
        self.offset = 0.0
        self.now = 0.0
        self.curves = [p for p in segments(route) if p.kind == 'curve']

    def add_truth(self, vehicle, t, x, y, yaw):
        """Recebe a pose real (na base) de um veículo no instante ``t``."""
        if vehicle not in self.names:
            return
        self.now = max(self.now, t)
        last = self._last.get(vehicle)
        moved = math.inf if last is None else math.hypot(x - last[0], y - last[1])
        if self.step > 0.0 and moved < self.step:
            return
        self._last[vehicle] = (x, y)
        ax, ay = layers.antenna(vehicle, x, y, yaw)
        if vehicle == self.names[0]:
            if not self.reference.points:
                self.offset = self.route.project(ax, ay)[0]
            self.reference.add(ax, ay, t)
        else:
            self.deviation[vehicle].add(t, ax, ay, self.reference)
