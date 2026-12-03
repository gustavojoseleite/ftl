"""
A janela e a escala do gráfico do desvio de cada trator em relação à pickup, sem desenho.

O ``rviz_layout`` desenha o gráfico no RViz: o desvio lateral de cada trator em relação ao caminho
da pickup, em cm (+ à esquerda), ao longo desse caminho. Aqui fica de onde a onde vai o eixo de
``s`` (``strip_window``: do último trator à pickup), o trecho visível de cada trator
(``visible``) e a meia altura redonda do eixo do desvio (``nice_scale``, ``ScaleHold``: cresce na
hora e só encolhe depois de ``SHRINK`` s simulados com menos desvio).
"""

import numpy as np

BEHIND, AHEAD = 20.0, 10.0  # folga atrás do último trator e à frente da pickup, em m
MIN_WIDTH = 120.0  # largura mínima da janela de s, em m
NICE = (5, 10, 15, 20, 30, 40, 50, 75, 100, 150, 200, 300, 500)  # meias alturas, em cm
SHRINK = 3.0  # tempo simulado, em s, com menos desvio antes de o eixo encolher


def nice_scale(peak_cm):
    """Dá a meia altura redonda do eixo do desvio, em cm, para um desvio máximo de ``peak_cm``."""
    need = 1.25 * abs(peak_cm)
    return next((v for v in NICE if v >= need), NICE[-1])


def _upto(data, t):
    """As linhas de ``(t, s, d)`` até o instante ``t``."""
    return data[:int(np.searchsorted(data[:, 0], t, side='right'))] if len(data) else data


def strip_window(scene, t):
    """
    Dá a janela de ``s`` do gráfico no instante ``t``: do último trator à pickup, com folga.

    Returns:
        ``(primeiro, último, pickup)``, em m ao longo do caminho da pickup; a janela tem pelo menos
        ``MIN_WIDTH`` m e vai de ``BEHIND`` m atrás do último trator a ``AHEAD`` m à frente da
        pickup.
    """
    lead = scene.reference.s_at(t)
    lead = scene.offset + (lead if lead is not None else 0.0)
    first = lead - MIN_WIDTH + AHEAD
    for v in scene.names[1:]:
        data = _upto(scene.deviation[v].data(), t)
        finite = data[np.isfinite(data[:, 2])]
        if len(finite):
            first = min(first, scene.offset + float(finite[-1, 1]) - BEHIND)
    return first, lead + AHEAD, lead


def visible(scene, vehicle, t, first):
    """O trecho do desvio do trator até ``t`` a partir de ``first``: ``(s em m, desvio em cm)``."""
    data = _upto(scene.deviation[vehicle].data(), t)
    s = scene.offset + data[:, 1]
    keep = s >= first - 5.0  # só o trecho visível vai para o desenho
    return s[keep], 100 * data[keep, 2]


class ScaleHold:
    """
    A meia altura redonda do eixo do gráfico, em cm, que acompanha o desvio visível.

    Cresce na hora e só encolhe depois de ``SHRINK`` s simulados abaixo, para o eixo não ficar
    pulando.
    """

    def __init__(self):
        """Começa na menor escala."""
        self.value, self.lower_since = NICE[0], None

    def update(self, peak_cm, t):
        """Recebe o maior desvio visível no instante ``t`` e devolve a meia altura."""
        want = nice_scale(peak_cm)
        if want >= self.value:
            self.value, self.lower_since = want, None
        elif self.lower_since is None:
            self.lower_since = t
        elif t - self.lower_since >= SHRINK:
            self.value, self.lower_since = want, None
        return self.value
