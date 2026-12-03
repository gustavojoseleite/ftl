"""
O quadro do layout do comboio, com matplotlib: o erro de cada trator em relação à pickup.

A pickup gera a rota; a referência é o caminho que ela executou (``replay.Reference``). Cada
quadro tem, à direita do Gazebo (juntado por ``compose``):

- **(B)** a vista de cima do comboio inteiro, girada para que a corda do último trator ao líder
  fique na horizontal, com o líder à direita, e com o zoom ajustado ao comboio (suavizado entre
  quadros): o caminho da pickup em preto, o de cada trator na cor dele e a caixa de cada veículo
  sobre o corpo;
- **(C)** o desvio lateral de cada trator em relação ao caminho da pickup, em cm (+ à esquerda),
  ao longo dele (eixo x no ``s`` da rota, com as curvas sombreadas), cada um até onde está agora,
  marcado com um ponto;
- a tabela do desvio de cada trator: agora, RMS e máximo desde o início, em m.

Serve ao vídeo do bag (``Scene``, ``layout_video``) e à janela ao vivo (``live.LiveScene``,
``layout_live``). As cores e os tamanhos são os do ``ftl_viz.layers``, os mesmos do RViz.
"""

import math

from ftl_viz import layers, replay
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from matplotlib.patches import Polygon
import numpy as np

VIEW = 50.0  # largura mínima da vista de cima, em m
MARGIN = 7.0  # folga em volta do comboio na vista de cima, em m
SMOOTH = 0.15  # peso do quadro novo no zoom da vista de cima (média exponencial)
BEHIND, AHEAD = 20.0, 10.0  # folga de (C) atrás do último trator e à frente da pickup, em m
MIN_WIDTH = 120.0  # largura mínima da janela de (C), em m
MIN_SCALE = 0.2  # meia altura mínima do eixo de (C), em m (escala da cena)
NICE = (5, 10, 15, 20, 30, 40, 50, 75, 100, 150, 200, 300, 500)  # meias alturas de (C), em cm
SHRINK = 3.0  # tempo simulado, em s, com menos desvio antes de o eixo de (C) encolher
TRAIL_POINTS = 800  # pontos finais de cada linha desenhados na vista de cima
SHORT = {'pickup': 'P'}


def _short(vehicle):
    return SHORT.get(vehicle, f'T{vehicle.rsplit("_", 1)[-1]}')


def table_text(rows):
    """
    Monta a tabela do desvio de cada trator, em ASCII e com colunas fixas.

    Args:
        rows: ``[(trator, (agora, rms, máximo))]``, em m; ``None`` vira ``-``.

    Returns:
        O texto, uma linha por trator, começando por ``T<n>``.
    """
    lines = ['desvio em relacao a pickup (m)', '       agora     RMS     max']
    for tractor, values in rows:
        now, rms, top = values or (None, None, None)
        cells = ['    -   ' if now is None else f'{now:+8.2f}']
        cells += ['    -   ' if v is None else f'{v:8.2f}' for v in (rms, top)]
        lines.append(f'{_short(tractor):<4}' + ''.join(cells))
    return '\n'.join(lines)


def _resize(image, height):
    """Muda a altura da imagem, mantendo a proporção, pelo vizinho mais próximo."""
    h, w = image.shape[:2]
    width = max(1, round(w * height / h))
    rows = (np.arange(height) * h / height).astype(int)
    cols = (np.arange(width) * w / width).astype(int)
    return image[rows][:, cols]


def compose(left, right):
    """
    Junta o Gazebo (à esquerda) e o desenho (à direita) num quadro só.

    Args:
        left: O quadro do Gazebo, RGB ``uint8``, ou ``None``.
        right: O quadro do ``Renderer``.

    Returns:
        O quadro, com a esquerda na altura da direita e largura par.
    """
    if left is None:
        return right
    if left.shape[0] != right.shape[0]:
        left = _resize(left, right.shape[0])
    both = np.concatenate([left[..., :3], right[..., :3]], axis=1)
    if both.shape[1] % 2:
        both = np.concatenate([both, both[:, -1:]], axis=1)
    return both


def nice_scale(peak_cm):
    """Dá a meia altura redonda do eixo de (C), em cm, para um desvio máximo de ``peak_cm``."""
    need = 1.25 * abs(peak_cm)
    return next((v for v in NICE if v >= need), NICE[-1])


def scale_of(deviations):
    """Meia altura do eixo de (C), em cm: o percentil 99,5 dos desvios, com folga."""
    values = [np.abs(d.data()[:, 2]) for d in deviations if len(d.rows)]
    values = np.concatenate(values) if values else np.zeros(1)
    values = values[np.isfinite(values)]
    top = float(np.percentile(values, 99.5)) if len(values) else 0.0
    return 100.0 * max(MIN_SCALE, 1.15 * top)


class Scene:
    """Tudo o que o vídeo de uma execução desenha, calculado uma vez a partir das poses."""

    @classmethod
    def build(cls, route, names, real, target='tractor_3', step=0.25):
        """
        Calcula a cena de uma execução.

        Args:
            route: A ``Route`` do mundo, para as curvas sombreadas.
            names: Os veículos, do líder ao último trator.
            real: ``{veículo: Track}`` reais, na base.
            target: O veículo que a câmera do Gazebo segue; a vista de cima mostra o comboio.
            step: Distância andada, em m, entre duas amostras do desvio.

        Returns:
            A ``Scene``.
        """
        from ftl_analysis.segments import segments
        scene = cls()
        scene.route, scene.names, scene.target = route, list(names), target
        scene.real = {v: real[v] for v in names if v in real}
        scene.antenna = {v: t.antenna(v) for v, t in scene.real.items()}
        leader = scene.antenna.get(names[0])
        scene.reference = replay.Reference()
        if leader is not None:
            for t, x, y in zip(leader.t, leader.x, leader.y):
                scene.reference.add(float(x), float(y), float(t))
        scene.offset = (route.project(*scene.reference.points[0])[0]
                        if scene.reference.points else 0.0)
        scene.deviation = {}
        for v in names[1:]:
            scene.deviation[v] = replay.Deviation(step)
            track = scene.antenna.get(v)
            if track is not None:
                for t, x, y in zip(track.t, track.x, track.y):
                    scene.deviation[v].add(float(t), float(x), float(y), scene.reference)
        scene.curves = [p for p in segments(route) if p.kind == 'curve']
        scene.scale = scale_of(scene.deviation.values())
        return scene


def _upto(data, t):
    """As linhas de ``(t, s, d)`` até o instante ``t``."""
    return data[:int(np.searchsorted(data[:, 0], t, side='right'))] if len(data) else data


def strip_window(scene, t):
    """
    Dá a janela de ``s`` de (C) no instante ``t``: do último trator à pickup, com folga.

    Returns:
        ``(primeiro, último, pickup)``, em m de ``s`` da rota; a janela tem pelo menos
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
    A meia altura redonda do eixo de (C), em cm, que acompanha o desvio visível.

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


class Renderer:
    """Desenha os quadros de uma cena, reaproveitando a figura entre eles."""

    def __init__(self, scene, width=1376, height=1080, figure=None):
        """
        Monta a figura e os artistas; ``frame`` só atualiza os dados.

        Args:
            scene: A ``Scene`` (do bag) ou a ``live.LiveScene`` (ao vivo).
            width: Largura da figura nova, em pixels.
            height: Altura da figura nova, em pixels.
            figure: Uma figura já aberta (a janela do ``layout_live``); sem ela, uma nova, sem
                janela.
        """
        self.scene = scene
        if figure is None:
            figure = Figure(figsize=(width / 100, height / 100), dpi=100, facecolor='white')
        if not hasattr(figure.canvas, 'buffer_rgba'):  # figura sem janela: desenha no Agg
            FigureCanvasAgg(figure)
        self.figure = figure
        self.canvas = figure.canvas
        grid = self.figure.add_gridspec(2, 2, width_ratios=[2.3, 1], height_ratios=[1.1, 1.3],
                                        left=0.06, right=0.99, top=0.96, bottom=0.07,
                                        hspace=0.22, wspace=0.04)
        self.top = self.figure.add_subplot(grid[0, :])
        self.strip = self.figure.add_subplot(grid[1, 0])
        side = self.figure.add_subplot(grid[1, 1])
        side.axis('off')
        self.half = None  # meia largura atual da vista de cima, em m
        self.hold = ScaleHold()  # a meia altura do eixo de (C)
        self.table = side.text(0.02, 0.98, '', va='top', ha='left', family='monospace',
                               fontsize=10, transform=side.transAxes,
                               bbox={'boxstyle': 'round', 'fc': '#fafafa', 'ec': '#999999'})
        self._top()
        self._strip()

    def _top(self):
        ax, scene = self.top, self.scene
        ax.set_aspect('equal', adjustable='datalim')  # a caixa fica; os limites se ajustam
        ax.set_xticks([])
        ax.set_yticks([])
        ax.set_facecolor('#f4f4f2')
        ax.set_title('(B) vista de cima: caminho da pickup (preto) e de cada trator (na cor dele)',
                     loc='left', fontsize=10)
        self.lines, self.boxes, self.labels = {}, {}, {}
        leader = scene.names[0]
        for v in scene.names:
            color = layers.color_of(v)
            line = layers.SENT if v == leader else color
            width, z = (1.6, 2) if v == leader else (1.8, 3)
            self.lines[v], = ax.plot([], [], color=line, lw=width, zorder=z)
            self.boxes[v] = Polygon(np.zeros((4, 2)), closed=True, fc=color, ec='none',
                                    alpha=0.85, zorder=4)
            ax.add_patch(self.boxes[v])
            self.labels[v] = ax.text(0, 0, _short(v), ha='center', va='center', fontsize=8,
                                     color='white', weight='bold', zorder=5)

    def _strip(self):
        ax, scene = self.strip, self.scene
        ax.axhline(0.0, color=layers.SENT, lw=1.2, label='caminho da pickup')
        ax.grid(alpha=0.3)
        ax.tick_params(labelsize=8)
        for curve in scene.curves:
            ax.axvspan(curve.s0, curve.s1, color='#f2e6c9', zorder=0)
            ax.text((curve.s0 + curve.s1) / 2, 0.97, f'curva {curve.index}',
                    transform=ax.get_xaxis_transform(), ha='center', va='top', fontsize=8,
                    color='#8a6d1f', clip_on=True)
        ax.set_title('(C) desvio lateral de cada trator em relacao ao caminho da pickup',
                     loc='left', fontsize=10)
        ax.set_ylabel('cm (+ a esquerda da pickup)', fontsize=9)
        ax.set_xlabel('s ao longo da rota (m)', fontsize=9)
        self.curves, self.dots = {}, {}
        for v in scene.names[1:]:
            color = layers.color_of(v)
            self.curves[v], = ax.plot([], [], color=color, lw=1.8, label=_short(v))
            self.dots[v], = ax.plot([], [], 'o', color=color, ms=6)
        ax.legend(loc='lower left', fontsize=8, ncol=len(scene.names), framealpha=0.85)
        self.now_line = ax.axvline(0.0, color='#555555', lw=0.8, ls=':')

    @property
    def yhalf(self):
        """Dá a meia altura atual do eixo de (C), em cm."""
        return self.hold.value

    @yhalf.setter
    def yhalf(self, value):
        self.hold.value, self.hold.lower_since = value, None

    def _positions(self, t):
        """Dá ``{veículo: (x, y)}`` da base de cada veículo que já tem pose em ``t``."""
        found = {}
        for v, track in self.scene.real.items():
            k = track.index(t)
            if k >= 0:
                found[v] = (float(track.x[k]), float(track.y[k]))
        return found

    def _view(self, t):
        """Dá o centro e o rumo da vista de cima: a média dos veículos e a corda do comboio."""
        where = self._positions(t)
        names = [v for v in self.scene.names if v in where]
        if not names:
            return 0.0, 0.0, 0.0
        (x0, y0), (x1, y1) = where[names[-1]], where[names[0]]
        heading = math.atan2(y1 - y0, x1 - x0) if names[0] != names[-1] else 0.0
        cx = sum(where[v][0] for v in names) / len(names)
        cy = sum(where[v][1] for v in names) / len(names)
        return cx, cy, heading

    def _update_top(self, t):
        scene = self.scene
        cx, cy, heading = self._view(t)
        c, s = math.cos(-heading), math.sin(-heading)

        def local(xs, ys):
            dx, dy = np.asarray(xs) - cx, np.asarray(ys) - cy
            return c * dx - s * dy, s * dx + c * dy

        for v in scene.names:
            track = scene.antenna.get(v)
            if track is None:
                continue
            k = track.index(t) + 1
            first = max(0, k - TRAIL_POINTS)
            self.lines[v].set_data(*local(track.x[first:k], track.y[first:k]))
            if k <= 0:
                self.boxes[v].set_visible(False)
                self.labels[v].set_visible(False)
                continue
            base = scene.real[v]
            x, y, yaw = (float(base.x[k - 1]), float(base.y[k - 1]), float(base.yaw[k - 1]))
            length, width, _ = layers.SIZES[layers.kind(v)]
            bx, by = layers.ahead(v, x, y, yaw, layers.BODY[layers.kind(v)])
            u, n = (math.cos(yaw), math.sin(yaw)), (-math.sin(yaw), math.cos(yaw))
            corners = [(bx + a * length / 2 * u[0] + b * width / 2 * n[0],
                        by + a * length / 2 * u[1] + b * width / 2 * n[1])
                       for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
            xs, ys = local([p[0] for p in corners], [p[1] for p in corners])
            self.boxes[v].set_xy(np.column_stack([xs, ys]))
            self.boxes[v].set_visible(True)
            lx, ly = local([bx], [by])
            self.labels[v].set_position((float(lx[0]), float(ly[0])))
            self.labels[v].set_visible(True)
        # A proporção vem da célula do layout, não da caixa já desenhada (que o aspecto igual
        # pode ter encolhido).
        cell = self.top.get_position(original=True)
        width, height = self.figure.get_size_inches()
        aspect = (cell.height * height) / max(cell.width * width, 1e-6)
        where = self._positions(t)
        if where:
            xs, ys = local([p[0] for p in where.values()], [p[1] for p in where.values()])
            need = max(VIEW / 2, float(np.max(np.abs(xs))) + MARGIN,
                       (float(np.max(np.abs(ys))) + MARGIN) / aspect)
        else:
            need = VIEW / 2
        self.half = need if self.half is None else self.half + SMOOTH * (need - self.half)
        self.top.set_xlim(-self.half, self.half)
        self.top.set_ylim(-self.half * aspect, self.half * aspect)

    def _update_strip(self, t):
        first, last, lead = strip_window(self.scene, t)
        peak = 0.0
        for v, line in self.curves.items():
            x, y = visible(self.scene, v, t, first)
            line.set_data(x, y)
            finite = np.isfinite(y)
            self.dots[v].set_data(x[finite][-1:], y[finite][-1:])
            if finite.any():
                peak = max(peak, float(np.max(np.abs(y[finite]))))
        self.strip.set_xlim(first, last)
        self.now_line.set_xdata([lead, lead])
        self.strip.set_ylim(-self.hold.update(peak, t), self.hold.value)

    def _update_table(self, t):
        rows = [(v, self.scene.deviation[v].at(t)) for v in self.scene.names[1:]]
        self.table.set_text(table_text(rows))

    def frame(self, t):
        """Desenha o quadro do instante simulado ``t`` e o devolve em RGB ``uint8``."""
        self._update_top(t)
        self._update_strip(t)
        self._update_table(t)
        self.canvas.draw()
        return np.asarray(self.canvas.buffer_rgba())[..., :3].copy()
