"""
O quadro do vídeo do comboio montado depois, a partir do bag, com matplotlib.

Cada quadro tem, à direita do Gazebo (que vem do replay e é juntado por ``compose``):

- **(B)** a vista de cima do comboio inteiro, girada para que a corda do último trator ao líder
  fique na horizontal, com o líder à direita, e com o zoom ajustado ao comboio (suavizado entre
  quadros): a caixa de cada veículo sobre o corpo, a executada de cada um na cor dele e a enviada
  pela pickup, preta, tracejada e fina, por baixo;
- **(C1)** ``ideal>receb``: o desvio lateral, em cm, da enviada pela pickup e da executada da
  pickup, ao longo da rota "esticada" (eixo x em ``s``);
- **(C2)** ``ideal>exec``: o desvio lateral da executada de cada trator, cada um até onde está
  agora, marcado com um ponto;
- a tabela do erro decomposto (agora e RMS desde o início), em fonte monoespaçada.

As cores e os tamanhos são os do ``ftl_viz.layers``, os mesmos do RViz.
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
BEHIND, AHEAD = 150.0, 15.0  # janela de (C) atrás e à frente do líder, em m
MIN_SCALE = 0.2  # meia altura mínima dos eixos de (C), em m
TRAIL_POINTS = 2000  # pontos finais de cada linha desenhados na vista de cima
SHORT = {'pickup': 'P'}


def _short(vehicle):
    return SHORT.get(vehicle, f'T{vehicle.rsplit("_", 1)[-1]}')


def _cell(value):
    return '   -  ' if value is None else f'{value:6.2f}'


def table_text(rows):
    """
    Monta a tabela do erro decomposto, em ASCII e com colunas fixas.

    Args:
        rows: ``[(trator, (ir, re, ie), (rms_ir, rms_re, rms_ie))]``, em m; ``None`` vira ``-``.

    Returns:
        O texto, uma linha por trator, começando por ``T<n>``.
    """
    lines = ['erro (m)   agora                    RMS desde o inicio',
             '      ideal>  receb>  ideal>  |  ideal>  receb>  ideal>',
             '      receb   exec    exec    |  receb   exec    exec']
    for tractor, now, rms in rows:
        now = now or (None, None, None)
        rms = rms or (None, None, None)
        cells = '  '.join(_cell(v) for v in now) + '  |' + '  '.join(_cell(v) for v in rms)
        lines.append(f'{_short(tractor):<4}' + cells)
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


class Scene:
    """Tudo o que o vídeo de uma execução desenha, calculado uma vez."""

    @classmethod
    def build(cls, route, names, follower, real, estimates, target='tractor_3', trail=None):
        """
        Calcula a cena de uma execução.

        Args:
            route: A ``Route`` da execução.
            names: Os veículos, do líder ao último trator.
            follower: ``trail`` (E1) ou ``pure_pursuit`` (B0).
            real: ``{veículo: Track}`` reais, na base.
            estimates: ``{veículo: Track}`` estimadas, na base.
            target: O veículo que a câmera do Gazebo segue; a vista de cima mostra o comboio.
            trail: O ``TrailReplay`` do E1, se já houver um.

        Returns:
            A ``Scene``.
        """
        from ftl_analysis.segments import segments
        scene = cls()
        scene.route, scene.names, scene.target = route, list(names), target
        scene.real = {v: real[v] for v in names if v in real}
        scene.antenna = {v: t.antenna(v) for v, t in scene.real.items()}
        leader = names[0]
        scene.sent = estimates[leader].antenna(leader) if leader in estimates else None
        scene.lateral = {v: replay.lateral(route, t) for v, t in scene.antenna.items()}
        scene.sent_lateral = (replay.lateral(route, scene.sent) if scene.sent is not None
                              else np.zeros((0, 3)))
        scene.series = replay.error_series(route, names, real, estimates, follower, trail)
        scene.curves = [p for p in segments(route) if p.kind == 'curve']
        scene.scale_sent = _scale([scene.sent_lateral, scene.lateral.get(leader)])
        scene.scale_exec = _scale([scene.lateral[v] for v in names[1:] if v in scene.lateral])
        return scene


def _scale(arrays):
    """Meia altura dos eixos, em cm: o percentil 99,5 dos desvios, com folga."""
    values = [np.abs(a[:, 2]) for a in arrays if a is not None and len(a)]
    values = np.concatenate(values) if values else np.zeros(1)
    values = values[np.isfinite(values)]
    top = float(np.percentile(values, 99.5)) if len(values) else 0.0
    return 100.0 * max(MIN_SCALE, 1.15 * top)


def _upto(data, t):
    """As linhas de ``(t, s, d)`` até o instante ``t``."""
    return data[:int(np.searchsorted(data[:, 0], t, side='right'))] if len(data) else data


class Renderer:
    """Desenha os quadros de uma ``Scene``, reaproveitando a figura entre eles."""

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
        grid = self.figure.add_gridspec(3, 2, width_ratios=[2.0, 1], height_ratios=[1.3, 0.7, 1.0],
                                        left=0.06, right=0.99, top=0.96, bottom=0.07,
                                        hspace=0.32, wspace=0.04)
        self.top = self.figure.add_subplot(grid[0, :])
        self.c1 = self.figure.add_subplot(grid[1, 0])
        self.c2 = self.figure.add_subplot(grid[2, 0], sharex=self.c1)
        side = self.figure.add_subplot(grid[1:, 1])
        side.axis('off')
        self.half = None  # meia largura atual da vista de cima, em m
        self.table = side.text(0.0, 1.0, '', va='top', ha='left', family='monospace',
                               fontsize=7.5, transform=side.transAxes,
                               bbox={'boxstyle': 'round', 'fc': '#fafafa', 'ec': '#999999'})
        self._top()
        self._strips()

    def _top(self):
        ax, scene = self.top, self.scene
        ax.set_aspect('equal', adjustable='datalim')  # a caixa fica; os limites se ajustam
        ax.set_xticks([])
        ax.set_yticks([])
        ax.set_facecolor('#f4f4f2')
        ax.set_title('(B) vista de cima: executada (cor do veiculo) e enviada pela pickup '
                     '(tracejada)', loc='left', fontsize=10)
        self.sent_line = None
        if scene.sent is not None:
            self.sent_line, = ax.plot([], [], '--', color=layers.SENT, lw=1.0, zorder=2)
        self.real_lines, self.boxes, self.labels = {}, {}, {}
        for v in scene.antenna:
            color = layers.color_of(v)
            self.real_lines[v], = ax.plot([], [], color=color, lw=1.8, zorder=3)
            self.boxes[v] = Polygon(np.zeros((4, 2)), closed=True, fc=color, ec='none',
                                    alpha=0.85, zorder=4)
            ax.add_patch(self.boxes[v])
            self.labels[v] = ax.text(0, 0, _short(v), ha='center', va='center', fontsize=8,
                                     color='white', weight='bold', zorder=5)

    def _strips(self):
        scene = self.scene
        for ax, scale in ((self.c1, scene.scale_sent), (self.c2, scene.scale_exec)):
            ax.axhline(0.0, color='black', lw=0.8)
            ax.grid(alpha=0.3)
            ax.set_ylim(-scale, scale)
            ax.set_ylabel('cm', fontsize=9)
            ax.tick_params(labelsize=8)
            for curve in scene.curves:
                ax.axvspan(curve.s0, curve.s1, color='#f2e6c9', zorder=0)
                if ax is self.c1:
                    ax.text((curve.s0 + curve.s1) / 2, 0.95, f'curva {curve.index}',
                            transform=ax.get_xaxis_transform(), ha='center', va='top',
                            fontsize=8, color='#8a6d1f', clip_on=True)
        self.c1.set_title('(C1) ideal>receb: desvio lateral do que a pickup envia', loc='left',
                          fontsize=10)
        self.c2.set_title('(C2) ideal>exec: desvio lateral do que cada trator executa',
                          loc='left', fontsize=10)
        self.c1.tick_params(labelbottom=False)
        self.c2.set_xlabel('s ao longo da rota (m)', fontsize=9)
        leader = scene.names[0]
        self.sent_strip, = self.c1.plot([], [], '--', color=layers.SENT, lw=1.6,
                                        label='enviada pela pickup')
        self.leader_strip, = self.c1.plot([], [], color=layers.color_of(leader), lw=1.4,
                                          label='pickup executada')
        self.c1.legend(loc='lower left', fontsize=7.5, ncol=2, framealpha=0.85)
        self.strips, self.dots = {}, {}
        for v in scene.names[1:]:
            if v in scene.lateral:
                color = layers.color_of(v)
                self.strips[v], = self.c2.plot([], [], color=color, lw=1.6, label=_short(v))
                self.dots[v], = self.c2.plot([], [], 'o', color=color, ms=5)
        self.c2.legend(loc='lower left', fontsize=7.5, ncol=len(self.strips), framealpha=0.85)
        self.now_lines = [ax.axvline(0.0, color='#555555', lw=0.8, ls=':') for ax in
                          (self.c1, self.c2)]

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

        for v, track in scene.antenna.items():
            k = track.index(t) + 1
            first = max(0, k - TRAIL_POINTS)
            self.real_lines[v].set_data(*local(track.x[first:k], track.y[first:k]))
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
        if self.sent_line is not None:
            k = scene.sent.index(t) + 1
            first = max(0, k - TRAIL_POINTS)
            self.sent_line.set_data(*local(scene.sent.x[first:k], scene.sent.y[first:k]))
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

    def _update_strips(self, t):
        scene = self.scene
        leader = scene.names[0]
        sent = _upto(scene.sent_lateral, t)
        self.sent_strip.set_data(sent[:, 1], 100 * sent[:, 2])
        lead = _upto(scene.lateral.get(leader, np.zeros((0, 3))), t)
        self.leader_strip.set_data(lead[:, 1], 100 * lead[:, 2])
        for v, line in self.strips.items():
            data = _upto(scene.lateral[v], t)
            line.set_data(data[:, 1], 100 * data[:, 2])
            finite = data[np.isfinite(data[:, 1])]
            self.dots[v].set_data(finite[-1:, 1], 100 * finite[-1:, 2])
        # As escalas da cena ao vivo crescem; a do bag não muda.
        self.c1.set_ylim(-scene.scale_sent, scene.scale_sent)
        self.c2.set_ylim(-scene.scale_exec, scene.scale_exec)
        lead_s = lead[np.isfinite(lead[:, 1]), 1]
        now = float(lead_s[-1]) if len(lead_s) else 0.0
        # A janela vai até o último trator já na rota (no E1 o comboio parte esticado).
        first = now - BEHIND
        for v in self.strips:
            data = _upto(scene.lateral[v], t)
            s = data[np.isfinite(data[:, 1]), 1]
            if len(s) and now - 4 * BEHIND < s[-1] < first + AHEAD:
                first = min(first, float(s[-1]) - AHEAD)
        self.c1.set_xlim(first, now + AHEAD)
        for line in self.now_lines:
            line.set_xdata([now, now])

    def _update_table(self, t):
        rows = []
        for tractor in self.scene.names[1:]:
            series = self.scene.series.get(tractor)
            now, rms = series.at(t) if series is not None else (None, None)
            rows.append((tractor, now, rms))
        self.table.set_text(table_text(rows))

    def frame(self, t):
        """Desenha o quadro do instante simulado ``t`` e o devolve em RGB ``uint8``."""
        self._update_top(t)
        self._update_strips(t)
        self._update_table(t)
        self.canvas.draw()
        return np.asarray(self.canvas.buffer_rgba())[..., :3].copy()
