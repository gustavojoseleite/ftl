"""
O layout ao vivo desenhado no RViz: os marcadores de cada instante, sem nó.

O RViz usa como quadro fixo o ``FRAME`` (``ftl_layout``), que o ``layout_rviz`` publica no
centro do comboio, girado na corda do último trator à pickup (``frame_pose``). Assim o comboio
fica parado e horizontal na tela, com a pickup à direita, e o que é desenhado no ``FRAME`` fica
preso à tela:

- a vista de cima, em ``world``: o caminho da pickup em preto, o de cada trator na cor dele
  (antena, como no ``layout``) e a caixa de cada veículo com o nome;
- o gráfico, no ``FRAME``, abaixo do comboio (``CHART``), sobre um fundo branco que encobre o
  que passa por baixo: o desvio de cada trator em cm (+ à esquerda) ao longo do caminho da pickup,
  com a janela e a escala do ``layout`` (``strip_window``, ``visible``, ``ScaleHold``);
- a tabela, no ``FRAME``, à direita do gráfico (``TABLE``): agora, RMS e máximo, em m.

Os tamanhos estão em m do ``FRAME``; o ``config/layout.rviz`` mostra essa região toda.
"""

from collections import namedtuple
import math

from ftl_viz import layers, layout
from visualization_msgs.msg import Marker

FRAME = 'ftl_layout'
CONVOY = 10.0  # meia altura da faixa do comboio, em m do FRAME
CHART = (-42.0, -46.0, 64.0, 28.0)  # esquerda, baixo, largura e altura do gráfico, em m
TABLE = (27.0, -19.0)  # canto de cima à esquerda da tabela, em m
COLUMNS = (2.0, 7.5, 13.0, 18.5)  # centro de cada coluna da tabela, a partir de TABLE[0]
ROW = 2.2  # altura de uma linha da tabela, em m
SMOOTH = 0.2  # peso do rumo novo do quadro a cada publicação (média exponencial)
STEPS = (5, 10, 20, 25, 50, 100, 200, 250, 500)  # passos das marcas de s, em m
# Alturas no mundo (linhas, caixas e nomes) e no gráfico, que fica por cima de tudo.
Z_WORLD = {'reference': 0.10, 'real': 0.20, 'boxes': 2.6, 'labels': 4.0}
Z_CHART = {'background': 6.0, 'shade': 6.05, 'grid': 6.1, 'lines': 6.2, 'text': 6.5}
WIDTH = {'real': 0.2, 'reference': 0.45, 'curve': 0.35, 'zero': 0.25, 'grid': 0.06}
TEXT = {'title': 1.5, 'label': 1.2, 'table': 1.4}
GRID, INK, MUTED, SHADE = '#d6d6d2', '#1f1f1f', '#555555', '#f2e6c9'
MAX_TICKS = 8
CHUNK = 100  # pontos de cada pedaço das linhas do mundo
MAX_POINTS = 300  # pontos de cada curva do gráfico, no máximo
# O que não muda entre quadros só vai nas publicações completas: fundos, moldura, linha zero,
# títulos e o cabeçalho da tabela.
STATIC = {('chart', k) for k in (0, 1, 3, 6, 7, 8)} | {('table', k) for k in range(0, 14)}

TableCell = namedtuple('TableCell', 'text row column color')


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def frame_pose(positions, names, previous=None, smooth=SMOOTH):
    """
    Dá o centro e o rumo do quadro do comboio.

    Args:
        positions: ``{veículo: (x, y)}`` de quem já tem pose.
        names: Os veículos, do líder ao último trator.
        previous: O rumo publicado antes, em rad; ``None`` na primeira vez.
        smooth: Quanto o rumo anda do anterior para o novo (1 = direto).

    Returns:
        ``(x, y, rumo)``: a média dos veículos e o rumo do último trator à pickup, suavizado
        pelo lado mais curto; sem corda, o rumo anterior (ou 0). ``None`` sem nenhuma pose.
    """
    present = [v for v in names if v in positions]
    if not present:
        return None
    cx = sum(positions[v][0] for v in present) / len(present)
    cy = sum(positions[v][1] for v in present) / len(present)
    if len(present) < 2:
        return cx, cy, previous if previous is not None else 0.0
    (x0, y0), (x1, y1) = positions[present[-1]], positions[present[0]]
    heading = math.atan2(y1 - y0, x1 - x0)
    if previous is not None:
        heading = _wrap(previous + smooth * _wrap(heading - previous))
    return cx, cy, heading


def chart_point(s, cm, window, yhalf):
    """
    Leva um ponto do desvio ao gráfico.

    Args:
        s: Posição ao longo do caminho da pickup, em m.
        cm: Desvio, em cm; fora de ``±yhalf`` fica na borda.
        window: ``(primeiro, último)`` ``s`` do gráfico.
        yhalf: Meia altura do eixo, em cm.

    Returns:
        ``(x, y)`` no ``FRAME``, em m.
    """
    left, bottom, width, height = CHART
    first, last = window
    x = left + (s - first) / max(last - first, 1e-9) * width
    ratio = max(-1.0, min(1.0, cm / yhalf))
    return x, bottom + height / 2 * (1.0 + ratio)


def s_ticks(first, last):
    """As marcas de ``s`` dentro da janela, num passo redondo, até ``MAX_TICKS - 1`` vãos."""
    span = max(last - first, 1e-9)
    step = next((v for v in STEPS if span / v <= MAX_TICKS - 1), STEPS[-1])
    start = math.ceil(first / step) * step
    return [float(s) for s in range(int(start), int(last) + 1, step) if first <= s <= last]


def _tick_label(cm):
    """O rótulo de uma linha de grade do eixo do desvio: ``0``, ``+2.5``, ``-10``."""
    return '0' if abs(cm) < 1e-9 else f'{cm:+g}'


def _cell(value, signed=False):
    if value is None:
        return '-'
    return f'{value:+.2f}' if signed else f'{value:.2f}'


def table_cells(rows):
    """
    Divide a tabela em células, um texto para cada uma.

    Args:
        rows: ``[(trator, (agora, rms, máximo))]``, em m; ``None`` vira ``-``.

    Returns:
        ``[TableCell]``: a linha 0 é o cabeçalho; cada trator vem numa linha, na cor dele.
    """
    cells = [TableCell(text, 0, k, MUTED) for k, text in enumerate(('', 'agora', 'RMS', 'max'))]
    for row, (tractor, values) in enumerate(rows, start=1):
        now, rms, top = values or (None, None, None)
        color = layers.color_of(tractor)
        cells.append(TableCell('T' + tractor.rsplit('_', 1)[-1], row, 0, color))
        cells += [TableCell(_cell(now, True), row, 1, color), TableCell(_cell(rms), row, 2, color),
                  TableCell(_cell(top), row, 3, color)]
    return cells


def _delete(ns, ident, frame):
    marker = Marker()
    marker.header.frame_id = frame
    marker.ns, marker.id, marker.action = ns, ident, Marker.DELETE
    return marker


def _cube(ns, ident, x, y, z, sx, sy, color, frame):
    marker = layers.box_marker(ns, ident, 'tractor_1', 0.0, 0.0, 0.0, frame, alpha=1.0)
    marker.pose.position.x, marker.pose.position.y = float(x), float(y)
    marker.pose.position.z = float(z)
    marker.scale.x, marker.scale.y, marker.scale.z = float(sx), float(sy), 0.01
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = layers.rgba(color)
    return marker


class LayoutMarkers:
    """Guarda as linhas do mundo e monta os marcadores de cada instante."""

    def __init__(self, scene, frame='world', step=0.15):
        """
        Prepara as linhas vazias.

        Args:
            scene: A ``live.LiveScene`` (ou a ``layout.Scene``): caminho da pickup e desvios.
            frame: O quadro do mundo, em que chegam as poses.
            step: Distância mínima, em m, entre dois pontos de cada linha.
        """
        self.scene, self.frame = scene, frame
        # Pedaços curtos: só o último muda, e ele vai a cada quadro.
        self.lines = {v: layers.Polyline(step, chunk=CHUNK) for v in scene.names}
        self._last = {}  # (ns, id) -> o último texto ou remoção enviado
        self.pose = {}
        self.sent = {}  # ns -> pontos já publicados
        self.hold = layout.ScaleHold()

    def add_pose(self, vehicle, x, y, yaw):
        """Recebe a pose real da base de um veículo."""
        if vehicle not in self.lines:
            return
        self.pose[vehicle] = (x, y, yaw)
        self.lines[vehicle].add(*layers.antenna(vehicle, x, y, yaw))

    def positions(self):
        """``{veículo: (x, y)}`` da base de quem já tem pose."""
        return {v: p[:2] for v, p in self.pose.items()}

    def build(self, t, full=False):
        """Os marcadores do instante ``t``; as linhas, só no pedaço que mudou (ou todas)."""
        world = self._lines(full) + self._vehicles()
        # O quadro fixo do RViz (FRAME) anda com o comboio. Sem frame_locked, o RViz posiciona
        # cada marcador do mundo com a transformação de quando ele chegou e não o move mais: os
        # pedaços antigos das linhas, que não são republicados, ficam deslocados dos novos.
        for marker in world:
            marker.frame_locked = True
        out = world + self._chart(t) + self._table(t)
        if full:
            self._last = {}
        else:
            out = [m for m in out if (m.ns, m.id) not in STATIC]
        return [m for m in out if self._changed(m)]

    def _changed(self, marker):
        """Diz se o texto ou a remoção mudou desde a última vez; os outros vão sempre."""
        if marker.action == Marker.DELETE:
            key = 'delete'
        elif marker.type == Marker.TEXT_VIEW_FACING:
            p, c = marker.pose.position, marker.color
            key = (marker.text, round(p.x, 2), round(p.y, 2), round(c.r, 3), round(c.g, 3))
        else:
            self._last[(marker.ns, marker.id)] = None
            return True
        if self._last.get((marker.ns, marker.id), 0) == key:
            return False
        self._last[(marker.ns, marker.id)] = key
        return True

    def _lines(self, full):
        out = []
        leader = self.scene.names[0]
        for v, line in self.lines.items():
            ns, count = f'real/{v}', len(line.points)
            before = self.sent.get(ns)
            if count < 2 or (before == count and not full):
                continue
            if v == leader:
                color, kind = layers.SENT, 'reference'
            else:
                color, kind = layers.color_of(v), 'real'
            chunks = line.chunks()
            first = 0 if full or before is None else min(
                len(chunks) - 1, max(0, (before - 1) // (line.chunk - 1)))
            for k in range(first, len(chunks)):
                out.append(layers.line_marker(ns, k, chunks[k], color, WIDTH[kind], self.frame,
                                              Z_WORLD[kind]))
            self.sent[ns] = count
        return out

    def _vehicles(self):
        out = []
        for k, v in enumerate(self.scene.names):
            if v not in self.pose:
                continue
            box = layers.box_marker('vehicles', 2 * k, v, *self.pose[v], self.frame, alpha=0.9)
            out.append(box)
            short = 'P' if k == 0 else 'T' + v.rsplit('_', 1)[-1]
            out.append(layers.text_marker('vehicles', 2 * k + 1, short, box.pose.position.x,
                                          box.pose.position.y, self.frame, z=Z_WORLD['labels'],
                                          size=1.6, color='#ffffff'))
        return out

    def _chart(self, t):
        scene, f = self.scene, FRAME
        left, bottom, width, height = CHART
        first, last, lead = layout.strip_window(scene, t)
        series, peak = {}, 0.0
        for v in scene.names[1:]:
            s, cm = layout.visible(scene, v, t, first)
            series[v] = (s, cm)
            finite = [abs(c) for c in cm if math.isfinite(c)]
            if finite:
                peak = max(peak, max(finite))
        yhalf = self.hold.update(peak, t)
        window = (first, last)
        z = Z_CHART

        def point(s, cm):
            return chart_point(s, cm, window, yhalf)

        out = [_cube('chart', 0, left + width / 2 - 2.5, bottom + height / 2 - 0.5,
                     z['background'], width + 11.0, height + 11.0, '#ffffff', f)]
        corners = [(left, bottom), (left + width, bottom), (left + width, bottom + height),
                   (left, bottom + height), (left, bottom)]
        out.append(layers.line_marker('chart', 1, corners, '#999999', WIDTH['grid'] * 2, f,
                                      z['grid']))
        ticks = s_ticks(first, last)
        grid = []
        for ratio in (-1.0, -0.5, 0.5, 1.0):
            y = bottom + height / 2 * (1.0 + ratio)
            grid.append(((left, y), (left + width, y)))
        for s in ticks:
            x = point(s, 0.0)[0]
            grid.append(((x, bottom), (x, bottom + height)))
        out.append(layers.dash_marker('chart', 2, grid, GRID, WIDTH['grid'], f, z['grid']))
        middle = bottom + height / 2
        out.append(layers.line_marker('chart', 3, [(left, middle), (left + width, middle)],
                                      layers.SENT, WIDTH['zero'], f, z['lines']))
        shade = []
        for curve in scene.curves:
            a, b = max(curve.s0, first), min(curve.s1, last)
            if a >= b:
                continue
            (xa, _), (xb, _) = point(a, 0.0), point(b, 0.0)
            ya, yb = bottom, bottom + height
            shade += [(xa, ya), (xb, ya), (xb, yb), (xa, ya), (xb, yb), (xa, yb)]
        if shade:
            marker = layers.line_marker('chart', 4, shade, SHADE, 1.0, f, z['shade'])
            marker.type, marker.scale.x, marker.scale.y, marker.scale.z = (
                Marker.TRIANGLE_LIST, 1.0, 1.0, 1.0)
            out.append(marker)
        else:
            out.append(_delete('chart', 4, f))
        x_lead = point(lead, 0.0)[0]
        out.append(layers.dash_marker('chart', 5, [((x_lead, bottom), (x_lead, bottom + height))],
                                      MUTED, WIDTH['grid'] * 2, f, z['grid']))
        title = 'desvio lateral em relacao ao caminho da pickup (cm, + a esquerda)'
        out.append(layers.text_marker('chart', 6, title, left + width / 2, bottom + height + 2.2,
                                      f, z['text'], TEXT['title'], INK))
        axis = 's ao longo do caminho da pickup (m)'
        out.append(layers.text_marker('chart', 7, axis, left + width / 2, bottom - 4.2,
                                      f, z['text'], TEXT['label'], MUTED))
        out.append(layers.text_marker('chart', 8, 'caminho da pickup', left + 7.0, middle + 1.0,
                                      f, z['text'], TEXT['label'], INK))
        for k, ratio in enumerate((1.0, 0.5, 0.0, -0.5, -1.0)):
            out.append(layers.text_marker('chart', 10 + k, _tick_label(ratio * yhalf), left - 3.0,
                                          bottom + height / 2 * (1.0 + ratio), f, z['text'],
                                          TEXT['label'], MUTED))
        for k in range(MAX_TICKS + 1):
            if k < len(ticks):
                out.append(layers.text_marker('chart', 20 + k, f'{ticks[k]:.0f}',
                                              point(ticks[k], 0.0)[0], bottom - 1.8, f,
                                              z['text'], TEXT['label'], MUTED))
            else:
                out.append(_delete('chart', 20 + k, f))
        for curve in scene.curves:
            a, b = max(curve.s0, first), min(curve.s1, last)
            if a < b:
                out.append(layers.text_marker('chart', 40 + curve.index, f'curva {curve.index}',
                                              point((a + b) / 2, 0.0)[0],
                                              bottom + height - 1.2, f, z['text'],
                                              TEXT['label'], '#8a6d1f'))
            else:
                out.append(_delete('chart', 40 + curve.index, f))
        for v, (s, cm) in series.items():
            out += self._series(v, s, cm, window, yhalf)
        return out

    def _series(self, vehicle, s, cm, window, yhalf):
        f, ns, color = FRAME, f'chart/{vehicle}', layers.color_of(vehicle)
        first, last = window
        points = [chart_point(sk, ck, window, yhalf) for sk, ck in zip(s, cm)
                  if math.isfinite(ck) and first <= sk <= last]
        if len(points) > MAX_POINTS:  # o gráfico tem ~900 pixels: mais pontos só pesam
            every = math.ceil(len(points) / MAX_POINTS)
            points = points[-1::-every][::-1]
        end = points[-1] if points else None
        # Marcador sem geometria derruba o RViz: sem pontos, apaga em vez de mandar vazio.
        out = [layers.line_marker(ns, 0, points, color, WIDTH['curve'], f, Z_CHART['lines'])
               if len(points) > 1 else _delete(ns, 0, f)]
        if end is None:
            return out + [_delete(ns, 1, f), _delete(ns, 2, f)]
        dot = layers.box_marker(ns, 1, 'tractor_1', 0.0, 0.0, 0.0, f, alpha=1.0)
        dot.type = Marker.SPHERE
        dot.pose.position.x, dot.pose.position.y = float(end[0]), float(end[1])
        dot.pose.position.z = Z_CHART['lines'] + 0.05
        dot.scale.x = dot.scale.y = dot.scale.z = 1.0
        dot.color.r, dot.color.g, dot.color.b, dot.color.a = layers.rgba(color)
        label = layers.text_marker(ns, 2, 'T' + vehicle.rsplit('_', 1)[-1], end[0] + 1.8,
                                   end[1] + 1.0, f, Z_CHART['text'], TEXT['label'], color)
        return out + [dot, label]

    def _table(self, t):
        f = FRAME
        x0, y0 = TABLE
        names = self.scene.names[1:]
        rows = [(v, self.scene.deviation[v].at(t)) for v in names]
        height = ROW * (len(names) + 2) + 1.5
        out = [_cube('table', 0, x0 + 10.5, y0 - height / 2 + 1.2, Z_CHART['background'],
                     23.0, height, '#fafafa', f)]
        out.append(layers.text_marker('table', 1, 'desvio em relacao a pickup (m)', x0 + 10.5,
                                      y0, f, Z_CHART['text'], TEXT['label'], INK))
        for k, cell in enumerate(table_cells(rows)):
            if not cell.text:  # texto vazio também derruba o RViz
                continue
            out.append(layers.text_marker('table', 10 + k, cell.text,
                                          x0 + COLUMNS[cell.column], y0 - ROW * (cell.row + 1),
                                          f, Z_CHART['text'], TEXT['table'], cell.color))
        return out
