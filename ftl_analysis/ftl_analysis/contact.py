"""
Aproximação crítica entre vizinhos do comboio, pela saída da localização (``ftl/state``).

Para cada trator, a menor distância, base a base e em linha reta, ao veículo da frente ao longo da
execução, e o instante dela. Abaixo de ``CONTACT_DISTANCE`` a execução é marcada com contato: os
tratores têm ~4 m de comprimento com a base no eixo traseiro, então a 3 m base a base eles se
tocam ou quase. Na partida das campanhas v4 e v5 o T4 chegava a 0,2–0,5 m do T3; essas execuções
não servem para comparar métodos sem essa marca.

Só medição: nada aqui age no controle. É lógica pura; a leitura do bag e o comando
``ros2 run ftl_analysis contacts`` ficam em ``contacts``.
"""

import bisect
import math

CONTACT_DISTANCE = 3.0  # m, base a base


def closest_approach(tracks, order):
    """
    Devolve a menor distância de cada veículo ao da frente.

    Args:
        tracks: ``{veículo: [(t, x, y), ...]}`` em ordem de tempo.
        order: Os veículos do líder ao último trator.

    Returns:
        ``{veículo: (distância, t)}`` para cada veículo depois do primeiro que tem amostras dos
        dois lados; a posição do da frente é a amostra mais próxima no tempo.
    """
    result = {}
    for ahead, mine in zip(order, order[1:]):
        front, own = tracks.get(ahead) or [], tracks.get(mine) or []
        if not front or not own:
            continue
        times = [s[0] for s in front]
        best = (math.inf, None)
        for t, x, y in own:
            j = bisect.bisect_left(times, t)
            j = min(range(max(0, j - 1), min(len(front), j + 1)),
                    key=lambda k: abs(times[k] - t))
            d = math.hypot(x - front[j][1], y - front[j][2])
            if d < best[0]:
                best = (d, t)
        result[mine] = best
    return result


def summary(closest, start=0.0, threshold=CONTACT_DISTANCE):
    """
    O bloco ``closest`` do ``run.yaml``: distância e instante por veículo e a marca ``contact``.

    ``start`` é o primeiro instante da execução, para o tempo sair relativo a ela.
    """
    vehicles = {name: {'distance': round(float(d), 3), 'time': round(float(t - start), 2)}
                for name, (d, t) in closest.items()}
    contact = sorted(name for name, (d, _) in closest.items() if d < threshold)
    return {'threshold': threshold, 'contact': contact, 'vehicles': vehicles}
