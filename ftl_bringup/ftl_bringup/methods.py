"""
Quem monta cada caminho, quem segue qual e com que mira, nos métodos m0 e m1.

- **m0, cascata sem caminho.** Nenhum caminho é montado: cada trator mira o último fix de GNSS do
  veículo da frente (o T1 o da pickup, o T2 o do T1, ...), mira ``fix`` do ``trail_follower``.
  O erro de um trator vira o alvo do seguinte.
- **m1, caminho único.** Só o primeiro trator monta o caminho, com o GNSS da pickup, amostrado e
  suavizado uma vez (D9); todos os tratores o seguem ponto a ponto, mira ``next_point``.

Nos dois, cada trator mede o espaçamento pelo GNSS do veículo imediatamente à frente.
"""

METHODS = ('m0', 'm1')


def plan(method, leader, followers):
    """
    Diz quais nós de caminho e de seguidor sobem, e com o quê.

    Args:
        method: ``m0`` ou ``m1``.
        leader: Namespace do líder, sem barra.
        followers: Namespaces dos tratores, na ordem da fila.

    Returns:
        ``{'publishers': [(namespace, source, smooth)], 'followers': [(namespace, ahead,
        trail, aim)]}``, com ``source`` e ``ahead`` como ``/<namespace>``; no m0 ``trail`` é
        ``''``.

    Raises:
        ValueError: Se o método não for ``m0`` nem ``m1``.
    """
    if method not in METHODS:
        raise ValueError(f'method: {method!r} is not m0 or m1')
    ahead = [f'/{name}' for name in [leader, *followers[:-1]]]
    if method == 'm0':
        publishers, trail, aim = [], '', 'fix'
    else:
        publishers = [(followers[0], f'/{leader}', True)] if followers else []
        trail, aim = (f'/{followers[0]}/ftl/trail' if followers else ''), 'next_point'
    return {'publishers': publishers,
            'followers': [(name, source, trail, aim) for name, source in zip(followers, ahead)]}
