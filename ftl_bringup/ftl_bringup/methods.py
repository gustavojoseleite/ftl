"""
Quem monta cada caminho e quem segue qual, nos métodos m0 e m1.

- **m0, cascata.** Cada trator monta o próprio caminho com o GNSS cru do veículo da frente (o T1 com
  o da pickup, o T2 com o do T1, ...) e o segue. O erro de um trator vira o caminho do seguinte.
- **m1, caminho único.** Só o primeiro trator monta o caminho, com o GNSS da pickup, amostrado e
  suavizado uma vez (D9); todos os tratores seguem esse caminho.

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
        trail)]}``, com ``source`` e ``ahead`` como ``/<namespace>``.

    Raises:
        ValueError: Se o método não for ``m0`` nem ``m1``.
    """
    if method not in METHODS:
        raise ValueError(f'method: {method!r} is not m0 or m1')
    ahead = [f'/{name}' for name in [leader, *followers[:-1]]]
    if method == 'm0':
        publishers = [(name, source, False) for name, source in zip(followers, ahead)]
        trails = [f'/{name}/ftl/trail' for name in followers]
    else:
        publishers = [(followers[0], f'/{leader}', True)] if followers else []
        trails = [f'/{followers[0]}/ftl/trail'] * len(followers)
    return {'publishers': publishers,
            'followers': list(zip(followers, ahead, trails))}
