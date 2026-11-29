"""
O `main()` dos nós do `ftl_trajectory` gira o nó no `EventsExecutor`.

O executor padrão do rclpy refaz o conjunto de espera a cada acordada e, com tempo simulado, o
nó acorda a cada mensagem do `/clock`; o `EventsExecutor` não. O teste troca a classe do nó por
uma falsa e o `rclpy.spin` por um espião, roda o `main()` e confere o executor recebido.
"""

from ftl_trajectory import trail_follower, trail_publisher
import pytest
import rclpy


class _FakeNode:
    def destroy_node(self):
        pass


@pytest.mark.parametrize('module, cls', [
    (trail_follower, 'TrailFollower'),
    (trail_publisher, 'TrailPublisher'),
])
def test_main_spins_on_the_events_executor(module, cls, monkeypatch):
    seen = {}

    def spin(node, executor=None):
        seen['executor'] = executor

    monkeypatch.setattr(module, cls, _FakeNode)
    monkeypatch.setattr(rclpy, 'spin', spin)
    module.main()
    assert type(seen.get('executor')).__name__ == 'EventsExecutor'
