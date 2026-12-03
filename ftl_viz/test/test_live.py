"""A cena ao vivo mede cada trator em relação ao caminho da pickup (viz-limpeza, R8)."""

from ftl_viz import layers, live, replay
import pytest
from synthetic import route, scene


def test_live_scene_measures_each_tractor_against_the_pickup():
    built = scene()
    assert set(built.deviation) == {'tractor_1', 'tractor_2'}
    d1, rms1, _ = built.deviation['tractor_1'].at(80.0)
    d2, _, _ = built.deviation['tractor_2'].at(80.0)
    assert d1 == pytest.approx(0.2, abs=0.02) and rms1 == pytest.approx(0.2, abs=0.02)
    assert d2 == pytest.approx(-0.3, abs=0.02)
    # o caminho da pickup começa (na antena) a ~31,5 m da rota: o eixo do gráfico fica em s
    assert built.offset == pytest.approx(30.0 + layers.ANTENNA['leader'], abs=0.1)
    assert [c.index for c in built.curves] == [0]
    assert built.now == pytest.approx(89.9)


def test_live_scene_keeps_points_a_step_apart_and_ignores_strangers():
    built = live.LiveScene(route(), ['pickup', 'tractor_1'], step=1.0)
    for k in range(10):
        built.add_truth('pickup', k * 0.1, 0.3 * k, 0.0, 0.0)
    assert len(built.reference.points) == 3  # 0, 1,2 e 2,4 m
    built.add_truth('tractor_9', 1.0, 0.0, 0.0, 0.0)
    assert 'tractor_9' not in built.deviation
    for gone in ('update', 'real', 'antenna', 'scale'):
        assert not hasattr(built, gone), gone
    assert isinstance(built.reference, replay.Reference)
