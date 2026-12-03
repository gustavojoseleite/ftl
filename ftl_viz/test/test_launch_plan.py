"""
O que o ``viz.launch.py`` sobe: o ``layout_rviz``, ao vivo ou com o bag (viz-limpeza, R3).

``bag_plan`` lê o ``config.yaml`` da execução; ``live_plan`` recebe a configuração nos
argumentos. Os dois usam o tempo simulado.
"""

from ftl_viz.launch_plan import bag_plan, live_plan
import pytest
import yaml


def _run(tmp_path):
    run = tmp_path / 'run'
    (run / 'bag').mkdir(parents=True)
    config = {'world': 'citrus_farm_60.sdf',
              'convoy': {'leader': 'pickup', 'followers': 3},
              'route': {'enabled': True},
              'ftl': {'localization': 'ukf', 'follower': 'trail'}}
    (run / 'config.yaml').write_text(yaml.safe_dump(config))
    return run


def test_bag_plan(tmp_path):
    run = _run(tmp_path)
    plan = bag_plan(run, rate=2.0, start=30.0)
    assert plan['params'] == {'leader': 'pickup', 'followers': 3, 'world': 'citrus_farm_60',
                              'use_sim_time': True}
    assert plan['bag'] == ['ros2', 'bag', 'play', str(run / 'bag'), '--clock', '--rate', '2.0',
                           '--start-offset', '30.0']
    assert 'trail_publisher' not in plan


def test_bag_plan_needs_a_run(tmp_path):
    with pytest.raises(FileNotFoundError):
        bag_plan(tmp_path / 'missing')


def test_live_plan():
    plan = live_plan('pickup', 4, 'citrus_farm_90.sdf')
    assert plan == {'params': {'leader': 'pickup', 'followers': 4, 'world': 'citrus_farm_90',
                               'use_sim_time': True}, 'bag': None}
