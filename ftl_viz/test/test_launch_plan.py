"""
O que o ``viz.launch.py`` sobe, nos modos bag e ao vivo (ftl-viz, R5, R6).

``bag_plan`` lê o ``config.yaml`` da execução; ``live_plan`` recebe a configuração nos
argumentos. O ``trail_publisher`` só entra no modo bag do E1.
"""

from ftl_viz.launch_plan import bag_plan, live_plan
import pytest
import yaml


def _run(tmp_path, follower, params_file=''):
    run = tmp_path / 'run'
    (run / 'bag').mkdir(parents=True)
    config = {'world': 'citrus_farm_60.sdf',
              'convoy': {'leader': 'pickup', 'followers': 4},
              'route': {'enabled': True},
              'ftl': {'localization': 'ukf', 'follower': follower,
                      'params_file': params_file}}
    (run / 'config.yaml').write_text(yaml.safe_dump(config))
    return run


def test_bag_plan_e1(tmp_path):
    run = _run(tmp_path, 'trail')
    plan = bag_plan(run, rate=2.0, start=30.0, estimate=True, target='tractor_2',
                    default_params='/share/ftl.yaml')
    params = plan['params']
    assert params['leader'] == 'pickup' and params['followers'] == 4
    assert params['world'] == 'citrus_farm_60' and params['follower'] == 'trail'
    assert params['route'] is True and params['estimate'] is True
    assert params['target'] == 'tractor_2' and params['use_sim_time'] is True
    cmd = plan['bag']
    assert cmd[:3] == ['ros2', 'bag', 'play'] and str(run / 'bag') in cmd and '--clock' in cmd
    assert cmd[cmd.index('--rate') + 1] == '2.0'
    assert cmd[cmd.index('--start-offset') + 1] == '30.0'
    trail = plan['trail_publisher']
    assert trail == {'namespace': 'tractor_1', 'leader': '/pickup',
                     'params_file': '/share/ftl.yaml'}


def test_bag_plan_uses_the_run_params_file(tmp_path):
    run = _run(tmp_path, 'trail', params_file='/x/exp.yaml')
    plan = bag_plan(run, default_params='/share/ftl.yaml')
    assert plan['trail_publisher']['params_file'] == '/x/exp.yaml'


def test_bag_plan_b0_has_no_trail_publisher(tmp_path):
    run = _run(tmp_path, 'pure_pursuit')
    plan = bag_plan(run, default_params='/share/ftl.yaml')
    assert plan['trail_publisher'] is None
    assert plan['params']['follower'] == 'pure_pursuit'
    assert plan['params']['estimate'] is False and plan['params']['target'] == 'tractor_3'


def test_bag_plan_needs_a_run(tmp_path):
    with pytest.raises(FileNotFoundError):
        bag_plan(tmp_path / 'missing', default_params='/share/ftl.yaml')


def test_live_plan():
    plan = live_plan(leader='pickup', followers=4, world='citrus_farm_90', follower='trail')
    assert plan['bag'] is None and plan['trail_publisher'] is None
    assert plan['params']['use_sim_time'] is True
    assert plan['params']['world'] == 'citrus_farm_90'
