"""Mede o RTF (tempo simulado / tempo de parede) no trecho das curvas gravadas.

rtf_probe.py <saída.yaml> <curvas, p.ex. 0,1>: de 30 m antes da primeira curva até 45 m depois da
última; também por curva. Rodava no contêiner da simulação (ver ../obs.md).
"""
import sys
import time

import rclpy
import yaml
from ftl_analysis.segments import segments
from ftl_route_driver.routes import route
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float64

BEFORE, TAIL = 30.0, 45.0
out, curves = sys.argv[1], [int(c) for c in sys.argv[2].split(',')]
rclpy.init()
node = rclpy.create_node('rtf_probe')
state = {'s': None, 'sim': None}
node.create_subscription(Float64, '/pickup/route/progress', lambda m: state.update(s=m.data), 10)
node.create_subscription(Clock, '/clock',
                         lambda m: state.update(sim=m.clock.sec + m.clock.nanosec * 1e-9), 10)
parts = [p for p in segments(route('citrus_farm_90')) if p.kind == 'curve']
result = {}
for index in curves:
    part = parts[index]
    while state['s'] is None or state['s'] < part.s0 - BEFORE:
        rclpy.spin_once(node, timeout_sec=0.2)
    sim0, wall0 = state['sim'], time.monotonic()
    print(f'curve {index}: start', flush=True)
    while state['s'] < part.s1 + TAIL:
        rclpy.spin_once(node, timeout_sec=0.2)
    sim, wall = state['sim'] - sim0, time.monotonic() - wall0
    result[f'curve_{index}'] = {'sim_s': round(sim, 2), 'wall_s': round(wall, 2),
                                'rtf': round(sim / wall, 3)}
    print(f'curve {index}: rtf {sim / wall:.3f}', flush=True)
sim = sum(r['sim_s'] for r in result.values())
wall = sum(r['wall_s'] for r in result.values())
result['total'] = {'sim_s': round(sim, 2), 'wall_s': round(wall, 2), 'rtf': round(sim / wall, 3)}
with open(out, 'w') as f:
    yaml.safe_dump(result, f)
print('saved', out, result['total'], flush=True)
