"""
O ``rms_rate`` com instantes repetidos (pos-campanha, R1).

Duas mensagens do ``cmd_vel`` às vezes ficam gravadas no bag com o mesmo instante. Antes, o
``np.gradient`` dividia por zero, a métrica saía infinita e o ``analyze`` a descartava. Agora
fica a primeira amostra de cada instante, e o valor é o mesmo da série sem as repetidas.
"""

import math

from ftl_analysis.metrics import rms_rate
import numpy as np
import pytest


def test_repeated_instants_give_the_value_without_them():
    t = np.linspace(0.0, 10.0, 201)
    values = np.sin(t)
    clean = rms_rate(t, values)
    repeated_t = np.insert(t, [50, 120, 121], [t[49], t[119], t[120]])
    repeated_v = np.insert(values, [50, 120, 121], [7.0, -3.0, 9.0])
    result = rms_rate(repeated_t, repeated_v)
    assert math.isfinite(result)
    assert result == pytest.approx(clean, rel=1e-12)


def test_instant_going_back_is_ignored():
    t = np.array([0.0, 1.0, 2.0, 1.5, 3.0])
    values = np.array([0.0, 1.0, 2.0, 50.0, 3.0])
    assert rms_rate(t, values) == pytest.approx(1.0)


def test_series_without_repeats_is_unchanged():
    t = np.linspace(0.0, 10.0, 1001)
    assert rms_rate(t, 0.3 * t) == pytest.approx(0.3, rel=1e-3)
