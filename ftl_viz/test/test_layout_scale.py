"""A escala de (C) acompanha o desvio visível, em valores redondos, sem pular."""

from ftl_viz import layout
import numpy as np
import pytest
from test_layout import _scene


def test_nice_scale_rounds_up_with_margin():
    assert layout.nice_scale(0.0) == 5
    assert layout.nice_scale(3.0) == 5
    assert layout.nice_scale(4.5) == 10  # 1,25 × 4,5 = 5,6
    assert layout.nice_scale(30.0) == 40
    assert layout.nice_scale(-55.0) == 75
    assert layout.nice_scale(1e6) == layout.NICE[-1]


def test_renderer_scale_grows_at_once_and_shrinks_after_a_while():
    renderer = layout.Renderer(_scene(), width=960, height=720)
    renderer.frame(50.0)  # tratores a 20 e 30 cm da pickup
    assert renderer.yhalf == 40
    assert renderer.strip.get_ylim() == pytest.approx((-40, 40))
    renderer.yhalf = 100  # como depois de uma curva com desvio maior
    renderer.frame(51.0)
    assert renderer.yhalf == 100  # ainda não encolhe
    renderer.frame(51.0 + layout.SHRINK)
    assert renderer.yhalf == 40


def test_deviation_data_is_cached_until_a_new_row():
    scene = _scene()
    dev = scene.deviation['tractor_1']
    first = dev.data()
    assert dev.data() is first
    dev.rows.append((1e9, np.nan, np.nan))
    dev._times.append(1e9)
    dev._array = None
    assert len(dev.data()) == len(first) + 1
