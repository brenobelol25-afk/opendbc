import numpy as np
from opendbc.car.gwm.mk4_long import mk4_accel_comp


def test_never_amplifies_and_keeps_sign():
  for a in np.linspace(-3.5, 2.0, 551):
    o = mk4_accel_comp(float(a))
    assert abs(o) <= abs(a) + 1e-9
    assert o == 0.0 or np.sign(o) == np.sign(a)


def test_monotonic():
  xs = np.linspace(-3.5, 2.0, 551)
  ys = [mk4_accel_comp(float(x)) for x in xs]
  assert all(b >= a - 1e-9 for a, b in zip(ys, ys[1:]))


def test_hard_braking_unchanged():
  assert abs(mk4_accel_comp(-2.0) - -2.0) < 0.1
  assert mk4_accel_comp(-3.5) == -3.5


def test_small_brake_becomes_coast():
  # -0.16 used to cross the -0.15 brake-request threshold; now it stays in the coast band
  assert mk4_accel_comp(-0.16) > -0.15
