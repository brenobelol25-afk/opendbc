import numpy as np
from opendbc.car.gwm.mk4_long import mk4_accel_comp


def test_never_amplifies_and_keeps_sign():
  for v in (0., 5., 10., 15., 20., 30.):
    for a in np.linspace(-3.5, 2.0, 551):
      o = mk4_accel_comp(float(a), v)
      assert abs(o) <= abs(a) + 1e-9
      assert o == 0.0 or np.sign(o) == np.sign(a)


def test_gas_scaled_by_speed():
  assert abs(mk4_accel_comp(0.4, 15 / 3.6) - 0.4 / 1.7) < 1e-6   # town: car over-delivers 1.7x
  assert abs(mk4_accel_comp(0.4, 80 / 3.6) - 0.4 / 1.35) < 1e-6  # highway: still ~1.35x (v15)


def test_monotonic():
  xs = np.linspace(-3.5, 2.0, 551)
  ys = [mk4_accel_comp(float(x), 10.) for x in xs]
  assert all(b >= a - 1e-9 for a, b in zip(ys, ys[1:]))


def test_hard_braking_unchanged():
  assert abs(mk4_accel_comp(-2.0) - -2.0) < 0.1
  assert mk4_accel_comp(-3.5) == -3.5


def test_small_brake_becomes_coast():
  # -0.16 used to cross the -0.15 brake-request threshold; now it stays in the coast band
  assert mk4_accel_comp(-0.16) > -0.15
