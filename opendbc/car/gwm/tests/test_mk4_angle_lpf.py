"""MK4 requested-angle low-pass: the model's curvature alternates frame to frame (route 1ec: +-3 deg of wheel at
5 kph while stopping behind a car, ~1 deg at highway); the wheel followed it. The filter must damp that jitter and
still follow a real steering change quickly at highway speed."""
import unittest

from opendbc.car.gwm.carcontroller import MK4_ANGLE_LPF_DT, mk4_angle_lpf


def _run(targets, v_kph, start=0.0):
  y, out = start, []
  for x in targets:
    y = mk4_angle_lpf(y, x, v_kph)
    out.append(y)
  return out


class TestMk4AngleLpf(unittest.TestCase):
  def test_low_speed_jitter_is_damped(self):
    targets = [5 + (3 if k % 2 else -3) for k in range(200)]  # +-3 deg every 20 ms around 5 deg
    out = _run(targets, 5, start=5.0)[50:]
    self.assertLess(max(out) - min(out), 0.6)  # was 6 deg peak to peak
    self.assertAlmostEqual(sum(out) / len(out), 5.0, delta=0.2)

  def test_highway_step_is_followed_quickly(self):
    out = _run([2.0] * 50, 100)
    k90 = next(k for k, y in enumerate(out) if y >= 1.8)
    self.assertLessEqual(k90 * MK4_ANGLE_LPF_DT, 0.16)  # 90% within ~0.15 s (tau 0.06 s)

  def test_no_steady_state_error(self):
    for v in (0, 30, 60, 120):
      self.assertAlmostEqual(_run([7.5] * 500, v)[-1], 7.5, places=3)


if __name__ == "__main__":
  unittest.main()
