"""MK4 lateral hand-off latch (mk4_lat_latch.py): override hold, low-speed re-entry, wheel past the clip."""
import unittest

from opendbc.car.gwm.mk4_lat_latch import (Mk4LatLatch, MK4_LAT_MAX_DEG, MK4_LAT_MAX_RESUME_DEG, MK4_LAT_QUIET_FRAMES,
                                           MK4_LAT_REENTRY_DEG, OVERRIDE_HOLD_FRAMES)


class TestMk4LatLatch(unittest.TestCase):
  def setUp(self):
    self.L = Mk4LatLatch()
    self.wheel = 0.

  def run_frames(self, n, tq=0., v=20., rate=0., req=True):
    """n frames at 100 Hz; rate in deg/s moves the wheel. Returns the latch output per frame."""
    out = []
    for _ in range(n):
      self.wheel += rate * 0.01
      out.append(self.L.update(req, tq, self.wheel, v))
    return out

  def engaged(self, v=20.):
    self.run_frames(MK4_LAT_QUIET_FRAMES, v=v)
    self.assertTrue(self.run_frames(1, v=v)[0])

  def grab(self, v=20.):
    self.run_frames(1, tq=200, v=v)
    self.assertTrue(self.L.override_active)

  def test_highway_engage_is_immediate(self):
    self.assertTrue(self.run_frames(1, v=80.)[0])

  def test_low_speed_engage_waits_for_quiet_hands(self):
    out = self.run_frames(MK4_LAT_QUIET_FRAMES + 1, v=20.)
    self.assertFalse(any(out[:MK4_LAT_QUIET_FRAMES - 1]))
    self.assertTrue(out[-1])

  def test_hand_over_hand_corner_does_not_regrab(self):
    # route 201: the driver turns the corner by hand; torque dips below the override level between hand moves
    self.engaged()
    self.grab()
    for _ in range(4):
      out = self.run_frames(40, tq=150, rate=120.) + self.run_frames(80, tq=40, rate=120.)
      self.assertFalse(any(out))
    # wheel stopped, hands off for 0.3 s (and under the re-entry angle on the way back): openpilot takes over again
    self.wheel = 30.
    out = self.run_frames(2 * MK4_LAT_QUIET_FRAMES)
    self.assertFalse(any(out[:MK4_LAT_QUIET_FRAMES - 1]))
    self.assertTrue(out[-1])

  def test_no_reentry_with_the_wheel_wound_up(self):
    self.engaged()
    self.grab()
    self.wheel = MK4_LAT_REENTRY_DEG + 10
    self.assertFalse(any(self.run_frames(300)))
    self.wheel = MK4_LAT_REENTRY_DEG - 10
    self.assertTrue(self.run_frames(2 * MK4_LAT_QUIET_FRAMES)[-1])

  def test_highway_release_unchanged(self):
    # above 45 kph a resting hand (100, under the 130 override) does not keep lateral off after the 1 s hold
    self.engaged(v=80.)
    self.grab(v=80.)
    out = self.run_frames(OVERRIDE_HOLD_FRAMES + 20, tq=100., v=80.)
    self.assertTrue(out[-1])

  def test_speed_hysteresis(self):
    self.run_frames(1, v=50.)
    self.assertFalse(self.L.slow)
    self.run_frames(1, v=40.)
    self.assertFalse(self.L.slow)
    self.run_frames(1, v=30.)
    self.assertTrue(self.L.slow)
    self.run_frames(1, v=40.)
    self.assertTrue(self.L.slow)

  def test_a_turn_openpilot_steers_is_not_dropped_by_the_reentry_angle(self):
    self.engaged()
    self.assertTrue(all(self.run_frames(250, tq=50., rate=100.)))  # hands-off, to 250 deg
    self.assertGreater(self.wheel, MK4_LAT_REENTRY_DEG)

  def test_never_holds_the_wheel_past_the_clip(self):
    self.engaged(v=80.)
    self.wheel = MK4_LAT_MAX_DEG + 1
    self.assertFalse(self.run_frames(1, v=80.)[0])
    self.wheel = MK4_LAT_MAX_RESUME_DEG + 5  # hysteresis
    self.assertFalse(self.run_frames(1, v=80.)[0])
    self.wheel = MK4_LAT_MAX_RESUME_DEG - 5
    self.assertTrue(self.run_frames(1, v=80.)[0])

  def test_disengaged_is_off(self):
    self.assertFalse(any(self.run_frames(100, v=80., req=False)))


if __name__ == "__main__":
  unittest.main()
