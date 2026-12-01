"""MK4 lateral hand-off latch (mk4_lat_latch.py): override hold, wheel handed back near center, wheel past the clip."""
import unittest

from opendbc.car.gwm.mk4_lat_latch import (Mk4LatLatch, MK4_LAT_MAX_DEG, MK4_LAT_RETURN_DEG,
                                           OVERRIDE_HOLD_FRAMES)


class TestMk4LatLatch(unittest.TestCase):
  def setUp(self):
    self.L = Mk4LatLatch()
    self.wheel = 0.

  def run_frames(self, n, tq=0., rate=0., req=True):
    """n frames at 100 Hz; rate in deg/s moves the wheel. Returns the latch output per frame."""
    out = []
    for _ in range(n):
      self.wheel += rate * 0.01
      out.append(self.L.update(req, tq, self.wheel))
    return out

  def grab(self):
    self.run_frames(1, tq=200)
    self.assertTrue(self.L.override_active)

  def test_engage_is_immediate(self):
    self.assertTrue(self.run_frames(1)[0])

  def test_disengaged_is_off(self):
    self.assertFalse(any(self.run_frames(100, req=False)))

  def test_hand_over_hand_corner_does_not_regrab(self):
    # route 201: the driver turns the corner by hand; the torque dips below 130 between hand moves and while unwinding
    self.run_frames(10)
    self.grab()
    out = []
    for _ in range(3):  # wind up to ~270 deg, hand over hand
      out += self.run_frames(40, tq=150, rate=50.) + self.run_frames(150, tq=40, rate=50.)
    out += self.run_frames(250, tq=20, rate=-100.)  # unwind on caster torque, past the 1 s hold
    self.assertFalse(any(out))
    self.assertTrue(self.L.return_wait)  # gwmLatState wheelReturning
    # back near center and still: openpilot steers again
    self.wheel = 10.
    out = self.run_frames(30)
    self.assertFalse(out[0])
    self.assertTrue(out[-1])
    self.assertFalse(self.L.return_wait)

  def test_hold_refreshes_while_the_driver_keeps_pushing(self):
    self.grab()
    out = self.run_frames(OVERRIDE_HOLD_FRAMES * 3, tq=150)  # straight wheel, long steady push
    out += self.run_frames(OVERRIDE_HOLD_FRAMES - 2)
    self.assertFalse(any(out))
    self.assertTrue(any(self.run_frames(5)))

  def test_highway_nudge_hands_back_after_the_hold(self):
    # a lane-change nudge: wheel near center, hand off after it -> 1 s hold, then openpilot again
    self.grab()
    out = self.run_frames(OVERRIDE_HOLD_FRAMES + 20, tq=60)
    self.assertFalse(any(out[:OVERRIDE_HOLD_FRAMES - 1]))
    self.assertTrue(out[-1])

  def test_resume_into_a_turning_wheel_is_the_drivers(self):
    # standstill at an intersection: latActive comes back while the driver is already turning the wheel
    self.run_frames(20, rate=200., req=False)
    self.assertGreater(abs(self.wheel), MK4_LAT_RETURN_DEG)
    self.assertFalse(self.run_frames(1, rate=200.)[0])
    self.assertTrue(self.L.override_active)

  def test_resume_into_a_still_wheel_steers(self):
    self.wheel = 60.
    self.run_frames(20, req=False)
    self.assertTrue(self.run_frames(1)[0])

  def test_a_turn_openpilot_steers_is_not_dropped(self):
    self.assertTrue(all(self.run_frames(250, tq=50., rate=100.)))  # hands-off, to 250 deg
    self.assertGreater(self.wheel, MK4_LAT_RETURN_DEG)

  def test_never_starts_on_a_wheel_past_the_clip(self):
    # leaving a standstill mid-U-turn with the wheel still past 330: the command would clip at 360 and pull it back
    self.wheel = MK4_LAT_MAX_DEG + 20
    self.run_frames(20, req=False)
    self.assertFalse(any(self.run_frames(50)))
    self.assertTrue(self.L.past_max)  # gwmLatState wheelPastMax
    self.wheel = MK4_LAT_MAX_DEG - 5
    self.assertTrue(self.run_frames(1)[0])
    self.assertFalse(self.L.past_max)

  def test_a_turn_openpilot_steers_past_330_is_kept(self):
    self.assertTrue(all(self.run_frames(400, tq=50., rate=100.)))  # hands-off, to 400 deg
    self.assertGreater(self.wheel, MK4_LAT_MAX_DEG)


if __name__ == "__main__":
  unittest.main()
