import unittest

from opendbc.car.gwm.mk4_rearm import Mk4EpsRearm, STUCK_FRAMES, QUIET_FRAMES, RELEASE_FRAMES, MAX_ATTEMPTS


def run(r, n, **kw):
  args = dict(lat_active=True, cc_lat_active=True, eps_obeying=True, driver_quiet=True)
  args.update(kw)
  return [r.update(**args) for _ in range(n)]


class TestMk4EpsRearm(unittest.TestCase):
  def test_obeying_never_releases(self):
    self.assertTrue(all(run(Mk4EpsRearm(), 1000)))

  def test_stuck_releases_once_then_resumes(self):
    r = Mk4EpsRearm()
    out = run(r, STUCK_FRAMES - 1, eps_obeying=False)
    self.assertTrue(all(out))
    out = run(r, RELEASE_FRAMES + 1, eps_obeying=False)
    self.assertEqual(out.count(False), RELEASE_FRAMES)
    self.assertTrue(out[-1])

  def test_driver_override_one_second_is_left_alone(self):
    # a normal grab: A_RX=2 for ~1 s with torque high -> no release from this helper
    r = Mk4EpsRearm()
    self.assertTrue(all(run(r, 100, eps_obeying=False, driver_quiet=False)))

  def test_needs_quiet_driver(self):
    r = Mk4EpsRearm()
    out = run(r, STUCK_FRAMES + 50, eps_obeying=False, driver_quiet=False)
    self.assertTrue(all(out))
    out = run(r, QUIET_FRAMES + 1, eps_obeying=False, driver_quiet=True)
    self.assertIn(False, out)

  def test_gives_up_after_max_attempts(self):
    r = Mk4EpsRearm()
    out = run(r, (STUCK_FRAMES + RELEASE_FRAMES) * (MAX_ATTEMPTS + 3), eps_obeying=False)
    releases = sum(1 for a, b in zip([True] + out, out) if a and not b)
    self.assertEqual(releases, MAX_ATTEMPTS)
    run(r, 1, eps_obeying=True)
    self.assertEqual(r.attempts, 0)

  def test_not_engaged_does_nothing(self):
    r = Mk4EpsRearm()
    out = run(r, 1000, lat_active=False, cc_lat_active=False, eps_obeying=False)
    self.assertFalse(any(out))
    self.assertEqual(r.stuck_frames, 0)


if __name__ == "__main__":
  unittest.main()
