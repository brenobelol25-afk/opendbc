"""H6 MK4 EPS re-arm (h6-flex-v1).

After a driver override the carcontroller drops the steer request, and when it resumes the EPS grants
authority again (A_RX_STEER_REQUESTED 2 -> 1, always ~1.0 s after the grab). Without a driver override the
request never drops, and on the 2027 PHEV19 flex the EPS stayed latched in A_RX=2 for up to 49 s while
openpilot believed it was steering (routes 96b768f3e1, fc843a8661). This helper releases the request for a
short moment, the same way an override hand-back does, so the EPS can re-handshake.

All counts are in carcontroller frames (100 Hz).
"""

STUCK_FRAMES = 150    # EPS refusing (A_RX != 1) this long while we request -> release once
QUIET_FRAMES = 50     # ...only if driver torque stayed below the override threshold for the last 0.5 s
RELEASE_FRAMES = 30   # request released for 0.3 s
MAX_ATTEMPTS = 3      # then give up until the EPS obeys again (the 2 s steerFaultTemporary warning stays)


class Mk4EpsRearm:
  def __init__(self) -> None:
    self.stuck_frames = 0
    self.quiet_frames = 0
    self.release_frames = 0
    self.attempts = 0

  def update(self, *, lat_active: bool, cc_lat_active: bool, eps_obeying: bool, driver_quiet: bool) -> bool:
    """lat_active: request after the driver-override logic. Returns the request to actually send."""
    self.quiet_frames = min(self.quiet_frames + 1, QUIET_FRAMES) if driver_quiet else 0

    if eps_obeying or not cc_lat_active:
      self.stuck_frames = 0
      if eps_obeying:
        self.attempts = 0
    elif lat_active and self.release_frames == 0:
      self.stuck_frames += 1

    if self.stuck_frames >= STUCK_FRAMES and self.quiet_frames >= QUIET_FRAMES and self.attempts < MAX_ATTEMPTS:
      self.release_frames = RELEASE_FRAMES
      self.stuck_frames = 0
      self.attempts += 1

    if self.release_frames > 0:
      self.release_frames -= 1
      return False
    return lat_active
