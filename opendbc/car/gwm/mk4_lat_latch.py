"""MK4 lateral hand-off latch: when the carcontroller sends the angle request (0x3F) and when it leaves the wheel idle.

MK4 steers by angle: while the request is on, the EPS holds the commanded angle, so it fights a driver who turns the
wheel faster than the command can follow (0.6 deg/20 ms below 25 kph). Everything here only ever drops the request
(idle 0x1F, wheel free); openpilot's own engagement (CC.latActive) and the panda limits are unchanged.
"""
from collections import deque

from opendbc.car import DT_CTRL

# Driver override (NOT carstate.steeringPressed: that is the separate shared-code steerOverride event, on above 155 / off
# below 120). Tuned for fully hands-off use. 100 sustained was the "soquinho" cause: the torque sensor reads EPS reaction
# torque up to ~134 hands-off in light curves (routes 56/57/58: >100 for 8-23% of curve time), so the latch false-tripped
# ~1x/36s engaged and released the wheel mid-curve for the 1 s hold. 100 Hz replay on route 1f: 130/170 keeps every real
# grab (2/2) with ZERO hands-off trips (sustained hands-off never exceeds 140; longest run >120 was 160 ms). Trade-off: a
# gentle grab below 130 sustained no longer hands off (the old reason for 100) — accepted, it cost a soquinho every ~36 s.
OVERRIDE_TORQUE = 130          # sustained |driver torque| to hand off; hands-off peaks (~134) are single frames, absorbed by debounce
OVERRIDE_INSTANT_TORQUE = 170  # firm grab -> release within one frame
OVERRIDE_FRAMES = 10           # ~100 ms @100 Hz
# Hold lat off ~1 s after override (OEM-style) so OP does not re-grab every torque dip.
OVERRIDE_HOLD_FRAMES = 100

# Low-speed re-entry (the mid-corner "lock", routes 201/202): drivers turn intersection corners by hand, hand over hand,
# so the torque dips under 130 for a moment and the request came back after the 1 s hold 2-4x per corner; the rate-limited
# command then held a wheel turning 45-180 deg/s until the next override (~0.1 s). Below MK4_LAT_SLOW_ON_KPH (until above
# MK4_LAT_SLOW_OFF_KPH) the request only comes back (after an override, a standstill, or an engage) once the hands are off
# and the wheel is still for 0.3 s, with the wheel under MK4_LAT_REENTRY_DEG. Like Tesla/PSA, which wait for the driver to
# let go. A turn openpilot is already steering is never dropped by this. Replay of 16 drives / 238 min engaged: mid-corner
# re-grabs 168 -> ~34, no highway change.
MK4_LAT_SLOW_ON_KPH = 35.
MK4_LAT_SLOW_OFF_KPH = 45.
MK4_LAT_QUIET_TORQUE = 75      # |driver torque| below this counts as hands off
MK4_LAT_QUIET_RATE = 25.       # deg/s; the wheel counts as still below this
MK4_LAT_QUIET_FRAMES = 30      # 0.3 s
MK4_LAT_RATE_FRAMES = 5        # wheel rate from the angle 50 ms back (carstate STEERING_RATE is not validated on MK4)
MK4_LAT_REENTRY_DEG = 150.     # openpilot steers past this hands-off at low speed only ~0.2% of the time
# STEER_ANGLE_MAX is 360: past it the command clips, and a request that came back at 410 deg pulled the wheel back
# 50-80 deg (routes 201 9:00, 10:24). Never hold the wheel past MK4_LAT_MAX_DEG, at any speed.
MK4_LAT_MAX_DEG = 330.
MK4_LAT_MAX_RESUME_DEG = 300.


class Mk4LatLatch:
  def __init__(self):
    self.override_active = False
    self.override_counter = 0
    self.override_hold = 0
    self.slow = True
    self.quiet_frames = 0
    self.past_max = False
    self.active = False
    self.angles: deque[float] = deque(maxlen=MK4_LAT_RATE_FRAMES + 1)

  def update(self, lat_request: bool, driver_torque: float, wheel_deg: float, v_kph: float) -> bool:
    """True when the carcontroller should send the angle request this frame (called at 100 Hz)."""
    tq = abs(driver_torque)
    if tq > OVERRIDE_INSTANT_TORQUE:
      self.override_counter = OVERRIDE_FRAMES
    elif tq > OVERRIDE_TORQUE:
      self.override_counter = min(OVERRIDE_FRAMES, self.override_counter + 1)
    else:
      self.override_counter = max(0, self.override_counter - 1)
    if self.override_active:
      # OEM-style hold: keep control handed back for OVERRIDE_HOLD_FRAMES, then release only once the driver torque has
      # actually decayed.
      if self.override_hold > 0:
        self.override_hold -= 1
      if self.override_counter <= 0 and self.override_hold <= 0:
        self.override_active = False
    elif self.override_counter >= OVERRIDE_FRAMES:
      self.override_active = True
      self.override_hold = OVERRIDE_HOLD_FRAMES

    self.angles.append(wheel_deg)
    rate = (wheel_deg - self.angles[0]) / (DT_CTRL * (len(self.angles) - 1)) if len(self.angles) > 1 else 0.
    quiet = tq < MK4_LAT_QUIET_TORQUE and abs(rate) < MK4_LAT_QUIET_RATE
    self.quiet_frames = min(self.quiet_frames + 1, MK4_LAT_QUIET_FRAMES) if quiet else 0

    if v_kph < MK4_LAT_SLOW_ON_KPH:
      self.slow = True
    elif v_kph > MK4_LAT_SLOW_OFF_KPH:
      self.slow = False

    if abs(wheel_deg) > MK4_LAT_MAX_DEG:
      self.past_max = True
    elif abs(wheel_deg) < MK4_LAT_MAX_RESUME_DEG:
      self.past_max = False

    active = lat_request and not self.override_active and not self.past_max
    if active and not self.active and self.slow:
      active = self.quiet_frames >= MK4_LAT_QUIET_FRAMES and abs(wheel_deg) < MK4_LAT_REENTRY_DEG
    self.active = active
    return active
