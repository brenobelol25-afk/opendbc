"""MK4 lateral hand-off latch: when the carcontroller sends the angle request (0x3F) and when it leaves the wheel idle.

MK4 steers by angle: while the request is on, the EPS holds the commanded angle, so it fights a driver who turns the
wheel faster than the command can follow (0.6 deg/20 ms below 25 kph). Everything here only ever drops the request
(idle 0x1F, wheel free); openpilot's own engagement (CC.latActive) and the panda limits are unchanged.
Strategy, data and the alternatives rejected: docs/mk4_lat_latch.md.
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
# Hold lat off >= 1 s after the last |torque| > OVERRIDE_TORQUE (refreshed while the driver keeps pushing).
OVERRIDE_HOLD_FRAMES = 100

# The mid-corner "lock" (routes 201/202): drivers turn intersection corners by hand, hand over hand, and unwind on caster
# torque (< 130), so the 1 s hold ran out mid-turn and the request came back at the apex or while unwinding; the
# rate-limited command then held a wheel turning 45-180 deg/s until the next override (~0.1 s). After an override the
# request now comes back only once the driver has handed back a wheel near center and still: |wheel| <= MK4_LAT_RETURN_DEG
# and |rate| <= MK4_LAT_RETURN_RATE. Position, not hand force: this driver's hand alone holds 54 median / > 75 a third of
# the time on a straight road, so a "hands off" torque gate kept lateral off on straights and still let it in mid-corner.
# Replay of 16 drives / 238 min engaged: mid-corner re-grabs 141 -> 0, re-grabs at >= 40 kph followed by a new override
# 242 -> 171, wait on straights 70 s in total (p50 0.03 s), hands-off lateral lost at >= 40 kph 26 s.
MK4_LAT_RETURN_DEG = 30.
MK4_LAT_RETURN_RATE = 30.      # deg/s
MK4_LAT_RATE_FRAMES = 10       # wheel rate over 0.1 s of measured angle (carstate STEERING_RATE is not validated on MK4)
# STEER_ANGLE_MAX is 360: past it the command clips, and a request that came back at 410 deg pulled the wheel back
# 50-80 deg (routes 201 9:00, 10:24). Never START holding a wheel past MK4_LAT_MAX_DEG (e.g. leaving a standstill
# mid-U-turn with the wheel still); a turn openpilot is already steering is never dropped by it.
MK4_LAT_MAX_DEG = 330.


class Mk4LatLatch:
  def __init__(self):
    self.override_active = False
    self.override_counter = 0
    self.override_hold = 0
    self.return_wait = False   # override over, waiting for the wheel back near center (gwmLatState wheelReturning)
    self.past_max = False      # request held off: it would start on a wheel past MK4_LAT_MAX_DEG (gwmLatState wheelPastMax)
    self.active = False
    self.lat_request_last = False
    self.angles: deque[float] = deque(maxlen=MK4_LAT_RATE_FRAMES + 1)

  def update(self, lat_request: bool, driver_torque: float, wheel_deg: float) -> bool:
    """True when the carcontroller should send the angle request this frame (called at 100 Hz)."""
    tq = abs(driver_torque)
    self.angles.append(wheel_deg)
    rate = (wheel_deg - self.angles[0]) / (DT_CTRL * (len(self.angles) - 1)) if len(self.angles) > 1 else 0.

    if tq > OVERRIDE_INSTANT_TORQUE:
      self.override_counter = OVERRIDE_FRAMES
    elif tq > OVERRIDE_TORQUE:
      self.override_counter = min(OVERRIDE_FRAMES, self.override_counter + 1)
    else:
      self.override_counter = max(0, self.override_counter - 1)

    # openpilot asks to steer (engage, or leaving a standstill) into a wheel the driver is turning: theirs until handed back
    if lat_request and not self.lat_request_last and abs(wheel_deg) > MK4_LAT_RETURN_DEG and abs(rate) > MK4_LAT_RETURN_RATE:
      self.override_active = True
      self.override_hold = OVERRIDE_HOLD_FRAMES

    self.return_wait = False
    if self.override_active:
      if tq > OVERRIDE_TORQUE:
        self.override_hold = OVERRIDE_HOLD_FRAMES
      self.override_hold = max(0, self.override_hold - 1)
      if self.override_counter <= 0 and self.override_hold <= 0:
        if abs(wheel_deg) <= MK4_LAT_RETURN_DEG and abs(rate) <= MK4_LAT_RETURN_RATE:
          self.override_active = False
        else:
          self.return_wait = True
    elif self.override_counter >= OVERRIDE_FRAMES:
      self.override_active = True
      self.override_hold = OVERRIDE_HOLD_FRAMES

    active = lat_request and not self.override_active
    self.past_max = active and not self.active and abs(wheel_deg) > MK4_LAT_MAX_DEG
    self.active = active and not self.past_max
    self.lat_request_last = lat_request
    return self.active
