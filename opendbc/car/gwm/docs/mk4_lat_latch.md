# MK4 lateral hand-off latch

Code: `opendbc/car/gwm/mk4_lat_latch.py` (`Mk4LatLatch`), called from `carcontroller.py` every frame (100 Hz).
Tests: `tests/test_mk4_lat_latch.py`, `tests/test_mk4_end_to_end.py`. Decided 2026-11-30 after routes 201/202.

## Problem

The MK4 steers by **angle**: while the request is on (`EPS_LKAS_ANGLE_ENABLE` 0x3F) the EPS holds the commanded wheel
angle; idle (0x1F) leaves the wheel free. There is no torque-limit field, so unlike Toyota (`TORQUE_WIND_DOWN`) or Nissan
(`lkas_max_torque`) the EPS cannot "give" under the driver's hand. The only lever is *when* to send the request.

Driver report: "in the middle of a turn at an intersection, openpilot briefly locks the wheel".

Routes 201/202 (2026-11-30): the driver turns intersection corners by hand (override active 67-75% of turning time).
The old latch (override at |torque| > 130 for 100 ms or > 170 once, then a fixed 1 s hold) handed the wheel back as soon
as the torque dipped under 130, which happens hand over hand and while the wheel unwinds on caster torque. The command
then came back rate-limited (0.6 deg/20 ms = 30 deg/s below 25 kph) while the driver turned at 45-180 deg/s, so the EPS
held the wheel until the next override, ~0.1 s later: the lock. 2-4 times per corner. Past 360 deg (`STEER_ANGLE_MAX`)
the command clips, so a re-grab at 410 deg pulled the wheel back 50-80 deg.

## Strategy (shipped): one rule

1. **Override** (unchanged trigger): |driver torque| > 130 for 10 frames, or > 170 once.
2. **Hold** at least 1 s after the **last** |torque| > 130 (refreshed while the driver keeps pushing; the old hold ran out
   mid-turn).
3. **Hand back by position**: after the hold, openpilot steers again only once the wheel is near center and still:
   |wheel| <= 30 deg and |wheel rate| <= 30 deg/s (rate over 0.1 s of measured angle). Any speed.

The latch runs while disengaged too, so a turn the driver made just before engaging (or before a stop) stays theirs
until handed back. A turn openpilot is steering by itself is never dropped.

`interface.py` counts the EPS fault (`steerFaultTemporary`) against what the carcontroller **actually requested**
(`CC.lat_active_out`), not `CC.latActive`: while the latch leaves the wheel idle the EPS is not meant to obey, and a hold
longer than the 1.5 s grab hold-off would otherwise raise a false fault, latched until disengage.

Panda safety: unchanged. The latch only drops the request; idle frames carry the measured wheel angle, which passes
`steer_angle_cmd_inactive_check`, and re-entry starts from the measured wheel (bumpless).

Why position and not hand force: this driver's hand alone, driving straight by hand, reads 54 median and > 75 a third of
the time (openpilot steering straight: 22 median). A "hands off" torque gate sits in the middle of a normal grip: it
kept lateral off on straights and still let it back in mid-corner.

## How it was chosen

Replay of 16 drives with engagement (238 min engaged, 181 min lateral active), per-frame carState torque/angle/speed and
`CC.latActive`. Re-grab = request rising edge while `latActive` was on for the previous 2 s (not an engage or a
standstill resume); "fight" = a re-grab followed by |torque| > 130 within 1.5 s (the lock).

| Strategy | Mid-corner re-grabs (fights) | Wait on straights | >= 40 kph re-grabs followed by a fight | Hands-off lateral lost >= 40 kph |
|---|---|---|---|---|
| Old latch | 141 (127) | - | 242 | - |
| P3+: return below 35-45 kph once torque < 75 and rate < 25 deg/s for 0.3 s, wheel < 150 deg | 18 (10) | 133 s, p50 0.33 s | 228 | 3 s |
| **Shipped: hand back by position** | **0 (0)** | **69 s, p50 0.03 s** | **171** | 26 s |

The shipped rule came from an independent (blind) analysis of the same data by a second model; P3+ was ours.

Rules tried on top of it and dropped (`_scripts/lat_latch/simplify.py`), because each only patched another's side effect:

| Variant | Engages into a wheel the driver is turning | Engages past 330 deg |
|---|---|---|
| **The rule alone** | **3** | **0** |
| + reset the latch on disengage (so an engage in a curve steers at once) | 12 | 3 |
| + treat an engage into a turning wheel as an override | 0 | 3 |
| + never start a request past 330 deg | 0 | 0 |

Mid-corner re-grabs stay 0 in all four, and the lateral time lost differs by 2-4 s. The reset only matters when the
driver engages in a curve right after pushing the wheel: openpilot then waits for the wheel back near center, which is
safe (the wheel stays free). openpilot by itself never winds the wheel near 330 deg: over 141 min of it steering with
no driver push in the previous 5 s, the wheel was past 90 deg for 1.1 s and peaked at ~110 deg
(`_scripts/lat_latch/self_steer_max.py`). The one engage past 330 deg in the data (route 201 9:07.8, wheel at 410 deg
from the driver's turn before a stop) is already covered by the rule alone.

Also rejected:
- *Hand-force release at all speeds* (torque < 60-80 for 0.3-0.5 s): 111-330 s of lateral lost on the highway.
- *No request above 90 deg at low speed* (Hyundai): 90 deg is Hyundai's EPS fault limit; openpilot steers past it
  hands-off in roundabouts (up to ~110 deg).
- *Faster command on re-grab*: brings back the crawl hunting the 0.6 deg/20 ms cap fixed (routes 70/72/73), needs a
  panda change, and a faster grab of a turning wheel is still a grab.
- *Command tracking the wheel*: with the request on, the EPS holds whatever angle it is given; across CAN/EPS lag it
  still resists a 45-180 deg/s turn.

Counterfactual caveat: the torque was recorded under the old latch; the driver may react differently to the new one.

## Known costs and risks

- After taking over in a long bend or a roundabout, openpilot only steers again once the wheel is back under 30 deg.
- `steerSaturated` ("Turn Exceeds Steering Limit"): controlsd still sees `latActive` while the latch holds the wheel
  idle. latcontrol_angle flags saturation after `steerLimitTimer` (1.0 s) of an angle error worth >= 0.6 m/s^2
  (`GWM_SATURATION_LAT_ACCEL`); selfdrived then shows the visual alert (no sound on MK4, no disengage) if 2 s passed
  without `steeringPressed` (155 on / 120 off) and the desired lateral accel is > 1 m/s^2 and undershot by > 1.2x.
- Hand-back in a brisk highway curve (pre-existing, any engage does it): `apply_steer_angle_limits_vm` caps the command
  at 3 m/s^2 (16 deg of wheel at 100 kph), so a hand-back with the wheel between that and 30 deg starts above the cap;
  the panda rejects the first frames until the command walks down to the wheel. Narrower than with the old latch,
  which handed back at any angle.

## Logging and validation

`gwmLatState.reason` (card.py) tells why steering is held off: `driverOverride` (within the hold), `wheelReturning`
(hold over, waiting for the wheel back near center), besides `epsNotObeying` / `standstill` / `inactive`.

After a drive, check: remaining request rising edges with |wheel| > 30 deg; time in `wheelReturning` on straights;
`steerSaturated` and `steerFaultTemporary` events during held-off frames; the driver's count of locks.

## Re-tuning

Tools (local, not in git): `~/code/opendbc/_routes/_scripts/lat_latch/`; per-drive frame cache
`~/code/opendbc/_routes/_cache/lat_latch/*.npy` (columns in its README.md). Run from the worktree's opendbc so the replay
uses the code under test:

    cd ~/code/openpilot.worktrees/mk4-icc/opendbc_repo
    uv run --frozen python ~/code/opendbc/_routes/_scripts/lat_latch/latch_replay2.py   # old vs shipped latch
    uv run --frozen python ~/code/opendbc/_routes/_scripts/lat_latch/hwy.py             # >= 40 kph re-grabs / losses

New drives: extract them into the cache with `latch_replay.py <route_prefix>...` (from `~/code/opendbc`, it writes one
`.npy` per drive), then rerun the two above.
