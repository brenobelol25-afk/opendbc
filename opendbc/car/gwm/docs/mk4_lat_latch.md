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

## Strategy (shipped)

1. **Override** (unchanged trigger): |driver torque| > 130 for 10 frames, or > 170 once.
2. **Hold** at least 1 s after the **last** |torque| > 130 (it is refreshed while the driver keeps pushing; the old hold
   ran out mid-turn).
3. **Return by position**: after the hold, the request comes back only when the driver has handed back a wheel near
   center and still: |wheel| <= 30 deg and |wheel rate| <= 30 deg/s (rate over 0.1 s of measured angle). At all speeds.
4. **Resume into a turning wheel**: when `latActive` rises (engage, leaving a standstill) with |wheel| > 30 deg and
   |rate| > 30 deg/s, the wheel is the driver's (same as an override) until handed back.
5. **Never start holding a wheel past 330 deg** (any speed): a request that begins there is clipped to 360 and pulls
   the wheel back (e.g. leaving a standstill mid-U-turn with the wheel still, which rule 4 does not catch).
   This happened once in the data: route 201 9:07.8, leaving a stop with the wheel still at 410 deg from the driver's
   turn; the request started, the command clipped at 360 and pulled the wheel back ~50 deg.
6. A turn openpilot is already steering is never dropped by rules 3-5, not even past 330 deg (the 360 command clip is
   the limit there). In the data openpilot never winds the wheel that far by itself: over 141 min of it steering with no
   driver push in the previous 5 s, the wheel was past 90 deg for 1.1 s and peaked at ~110 deg
   (`_scripts/lat_latch/self_steer_max.py`).

`interface.py` counts the EPS fault (`steerFaultTemporary`) against what the carcontroller **actually requested**
(`CC.lat_active_out`), not `CC.latActive`: while the latch leaves the wheel idle the EPS is not meant to obey, and a hold
longer than the 1.5 s grab hold-off would otherwise raise a false fault, latched until disengage.

Panda safety: unchanged. Every rule only drops the request; idle frames carry the measured wheel angle, which passes
`steer_angle_cmd_inactive_check`, and re-entry starts from the measured wheel (bumpless).

Why position and not hand force: this driver's hand alone, driving straight by hand, reads 54 median and > 75 a third of
the time (openpilot steering straight: 22 median). A "hands off" torque gate sits in the middle of a normal grip: it
kept lateral off on straights and still let it back in mid-corner.

## Alternatives evaluated

Replay of 16 drives with engagement (238 min engaged, 181 min lateral active), per-frame carState torque/angle/speed and
`CC.latActive`. Re-grab = request rising edge while `latActive` was on for the previous 2 s (not an engage or a
standstill resume); "fight" = a re-grab followed by |torque| > 130 within 1.5 s (the lock).

| Strategy | Mid-corner re-grabs (fights) | Pulls > 330 deg | Wait on straights | >= 40 kph re-grabs followed by a fight | Hands-off lateral lost >= 40 kph |
|---|---|---|---|---|---|
| Old latch | 141 (127) | 12 | - | 242 | - |
| P3+: return below 35-45 kph once torque < 75 and rate < 25 deg/s for 0.3 s, wheel < 150 deg | 18 (10) | 0 | 133 s, p50 0.33 s | 228 | 3 s |
| **Shipped: return by position (30 deg, 30 deg/s), hold refreshed** | **0 (0)** | **0** | **70 s, p50 0.03 s** | **171** | 26 s |

Also rejected:
- *Hand-force release at all speeds* (torque < 60-80 for 0.3-0.5 s): 111-330 s of lateral lost on the highway.
- *No request above 90 deg at low speed* (Hyundai): 90 deg is Hyundai's EPS fault limit; openpilot steers past it
  hands-off in roundabouts (up to 90.6 deg at 24 kph, route 1c8).
- *Faster command on re-grab*: brings back the crawl hunting the 0.6 deg/20 ms cap fixed (routes 70/72/73), needs a
  panda change, and a faster grab of a turning wheel is still a grab.
- *Command tracking the wheel*: with the request on, the EPS holds whatever angle it is given; across CAN/EPS lag it
  still resists a 45-180 deg/s turn.

The shipped strategy came from an independent (blind) analysis by a second model of the same data; the P3+ variant was
ours. The counterfactual caveat applies to both: the torque was recorded under the old latch, and the driver may react
differently to the new one.

## Known costs and risks

- After taking over in a long bend or a roundabout, openpilot only steers again once the wheel is back under 30 deg.
- `steerSaturated` ("Turn Exceeds Steering Limit"): controlsd still sees `latActive` while the latch holds the wheel
  idle; once 2 s pass without `steeringPressed` (155 on / 120 off) in a curve > 1 m/s^2, the visual alert can show
  (no sound on MK4, no disengage). The replay found up to 26 unwinds > 1 s at > 18 kph with |torque| <= 120.

## Logging and validation

`gwmLatState.reason` (card.py) now tells why steering is held off: `driverOverride`, `wheelReturning` (override over,
waiting for the wheel back near center), `wheelPastMax`, besides `epsNotObeying` / `standstill` / `inactive`.

After a drive, check: remaining low-speed request rising edges with |wheel| > 30 deg; time in `wheelReturning` on
straights; `steerSaturated` and `steerFaultTemporary` events during held-off frames; the driver's count of locks.

## Re-tuning

Tools (local, not in git): `~/code/opendbc/_routes/_scripts/lat_latch/`; per-drive frame cache
`~/code/opendbc/_routes/_cache/lat_latch/*.npy` (columns in its README.md). Run from the worktree's opendbc so the replay
uses the code under test:

    cd ~/code/openpilot.worktrees/mk4-icc/opendbc_repo
    uv run --frozen python ~/code/opendbc/_routes/_scripts/lat_latch/latch_replay2.py   # old vs shipped latch
    uv run --frozen python ~/code/opendbc/_routes/_scripts/lat_latch/hwy.py             # >= 40 kph re-grabs / losses

New drives: extract them into the cache with `latch_replay.py <route_prefix>...` (from `~/code/opendbc`, it writes one
`.npy` per drive), then rerun the two above.
