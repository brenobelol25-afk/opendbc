"""H6 MK4 longitudinal response compensation (h6-flex-v7, speed-dependent gas side in v9).

The 2027 PHEV19 flex answers small brake requests and firm acceleration requests with more than was asked
(route 9969304f80, command -> measured aEgo 0.3-0.8 s later, hands/feet off):
  -0.16 -> -0.25 (x1.5)   -0.36 -> -0.42 (x1.2)   -0.65 -> -0.71 (x1.1)
  +0.17 -> +0.16 (x1.0)   +0.41 -> +0.46 (x1.1)   +0.78 -> +0.95 (x1.2)
(route 4962f57300 gives the same shape). The over-response makes every small correction a felt "tap" and
feeds a slow ~14 s speed hunt behind a lead. This map shrinks the request in those ranges so the car delivers
roughly what the planner asked; at -1 m/s^2 and beyond it is (almost) identity, so hard braking is unchanged.
It only ever reduces the magnitude, never increases it.
"""
import numpy as np

_CMD = [-3.5, -1.0, -0.5,  -0.36, -0.16, 0.0, 0.2, 0.41, 0.8,  1.2, 2.0]
_OUT = [-3.5, -0.96, -0.43, -0.30, -0.11, 0.0, 0.2, 0.37, 0.66, 1.0, 1.8]


# h6-flex-v9: the positive (gas) response depends on speed. Measured gain real/sent on routes 9969304f80, 4962f57300,
# 419f16a443, 539ed7a3e6 (0.5 s lag, hands/feet off): 5-25 km/h ~1.7x, 25-45 ~1.5x, 45-70 ~1.0-1.2x, 70+ ~1.0x.
# The v7 map (speed-independent) left town driving at +60-80% over the request, the main source of surges there.
_GAS_V_KPH = [0., 25., 40., 55., 65.]
# h6-flex-v15: highway night drive dbae7f9ac2 (relaxed/standard, no lead, catching up to set speed): at 55-90 km/h
# the car still delivered ~1.35x the command (0.29 -> 0.39 m/s2 median, p90 ~1.0), so the old 1.1/1.0 felt rushed.
_GAS_GAIN = [1.7, 1.7, 1.5, 1.35, 1.35]


def mk4_accel_comp(accel: float, v_ego: float = 30.) -> float:
  if accel > 0:
    out = accel / float(np.interp(v_ego * 3.6, _GAS_V_KPH, _GAS_GAIN))
  else:
    out = float(np.interp(accel, _CMD, _OUT))
  # never amplify, keep the sign
  if abs(out) > abs(accel):
    out = accel
  return out
