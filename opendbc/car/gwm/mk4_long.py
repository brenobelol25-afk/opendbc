"""H6 MK4 longitudinal response compensation (h6-flex-v7).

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


def mk4_accel_comp(accel: float) -> float:
  out = float(np.interp(accel, _CMD, _OUT))
  # never amplify, keep the sign
  if abs(out) > abs(accel):
    out = accel
  return out
