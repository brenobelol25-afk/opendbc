"""MK4 gear-stalk DOWN gestures: gentle = LKAS, detent x2 = steering (stock ACC follows the car's own rules)."""
from __future__ import annotations


def update_mk4_down_gestures(*, enable_gesture: bool, further: bool, gear_d: bool, v_ego: float,
                             prev_enable_gesture: bool, engage_latch: bool, gesture_fired: bool,
                             prev_engage: int) -> tuple[int, int, bool, bool]:
  """Return (engage, lkas, engage_latch, gesture_fired).

  Full engage on detent press. LKAS pulse on release of a press that never
  reached the detent, so a hard pull sweeping through gentle does not toggle LKAS.
  """
  if enable_gesture and not prev_enable_gesture:
    engage_latch = gear_d and abs(v_ego) > 0.5
    gesture_fired = False
  engage = int(enable_gesture and further and engage_latch)
  if engage and not prev_engage:
    gesture_fired = True
  lkas = int(prev_enable_gesture and not enable_gesture and engage_latch and not gesture_fired)
  return engage, lkas, engage_latch, gesture_fired


def mk4_stalk_cancel(ap_cancel: bool, stalk_up: bool) -> bool:
  """Any stalk UP turns everything off.

  The column module sends AP_CANCEL only when the lever reaches the UP detent. A lighter tap only sets
  GEAR_STALK.STALK_UP, which left openpilot engaged (route 1b9 @732 s): "UP turns off" must not depend
  on how far the lever went.
  """
  return ap_cancel or stalk_up


MK4_DOUBLE_PULL_FRAMES = 100  # h6-flex-v3: 1.0 s @100 Hz between the two detent pulls


def update_mk4_double_pull(*, detent: int, prev_detent: int, window: int) -> tuple[int, int]:
  """h6-flex-v3: one detent pull is left to the car (stock ACC); a second detent pull within
  MK4_DOUBLE_PULL_FRAMES engages openpilot steering on top. Returns (engage_pulse, window).

  `detent` is the level from update_mk4_down_gestures (already gated to D, moving). The pulse is one
  frame long so it produces exactly one setCruise press/release pair.
  """
  engage = 0
  if detent and not prev_detent:
    if window > 0:
      engage = 1
      window = 0
    else:
      window = MK4_DOUBLE_PULL_FRAMES
  elif window > 0:
    window -= 1
  return engage, window


MK4_RESUME_HOLD_FRAMES = 80  # h6-flex-v4: 0.8 s @100 Hz holding the detent = resume (like the stock ACC)


def update_mk4_hold_resume(*, detent: int, hold_frames: int, fired: bool) -> tuple[int, int, bool]:
  """h6-flex-v4: holding the stalk at the detent restores the state before the last disarm, the same
  gesture the car's own ACC uses to resume its set speed (the stock ACC still sees the stalk and resumes
  itself). Returns (resume_pulse, hold_frames, fired); one pulse per hold.
  """
  if detent:
    hold_frames += 1
  else:
    hold_frames = 0
    fired = False
  resume = 0
  if detent and not fired and hold_frames >= MK4_RESUME_HOLD_FRAMES:
    resume = 1
    fired = True
  return resume, hold_frames, fired
