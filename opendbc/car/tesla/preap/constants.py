# Pre-AP pedal accel envelopes, mapped to openpilot Driving Personality toggle.
# Breakpoints are speed in m/s; values are max accel in m/s².
# Based on Tinkla Pedal profiles but reduced for feedforward architecture:
# Tinkla uses PID which naturally dampens the ramp to the ceiling; our kf=1.0
# feedforward passes MPC targets straight through, so the ceilings must be
# lower to get the same feel.
#   aggressive(0) → spirited but controlled
#   standard(1)   → smooth daily driver
#   relaxed(2)    → gentle, minimal push
ACCEL_PREAP_BP = [0.0, 1.3, 7.5, 15.0, 25.0, 30.0, 40.0]  # m/s
#                  0    3    17    33    56    67    90  mph
ACCEL_PREAP_PROFILES = {
  0: [1.0, 1.0, 1.1, 1.0, 0.85, 0.7, 0.6],  # aggressive
  1: [0.9, 0.9, 1.0, 0.9, 0.8, 0.6, 0.5],  # standard
  2: [0.8, 0.8, 0.9, 0.8, 0.7, 0.5, 0.45],  # relaxed
}

# When following a lead car, cap positive accel to these values regardless
# of personality. Prevents overshoot → regen → overshoot oscillation.
# Open road uses the full profile above; this only limits follow mode.
ACCEL_PREAP_FOLLOW = [0.8, 0.8, 0.9, 0.8, 0.7, 0.5, 0.45]

# Generic LongControl passes the planner acceleration target through with
# kf=1.0 and no feedback. VirtualDAS owns acceleration feedback and converts
# the target into pedal DI.
PEDAL_LONG_K_BP = [0.0, 3.0, 6.0, 35.0]
PEDAL_LONG_KP_V = [0.0, 0.0, 0.0, 0.0]
PEDAL_LONG_KI_V = [0.0, 0.0, 0.0, 0.0]

# Asymmetric DI slew backstop at 50 Hz.
PEDAL_RAMP_RATE_UP = 5.0    # DI/step @ 50Hz = 250 DI/s
PEDAL_RAMP_RATE_DOWN = 2.5  # DI/step @ 50Hz = 125 DI/s

# Virtual DAS inner PI corrects residual acceleration tracking error before
# the acceleration-to-DI feedforward map. Error input and output trim are both
# m/s²: KP is dimensionless and KI is 1/s.
VDAS_INNER_K_BP = [0.0, 5.0, 35.0]
VDAS_INNER_KP_V = [0.25, 0.25, 0.20]
VDAS_INNER_KI_V = [0.40, 0.40, 0.35]

# Slow integral bleed toward zero (0.02 m/s²/s at 50 Hz).
VDAS_ACCEL_PID_UNWIND = 0.0004

# Delay compensation: predict a_ego this far into the future using
# estimated jerk. Longer at highway speed where powertrain is slower.
VDAS_FUTURE_T_BP = [2.0, 5.0]
VDAS_FUTURE_T_V = [0.25, 0.40]

# a_ego low-pass filter time constant (seconds). Smooths IMU noise
# without adding too much phase lag. Matches Toyota's 0.25s RC.
VDAS_AEGO_FILTER_RC = 0.25

# Physical bound on measured acceleration derivative used by delay prediction.
# Limits one-frame sensor/source discontinuities.
VDAS_EGO_JERK_MAX = 5.0  # m/s³

# Pre-AP EPAS steering angle limits (50 Hz command rate = 20 ms/frame).
# EPAS faults at 12 deg/frame at standstill; keeping turn-in at 7.5 deg/frame
# (375 deg/s) and unwind at 8.5 deg/frame (425 deg/s) unblocks low-speed
# turn-in and unwind below ~6 m/s while staying inside the VM lateral-jerk
# curve and well below the standstill fault threshold.
PREAP_MAX_ANGLE_RATE_UP = 7.5     # deg/frame @ 50 Hz (375 deg/s)
PREAP_MAX_ANGLE_RATE_DOWN = 8.5   # deg/frame @ 50 Hz (425 deg/s)
PREAP_MAX_STEER_ERROR_DEG = 20.0  # max command offset from measured steering wheel

# EPAS hands-on disengage/pause threshold encoded in safetyParam bits 8-9.
# Encoded 0 is the legacy default (level 2). Explicit 1/2/3 are accepted.
HANDS_ON_DISENGAGE_LEVEL_DEFAULT = 2
HANDS_ON_LEVEL_SHIFT = 8
HANDS_ON_LEVEL_MASK = 0x3


def get_hands_on_disengage_level(safety_param: int) -> int:
  encoded = (int(safety_param) >> HANDS_ON_LEVEL_SHIFT) & HANDS_ON_LEVEL_MASK
  if encoded in (1, 2, 3):
    return encoded
  return HANDS_ON_DISENGAGE_LEVEL_DEFAULT


def parse_hands_on_level_param(raw) -> int:
  if isinstance(raw, bool) or not isinstance(raw, (int, str, bytes, bytearray)):
    return HANDS_ON_DISENGAGE_LEVEL_DEFAULT
  try:
    if isinstance(raw, (bytes, bytearray)):
      raw = raw.decode("utf-8")
    value = int(raw)
  except ValueError:
    return HANDS_ON_DISENGAGE_LEVEL_DEFAULT
  if value in (1, 2, 3):
    return value
  return HANDS_ON_DISENGAGE_LEVEL_DEFAULT
