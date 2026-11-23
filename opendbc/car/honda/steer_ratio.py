"""Firmware-derived Honda CR-V 5G variable-gear-ratio (VGR) profile.

Scoped to Honda CR-V 5G (39990-TLA-A220 / 39990-TLA-A040), whose SH-2A EPS ROM
carries an identical Q14 primary position divisor table (Y_A at 0x11338, X_A at
0x11374). Unknown EPS images keep their normal fixed steer ratio.
"""

import math

from opendbc.car.honda.values import HondaFlags


HONDA_VGR_CRV_TLA_A040 = "crv_tla_a040"


# Firmware queries return the modified image with a comma in place of the stock
# image's hyphen. Normalize that representation, matching only exact traced images.
HONDA_VGR_PROFILE_BY_FW = {
  "39990-TLA-A040": HONDA_VGR_CRV_TLA_A040,
  # Position X/Y at 0x11374/0x11338 (0x11300-0x113B0) byte-identical to A040's.
  "39990-TLA-A220": HONDA_VGR_CRV_TLA_A040,
}

HONDA_VGR_PROFILE_FLAGS = {
  HONDA_VGR_CRV_TLA_A040: HondaFlags.VGR_CRV_TLA_A040,
}


def normalize_honda_eps_fw(version) -> str:
  if isinstance(version, bytes):
    version = version.split(b"\0", 1)[0].decode("ascii", errors="ignore")
  return str(version).split("\0", 1)[0].replace(",", "-")


def get_honda_vgr_profile(car_fw):
  for fw in car_fw:
    if fw.ecu == "eps" and not fw.logging:
      profile = HONDA_VGR_PROFILE_BY_FW.get(normalize_honda_eps_fw(fw.fwVersion))
      if profile is not None:
        return profile
  return None


def _build_vgr_position_inverse(raw_x, raw_y, raw_units_per_degree=10.0, max_raw_step=20):
  """Reproduce the firmware's primary angle conversion as an inverse map.

  The primary path linearly interpolates a Q14 divisor from ``abs(raw)`` and
  publishes ``raw * 2**14 / divisor``. VehicleModel's learned center steer
  ratio already includes the divisor at zero, so ``linear_bp`` expresses the
  same raw angle using that center divisor while ``angle_bp`` is the angle the
  EPS actually publishes.
  """
  linear_bp = []
  angle_bp = []
  relative_ratio = []
  center_divisor = raw_y[0]

  for raw0, raw1, divisor0, divisor1 in zip(raw_x, raw_x[1:], raw_y, raw_y[1:], strict=False):
    steps = max(1, math.ceil((raw1 - raw0) / max_raw_step))
    for step in range(steps):
      fraction = step / steps
      raw = raw0 + (raw1 - raw0) * fraction
      divisor = divisor0 + (divisor1 - divisor0) * fraction
      linear_bp.append(raw * (1 << 14) / center_divisor / raw_units_per_degree)
      angle_bp.append(raw * (1 << 14) / divisor / raw_units_per_degree)
      relative_ratio.append(center_divisor / divisor)

  raw = raw_x[-1]
  divisor = raw_y[-1]
  linear_bp.append(raw * (1 << 14) / center_divisor / raw_units_per_degree)
  angle_bp.append(raw * (1 << 14) / divisor / raw_units_per_degree)
  relative_ratio.append(center_divisor / divisor)
  return linear_bp, angle_bp, relative_ratio


# Honda CR-V 5G 39990-TLA-A040 / 39990-TLA-A220 primary angle table
# [Y_A=0x11338, X_A=0x11374].
_CRV_TLA_A040_POSITION_X = [0, 42, 84, 125, 167, 209, 251, 292, 335, 419,
                            636, 864, 1102, 1227, 1276, 1326, 1376, 1426, 1476, 1526,
                            1578, 1628, 1680, 1729, 2108, 2488, 2869, 3248, 3626, 5130]
_CRV_TLA_A040_POSITION_Y = [16783, 16783, 16790, 16795, 16979, 16979, 17100, 17086, 17100, 17110,
                            17300, 17597, 17964, 18170, 18247, 18322, 18378, 18460, 18521, 18566,
                            18651, 18697, 18761, 18803, 19129, 19345, 19527, 19657, 19756, 19989]

CRV_TLA_A040_VGR_LINEAR_BP, CRV_TLA_A040_VGR_ANGLE_BP, CRV_TLA_A040_VGR_REL_LOCAL = _build_vgr_position_inverse(
  _CRV_TLA_A040_POSITION_X, _CRV_TLA_A040_POSITION_Y)

HONDA_VGR_INVERSE_BY_PROFILE = {
  HONDA_VGR_CRV_TLA_A040: (CRV_TLA_A040_VGR_LINEAR_BP, CRV_TLA_A040_VGR_ANGLE_BP),
}

# Center divisor (Y[0]): published angle is raw * 2**14 / Y, so a published degree near center is
# Y[0] / 16384 raw (pre-table) degrees. The EPS's rate feedback R6 works on the raw angle.
HONDA_VGR_CENTRE_DIVISOR_BY_PROFILE = {
  HONDA_VGR_CRV_TLA_A040: _CRV_TLA_A040_POSITION_Y[0],
}

HONDA_VGR_INVERSE_BY_FLAG = {
  int(flag): HONDA_VGR_INVERSE_BY_PROFILE[profile]
  for profile, flag in HONDA_VGR_PROFILE_FLAGS.items()
}

HONDA_VGR_LEARNING_FLAGS: tuple[HondaFlags, ...] = ()


def get_honda_vgr_inverse(flags):
  for flag, inverse in HONDA_VGR_INVERSE_BY_FLAG.items():
    if int(flags) & flag:
      return inverse
  return None


def get_honda_vgr_learning_inverse(flags):
  for flag in HONDA_VGR_LEARNING_FLAGS:
    if int(flags) & int(flag):
      return HONDA_VGR_INVERSE_BY_FLAG[int(flag)]
  return None


def vgr_linear_to_physical(linear_deg: float, inverse) -> float:
  """Center-equivalent angle -> the angle the EPS will publish."""
  if inverse is None:
    return linear_deg
  linear_bp, angle_bp = inverse
  return math.copysign(float(_interp(abs(linear_deg), linear_bp, angle_bp)), linear_deg)


def vgr_physical_to_linear(physical_deg: float, inverse) -> float:
  """Published EPS angle -> center-equivalent angle. Inverse of the above."""
  if inverse is None:
    return physical_deg
  linear_bp, angle_bp = inverse
  return math.copysign(float(_interp(abs(physical_deg), angle_bp, linear_bp)), physical_deg)


def _interp(x, xp, fp):
  if x <= xp[0]:
    return fp[0]
  if x >= xp[-1]:
    return fp[-1]
  lo, hi = 0, len(xp) - 1
  while hi - lo > 1:
    mid = (lo + hi) // 2
    if xp[mid] <= x:
      lo = mid
    else:
      hi = mid
  span = xp[hi] - xp[lo]
  if span <= 0:
    return fp[lo]
  return fp[lo] + (fp[hi] - fp[lo]) * (x - xp[lo]) / span
