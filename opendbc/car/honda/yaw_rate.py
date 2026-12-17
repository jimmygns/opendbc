"""Honda VSA yaw rate (0x94 KINEMATICS YAW_RATE) with each car's zero learned at standstill.

The DBC decodes against the nominal zero, 512 counts, but a unit can sit a few counts off it and holds that offset
at every stop. With the wheels stopped the true yaw rate is zero, so the average reading there is the zero.
"""
from opendbc.car.honda.values import CAR

DBC_SCALE = 0.25   # deg/s per count, as the DBC decodes it
DBC_ZERO = 512.0   # counts

# (deg/s per count, standstill zero in counts until this drive's own standstill replaces it, clockwise
# under-read in deg/s)
YAW_RATE_CALIBRATION = {
  CAR.HONDA_CLARITY: (0.246, 512.0, 0.24),
  CAR.HONDA_CIVIC_BOSCH: (0.244, 513.0, 0.0),
  CAR.HONDA_CRV_5G: (0.245, 509.5, 0.49),
  CAR.HONDA_INSIGHT: (0.243, 512.0, 0.16),
  CAR.HONDA_CIVIC: (0.241, 512.0, 0.10),
  CAR.ACURA_RDX_3G: (0.2511, 512.3, -0.20),
}
RIGHT_LOSS_BP = (3.0, 5.0)  # counts from zero over which the clockwise under-read comes in

SETTLE_FRAMES = 50    # 0.5 s after the wheels stop before readings count
LEARN_FRAMES = 200    # 2 s of standstill readings before the zero is replaced
MAX_ZERO_OFFSET = 8.0  # counts (2 deg/s) from nominal; anything further is a fault, not a zero


def yaw_rate_deg_s(counts_from_zero: float, scale: float, right_loss: float = 0.0) -> float:
  """Yaw rate in deg/s, clockwise-positive, from counts relative to the zero."""
  lo, hi = RIGHT_LOSS_BP
  return counts_from_zero * scale + right_loss * min(max((counts_from_zero - lo) / (hi - lo), 0.0), 1.0)


class YawRateCalibration:
  def __init__(self, scale: float, zero: float, right_loss: float = 0.0):
    self.scale = scale
    self.zero = zero
    self.right_loss = right_loss
    self.stopped_frames = 0
    self.total = 0.0
    self.samples = 0

  def update(self, dbc_yaw_rate_deg_s: float, standstill: bool) -> float:
    """Returns the yaw rate in deg/s, clockwise-positive like the DBC signal."""
    counts = DBC_ZERO + dbc_yaw_rate_deg_s / DBC_SCALE
    if standstill:
      self.stopped_frames += 1
      if self.stopped_frames > SETTLE_FRAMES:
        self.total += counts
        self.samples += 1
        zero = self.total / self.samples
        if self.samples >= LEARN_FRAMES and abs(zero - DBC_ZERO) <= MAX_ZERO_OFFSET:
          self.zero = zero
    else:
      self.stopped_frames, self.total, self.samples = 0, 0.0, 0
    return yaw_rate_deg_s(counts - self.zero, self.scale, self.right_loss)


def get_yaw_rate_calibration(car_fingerprint) -> YawRateCalibration | None:
  calibration = YAW_RATE_CALIBRATION.get(car_fingerprint)
  return YawRateCalibration(*calibration) if calibration is not None else None
