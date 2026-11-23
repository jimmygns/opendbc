"""Honda CR-V 5G VSA yaw rate (0x94 KINEMATICS YAW_RATE) with standstill zero learning.

The DBC decodes against nominal zero 512 counts (0.25 deg/s/count), while individual
VSA units hold a fixed standstill offset (509.5 counts on CR-V 5G). Scale (0.245 deg/s/count)
and clockwise turn correction (+0.49 deg/s) were jointly fitted against 217 straight-to-straight
GPS heading windows across 143,904 bus-1 0x94 frames.
"""

from opendbc.car.honda.values import CAR

DBC_SCALE = 0.25   # deg/s per count, as the DBC decodes it
DBC_ZERO = 512.0   # counts

# (deg/s per count, standstill zero in counts until this drive's own standstill replaces it,
#  clockwise under-read in deg/s)
YAW_RATE_CALIBRATION = {
  CAR.HONDA_CRV_5G: (0.245, 509.5, 0.49),
}
RIGHT_LOSS_BP = (3.0, 5.0)  # counts from zero over which the clockwise under-read ramps in

SETTLE_FRAMES = 50     # 0.5 s after the wheels stop before readings count
LEARN_FRAMES = 200     # 2 s of standstill readings before the zero is replaced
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
