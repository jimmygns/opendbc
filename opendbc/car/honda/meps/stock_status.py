"""Angle-mode EPS status from stock frames only, for a car whose CAN gateway drops the EPS's 0x6A2-0x6A4 (the 2018-22
Accord: its gateway forwards only the EPS's 0x14A, 0x18F and 0x1AB). Stands in for the 0x6A4 interlock
(meps/cal_status.py) there. On the Accord only stock signals with their stock meaning are read; the RDX adds the carry.
"""
from opendbc.car.honda.values import CAR

STOCK_FRAME_CARS = frozenset({CAR.HONDA_ACCORD, CAR.ACURA_RDX_3G, CAR.ACURA_RDX_3G_MMR})
CARRY_CARS = frozenset({CAR.ACURA_RDX_3G, CAR.ACURA_RDX_3G_MMR})   # linear angle from 0x18F (carry_18f.py), not 0x14A
STOCK_BUILD = 0x15   # the only TVA angle build; the '+' ident carries no build number

# carState updates (100 Hz) an angle request may go without 0x18F STEER_CONTROL_ACTIVE: 2.0 s.
LOOP_START_FRAMES = 200
LOOP_START: dict[str, int | None] = {CAR.ACURA_RDX_3G: None, CAR.ACURA_RDX_3G_MMR: None}   # default LOOP_START_FRAMES

# Tracking monitor. Only a wheel that is off target AND still AND not driven, for long enough, is a fault.
TRACK_DEG = 3.0
TRACK_REL = 0.15
MOTOR_IDLE = 10           # 0x1AB MOTOR_TORQUE raw
STILL_DEGS = 5.0          # |0x14A STEER_ANGLE_RATE|, deg/s
TRACK_FRAMES = 150        # 1.5 s: about 2x the normal peak
TRACK_HOLD_FRAMES = 100   # a trip stays a fault for 1 s (request off long enough to clear the EPS latch), then re-arms


def stock_frames(CP) -> bool:
  return CP.carFingerprint in STOCK_FRAME_CARS


def carry(CP) -> bool:
  return CP.carFingerprint in CARRY_CARS


def loop_start_frames(CP) -> int | None:
  """carState updates an angle request may go without STEER_CONTROL_ACTIVE; None: not checked"""
  return LOOP_START.get(CP.carFingerprint, LOOP_START_FRAMES)


class Tracking:
  def __init__(self):
    self.count = 0
    self.hold = 0

  def update(self, armed: bool, target_deg: float, wheel_deg: float, motor_torque: float, wheel_rate_deg: float) -> bool:
    """armed: angle request sent, loop running, angle valid, not pressed. wheel_rate_deg: 0x14A STEER_ANGLE_RATE (deg/s).
    Returns True while tripped (and TRACK_HOLD_FRAMES after)."""
    if self.hold > 0:
      self.hold -= 1
      self.count = 0
      return True
    if not armed:
      self.count = 0
      return False
    off = abs(target_deg - wheel_deg) > TRACK_DEG + TRACK_REL * abs(target_deg)
    stuck = off and abs(wheel_rate_deg) <= STILL_DEGS and motor_torque <= MOTOR_IDLE
    self.count = self.count + 1 if stuck else max(self.count - 1, 0)
    if self.count >= TRACK_FRAMES:
      self.count, self.hold = 0, TRACK_HOLD_FRAMES
      return True
    return False
