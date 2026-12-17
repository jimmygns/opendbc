"""Angle mode: openpilot sends a steering-wheel angle target in 0xE4 to an angle-mode EPS build, protocol v3 only, builds
0x15 and 0x16 (meps/protocol.py, rwd-xray lab/PROTOCOL_V3_20261125.md). Every other build (v1 0x04-0x0A, v2 0x0B-0x0D, the prototypes
0x0E-0x14, a build this openpilot does not know yet) is unsupported: eps_cal_status faults it ("unsupported_build" /
"unknown_build") and nothing steers. The EPS owns the whole driver-override law, so openpilot never sends YIELD.

Chosen at startup by ANGLE_MODE_PARAM (default on): card's startup hook calls apply_angle_mode, which on a car with an
angle-mode EPS image sets HondaFlags.MEPS_ANGLE_MODE and steerControlType = angle. Off: the angle image runs its stock
torque mode with the stock tune (torque frames; the v3 front end reads any non-angle frame as stock mode). On an EPS
that is not a v3 build, the 0x6A4 interlock never reports ready and no 0x6A2 arrives, so nothing steers (panda: 0x6A2 is
an RX check).

0xE4 in angle mode (every frame, 100 Hz; CarController, hondacan._create_steering_control_v3):
  steering: byte 2 = 0x4C DRIVE (bits 3:2 = 3 with the request bit 0 mark an angle frame; never the 0x0C YIELD frame),
           bytes 0-1 the target, byte 3 0. Only while the EPS reports in 0x6A4 that it runs MODE 1 (eps_cal_status.angle_ready) and
           lateral is active.
  otherwise: STANDBY, byte 2 = 0x0D with target 0, so the EPS selects its angle table set at LKAS idle.
Panda (safety bit HondaSafetyFlags.ANGLE, honda.h): the marker only as STANDBY while lateral is not allowed; the
  request bit never in angle mode. Steering: the standard angle rule of the other angle brands, |target| <= the
  3.6 m/s^2 angle of the car's row (std_angle_limit, angle_profiles.py) and per-frame step <= the 3.6 m/s^3 jerk step (std_angle_step), at speed - 1 m/s,
  with the last target reset to the measured angle after a blocked frame or while not steering. No exemptions: the
  sender applies the same limits to every frame.
Units: bytes 0-1 = the EPS's rack-linear angle (0x6A2), 0.1 deg/bit, raw = -10 * CS.steeringAngleDeg.
"""
import numpy as np

from opendbc.car import DT_CTRL
from opendbc.car import structs
from opendbc.car.lateral import ISO_LATERAL_ACCEL
from opendbc.car.honda.meps.angle_profiles import MAX_LATERAL_ACCEL, AngleProfile, angle_profile, own_geometry, safety_param_bits, vm_angle_limit
from opendbc.car.honda.values import CAR, HondaFlags, HondaSafetyFlags, is_angle_image

ANGLE_MODE_PARAM = "HondaMepsAngleMode"   # BOOL, default "1" (params_keys.h); read once at startup
RAW_PER_DEG = -10.0           # 0x14A STEER_ANGLE factor is -0.1

# EPS limits (angle_ref.py v3: JUMP, SLEW, AMAX), speed m/s
_V = [0., 5., 8., 10., 12., 15., 20., 25., 30.]
EPS_JUMP_DEG = [4.0, 4.0, 3.1, 2.5, 1.9, 1.0, 1.0, 1.0, 1.0]                     # per 10 ms
EPS_SLEW_DEG_S = [170.0, 170.0, 170.0, 143.9, 103.1, 69.7, 43.8, 31.8, 25.3]
ANGLE_STEP_DEG = [min(0.6 * j, 0.9 * s * DT_CTRL) for j, s in zip(EPS_JUMP_DEG, EPS_SLEW_DEG_S, strict=True)]
# target trajectory (v2): rate and acceleration limits by speed, engage fade
_VT = [0., 5., 10., 15., 20., 30.]
TARGET_RATE_DEG_S = [150., 150., 100., 60., 40., 25.]
TARGET_ACCEL_DEG_S2 = [450., 600., 450., 300., 225., 180.]    # 1.5 x torque-mode hands-off p99
ENGAGE_S, ENGAGE_FLOOR = 1.5, 0.15    # limits ramp 15% -> 100% after the request rises; ENGAGE_S = default engage time
ENGAGE_FADE_S = 1.25                  # the engage fade CarController uses (the EPS owns the override law)
# Follow Wheel During Override:
FOLLOW_GATE_DEG = 10.0                # the target follows the wheel once a press has moved it this far from the trajectory
FOLLOW_MAX_SPEED = 12.0               # m/s: and only below this speed (from there up overrides stay with the EPS)
RELEASE_FADE_S = 0.6                  # the same fade after a driver press, from the wheel where the driver let go
HANDBACK_JERK = 1.5                   # m/s^3: lateral jerk of the trajectory closing on the plan after a press
HANDBACK_RATE_DEG_S = 40.0            # and never faster than this (parking speeds, where the jerk bound is loose)
PLAN_RATE_ALPHA, PLAN_RATE_MAX = 0.2, 200.0   # the plan's own rate (deg/s): first-order filter per frame, clamp
OVERRIDE_FOLLOW_PARAM = "HondaEpsOverrideFollow"   # BOOL, default "1" (params_keys.h)
RAW_MAX = 32767


def angle_build(CP) -> bool:
  """An EPS image that can run angle mode: a car with an angle profile (angle_profiles.py), only on an angle PTM image,
  which reports '+' in both separator slots (39990+TJB+A220, 39990+TRW+A020); a torque PTM image (39990-TJB,A220) keeps
  torque mode whatever the setting says."""
  if not CP.flags & HondaFlags.EPS_MODIFIED:
    return False
  return angle_profile(CP) is not None and angle_image(CP)


def angle_image(CP) -> bool:
  return bool(CP.flags & HondaFlags.EPS_DECLARED) or any(fw.ecu == "eps" and is_angle_image(fw.fwVersion) for fw in CP.carFw)


# EPS that cannot be queried over CAN: the angle image is declared by the owner (DECLARED_EPS_PARAM, default off) instead of
# read from the firmware version. The 9th-gen Accord's T2F EPS talks to the car only through the LKAS serial line
# (image 39990+T2F+L310, build 0x15). Declaring it on a stock EPS steers nothing: the stock EPS never sends 0x6A4.
DECLARED_EPS_PARAM = "HondaAccordT2FAngleEps"
DECLARED_EPS_CARS = frozenset((CAR.HONDA_ACCORD_9G,))


def declare_angle_eps(CP, declared: bool):
  """Startup, before apply_angle_mode: a declared angle EPS on a car whose EPS cannot be queried counts as an angle image."""
  if declared and CP.carFingerprint in DECLARED_EPS_CARS:
    CP.flags |= HondaFlags.EPS_MODIFIED.value | HondaFlags.EPS_DECLARED.value
  return CP


def apply_angle_mode(CP, requested: bool):
  """Startup choice. Only a car with an angle profile on its angle PTM image can run the angle build; every other car is
  untouched."""
  if angle_image(CP) and not (requested and angle_build(CP)):
    # an angle image with angle mode off runs its STOCK torque mode (v2 MODE 0): stock tune (interface.py), and no
    # modified-EPS behavior anywhere (steer maps, PTM calibration, thresholds, controller)
    CP.flags &= ~(HondaFlags.EPS_MODIFIED.value | HondaFlags.EPS_DECLARED.value)
  if requested and angle_build(CP):
    profile = angle_profile(CP)
    geometry = own_geometry(CP)
    assert profile is not None and geometry is not None
    CP.flags |= HondaFlags.MEPS_ANGLE_MODE.value
    CP.flags &= ~HondaFlags.LKAS_MINSPEED_CUTOFF.value
    CP.steerControlType = structs.CarParams.SteerControlType.angle
    # panda's angle rule (honda.h HONDA_PARAM_ANGLE), the standard angle rule: request/payload/target only while lateral
    # is allowed, |target| within the 3.6 m/s^2 angle, per-frame steps within the 3.6 m/s^3 jerk step, the first target
    # within one step of the wheel
    CP.safetyConfigs[-1].safetyParam |= HondaSafetyFlags.ANGLE.value
    # panda's vehicle-model row (0x6A2, or its gateway / carry stand-in, the RX check), in param bits 15:13 and 8. The EPS
    # publishes wheel degrees at the on-center ratio, so the vehicle model starts paramsd at that ratio (the CarSpecs
    # ratio of a VGR rack is not it: the RDX's 11.95 against 16.2 learned).
    CP.safetyConfigs[-1].safetyParam |= safety_param_bits(profile)
    CP.steerRatio = geometry.steer_ratio  # the platform's own ratio (rows may be shared)
    CP.maxLateralAccel = ISO_LATERAL_ACCEL
    # every angle build steers down to standstill; an angle image keeps the stock tune (interface.py), which may carry
    # a stock minimum steer speed, so angle mode sets these itself
    CP.steerAtStandstill = True
    CP.minSteerSpeed = -1.0
  return CP


def angle_mode(CP) -> bool:
  return bool(CP.flags & HondaFlags.MEPS_ANGLE_MODE)


def std_angle_limit(v_ego: float, profile: AngleProfile) -> float:
  """The 3.6 m/s^2 steering-wheel angle (deg, rack-linear), panda's absolute limit at this speed: the car's vehicle-model
  row (angle_profiles.vm_angle_limit)."""
  return vm_angle_limit(max(float(v_ego), 1.0), profile)


def std_angle_step(v_ego: float, profile: AngleProfile) -> float:
  """Per-frame step (deg) from the 3.6 m/s^3 jerk limit: jerk = accel = 3.6, so the 3.6 m/s^2 angle per second."""
  return std_angle_limit(v_ego, profile) * DT_CTRL


def angle_limit(v_ego: float, profile: AngleProfile) -> float:
  """The sender's clamp: panda's row (each car's EPS clamp is never tighter where openpilot asks, angle_profiles.py)."""
  return std_angle_limit(v_ego, profile)


def angle_to_raw(angle_deg: float) -> int:
  return int(max(-RAW_MAX, min(RAW_MAX, round(angle_deg * RAW_PER_DEG))))


class AngleModeSender:
  """Turns actuators.steeringAngleDeg (rack-linear) into the 0xE4 angle target. update() returns (raw, steering).
  profile: the car's angle profile (angle_profiles.py): the limits come from panda's row for it."""
  def __init__(self, profile: AngleProfile):
    self.profile = profile
    self.apply_angle = 0.0
    self.apply_rate = 0.0
    self.active_frames = 0
    self.sent_active = False
    self.out_angle = 0.0      # the angle actually sent (= apply_angle once the effort fade is done)
    self.follow_open = False  # this press has moved the wheel more than FOLLOW_GATE_DEG from the trajectory
    self.from_press = False   # the fade running now restarted at a driver release (RELEASE_FADE_S), not at engage
    self.handback = False     # after a press, until the trajectory is back on the plan: the closing rate is capped
    self.last_target: float | None = None
    self.target_rate = 0.0    # the plan's own rate, deg/s (the hand-back cap is a closing rate on top of it)

  def _plan_rate(self, target: float) -> None:
    if self.last_target is not None:
      rate = float(np.clip((target - self.last_target) / DT_CTRL, -PLAN_RATE_MAX, PLAN_RATE_MAX))
      self.target_rate += PLAN_RATE_ALPHA * (rate - self.target_rate)
    self.last_target = target

  def update(self, lat_active: bool, desired_deg: float, measured_deg: float, v_ego: float,
             angle_ready: bool, measured_rate_deg_s: float = 0.0, engage_s: float = ENGAGE_S,
             rate_limit_deg_s: float = 0.0, effort_fade: bool = True, driver_pressed: bool = False,
             override_follow: bool = False) -> tuple[int, bool]:
    active = bool(lat_active and angle_ready)
    if active and not self.sent_active and abs(float(measured_deg)) > std_angle_limit(v_ego, self.profile):
      # no engage while the wheel is beyond panda's 3.6 m/s^2 angle: the first target must be within one step of the
      # wheel and inside the limit, so panda would block every frame.
      active = False
    if not active:
      self.apply_angle, self.apply_rate = float(measured_deg), float(measured_rate_deg_s)
      self.out_angle = float(measured_deg)
      self.active_frames, self.sent_active = 0, False
      self.from_press, self.handback, self.last_target, self.target_rate = False, False, None, 0.0
      self.follow_open = False
      return 0, False
    # step: 0.6 x the EPS jump threshold and panda's jerk step (the 3.6 m/s^3 standard)
    step = min(float(np.interp(v_ego, _V, ANGLE_STEP_DEG)), std_angle_step(v_ego, self.profile))
    std_lim = std_angle_limit(v_ego, self.profile)
    if not (override_follow and driver_pressed):
      self.follow_open = False
    elif not self.follow_open:
      self.follow_open = v_ego < FOLLOW_MAX_SPEED and abs(self.apply_angle - float(measured_deg)) > FOLLOW_GATE_DEG
    if self.follow_open:
      self._plan_rate(float(np.clip(float(desired_deg), -std_lim, std_lim)))
      self.apply_angle, self.apply_rate = float(measured_deg), 0.0
      self.active_frames, self.from_press, self.handback = 0, True, True
      if not self.sent_active:
        self.out_angle = float(measured_deg)   # panda: the first target within one step of the measured angle
      self.out_angle = float(np.clip(self.out_angle + np.clip(float(measured_deg) - self.out_angle, -step, step), -std_lim, std_lim))
      self.sent_active = True
      return angle_to_raw(self.out_angle), True
    if self.from_press and engage_s > 0.0:
      engage_s = min(engage_s, RELEASE_FADE_S)
    lim = angle_limit(v_ego, self.profile)
    # clamp the target, not the output, so the output still moves along the limited trajectory
    target = float(np.clip(float(desired_deg), -lim, lim))
    self._plan_rate(target)
    fade = 1.0 if engage_s <= 0.0 else min(1.0, ENGAGE_FLOOR + (1.0 - ENGAGE_FLOOR) * self.active_frames * DT_CTRL / engage_s)
    rate_cap = min(float(np.interp(v_ego, _VT, TARGET_RATE_DEG_S)), step / DT_CTRL)
    if rate_limit_deg_s > 0.0:                # Steering Angle Rate Limit, 0 = off
      rate_cap = min(rate_cap, rate_limit_deg_s)
    if self.handback:
      rate_cap = min(rate_cap, min(HANDBACK_RATE_DEG_S, HANDBACK_JERK / MAX_LATERAL_ACCEL * std_lim) + abs(self.target_rate))
    rate_max = fade * rate_cap
    accel_max = fade * float(np.interp(v_ego, _VT, TARGET_ACCEL_DEG_S2))
    err = target - self.apply_angle
    # exact discrete braking curve: the fastest rate from which the trajectory can still stop at the target with accel_max per frame
    ad = accel_max * DT_CTRL
    brake = ad * (((0.25 + 2.0 * abs(err) / (ad * DT_CTRL)) ** 0.5) - 0.5) if ad > 0 else 0.0
    rate_des = float(np.sign(err)) * min(rate_max, brake, abs(err) / DT_CTRL)
    self.apply_rate += float(np.clip(rate_des - self.apply_rate, -accel_max * DT_CTRL, accel_max * DT_CTRL))
    step_rate = step / DT_CTRL
    self.apply_rate = float(np.clip(self.apply_rate, -step_rate, step_rate))
    self.apply_angle += self.apply_rate * DT_CTRL
    if self.handback:
      wheel = float(measured_deg)
      if (target - self.apply_angle) * (wheel - self.apply_angle) > 0.0:
        self.apply_angle = wheel if abs(wheel - self.apply_angle) < abs(target - self.apply_angle) else target
    out = self.apply_angle
    if effort_fade and engage_s > 0.0:
      x = min(1.0, (self.active_frames + 1) * DT_CTRL / engage_s)
      w = x * x * (3.0 - 2.0 * x)
      out = float(measured_deg) + w * (self.apply_angle - float(measured_deg))
    if not self.sent_active:
      self.out_angle = float(measured_deg)   # panda: the first target within one step of the measured angle
    self.out_angle = float(np.clip(self.out_angle + np.clip(out - self.out_angle, -step, step), -std_lim, std_lim))
    self.active_frames += 1
    self.sent_active = True
    if self.handback and abs(target - self.apply_angle) < 1.0 and self.active_frames * DT_CTRL >= engage_s:
      self.handback = False   # back on the plan: the normal limits from here
    return angle_to_raw(self.out_angle), True
