"""Modified-EPS Honda steering stage for validated PTM firmware (CR-V 5G 39990-TLA,A220).

Includes Honda-PTM-Testing's SteeringPressedHysteresis (0.1 s hold below 0.6x threshold,
validated on CR-V A220 torque logs to eliminate 58-79% post-press re-trigger flicker) and
soft-cut release gating.

Kept free of openpilot C++ Params keys: openpilot may attach a ModifiedEpsSettings provider
to CarController and CarState (with DEFAULT_SETTINGS, fade_up_s=0.5 + I-bleed in LatControlHondaEps);
when unattached (stock MVL LatControlPID), UNATTACHED_SETTINGS applies fade_up_s=0.0 so
controlsd never misreads post-override fade as steer_limited_by_safety and freezes the PID integrator.
"""

from dataclasses import dataclass

from opendbc.car import DT_CTRL, rate_limit
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.honda.values import HondaFlags, STEER_THRESHOLD

STOCK_STEER_THRESHOLD = 1200

# A press starts over the threshold and ends once torque stays under RELEASE_FRACTION of it for RELEASE_HOLD_S.
# Validated on CR-V A220 recorded torque logs (Honda-PTM-Testing PR #116): eliminates override flicker when
# cutting openpilot torque drops the reaction torque the driver leans on.
RELEASE_FRACTION = 0.6
RELEASE_HOLD_S = 0.1


@dataclass(frozen=True)
class ModifiedEpsSettings:
  override_threshold: int = 1700         # Driver torque for steeringPressed (stock 1200)
  min_steer_speed_mph: int = 1           # No steering torque below this speed
  fade_down_s: float = 0.0               # Soft cut on a press, request held while easing out (0 = cut at once)
  fade_up_s: float = 0.5                 # Torque fade back in after press (when paired w/ I-bleed)
  torque_scale: float = 0.0              # Fraction of torque kept while pressed
  assist_during_override: bool = False   # Keep LKAS active while pressed
  delta_limiter: bool = False            # Stock steer rate limit (opt-in on PTM)
  delta_up: float = 3.0                  # Normalized command / s
  delta_down: float = 3.0


DEFAULT_SETTINGS = ModifiedEpsSettings()
UNATTACHED_SETTINGS = ModifiedEpsSettings(fade_up_s=0.0)


def modified_eps(CP) -> bool:
  return (CP.brand == "honda" and bool(CP.flags & HondaFlags.EPS_MODIFIED) and
          not CP.passive and not CP.dashcamOnly and not CP.notCar)


def current_settings(source) -> ModifiedEpsSettings:
  return source.current() if source is not None else UNATTACHED_SETTINGS


def steering_pressed_threshold(CP, override_threshold: int) -> float:
  # A modified EPS develops substantial column torque of its own, tripping the stock 1200 threshold.
  stock = STEER_THRESHOLD.get(CP.carFingerprint, STOCK_STEER_THRESHOLD)
  if override_threshold <= 0:
    return stock
  return override_threshold if stock == STOCK_STEER_THRESHOLD else stock * override_threshold / STOCK_STEER_THRESHOLD


def lane_change_nudge_torque(CP) -> float | None:
  # With steeringPressed raised on a modified EPS, lane-change nudges still count at the stock threshold.
  return STEER_THRESHOLD.get(CP.carFingerprint, STOCK_STEER_THRESHOLD) if modified_eps(CP) else None


class SteeringPressedHysteresis:
  def __init__(self):
    self.pressed = False
    self.below_s = 0.0

  def update(self, steering_torque: float, threshold: float) -> bool:
    if not self.pressed:
      self.pressed = abs(steering_torque) > threshold
      self.below_s = 0.0
    else:
      self.below_s = self.below_s + DT_CTRL if abs(steering_torque) < RELEASE_FRACTION * threshold else 0.0
      self.pressed = self.below_s < RELEASE_HOLD_S - 1e-6
    return self.pressed


def get_eps_modified_steering_pressed(
  raw_pressed: bool, steering_torque: float, torque_cmd: float, filter_s: float, previous_pressed: bool
) -> tuple[float, bool]:
  # CarState's steeringPressed (SteeringPressedHysteresis) owns press detection. The former 0.28 s hold on
  # same-sign torque guarded the wrong side (EPS column torque reads against its command 60-85% of the time).
  return 0.0, bool(raw_pressed)


class ModifiedEpsSteering:
  def __init__(self):
    self.steering_pressed_filter_s = 0.0
    self.steering_pressed_prev = False
    self.override_ramp = 1.0
    self.lat_active_prev = False
    self.last_torque = 0.0

  def update(self, CC, CS, settings: ModifiedEpsSettings) -> tuple[float, bool, bool]:
    """Returns (torque to send, LKAS active, filtered steering pressed)."""
    torque_cmd = float(CC.actuators.torque) if CC.latActive else 0.0
    steering_pressed = False
    releasing = False
    below_min_steer_speed = CS.out.vEgo < settings.min_steer_speed_mph * CV.MPH_TO_MS
    if below_min_steer_speed:
      torque_cmd = 0.0

    if CC.latActive:
      self.steering_pressed_filter_s, steering_pressed = get_eps_modified_steering_pressed(
        bool(CS.out.steeringPressed), float(CS.out.steeringTorque), torque_cmd,
        self.steering_pressed_filter_s, self.steering_pressed_prev)
      self.steering_pressed_prev = steering_pressed

      if not self.lat_active_prev:
        self.override_ramp = 0.0
      if steering_pressed and settings.fade_down_s > 0.0:
        step = DT_CTRL / settings.fade_down_s
        self.override_ramp = max(settings.torque_scale, self.override_ramp - step)
        target = torque_cmd * self.override_ramp
        torque_cmd = rate_limit(target, self.last_torque, -step, step)
        releasing = self.override_ramp > settings.torque_scale + 1e-6 or abs(torque_cmd - target) > 1e-4
      elif steering_pressed:
        self.override_ramp = settings.torque_scale
        torque_cmd *= self.override_ramp
      else:
        self.override_ramp = 1.0 if settings.fade_up_s <= 0.0 else min(1.0, self.override_ramp + DT_CTRL / settings.fade_up_s)
        torque_cmd *= self.override_ramp
    else:
      self.override_ramp = 0.0
      self.steering_pressed_filter_s = 0.0
      self.steering_pressed_prev = False

    if settings.delta_limiter:
      torque_cmd = rate_limit(torque_cmd, self.last_torque, -settings.delta_down * DT_CTRL, settings.delta_up * DT_CTRL)

    self.last_torque = torque_cmd
    self.lat_active_prev = CC.latActive
    lkas_active = CC.latActive and (settings.assist_during_override or releasing or not steering_pressed) and not below_min_steer_speed
    return torque_cmd, lkas_active, steering_pressed
