"""Modified EPS: the 0x6A4 EPS_CAL_STATUS interlock, protocol v3, builds 0x15 and 0x16 (meps/protocol.py).

The v1 builds (MM 0x02, angle 0x04-0x0A, 0x6A4 layouts 2/3) fault "unsupported_build"; every layout-4 build outside
KNOWN_BUILDS (v2 0x0B-0x0D, the prototypes 0x0E-0x14, or a build newer than this openpilot) faults "unknown_build"
(fault_text tells which: "flash build 0x15 or newer", or "update openpilot").

Gateway car (meps/stock_status.py, the TVA Accord and RDX carry build): 0x6A4 never arrives, so the interlock reads
stock frames instead: the build from the firmware query, the loop from 0x18F STEER_CONTROL_ACTIVE, 0x1AB OUTPUT_DISABLED,
and openpilot's own tracking monitor ("output_disabled", "loop_not_running", "not_following").
A fault sets carState.steerFaultTemporary. Only checksum- and counter-valid frames count (CANParser drops the others).
angle_ready is True only when nothing faults; CarController sends angle payloads only then.
"""
from opendbc.car.carlog import carlog
from opendbc.car.honda.meps.angle_profiles import angle_profile
from opendbc.car.honda.meps.angle_mode import angle_mode
from opendbc.car.honda.meps import stock_status
from opendbc.car.honda.meps.protocol import KNOWN_BUILDS, MODE_ANGLE, decode_layout4, is_layout4, protocol_of
from opendbc.car.honda.meps.modified_eps import modified_eps
from opendbc.car.honda.values import CAR

STATUS_TIMEOUT_FRAMES = 50   # carState updates (100 Hz): 0.5 s, 25 periods of the 50 Hz frame
# carState updates (100 Hz) an angle request may go without the EPS reporting its loop running: 100 ms.
LOOP_START_FRAMES = 10
MSG = "EPS_CAL_STATUS"


def interlock_enabled(CP) -> bool:
  """A Clarity on modified EPS firmware: the 0x6A4 interlock applies (angle or torque mode). A car with an angle profile
  (angle_profiles.py): in angle mode only, since its torque PTM images never send 0x6A4."""
  if not modified_eps(CP):
    return False
  return CP.carFingerprint == CAR.HONDA_CLARITY or (angle_profile(CP) is not None and angle_mode(CP))


class EpsCalStatus:
  def __init__(self, CP):
    self.enabled = interlock_enabled(CP)
    self.angle = self.enabled and angle_mode(CP)   # angle mode chosen at startup
    self.announced = False      # a valid 0x6A4 seen since start: this EPS is switch-capable
    self.frames_since = 0
    self.last_ts = 0
    self.active_mode = -1
    self.build_id = -1
    self.fault = ""             # "" = OK, else the reason
    self.loop_running = False   # STEERING (byte 0 bit 5)
    self.angle_ref_deg = 0.0
    self.angle_out = 0
    self.request_sent = False   # the angle request bit CarController sent last frame (note_angle_request)
    self.not_running_frames = 0
    self.reason = ""            # the EPS's REASON for not steering (layout 4 byte 2)
    self.clamp = False          # the EPS lateral-accel clamp is acting
    # gateway car: no 0x6A4; the build is the firmware query's (angle mode needs the angle image), status from stock frames
    self.stock = self.angle and stock_status.stock_frames(CP)
    self.carry = self.stock and stock_status.carry(CP)          # RDX: the linear angle from 0x18F (meps/carry_18f.py)
    self.loop_start_frames = stock_status.loop_start_frames(CP)
    self.tracking = stock_status.Tracking()
    self.target_deg = 0.0       # the angle target CarController sent last frame (stock mode)
    self.not_following = False
    if self.stock:
      self.announced, self.build_id, self.active_mode = True, stock_status.STOCK_BUILD, MODE_ANGLE

  def update(self, cp) -> str:
    if not self.enabled:
      return ""
    if self.stock:
      return self._set_fault(self._check_stock(cp))
    ts = cp.ts_nanos[MSG]["COUNTER"]
    if ts and ts != self.last_ts:
      self.last_ts, self.frames_since, self.announced = ts, 0, True
    else:
      self.frames_since += 1
    if self.announced:
      fault = self._check(cp.vl[MSG])
    else:
      fault = "no_status" if self.angle else ""
    return self._set_fault(fault)

  def _set_fault(self, fault: str) -> str:
    if fault != self.fault:
      carlog.warning(f"EPS_CAL_STATUS: {fault or 'ok'} (active mode {self.active_mode}, angle {self.angle}, build {self.build_id:#04x})")
      self.fault = fault
    return fault

  def _check_stock(self, cp) -> str:
    self.loop_running = bool(cp.vl["STEER_STATUS"]["STEER_CONTROL_ACTIVE"])
    self.not_running_frames = self.not_running_frames + 1 if (self.request_sent and not self.loop_running) else 0
    if cp.vl["STEER_MOTOR_TORQUE"]["OUTPUT_DISABLED"]:
      return "output_disabled"
    if self.loop_start_frames is not None and self.not_running_frames > self.loop_start_frames:
      return "loop_not_running"
    if self.not_following:
      return "not_following"
    return ""

  def update_tracking(self, wheel_deg: float, angle_valid: bool, steering_pressed: bool, motor_torque: float,
                      wheel_rate_deg: float) -> str:
    """stock mode, after carState has the linear angle and steeringPressed: the tracking monitor. Returns the fault."""
    if not self.stock:
      return ""
    # RDX (loop_start_frames None): STEER_CONTROL_ACTIVE is not known to mean "loop running" there, so the monitor arms on
    # the request alone; a loop that never steers is then caught here, not hidden behind a bit that never rises
    loop = self.loop_running or self.loop_start_frames is None
    armed = self.request_sent and loop and angle_valid and not steering_pressed
    tripped = self.tracking.update(armed, self.target_deg, wheel_deg, motor_torque, wheel_rate_deg)
    if tripped != self.not_following:
      self.not_following = tripped
      carlog.warning(f"EPS stock status: {'not following' if tripped else 'following'} (target {self.target_deg:.1f}, wheel {wheel_deg:.1f})")
    if tripped and not self.fault:
      return self._set_fault("not_following")
    return self.fault

  def _check(self, vl) -> str:
    if self.frames_since > STATUS_TIMEOUT_FRAMES:
      return "lost"
    if not is_layout4(vl):
      self.build_id = int(vl["BUILD_ID"])
      return "unsupported_build"
    return self._check_layout4(vl)

  def _check_layout4(self, vl) -> str:
    s = decode_layout4(vl)
    self.build_id, self.active_mode = s["build"], s["mode"]
    self.reason, self.clamp = s["reason_name"], s["clamp"]
    if self.build_id not in KNOWN_BUILDS:
      return "unknown_build"
    if not self.angle:
      return "mode_not_built"
    if self.active_mode != MODE_ANGLE:
      return "inactive_mode"
    self.loop_running = s["steering"]
    self.angle_ref_deg, self.angle_out = float(vl["ANGLE_REF"]), int(vl["ANGLE_OUT"])
    self.not_running_frames = self.not_running_frames + 1 if (self.request_sent and not self.loop_running) else 0
    if s["fault"]:
      return f"angle_fault ({self.reason})"
    if self.not_running_frames > LOOP_START_FRAMES:
      return f"loop_not_running ({self.reason})"
    return ""

  def note_angle_request(self, sent: bool, target_deg: float = 0.0) -> None:
    """CarController, every frame in angle mode: whether the 0xE4 it just built carries the angle request, and its target
    (carState degrees)."""
    self.request_sent = bool(sent)
    self.target_deg = float(target_deg)
    if not self.request_sent:
      self.not_running_frames = 0

  @property
  def protocol(self) -> int | None:
    """3 (byte-2 angle marker, builds 0x15/0x16); None before a known build reports."""
    return protocol_of(self.build_id) if self.announced else None

  @property
  def angle_ready(self) -> bool:
    """Angle mode only: a v3 EPS runs MODE 1, reports no fault, and is not lost."""
    return self.angle and self.announced and self.fault == ""
