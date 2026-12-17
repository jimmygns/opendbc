import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.fw_versions import build_fw_dict, match_fw_to_car_exact
from opendbc.car.honda import hondacan
from opendbc.car.honda.carstate import CarState
from opendbc.car.honda.fingerprints import FW_VERSIONS
from opendbc.car.honda.hondacan import CanBus, honda_checksum
from opendbc.car.honda.meps import (
  angle_mode,
  angle_profiles,
  cal_status,
  carry_18f,
  fault_text,
  linear_angle,
  modified_eps,
  protocol,
  stock_status,
  tva_angle,
)
from opendbc.car.honda.values import CAR, DBC, MODIFIED_EPS_FW, HondaFlags, HondaSafetyFlags, is_angle_image
from opendbc.car.honda.yaw_rate import get_yaw_rate_calibration

try:
  from opendbc.car.honda.interface import CarInterface
except ImportError:
  CarInterface = None  # type: ignore[misc, assignment]

Ecu = structs.CarParams.Ecu
SteerControlType = structs.CarParams.SteerControlType


def _make_fw(fw_version: bytes, *, ecu=Ecu.eps, address=0x18DA30F1, sub_address=0, logging=False):
  fw = structs.CarParams.CarFw()
  fw.ecu = ecu
  fw.fwVersion = fw_version
  fw.address = address
  fw.subAddress = sub_address
  fw.logging = logging
  fw.brand = "honda"
  return fw


def _make_cp_light(car, fw_version: bytes | None = None, *, request_angle: bool = True, declared: bool = False):
  cp = structs.CarParams()
  cp.brand = "honda"
  cp.carFingerprint = car
  cp.flags = int(car.config.flags)
  if fw_version is not None:
    cp.carFw = [_make_fw(fw_version)]
    if fw_version in MODIFIED_EPS_FW.get(car, ()):
      cp.flags |= int(HondaFlags.EPS_MODIFIED)
  cp.safetyConfigs = [structs.CarParams.SafetyConfig(
    safetyModel=structs.CarParams.SafetyModel.hondaBosch if (cp.flags & HondaFlags.BOSCH) else structs.CarParams.SafetyModel.hondaNidec,
  )]
  angle_mode.declare_angle_eps(cp, declared)
  angle_mode.apply_angle_mode(cp, request_angle)
  return cp


def _make_cp(car, fw_version: bytes | None = None, *, request_angle: bool = True, declared: bool = False):
  assert CarInterface is not None
  fws = [_make_fw(fw_version)] if fw_version is not None else []
  cp = CarInterface.get_params(car, gen_empty_fingerprint(), fws, False, False, False)
  cp.carFw = fws
  angle_mode.declare_angle_eps(cp, declared)
  angle_mode.apply_angle_mode(cp, request_angle)
  return cp


class TestMepsProtocolAndProfiles(unittest.TestCase):
  def test_v3_frames_and_layout4_decode(self):
    self.assertTrue(protocol.is_v3_angle(protocol.V3_DRIVE))
    self.assertFalse(protocol.is_v3_angle(protocol.V3_STANDBY))
    self.assertFalse(protocol.is_v3_angle(0x00))
    self.assertEqual(protocol.V3_BUILDS, {0x15, 0x16})
    self.assertEqual(protocol.protocol_of(0x15), 3)
    self.assertEqual(protocol.protocol_of(0x16), 3)
    self.assertIsNone(protocol.protocol_of(0x14))

    # Layout 4 (byte0 bit 7 set): fault=0, steering=1, clamp=0, stock_state=2, active_mode=1
    b0 = 0x80 | 0x20 | (2 << 2) | 1
    b2 = (5 << 4) | 3
    vl = {
      "REQUESTED_MODE": b0 >> 4,
      "ANGLE_LOOP_RUNNING": (b0 >> 3) & 1,
      "ACTIVE_MODE": b0 & 7,
      "BUILD_ID": 0x15,
      "ANGLE_FAULT": b2 & 1,
      "ANGLE_FAULT_WHY": (b2 >> 1) & 3,
      "ANGLE_TARGET_HELD": (b2 >> 3) & 1,
    }
    self.assertTrue(protocol.is_layout4(vl))
    status = protocol.decode_layout4(vl)
    self.assertEqual(status["build"], 0x15)
    self.assertEqual(status["mode"], 1)
    self.assertEqual(status["lkas"], 2)
    self.assertTrue(status["steering"])
    self.assertFalse(status["fault"])
    self.assertEqual(status["reason"], 3)
    self.assertEqual(status["reason_name"], "PROTOCOL")

    self.assertFalse(protocol.is_layout4({"REQUESTED_MODE": 0x3, "BUILD_ID": 0x15}))

  def test_angle_profiles_within_own_geometry_band(self):
    for car, profile in angle_profiles.ANGLE_PROFILES.items():
      geom = angle_profiles.OWN_GEOMETRY[car]
      self.assertEqual(angle_profiles.PANDA_ROWS[profile.index], profile)
      bits = angle_profiles.safety_param_bits(profile)
      decoded = ((bits >> angle_profiles.ANGLE_PROFILE_SHIFT) & 7) | (8 if bits & angle_profiles.ANGLE_PROFILE_HI_BIT else 0)
      self.assertEqual(decoded, profile.index)
      for v in (5.0, 10.0, 15.0, 20.0, 30.0, 40.0):
        row_lim = angle_profiles.vm_angle_limit(v, profile, accel=4.0)
        own_lim = min(angle_profiles.own_angle_limit(v, geom, accel=4.0), angle_profiles.MAX_ANGLE_LINEAR)
        ratio = row_lim / own_lim
        self.assertGreaterEqual(ratio, 0.90, (car, v, ratio))
        self.assertLessEqual(ratio, 1.0001, (car, v, ratio))

  def test_all_modified_eps_fw_in_fingerprints(self):
    for car, fws in MODIFIED_EPS_FW.items():
      if car == CAR.ACURA_RDX_3G_MMR:
        continue
      eps_fws = FW_VERSIONS[car][(Ecu.eps, 0x18da30f1, None)]
      for fw in fws:
        self.assertTrue(fw in eps_fws, (car, fw))

  def test_clarity_fingerprints_without_fwd_radar(self):
    fws = [
      _make_fw(b"39990+TRW+A020\x00\x00", ecu=Ecu.eps, address=0x18da30f1),
      _make_fw(b"57114-TRW-A020\x00\x00", ecu=Ecu.vsa, address=0x18da28f1),
      _make_fw(b"77959-TRW-A210\x00\x00", ecu=Ecu.srs, address=0x18da53f1),
    ]
    self.assertTrue(is_angle_image(b"39990+TRW+A020\x00\x00"))
    self.assertFalse(is_angle_image(b"39990-TRW,A020\x00\x00"))
    matches = match_fw_to_car_exact(build_fw_dict(fws, filter_brand="honda"), match_brand="honda")
    self.assertEqual(matches, {CAR.HONDA_CLARITY})


class TestInterfaceAndFingerprinting(unittest.TestCase):
  def test_allowlisted_and_unknown_eps_fw(self):
    if CarInterface is None:
      self.skipTest("CarInterface requires openpilot.common.params")
    cp = _make_cp(CAR.HONDA_CLARITY, b"39990+TRW+A020\x00\x00", request_angle=True)
    self.assertFalse(cp.dashcamOnly)
    self.assertTrue(cp.flags & HondaFlags.EPS_MODIFIED)
    self.assertTrue(cp.flags & HondaFlags.MEPS_ANGLE_MODE)
    self.assertEqual(cp.steerControlType, SteerControlType.angle)
    self.assertTrue(cp.steerAtStandstill)
    self.assertEqual(cp.minSteerSpeed, -1.0)
    self.assertTrue(cp.safetyConfigs[-1].safetyParam & HondaSafetyFlags.ANGLE)

    # Angle mode off on '+' image clears EPS_MODIFIED and stays torque mode
    cp_off = _make_cp(CAR.HONDA_CLARITY, b"39990+TRW+A020\x00\x00", request_angle=False)
    self.assertFalse(cp_off.flags & HondaFlags.EPS_MODIFIED)
    self.assertFalse(cp_off.flags & HondaFlags.MEPS_ANGLE_MODE)
    self.assertEqual(cp_off.steerControlType, SteerControlType.torque)

    # CR-V 5G angle mode clears LKAS_MINSPEED_CUTOFF
    cp_crv = _make_cp(CAR.HONDA_CRV_5G, b"39990+TLA+A220\x00\x00", request_angle=True)
    self.assertFalse(cp_crv.flags & HondaFlags.LKAS_MINSPEED_CUTOFF)
    self.assertTrue(cp_crv.flags & HondaFlags.MEPS_ANGLE_MODE)

    # 9th-gen Accord declared EPS enables angle mode (row 9)
    cp_9g = _make_cp(CAR.HONDA_ACCORD_9G, None, request_angle=True, declared=True)
    self.assertTrue(cp_9g.flags & HondaFlags.EPS_DECLARED)
    self.assertTrue(cp_9g.flags & HondaFlags.MEPS_ANGLE_MODE)

    # Unknown modified EPS goes dashcamOnly
    cp_bad = _make_cp(CAR.HONDA_CIVIC_BOSCH, b"39990-TGG,A120\x00\x00", request_angle=True)
    self.assertTrue(cp_bad.dashcamOnly)
    self.assertFalse(cp_bad.flags & HondaFlags.EPS_MODIFIED)

    # Logging-only EPS query is ignored
    fws = [_make_fw(b"39990+TGG+A120\x00\x00"), _make_fw(b"SERIAL,12345678", logging=True)]
    cp_log = CarInterface.get_params(CAR.HONDA_CIVIC_BOSCH, gen_empty_fingerprint(), fws, False, False, False)
    self.assertFalse(cp_log.dashcamOnly)
    self.assertTrue(cp_log.flags & HondaFlags.EPS_MODIFIED)

    # Every profile car has clean base safetyParam bits for ANGLE profile encoding
    for car in angle_profiles.CAR_ROWS:
      cp_base = CarInterface.get_params(car, gen_empty_fingerprint(), [], False, False, False)
      base = cp_base.safetyConfigs[-1].safetyParam
      self.assertEqual(base & 0xE000, 0, car)
      self.assertEqual(base & 256, 0, car)


class TestAngleSenderCalStatusLinearAndGateways(unittest.TestCase):
  def test_angle_sender_engage_fade_and_override_follow(self):
    prof = angle_profiles.ANGLE_PROFILES[CAR.HONDA_CLARITY]
    sender = angle_mode.AngleModeSender(prof)

    # Not ready -> standby (0, False)
    self.assertEqual(sender.update(True, 10.0, 0.0, 15.0, False), (0, False))

    # Wheel past std_angle_limit -> refuses to engage
    lim = angle_mode.std_angle_limit(20.0, prof)
    self.assertEqual(sender.update(True, lim, lim + 5.0, 20.0, True), (0, False))

    # Normal engage starts at the wheel (zero jump) and fades smoothly toward target
    raw, sent = sender.update(True, 10.0, 0.0, 15.0, True)
    self.assertTrue(sent)
    self.assertEqual(raw, 0)
    for _ in range(150):
      raw, sent = sender.update(True, 10.0, sender.out_angle, 15.0, True)
      self.assertTrue(sent)
    self.assertNotEqual(raw, 0)
    self.assertAlmostEqual(sender.out_angle, 10.0, delta=0.5)

    # Override follow below FOLLOW_MAX_SPEED when wheel pulled > FOLLOW_GATE_DEG
    _, sent_f = sender.update(True, 10.0, 25.0, 8.0, True, driver_pressed=True, override_follow=True)
    self.assertTrue(sent_f)
    self.assertTrue(sender.follow_open)
    self.assertTrue(sender.handback)

    # Release hands back smoothly
    _, sent_r = sender.update(True, 10.0, 25.0, 8.0, True, driver_pressed=False, override_follow=True)
    self.assertTrue(sent_r)
    self.assertFalse(sender.follow_open)

  def test_tva_and_carry_18f_helpers(self):
    for wire in (-4893, -2500, -100, 0, 69, 100, 2500, 4500):
      lin = tva_angle.linear_raw(wire)
      deg = tva_angle.linear_deg(wire / -10.0)
      assert lin is not None and deg is not None
      self.assertAlmostEqual(deg, lin / -10.0, places=5)
    self.assertEqual(carry_18f.g_raw(0), 0)
    self.assertEqual(carry_18f.g_raw(-1000), -carry_18f.g_raw(1000))
    for raw in (0, 100, -100, 1000, -2500, 4500):
      raw156 = int(round(raw / 1.1))
      p = raw & 0xFF
      if abs(carry_18f.g_raw(raw156) - raw) < 128:
        self.assertEqual(carry_18f.resolve(p, raw156), raw)

  def test_fault_text_and_modified_eps_helpers(self):
    for reason in ("unknown_build", "unsupported_build", "no_status", "lost", "mode_not_built",
                   "inactive_mode", "angle_fault (JUMP)", "loop_not_running", "output_disabled",
                   "not_following", "linear_angle_mismatch", "linear_angle_not_aligned",
                   "linear_angle_lost", "no_linear_angle"):
      self.assertTrue(fault_text.describe(reason, 0x15))
    self.assertTrue("flash build 0x15 or newer" in fault_text.describe("unknown_build", 0x14))
    self.assertEqual(fault_text.describe("angle_fault (JUMP)", 0x15), "EPS angle fault: jump")
    self.assertEqual(fault_text.describe("", 0x15), "")

    hyst = modified_eps.SteeringPressedHysteresis()
    self.assertFalse(hyst.update(100.0, 200.0, 100.0))
    self.assertTrue(hyst.update(250.0, 200.0, 100.0))
    self.assertTrue(hyst.update(150.0, 200.0, 100.0))
    for _ in range(9):
      self.assertTrue(hyst.update(50.0, 200.0, 100.0))
    self.assertFalse(hyst.update(50.0, 200.0, 100.0))
    self.assertTrue(modified_eps.below_min_steer_speed(2.0, 10.0))
    self.assertFalse(modified_eps.below_min_steer_speed(10.0, 0.0))

  def test_hondacan_v3_packing_nidec_and_bosch(self):
    for car, fw in ((CAR.HONDA_CLARITY, b"39990+TRW+A020\x00\x00"),
                    (CAR.HONDA_CIVIC_BOSCH, b"39990+TGG+A120\x00\x00")):
      cp = _make_cp_light(car, fw, request_angle=True)
      packer = CANPacker(DBC[car][Bus.pt])
      can = CanBus(cp)
      addr, dat, bus = hondacan.create_steering_control(packer, can, -123, True, False, v3_byte2=protocol.V3_DRIVE)
      self.assertEqual(addr, 0xE4)
      self.assertEqual(bus, can.lkas)
      self.assertEqual(dat[2], protocol.V3_DRIVE)
      self.assertEqual(dat[3], 0)
      _, dat_sb, _ = hondacan.create_steering_control(packer, can, 0, False, False, v3_byte2=protocol.V3_STANDBY)
      self.assertEqual(dat_sb[0], 0)
      self.assertEqual(dat_sb[1], 0)
      self.assertEqual(dat_sb[2], protocol.V3_STANDBY)

  def test_cal_status_linear_angle_and_yaw_rate_in_carstate(self):
    cp = _make_cp_light(CAR.HONDA_CLARITY, b"39990+TRW+A020\x00\x00", request_angle=True)
    cs = CarState(cp)
    self.assertTrue(cs.eps_cal_status.enabled)
    self.assertTrue(cs.eps_cal_status.angle)
    self.assertFalse(cs.eps_cal_status.stock)
    self.assertIsNotNone(cs.yaw_rate)

    parsers = cs.get_can_parsers(cp)
    self.assertTrue(0x6A4 in parsers[Bus.pt].message_states)
    self.assertTrue(0x6A2 in parsers[Bus.pt].message_states)

    # Feed valid 0x6A4 (build 0x15, mode 1) and 0x6A2 (ref latched, linear angle = 12.5 deg -> raw -125)
    b0 = 0x80 | 0x20 | 1
    d6a4 = bytearray([b0, 0x15, 0, 0, 0, 0, 0, 0])
    d6a4[7] = honda_checksum(0x6A4, None, d6a4)
    raw = (-125) & 0xFFFF
    d6a2 = bytearray([raw >> 8, raw & 0xFF, 0, 0, 0, 0, 0x03, 0])
    d6a2[7] = honda_checksum(0x6A2, None, d6a2)
    parsers[Bus.pt].update([(1_000_000_000, [(0x6A4, bytes(d6a4), 0), (0x6A2, bytes(d6a2), 0)])])

    self.assertFalse(cs.eps_cal_status.update(parsers[Bus.pt]))
    self.assertTrue(cs.eps_cal_status.angle_ready)
    self.assertFalse(cs.linear_angle.update(parsers[Bus.pt], cs.eps_cal_status.build_id))
    self.assertTrue(cs.linear_angle.latched)
    self.assertAlmostEqual(cs.linear_angle.angle_deg, 12.5, places=1)

    # Yaw rate standstill learning (50 settle + 200 learn frames)
    yr = get_yaw_rate_calibration(CAR.HONDA_CLARITY)
    assert yr is not None
    for _ in range(250):
      yr.update(1.0, standstill=True)
    self.assertAlmostEqual(yr.update(1.0, standstill=True), 0.0, places=3)
    self.assertGreater(yr.update(6.0, standstill=False), 4.0)

  def test_gateway_stock_status_and_carry_mode(self):
    cp_acc = _make_cp_light(CAR.HONDA_ACCORD, b"39990+TVA+A160\x00\x00", request_angle=True)
    self.assertTrue(stock_status.stock_frames(cp_acc))
    self.assertFalse(stock_status.carry(cp_acc))
    st_acc = cal_status.EpsCalStatus(cp_acc)
    self.assertTrue(st_acc.stock)
    self.assertTrue(st_acc.angle_ready)
    st_acc.loop_running = True
    st_acc.note_angle_request(True, 20.0)
    for _ in range(150):
      st_acc.update_tracking(0.0, True, False, 0.0, 0.0)
    self.assertEqual(st_acc.fault, "not_following")

    cp_rdx = _make_cp_light(CAR.ACURA_RDX_3G, b"39990+TJB+A220\x00\x00", request_angle=True)
    self.assertTrue(stock_status.stock_frames(cp_rdx))
    self.assertTrue(stock_status.carry(cp_rdx))
    la = linear_angle.LinearAngle(True, from_carry=True)
    self.assertTrue(la.from_carry)
    p = CANParser(DBC[CAR.ACURA_RDX_3G][Bus.pt], [("STEER_STATUS", 100)], 1)
    self.assertEqual(la.update(p, 0x15), "no_linear_angle")


if __name__ == "__main__":
  unittest.main()
