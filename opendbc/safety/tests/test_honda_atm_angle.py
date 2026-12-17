#!/usr/bin/env python3
import unittest
import numpy as np

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.honda.hondacan import honda_checksum
from opendbc.car.honda.meps import carry_18f, tva_angle
from opendbc.car.honda.meps.angle_profiles import ANGLE_PROFILES, ANGLE_PROFILE_SHIFT, AngleProfile, CAR_ROWS, safety_param_bits, vm_angle_limit
from opendbc.car.honda.values import CAR, DBC, HondaFlags, HondaSafetyFlags
from opendbc.safety.tests import common
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_honda import (
  HondaBase,
  HondaPcmEnableBase,
  TestHondaBoschAltBrakeSafetyBase,
  TestHondaBoschSafetyBase,
  TestHondaNidecPcmAltSafety,
  TestHondaNidecPcmSafety,
)

SafetyModel = structs.CarParams.SafetyModel
JUMP = ([0., 5., 8., 10., 12., 15., 20., 25., 30.], [40., 40., 31., 25., 19., 10., 10., 10., 10.])
RT_MAX_MSGS = 31

_TVA_WIRES: dict[int, int] = {}


def tva_wire_for(raw: int) -> int:
  if not _TVA_WIRES:
    for w in range(-5600, 5601):
      lin = tva_angle.linear_raw(w)
      if lin is not None and (lin not in _TVA_WIRES or abs(w) < abs(_TVA_WIRES[lin])):
        _TVA_WIRES[lin] = w
  return _TVA_WIRES[min(_TVA_WIRES, key=lambda k: (abs(k - raw), abs(k)))]


def inv_rdx_156(raw: int) -> int:
  a = abs(raw)
  k = (carry_18f.G_BP[-1] - carry_18f.G_BP[-2]) / (carry_18f.G_LIN[-1] - carry_18f.G_LIN[-2])
  guess = int(np.sign(raw) * (np.interp(a, carry_18f.G_LIN, carry_18f.G_BP) if a <= carry_18f.G_LIN[-1]
                              else carry_18f.G_BP[-1] + (a - carry_18f.G_LIN[-1]) * k))
  for d in range(40):
    for c in (guess + d, guess - d):
      if carry_18f.resolve(raw & 0xFF, c) == raw:
        return c
  raise AssertionError(raw)


class HondaAngleMixin(HondaBase):
  PROFILE: AngleProfile | None = None
  ANGLE_MAX_CAN = 5785

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "HondaAngleMixin":
      raise unittest.SkipTest("")
    super().setUpClass()

  def _v3_msg(self, target: int, b2: int, byte3: int = 0, bus: int | None = None):
    t = target & 0xFFFF
    dat = bytearray([t >> 8, t & 0xFF, b2, byte3, 0])
    dat[4] = honda_checksum(0xE4, None, dat)
    return libsafety_py.make_CANPacket(0xE4, self.STEER_BUS if bus is None else bus, bytes(dat))

  def _lin_msg(self, raw: int, corrupt: bool = False, bus: int | None = None):
    self._lin_ctr = (getattr(self, "_lin_ctr", -1) + 1) & 3
    w = raw & 0xFFFF
    dat = bytearray([w >> 8, w & 0xFF, w >> 8, w & 0xFF, 0, 0, 0x03, self._lin_ctr << 4])
    dat[7] |= honda_checksum(0x6A2, None, dat) ^ (0x01 if corrupt else 0)
    return libsafety_py.make_CANPacket(0x6A2, self.PT_BUS if bus is None else bus, bytes(dat))

  def _eps_status_msg(self, status: int, length: int = 7, corrupt: bool = False, bus: int | None = None):
    self._st_ctr = (getattr(self, "_st_ctr", -1) + 1) & 3
    if length == 6:
      dat = bytearray([0, 0, 0, 0, status & 0xF, self._st_ctr << 4])
    elif length == 7:
      dat = bytearray([0, 0, 0, 0, (status & 0xF) << 4, 0, self._st_ctr << 4])
    else:
      dat = bytearray(length)
    dat[-1] |= honda_checksum(0x18F, None, dat) ^ (0x01 if corrupt else 0)
    return libsafety_py.make_CANPacket(0x18F, self.PT_BUS if bus is None else bus, bytes(dat))

  def _set_meas(self, raw: int):
    for _ in range(6):
      self._rx(self._lin_msg(raw))

  def _set_speed(self, v_ms: float):
    for _ in range(6):
      self._rx(self._speed_msg(v_ms * 3.6))

  def _start(self, meas: int, v_ms: float):
    self._now = 1_000_000
    self.safety.set_timer(self._now)
    self._set_speed(v_ms)
    self._set_meas(meas)
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._v3_msg(0, 0x0D)))

  def _lim(self, v_ms: float) -> int:
    assert self.PROFILE is not None
    return int(vm_angle_limit(max(v_ms - 1.0, 1.0), self.PROFILE) * 10 + 1)

  def _step(self, v_ms: float) -> int:
    assert self.PROFILE is not None
    s = max(v_ms - 1.0, 1.0)
    return int(min(vm_angle_limit(s, self.PROFILE) * 10 / 100.0, float(np.interp(s, *JUMP))) + 1)

  def test_steer_safety_check(self):
    # Angle mode uses protocol v3 frames; verify inactive/active behavior here instead of torque test.
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._tx(self._v3_msg(0, 0x0D)))
    self.assertTrue(self._tx(self._v3_msg(0, 0x00)))
    self.assertFalse(self._tx(self._v3_msg(0, 0x4C)))
    self.assertFalse(self._tx(self._v3_msg(10, 0x0D)))
    self.assertFalse(self._tx(self._v3_msg(10, 0x00)))

  def test_v3_format_and_bounds(self):
    self._start(0, 20.0)
    step = self._step(20.0)
    lim = self._lim(20.0)

    # STANDBY and zero-frame pass; malformed marker, YIELD, request, payload, nonzero byte3 fail
    self.assertTrue(self._tx(self._v3_msg(0, 0x0D)))
    self.assertTrue(self._tx(self._v3_msg(0, 0x00)))
    self.assertFalse(self._tx(self._v3_msg(0, 0x0C)))   # YIELD blocked
    self.assertFalse(self._tx(self._v3_msg(0, 0x4D)))   # bad standby
    self.assertFalse(self._tx(self._v3_msg(10, 0x0D)))  # standby with target
    self.assertFalse(self._tx(self._v3_msg(0, 0x80)))   # request bit set
    self.assertFalse(self._tx(self._v3_msg(0, 0x20)))   # payload bit set
    self.assertFalse(self._tx(self._v3_msg(0, 0x4C, byte3=1)))
    self.assertFalse(self._tx(self._v3_msg(0, 0x0D, byte3=1)))

    # From wheel: within step passes, beyond step fails
    self.assertTrue(self._tx(self._v3_msg(step, 0x4C)))
    # From last target: within step passes, beyond step fails
    self.assertTrue(self._tx(self._v3_msg(2 * step, 0x4C)))
    self.assertFalse(self._tx(self._v3_msg(2 * step + step + 1, 0x4C)))
    # After violation, resets to wheel (0), so 2 * step now fails (> step from wheel)
    self.assertFalse(self._tx(self._v3_msg(2 * step, 0x4C)))
    self.assertTrue(self._tx(self._v3_msg(step, 0x4C)))

    # Accel limit boundary (start at lim so lim + 1 is within step_can and hits accel_violation directly)
    self._start(lim - step, 20.0)
    self.assertTrue(self._tx(self._v3_msg(lim, 0x4C)))
    self._start(lim, 20.0)
    self.assertFalse(self._tx(self._v3_msg(lim + 1, 0x4C)))

    # High speed (> 30 m/s fudged) hits jump table end and low speed (2 m/s) hits linear cap
    self._start(0, 35.0)
    self.assertTrue(self._tx(self._v3_msg(self._step(35.0), 0x4C)))
    self._start(0, 2.0)
    self.assertTrue(self._tx(self._v3_msg(self._step(2.0), 0x4C)))

  def test_stale_and_unseen_measured_angle(self):
    self._reset_safety_hooks()
    self.safety.set_timer(1_000_000)
    self._set_speed(10.0)
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._v3_msg(0, 0x4C)))  # unseen measured angle

    self._start(0, 10.0)
    self.assertTrue(self._tx(self._v3_msg(0, 0x4C)))
    self.safety.set_timer(1_000_000 + 50_001)
    self.assertFalse(self._tx(self._v3_msg(0, 0x4C)))  # stale measured angle

  def test_rt_rate_limit_and_reset(self):
    self._start(0, 10.0)
    for _ in range(RT_MAX_MSGS + 1):
      self.assertTrue(self._tx(self._v3_msg(0, 0x4C)))
    self.assertFalse(self._tx(self._v3_msg(0, 0x4C)))
    # STANDBY resets window
    self.assertTrue(self._tx(self._v3_msg(0, 0x0D)))
    self.assertTrue(self._tx(self._v3_msg(0, 0x4C)))

  def test_hard_press_latch_via_0x18f(self):
    self._start(0, 10.0)
    self.assertTrue(self._tx(self._v3_msg(0, 0x4C)))
    # 7-byte and 6-byte status == 4 latch, bad checksum / bad length / wrong bus / unrelated addr ignored
    for length in (7, 6):
      self._rx(self._eps_status_msg(4, length=length))
      self.assertFalse(self._tx(self._v3_msg(0, 0x4C)))
      self.assertTrue(self._tx(self._v3_msg(0, 0x0D)))
      self._rx(self._eps_status_msg(0, length=length))
      self.assertTrue(self._tx(self._v3_msg(0, 0x4C)))
    self._rx(self._eps_status_msg(4, length=7, corrupt=True))
    self.assertTrue(self._tx(self._v3_msg(0, 0x4C)))
    self._rx(self._eps_status_msg(4, length=5))
    self.assertTrue(self._tx(self._v3_msg(0, 0x4C)))
    self._rx(self._eps_status_msg(4, length=7, bus=(self.PT_BUS + 1) % 3))
    self.assertTrue(self._tx(self._v3_msg(0, 0x4C)))
    self._rx(libsafety_py.make_CANPacket(0x123, self.PT_BUS, bytes(8)))
    self.assertTrue(self._tx(self._v3_msg(0, 0x4C)))

  def test_redundancy_parity_in_angle_mode(self):
    self._start(0, 15.0)
    self.assertTrue(self._tx(self._v3_msg(5, 0x4C)))
    self.safety.safety_tick()
    self.assertFalse(libsafety_py.libsafety.safety_redundancy_fault)


class TestHondaNidecClarityAngleSafety(HondaAngleMixin, TestHondaNidecPcmSafety):
  DBC = "honda_clarity_hybrid_2018_can_generated"
  PROFILE = ANGLE_PROFILES[CAR.HONDA_CLARITY]
  SAFETY_PARAM = HondaSafetyFlags.NIDEC_HYBRID | HondaSafetyFlags.ANGLE | safety_param_bits(PROFILE)

  def _send_brake_msg(self, brake, aeb_req=0, bus=0):
    values = {"COMPUTER_BRAKE_HYBRID": brake, "AEB_REQ_1": aeb_req}
    return self.packer.make_can_msg_safety("BRAKE_COMMAND", bus, values)

  def test_invalid_profile_blocks_steering(self):
    for profile in (0, 12, 15):
      word = HondaSafetyFlags.ANGLE | ((profile & 7) << ANGLE_PROFILE_SHIFT) | (256 if profile & 8 else 0)
      self.safety.set_safety_hooks(self.SAFETY_MODEL, int(word))
      self.safety.init_tests()
      self._start(0, 10.0)
      self.assertFalse(self._tx(self._v3_msg(0, 0x4C)), profile)
      self.assertTrue(self._tx(self._v3_msg(0, 0x0D)), profile)

  def test_nidec_0x194_in_angle_mode(self):
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(common.make_msg(0, 0x194, dat=b'\x10\x00\x00\x00')))
    self.assertTrue(self._tx(common.make_msg(0, 0x194, dat=b'\x00\x00\x00\x00')))

  def test_bad_0x6a2_checksum_drops_controls(self):
    self._start(0, 10.0)
    self.assertFalse(self._rx(self._lin_msg(0, corrupt=True)))
    self.assertFalse(self.safety.get_controls_allowed())


class TestHondaNidecFitAltAngleSafety(HondaAngleMixin, TestHondaNidecPcmAltSafety):
  PROFILE = ANGLE_PROFILES[CAR.HONDA_FIT]
  SAFETY_PARAM = HondaSafetyFlags.NIDEC_ALT | HondaSafetyFlags.ANGLE | safety_param_bits(PROFILE)


class TestHondaBoschCivicAngleSafety(HondaAngleMixin, HondaPcmEnableBase, TestHondaBoschSafetyBase):
  PROFILE = ANGLE_PROFILES[CAR.HONDA_CIVIC_BOSCH]
  SAFETY_PARAM = HondaSafetyFlags.ANGLE | safety_param_bits(PROFILE)


class TestHondaBoschCrvAltBrakeAngleSafety(HondaAngleMixin, HondaPcmEnableBase, TestHondaBoschAltBrakeSafetyBase):
  PROFILE = ANGLE_PROFILES[CAR.HONDA_CRV_5G]
  SAFETY_PARAM = HondaSafetyFlags.ALT_BRAKE | HondaSafetyFlags.ANGLE | safety_param_bits(PROFILE)


class TestHondaBoschAccordTvaAltBrakeAngleSafety(HondaAngleMixin, HondaPcmEnableBase, TestHondaBoschAltBrakeSafetyBase):
  PROFILE = ANGLE_PROFILES[CAR.HONDA_ACCORD]
  SAFETY_PARAM = HondaSafetyFlags.ALT_BRAKE | HondaSafetyFlags.ANGLE | safety_param_bits(PROFILE)

  def _sensors(self, wire: int, status: int = 7, corrupt: bool = False, bus: int | None = None):
    self._tva_ctr = (getattr(self, "_tva_ctr", -1) + 1) & 3
    msg = self.packer.make_can_msg("STEERING_SENSORS", self.PT_BUS if bus is None else bus, {
      "STEER_ANGLE": wire / -10.0,
      "STEER_SENSOR_STATUS_1": (status >> 2) & 1,
      "STEER_SENSOR_STATUS_2": (status >> 1) & 1,
      "STEER_SENSOR_STATUS_3": status & 1,
      "COUNTER": self._tva_ctr,
    })
    dat = bytearray(msg[1])
    if corrupt:
      dat[7] ^= 0x01
    return libsafety_py.make_CANPacket(msg[0], msg[2], bytes(dat))

  def _lin_msg(self, raw: int, corrupt: bool = False, bus: int | None = None):
    return self._sensors(tva_wire_for(raw), corrupt=corrupt, bus=bus)

  def test_tva_inverse_matches_python_and_branches(self):
    # Includes tie_true (-4893), tie_false (69), high angles where x >= X[7] and i == 7, negative, zero, positive
    for wire in (-5500, -4893, -4000, -1234, -1, 0, 1, 69, 77, 2500, 4321, 5500):
      self._reset_safety_hooks()
      self.safety.set_timer(1_000_000)
      self._rx(self._sensors(wire))
      expected = tva_angle.linear_raw(wire)
      self.assertEqual(self.safety.get_angle_meas_min(), expected, wire)
      self.assertEqual(self.safety.get_angle_meas_max(), expected, wire)

  def test_tva_invalid_status_or_angle_does_not_feed(self):
    for wire, status in ((0, 0), (0, 5), (0x7FFF, 7)):
      self._start(0, 10.0)
      self.safety.set_timer(1_000_000 + 50_001)
      self._rx(self._sensors(wire, status=status))
      self.assertFalse(self._tx(self._v3_msg(0, 0x4C)), (wire, status))
    self._rx(self._sensors(0, status=7))
    self.assertTrue(self._tx(self._v3_msg(0, 0x4C)))

  def test_tva_bad_checksum_drops_controls(self):
    self._start(0, 10.0)
    self.assertFalse(self._rx(self._sensors(0, corrupt=True)))
    self.assertFalse(self.safety.get_controls_allowed())


class TestHondaBoschAccordTvaNoAltBrakeAngleSafety(TestHondaBoschAccordTvaAltBrakeAngleSafety):
  SAFETY_PARAM = HondaSafetyFlags.ANGLE | safety_param_bits(ANGLE_PROFILES[CAR.HONDA_ACCORD])

  def _user_brake_msg(self, brake):
    return self._powertrain_data_msg(brake_pressed=brake)

  def test_alt_brake_rx_hook(self):
    pass

  def test_alt_disengage_on_brake(self):
    pass


class TestHondaBoschRdxCarryAltBrakeAngleSafety(HondaAngleMixin, HondaPcmEnableBase, TestHondaBoschAltBrakeSafetyBase):
  DBC = "acura_rdx_2020_can_generated"
  PROFILE = ANGLE_PROFILES[CAR.ACURA_RDX_3G]
  SAFETY_PARAM = HondaSafetyFlags.ALT_BRAKE | HondaSafetyFlags.ANGLE | safety_param_bits(PROFILE)

  def setUp(self):
    self._last_carry_raw = 0
    super().setUp()

  def _s156(self, raw156: int, corrupt: bool = False):
    msg = self.packer.make_can_msg_safety("STEERING_SENSORS", self.PT_BUS, {"STEER_ANGLE": raw156 * -0.1})
    if corrupt:
      msg[0].data[5] ^= 0x01
    return msg

  def _f18f(self, p: int, marker: bool = True, status: int = 0, corrupt: bool = False):
    self._c18 = (getattr(self, "_c18", -1) + 1) & 3
    dat = bytearray([0, 0, 0, 0, ((status & 0xF) << 4) | (p & 7), ((p >> 3) & 0xF) << 4,
                     (int(marker) << 7) | (((p >> 7) & 1) << 6) | (self._c18 << 4)])
    dat[6] |= honda_checksum(0x18F, None, dat) ^ (0x01 if corrupt else 0)
    return libsafety_py.make_CANPacket(0x18F, self.PT_BUS, bytes(dat))

  def _carry(self, raw: int, marker: bool = True, status: int = 0, raw156: int | None = None):
    self._rx(self._s156(inv_rdx_156(raw) if raw156 is None else raw156))
    return self._f18f(raw & 0xFF, marker=marker, status=status)

  def _set_meas(self, raw: int):
    # Reset carry slip history across large jumps in test helpers
    self._rx(self._f18f(0, marker=False))
    for _ in range(6):
      self._rx(self._carry(raw))
    self._last_carry_raw = raw

  def test_hard_press_latch_via_0x18f(self):
    self._start(0, 10.0)
    self.assertTrue(self._tx(self._v3_msg(0, 0x4C)))
    self._rx(self._carry(0, status=4))
    self.assertFalse(self._tx(self._v3_msg(0, 0x4C)))
    self._rx(self._carry(0, status=0))
    self.assertTrue(self._tx(self._v3_msg(0, 0x4C)))

  def test_carry_resolution_extrapolation_and_slip(self):
    # Positive, negative, zero, small, and past-end (> 4100 raw156) extrapolation
    for raw in (0, 50, -50, 500, -500, 4800, -4800):
      self._start(raw, 10.0)
      self.assertEqual((self.safety.get_angle_meas_min(), self.safety.get_angle_meas_max()), (raw, raw), raw)

    # Unseen 0x156 -> no sample
    self._reset_safety_hooks()
    self.safety.set_timer(1_000_000)
    self._set_speed(10.0)
    self.safety.set_controls_allowed(True)
    self._rx(self._f18f(0, marker=True))
    self.assertFalse(self._tx(self._v3_msg(0, 0x4C)))

    # Stale 0x156 (> 20 ms) -> no sample
    self._start(0, 10.0)
    self.safety.set_timer(1_000_000 + 50_001)
    self._rx(self._s156(0))
    self.safety.set_timer(1_000_000 + 50_001 + 20_001)
    self._rx(self._f18f(0, marker=True))
    self.assertFalse(self._tx(self._v3_msg(0, 0x4C)))

    # Resolution slip > +128 and < -128 dropped
    self._start(0, 10.0)
    self._rx(self._carry(0, raw156=inv_rdx_156(256)))
    self.assertEqual((self.safety.get_angle_meas_min(), self.safety.get_angle_meas_max()), (0, 0))
    self._start(0, 10.0)
    self._rx(self._carry(0, raw156=inv_rdx_156(-256)))
    self.assertEqual((self.safety.get_angle_meas_min(), self.safety.get_angle_meas_max()), (0, 0))

    # Bad checksums on 0x156 and 0x18F fail RX check
    self.assertFalse(self._rx(self._s156(0, corrupt=True)))
    self.assertFalse(self._rx(self._f18f(0, corrupt=True)))


class TestHondaBoschRdxCarryNoAltBrakeAngleSafety(TestHondaBoschRdxCarryAltBrakeAngleSafety):
  SAFETY_PARAM = HondaSafetyFlags.ANGLE | safety_param_bits(ANGLE_PROFILES[CAR.ACURA_RDX_3G])

  def _user_brake_msg(self, brake):
    return self._powertrain_data_msg(brake_pressed=brake)

  def test_alt_brake_rx_hook(self):
    pass

  def test_alt_disengage_on_brake(self):
    pass


class TestHondaAtmProfileCatalog(unittest.TestCase):
  def test_every_profile_car_installs_and_checks_bosch_long(self):
    safety = libsafety_py.libsafety
    for car, row in CAR_ROWS.items():
      with self.subTest(car=car):
        is_bosch = bool(CAR(car).config.flags & HondaFlags.BOSCH)
        model = SafetyModel.hondaBosch if is_bosch else SafetyModel.hondaNidec
        word = int(HondaSafetyFlags.ANGLE) | safety_param_bits(ANGLE_PROFILES[car])
        self.assertEqual(safety.set_safety_hooks(model, word), 0)
        self.assertEqual(((word >> 13) & 7) | (8 if word & 256 else 0), row)
        if is_bosch:
          # Bosch long with angle mode moves 0xE4 to bus 1
          long_word = word | int(HondaSafetyFlags.BOSCH_LONG)
          self.assertEqual(safety.set_safety_hooks(model, long_word), 0)
          safety.init_tests()
          safety.set_timer(1_000_000)
          packer = CANPacker(DBC[car][Bus.pt])
          for _ in range(6):
            m = packer.make_can_msg("ENGINE_DATA", 1, {"XMISSION_SPEED": 36.0})
            safety.safety_rx_hook(libsafety_py.make_CANPacket(m[0], m[2], m[1]))
          safety.set_controls_allowed(True)
          dat = bytearray([0, 0, 0x0D, 0, 0])
          dat[4] = honda_checksum(0xE4, None, dat)
          self.assertTrue(safety.safety_tx_hook(libsafety_py.make_CANPacket(0xE4, 1, bytes(dat))))
          self.assertFalse(safety.safety_tx_hook(libsafety_py.make_CANPacket(0xE4, 0, bytes(dat))))


if __name__ == "__main__":
  unittest.main()
