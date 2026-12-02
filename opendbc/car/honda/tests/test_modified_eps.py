import os
import unittest
from types import SimpleNamespace
from unittest import mock

import numpy as np

from opendbc.car import DT_CTRL, car_helpers, gen_empty_fingerprint, structs
from opendbc.car.docs import get_params_for_docs
from opendbc.car.fw_versions import match_fw_to_car
from opendbc.car.honda.hondacan import CanBus
from opendbc.car.honda.interface import CarInterface, MODIFIED_EPS_KF_SPEED_BP, MODIFIED_EPS_KF_V
from opendbc.car.honda.modified_eps import (
  DEFAULT_SETTINGS,
  UNATTACHED_SETTINGS,
  ModifiedEpsSettings,
  ModifiedEpsSteering,
  SteeringPressedHysteresis,
  current_settings,
  get_eps_modified_steering_pressed,
  lane_change_nudge_torque,
  modified_eps,
  steering_pressed_threshold,
)
from opendbc.car.honda.steer_ratio import (
  HONDA_VGR_CRV_TLA_A040,
  get_honda_vgr_inverse,
  get_honda_vgr_profile,
  vgr_linear_to_physical,
  vgr_physical_to_linear,
)
from opendbc.car.honda.values import CAR, CarControllerParams, HondaFlags, MODIFIED_EPS_FW
from opendbc.car.honda.yaw_rate import DBC_SCALE, DBC_ZERO, LEARN_FRAMES, SETTLE_FRAMES, get_yaw_rate_calibration
from opendbc.testing import parameterized

Ecu = structs.CarParams.Ecu

CRV_2020_BASELINE = {
  (Ecu.transmission, 0x18da1ef1, None): b'28101-5RG-A220\x00\x00',
  (Ecu.vsa, 0x18da28f1, None): b'57114-TLA-A060\x00\x00',
  (Ecu.eps, 0x18da30f1, None): b'39990-TLA,A220\x00\x00',
  (Ecu.electricBrakeBooster, 0x18da2bf1, None): b'46114-TLA-A050\x00\x00',
  (Ecu.gateway, 0x18daeff1, None): b'38897-TLA-A110\x00\x00',
  (Ecu.fwdRadar, 0x18dab0f1, None): b'36802-TLA-A070\x00\x00',
  (Ecu.fwdCamera, 0x18dab5f1, None): b'36161-TLA-A070\x00\x00',
  (Ecu.srs, 0x18da53f1, None): b'77959-TLA-A320\x00\x00',
}

MODIFIED_EPS_KP = [0.018, 0.024, 0.048, 0.060]
MODIFIED_EPS_KI = [0.006, 0.008, 0.016, 0.020]


def _params(candidate, firmware, alpha_long=True):
  fingerprint = gen_empty_fingerprint()
  initial = CarInterface.get_params(candidate, fingerprint, [], alpha_long, False, False)
  fingerprint[CanBus(initial).pt][0x191] = 8
  fingerprint[CanBus(initial).pt][0x1BE] = 3
  return CarInterface.get_params(candidate, fingerprint, firmware, alpha_long, False, False)


def _eps_fw(version, address=0x18DA30F1, sub=0, logging=False):
  return structs.CarParams.CarFw(
    ecu=Ecu.eps, address=address, subAddress=sub, fwVersion=version, brand="honda", logging=logging
  )


class TestCrv2020ModifiedEps(unittest.TestCase):
  def test_inventory_scoped_exclusively_to_crv_tla_a220(self):
    self.assertEqual(MODIFIED_EPS_FW, {CAR.HONDA_CRV_5G: (b'39990-TLA,A220\x00\x00',)})

  def test_full_cohort_fingerprinting_and_car_params(self):
    firmware = [
      structs.CarParams.CarFw(ecu=ecu, address=addr, subAddress=0 if sub is None else sub, fwVersion=ver, brand="honda")
      for (ecu, addr, sub), ver in CRV_2020_BASELINE.items()
    ]
    # Logging-only F112 EPS response must be ignored and never force dashcamOnly
    firmware.append(_eps_fw(b'39990-SERIAL,0000\x00\x00', logging=True))

    for allow_exact in (True, False):
      self.assertEqual(match_fw_to_car(firmware, "", allow_exact=allow_exact, log=False)[1], {CAR.HONDA_CRV_5G})

    stock = _params(CAR.HONDA_CRV_5G, [_eps_fw(b'39990-TLA-A220\x00\x00')])
    cp = _params(CAR.HONDA_CRV_5G, firmware)

    self.assertFalse(bool(stock.flags & HondaFlags.EPS_MODIFIED))
    self.assertTrue(bool(stock.flags & HondaFlags.LKAS_MINSPEED_CUTOFF))
    np.testing.assert_allclose(list(stock.lateralTuning.pid.kpV), [0.64], rtol=1e-6)
    np.testing.assert_allclose(list(stock.lateralTuning.pid.kiV), [0.192], rtol=1e-6)

    self.assertTrue(bool(cp.flags & HondaFlags.EPS_MODIFIED))
    self.assertTrue(bool(cp.flags & HondaFlags.VGR_CRV_TLA_A040))
    self.assertFalse(bool(cp.flags & HondaFlags.LKAS_MINSPEED_CUTOFF))
    self.assertFalse(cp.dashcamOnly)
    self.assertTrue(modified_eps(cp))
    self.assertTrue(cp.steerAtStandstill)
    self.assertEqual(cp.minSteerSpeed, -1.0)
    np.testing.assert_allclose(list(cp.lateralTuning.pid.kpV), MODIFIED_EPS_KP, rtol=1e-6)
    np.testing.assert_allclose(list(cp.lateralTuning.pid.kiV), MODIFIED_EPS_KI, rtol=1e-6)
    self.assertAlmostEqual(cp.lateralTuning.pid.kf, 3.6e-6, places=10)

    # 100% MVL longitudinal and safety parity
    self.assertEqual(cp.openpilotLongitudinalControl, stock.openpilotLongitudinalControl)
    self.assertAlmostEqual(cp.longitudinalActuatorDelay, stock.longitudinalActuatorDelay, places=6)
    self.assertEqual(
      [(c.safetyModel.raw, c.safetyParam) for c in cp.safetyConfigs],
      [(c.safetyModel.raw, c.safetyParam) for c in stock.safetyConfigs],
    )

    ccp = CarControllerParams(cp)
    self.assertEqual(ccp.STEER_MAX, 4096)
    self.assertEqual(ccp.STEER_LOOKUP_BP, [-4096, 0, 4096])
    self.assertEqual(ccp.STEER_LOOKUP, [-4096, 0, 4096])
    self.assertEqual(ccp.STEER_LOOKUP_V, [-4096, 0, 4096])

  @parameterized("case", [("unknown",), ("wrong-car",), ("wrong-address",), ("wrong-subaddress",), ("mixed",), ("mixed-stock",)])
  def test_unrecognized_or_inconsistent_modified_eps_stays_dashcam(self, case):
    candidate = CAR.HONDA_CRV_HYBRID if case == "wrong-car" else CAR.HONDA_CRV_5G
    version = b'39990-TLA,A040\x00\x00' if case == "unknown" else b'39990-TLA,A220\x00\x00'
    addr = 0x18DA31F1 if case == "wrong-address" else 0x18DA30F1
    sub = 1 if case == "wrong-subaddress" else 0
    firmware = [_eps_fw(version, address=addr, sub=sub)]
    if case == "mixed":
      firmware.append(_eps_fw(b'39990-UNKNOWN,0000\x00\x00'))
    elif case == "mixed-stock":
      firmware.append(_eps_fw(b'39990-TLA-A220\x00\x00'))

    cp = _params(candidate, firmware)
    self.assertTrue(cp.dashcamOnly)
    self.assertFalse(bool(cp.flags & HondaFlags.EPS_MODIFIED))
    self.assertFalse(modified_eps(cp))

  def test_eps_that_did_not_answer_stays_dashcam(self):
    # What a missed EPS firmware read looks like: every other ECU of the cohort answered
    firmware = [
      structs.CarParams.CarFw(ecu=ecu, address=addr, subAddress=0 if sub is None else sub, fwVersion=ver, brand="honda")
      for (ecu, addr, sub), ver in CRV_2020_BASELINE.items() if ecu != Ecu.eps
    ]

    # The car still fingerprints, because fuzzy matching never needs the EPS
    exact, matches = match_fw_to_car(firmware, "", log=False)
    self.assertFalse(exact)
    self.assertEqual(matches, {CAR.HONDA_CRV_5G})

    # A PTM car cannot be told from a stock one here, so neither steers
    cp = _params(CAR.HONDA_CRV_5G, firmware)
    self.assertTrue(cp.dashcamOnly)
    self.assertFalse(bool(cp.flags & HondaFlags.EPS_MODIFIED))
    self.assertFalse(modified_eps(cp))

    # A logging-only EPS response is not a firmware read
    self.assertTrue(_params(CAR.HONDA_CRV_5G, firmware + [_eps_fw(b'39990-SERIAL,0000\x00\x00', logging=True)]).dashcamOnly)

    # Unchanged: an EPS that answered, callers that pass no firmware at all (replays, tests), the docs (which pass one
    # placeholder entry), and platforms without a PTM image
    self.assertFalse(_params(CAR.HONDA_CRV_5G, firmware + [_eps_fw(b'39990-TLA-A220\x00\x00')]).dashcamOnly)
    self.assertFalse(_params(CAR.HONDA_CRV_5G, firmware + [_eps_fw(b'39990-TLA,A220\x00\x00')]).dashcamOnly)
    self.assertFalse(_params(CAR.HONDA_CRV_5G, []).dashcamOnly)
    self.assertFalse(get_params_for_docs(CAR.HONDA_CRV_5G).dashcamOnly)
    self.assertFalse(_params(CAR.HONDA_CRV_HYBRID, firmware).dashcamOnly)

  def test_missed_eps_read_is_queried_again_not_reused_from_cache(self):
    complete = [
      structs.CarParams.CarFw(ecu=ecu, address=addr, subAddress=0 if sub is None else sub, fwVersion=ver, brand="honda")
      for (ecu, addr, sub), ver in CRV_2020_BASELINE.items()
    ]
    without_eps = [fw for (ecu, _, _), fw in zip(CRV_2020_BASELINE, complete, strict=True) if ecu != Ecu.eps]
    vin = "2HKRW2H59LH600001"

    def cached_params(firmware, fuzzy, dashcam):
      cp = structs.CarParams()
      cp.brand, cp.carVin, cp.carFw, cp.fuzzyFingerprint, cp.dashcamOnly = "honda", vin, firmware, fuzzy, dashcam
      return cp.as_reader()

    def run(cached):
      # A silent bus: only the cache or the (mocked) firmware query can identify the car
      with mock.patch.object(car_helpers, "get_vin", return_value=(-1, -1, vin)), \
           mock.patch.object(car_helpers, "get_present_ecus", return_value=set()), \
           mock.patch.object(car_helpers, "get_fw_versions_ordered", return_value=complete) as query:
        candidate, _, _, car_fw, _, exact = car_helpers.fingerprint(lambda wait_for_one=False: [[]], lambda msgs: None, lambda obd: None, cached)
      return query.called, candidate, exact, any(fw.ecu == "eps" for fw in car_fw)

    # An exact fingerprint is reused as before: no query
    self.assertEqual(run(cached_params(complete, fuzzy=False, dashcam=False)), (False, CAR.HONDA_CRV_5G, True, True))

    # The missed EPS read (fuzzy, and dashcam by the guard above) is not: the next start queries again and finds the EPS
    self.assertEqual(run(cached_params(without_eps, fuzzy=True, dashcam=True)), (True, CAR.HONDA_CRV_5G, True, True))

    # A fuzzy fingerprint that did not end in dashcam is reused as before
    self.assertEqual(run(cached_params(without_eps, fuzzy=True, dashcam=False)), (False, CAR.HONDA_CRV_5G, False, False))

    # Replays keep their logged CarParams whatever the match was
    with mock.patch.dict(os.environ, {"REPLAY": "1"}):
      self.assertEqual(run(cached_params(without_eps, fuzzy=True, dashcam=True)), (False, CAR.HONDA_CRV_5G, False, False))

  def test_eps_modified_feedforward_banding(self):
    ptm_cp = _params(CAR.HONDA_CRV_5G, [_eps_fw(b'39990-TLA,A220\x00\x00')])
    stock_cp = _params(CAR.HONDA_CRV_5G, [_eps_fw(b'39990-TLA-A220\x00\x00')])

    dummy_ptm = SimpleNamespace(
      CP=ptm_cp,
      get_steer_feedforward_eps_modified=CarInterface.get_steer_feedforward_eps_modified,
      get_steer_feedforward_default=CarInterface.get_steer_feedforward_default,
    )
    dummy_stock = SimpleNamespace(
      CP=stock_cp,
      get_steer_feedforward_eps_modified=CarInterface.get_steer_feedforward_eps_modified,
      get_steer_feedforward_default=CarInterface.get_steer_feedforward_default,
    )

    ff_ptm = CarInterface.get_steer_feedforward_function(dummy_ptm)
    ff_stock = CarInterface.get_steer_feedforward_function(dummy_stock)

    for v_ego in (5.0, 11.0, 12.0, 25.0):
      expected_kf = float(np.interp(v_ego, MODIFIED_EPS_KF_SPEED_BP, MODIFIED_EPS_KF_V))
      self.assertAlmostEqual(ptm_cp.lateralTuning.pid.kf * ff_ptm(10.0, v_ego), expected_kf * 10.0 * (v_ego ** 2), places=7)
      self.assertAlmostEqual(ff_stock(10.0, v_ego), 10.0 * (v_ego ** 2), places=7)

  def test_modified_eps_press_detector_and_steering_stage(self):
    cp = _params(CAR.HONDA_CRV_5G, [_eps_fw(b'39990-TLA,A220\x00\x00')])
    self.assertEqual(DEFAULT_SETTINGS.override_threshold, 1700)
    self.assertEqual(UNATTACHED_SETTINGS.override_threshold, 1700)
    self.assertEqual(steering_pressed_threshold(cp, DEFAULT_SETTINGS.override_threshold), 1700)
    self.assertEqual(lane_change_nudge_torque(cp), 1200)

    # SteeringPressedHysteresis: triggers at |torque| > 1700, holds until |torque| < 1020 (0.6x) for 0.1 s (10 frames)
    hyst = SteeringPressedHysteresis()
    self.assertFalse(hyst.update(1500.0, 1700.0))
    self.assertFalse(hyst.update(1700.0, 1700.0))
    self.assertTrue(hyst.update(1800.0, 1700.0))

    # Dropping below 1700 into [1020, 1700] stays latched indefinitely (prevents post-cut override flicker)
    for _ in range(25):
      self.assertTrue(hyst.update(1300.0, 1700.0))
    self.assertEqual(hyst.below_s, 0.0)

    # Dropping below 1020 starts the 0.1 s release timer; bouncing back >= 1020 mid-hold resets it
    for _ in range(5):
      self.assertTrue(hyst.update(800.0, 1700.0))
    self.assertTrue(hyst.update(1050.0, 1700.0))
    self.assertEqual(hyst.below_s, 0.0)

    for step in range(9):
      self.assertTrue(hyst.update(800.0, 1700.0), f"premature release at step {step}")
    self.assertFalse(hyst.update(800.0, 1700.0))

    # Negative-sign driver press also triggers on frame 1
    self.assertTrue(hyst.update(-1800.0, 1700.0))

    # get_eps_modified_steering_pressed passes through CarState's hysteresis decision immediately regardless of sign
    self.assertEqual(get_eps_modified_steering_pressed(True, 2200.0, 0.5, 0.0, False), (0.0, True))
    self.assertEqual(get_eps_modified_steering_pressed(True, -2200.0, 0.5, 0.0, False), (0.0, True))
    self.assertEqual(get_eps_modified_steering_pressed(False, 500.0, 0.5, 0.0, True), (0.0, False))

    # Unattached settings (Mode A: stock MVL LatControlPID) uses fade_up_s=0.0 (no integrator freeze)
    self.assertEqual(current_settings(None), UNATTACHED_SETTINGS)
    self.assertEqual(current_settings(None).fade_up_s, 0.0)
    self.assertEqual(DEFAULT_SETTINGS.fade_up_s, 0.5)

    stage = ModifiedEpsSteering()

    def _step(torque, v_mps, raw_pressed=False, driver_torque=0.0, lat_active=True, settings=UNATTACHED_SETTINGS):
      cc = SimpleNamespace(latActive=lat_active, actuators=SimpleNamespace(torque=torque))
      cs = SimpleNamespace(out=SimpleNamespace(vEgo=v_mps, steeringPressed=raw_pressed, steeringTorque=driver_torque))
      return stage.update(cc, cs, settings)

    # Below 1 mph -> 0 torque and LKAS inactive
    tq, active, _ = _step(0.8, 0.2)
    self.assertEqual(tq, 0.0)
    self.assertFalse(active)

    # Above 1 mph -> full command immediately (STEER_DELTA bypassed, fade_up_s=0.0)
    tq, active, _ = _step(0.8, 5.0)
    self.assertAlmostEqual(tq, 0.8)
    self.assertTrue(active)

    # Immediate cut (fade_down_s=0.0); release w/ unattached settings -> immediate full recovery
    tq, active, pressed = _step(0.8, 5.0, raw_pressed=True, driver_torque=-2500.0)
    self.assertEqual(tq, 0.0)
    self.assertFalse(active)
    self.assertTrue(pressed)
    tq, active, pressed = _step(0.8, 5.0, raw_pressed=False, driver_torque=0.0)
    self.assertAlmostEqual(tq, 0.8)
    self.assertTrue(active)
    self.assertFalse(pressed)

    # Attached settings (Mode B: LatControlHondaEps w/ fade_up_s=0.5) -> smooth 0.5 s ramp after override
    _step(0.8, 5.0, raw_pressed=True, driver_torque=-2500.0, settings=DEFAULT_SETTINGS)
    tq, active, pressed = _step(1.0, 5.0, raw_pressed=False, driver_torque=0.0, settings=DEFAULT_SETTINGS)
    self.assertAlmostEqual(tq, DT_CTRL / 0.5)
    self.assertTrue(active)
    self.assertFalse(pressed)

    # Soft-cut (fade_down_s=0.05 -> 5 frames): keeps LKAS request active while easing out, then drops request at 0
    soft_cut = ModifiedEpsSettings(fade_down_s=0.05, fade_up_s=0.0)
    _step(0.8, 5.0, raw_pressed=False, settings=soft_cut)
    for step in range(4):
      tq, active, pressed = _step(0.8, 5.0, raw_pressed=True, driver_torque=2500.0, settings=soft_cut)
      self.assertGreater(tq, 0.0, f"zero torque too early at step {step}")
      self.assertTrue(active, f"dropped request before ramp finished at step {step}")
      self.assertTrue(pressed)
    tq, active, pressed = _step(0.8, 5.0, raw_pressed=True, driver_torque=2500.0, settings=soft_cut)
    self.assertAlmostEqual(tq, 0.0)
    self.assertFalse(active)
    self.assertTrue(pressed)

  def test_crv_tla_a220_vgr_profile_and_round_trip(self):
    self.assertEqual(get_honda_vgr_profile([_eps_fw(b'39990-TLA,A220\x00\x00')]), HONDA_VGR_CRV_TLA_A040)
    self.assertEqual(get_honda_vgr_profile([_eps_fw(b'39990-TLA-A220\x00\x00')]), HONDA_VGR_CRV_TLA_A040)
    self.assertIsNone(get_honda_vgr_profile([_eps_fw(b'39990-TME-T030\x00\x00')]))

    inv = get_honda_vgr_inverse(HondaFlags.VGR_CRV_TLA_A040)
    self.assertIsNotNone(inv)
    self.assertEqual(vgr_linear_to_physical(0.0, inv), 0.0)
    for deg in (-360.0, -120.0, -30.0, -5.0, 5.0, 30.0, 120.0, 360.0):
      phys = vgr_linear_to_physical(deg, inv)
      self.assertLessEqual(abs(phys), abs(deg) + 1e-9)
      self.assertAlmostEqual(vgr_physical_to_linear(phys, inv), deg, places=5)

  def test_crv_5g_yaw_rate_calibration_and_standstill_learning(self):
    cal = get_yaw_rate_calibration(CAR.HONDA_CRV_5G)
    assert cal is not None
    self.assertIsNone(get_yaw_rate_calibration(CAR.HONDA_ACCORD))

    # Seed zero = 509.5 counts -> DBC signal at 509.5 counts is -0.625 deg/s -> calibrated 0.0
    self.assertAlmostEqual(cal.update(-0.625, standstill=False), 0.0)

    # Clockwise (+10 counts above zero) includes +0.49 deg/s right_loss; left (-10 counts) does not
    self.assertAlmostEqual(cal.update((519.5 - DBC_ZERO) * DBC_SCALE, standstill=False), 10.0 * 0.245 + 0.49)
    self.assertAlmostEqual(cal.update((499.5 - DBC_ZERO) * DBC_SCALE, standstill=False), -10.0 * 0.245)

    # Standstill learning shifts zero to 511.0 counts after SETTLE_FRAMES + LEARN_FRAMES
    dbc_at_511 = (511.0 - DBC_ZERO) * DBC_SCALE
    for _ in range(SETTLE_FRAMES + LEARN_FRAMES):
      cal.update(dbc_at_511, standstill=True)
    self.assertAlmostEqual(cal.zero, 511.0)
    self.assertAlmostEqual(cal.update(dbc_at_511, standstill=False), 0.0)

  def test_end_to_end_car_interface_can_state_and_steering_control(self):
    from opendbc.can import CANPacker, CANParser

    ptm_cp = _params(CAR.HONDA_CRV_5G, [_eps_fw(b'39990-TLA,A220\x00\x00')])
    stock_cp = _params(CAR.HONDA_CRV_5G, [_eps_fw(b'39990-TLA-A220\x00\x00')])

    ci_ptm = CarInterface(ptm_cp)
    ci_stock = CarInterface(stock_cp)

    # First empty update registers lazy CANParser subscriptions
    ci_ptm.update([])
    ci_stock.update([])

    pt_bus = CanBus(ptm_cp).pt
    packer = CANPacker('honda_civic_hatchback_ex_2017_can_generated')
    lkas_parser = CANParser('honda_civic_hatchback_ex_2017_can_generated', [('STEERING_CONTROL', 100)], CanBus(ptm_cp).lkas)

    # Pack 10 mph (~16.1 kph) moving frames + 1500 driver torque (between stock 1200 and PTM 1700) + KINEMATICS yaw rate
    can_msgs = [
      packer.make_can_msg('ENGINE_DATA', pt_bus, {'XMISSION_SPEED': 16.1}),
      packer.make_can_msg('WHEEL_SPEEDS', pt_bus, {
        'WHEEL_SPEED_FL': 16.1, 'WHEEL_SPEED_FR': 16.1, 'WHEEL_SPEED_RL': 16.1, 'WHEEL_SPEED_RR': 16.1,
      }),
      packer.make_can_msg('STEER_STATUS', pt_bus, {'STEER_TORQUE_SENSOR': 1500, 'STEER_CONTROL_ACTIVE': 1}),
      packer.make_can_msg('KINEMATICS', pt_bus, {'YAW_RATE': (520 - DBC_ZERO) * DBC_SCALE}),
    ]

    cs_ptm = ci_ptm.update([(0, can_msgs)])
    cs_stock = ci_stock.update([(0, can_msgs)])

    # 1500 torque: not pressed on PTM (1700 threshold), pressed on stock (1200 threshold)
    self.assertFalse(cs_ptm.steeringPressed)
    self.assertTrue(cs_stock.steeringPressed)

    # Calibrated KINEMATICS yawRate populated (left-positive rad/s; 520 - 509.5 = 10.5 counts) on PTM, 0.0 on stock
    self.assertAlmostEqual(cs_ptm.yawRate, -np.deg2rad(10.5 * 0.245 + 0.49), places=6)
    self.assertEqual(cs_stock.yawRate, 0.0)

    # Full +1.0 torque command on frame 1 -> PTM sends full -4096 immediately; stock rate-limits to 0.03 (-122)
    cc = structs.CarControl()
    cc.enabled = True
    cc.latActive = True
    cc.actuators.torque = 1.0
    act_out, sends = ci_ptm.apply(cc.as_reader(), 0)
    act_stock, _ = ci_stock.apply(cc.as_reader(), 0)
    self.assertAlmostEqual(act_out.torque, 1.0)
    self.assertEqual(act_out.torqueOutputCan, -4096)
    self.assertAlmostEqual(act_stock.torque, 0.03)
    self.assertLess(abs(act_stock.torqueOutputCan), 200)

    steer_frames = [m for m in sends if m[0] == 0xE4]
    self.assertEqual(len(steer_frames), 1)
    lkas_parser.update([(0, steer_frames)])
    self.assertEqual(lkas_parser.vl['STEERING_CONTROL']['STEER_TORQUE'], -4096)
    self.assertEqual(lkas_parser.vl['STEERING_CONTROL']['STEER_TORQUE_REQUEST'], 1)

    # End-to-end driver override hysteresis: 1800 triggers press & cuts torque; 1300 stays latched; <1020 for 10 frames releases
    def _send_torque_sensor(sensor_tq):
      msgs = [
        packer.make_can_msg('ENGINE_DATA', pt_bus, {'XMISSION_SPEED': 16.1}),
        packer.make_can_msg('WHEEL_SPEEDS', pt_bus, {
          'WHEEL_SPEED_FL': 16.1, 'WHEEL_SPEED_FR': 16.1, 'WHEEL_SPEED_RL': 16.1, 'WHEEL_SPEED_RR': 16.1,
        }),
        packer.make_can_msg('STEER_STATUS', pt_bus, {'STEER_TORQUE_SENSOR': sensor_tq, 'STEER_CONTROL_ACTIVE': 1}),
        packer.make_can_msg('KINEMATICS', pt_bus, {'YAW_RATE': (520 - DBC_ZERO) * DBC_SCALE}),
      ]
      return ci_ptm.update([(0, msgs)])

    self.assertTrue(_send_torque_sensor(1800).steeringPressed)
    act_cut, sends_cut = ci_ptm.apply(cc.as_reader(), 0)
    self.assertEqual(act_cut.torque, 0.0)
    lkas_parser.update([(0, [m for m in sends_cut if m[0] == 0xE4])])
    self.assertEqual(lkas_parser.vl['STEERING_CONTROL']['STEER_TORQUE'], 0)
    self.assertEqual(lkas_parser.vl['STEERING_CONTROL']['STEER_TORQUE_REQUEST'], 0)

    # Dropping to 1300 after torque cut stays pressed (hysteresis >= 1020)
    self.assertTrue(_send_torque_sensor(1300).steeringPressed)

    # Dropping to 500 (< 1020) stays pressed for 9 frames, releases on frame 10
    for _ in range(9):
      self.assertTrue(_send_torque_sensor(500).steeringPressed)
    self.assertFalse(_send_torque_sensor(500).steeringPressed)
    act_resume, _ = ci_ptm.apply(cc.as_reader(), 0)
    self.assertEqual(act_resume.torqueOutputCan, -4096)


if __name__ == "__main__":
  unittest.main()
