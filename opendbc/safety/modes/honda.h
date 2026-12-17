#ifndef SAFETY_MODES_HONDA_H
#define SAFETY_MODES_HONDA_H

#include "opendbc/safety/declarations.h"

// All common address checks except SCM_BUTTONS which isn't on one Nidec safety configuration
#define HONDA_COMMON_NO_SCM_FEEDBACK_RX_CHECKS(pt_bus)                                                                                      \
  {.msg = {{0x1A6, (pt_bus), 8, 25U, .max_counter = 3U, .ignore_quality_flag = true},                  /* SCM_BUTTONS */       \
           {0x296, (pt_bus), 4, 25U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }}},                                 \
  {.msg = {{0x158, (pt_bus), 8, 100U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* ENGINE_DATA */      \
  {.msg = {{0x17C, (pt_bus), 8, 100U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* POWERTRAIN_DATA */  \

#define HONDA_COMMON_RX_CHECKS(pt_bus)                                                                                                  \
  HONDA_COMMON_NO_SCM_FEEDBACK_RX_CHECKS(pt_bus)                                                                                        \
  {.msg = {{0x326, (pt_bus), 8, 10U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* SCM_FEEDBACK */  \

// For radarless cars without ENGINE_DATA (e.g. Integra), use ABS_SENSOR instead of ENGINE_DATA.
#define HONDA_NO_ENGINE_DATA_NO_SCM_FEEDBACK_RX_CHECKS(pt_bus)                                                                            \
  {.msg = {{0x1A6, (pt_bus), 8, 25U, .max_counter = 3U, .ignore_quality_flag = true},                  /* SCM_BUTTONS */       \
           {0x296, (pt_bus), 4, 25U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }}},                                 \
  {.msg = {{0x20E, (pt_bus), 8, 50U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* ABS_SENSOR */        \
  {.msg = {{0x17C, (pt_bus), 8, 100U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* POWERTRAIN_DATA */  \

#define HONDA_NO_ENGINE_DATA_RX_CHECKS(pt_bus)                                                                                          \
  HONDA_NO_ENGINE_DATA_NO_SCM_FEEDBACK_RX_CHECKS(pt_bus)                                                                                \
  {.msg = {{0x326, (pt_bus), 8, 10U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* SCM_FEEDBACK */  \

// Alternate brake message is used on some Honda Bosch, and Honda Bosch radarless (where PT bus is 0)
#define HONDA_ALT_BRAKE_ADDR_CHECK(pt_bus)                                                                                              \
  {.msg = {{0x1BE, (pt_bus), 3, 50U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* BRAKE_MODULE */  \

// Modified-EPS protocol v3 angle mode measured-angle sources
#define HONDA_ANGLE_LINEAR_ADDR_CHECK(pt_bus)                                                                                           \
  {.msg = {{0x6A2, (pt_bus), 8, 100U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* EPS_LINEAR_ANGLE */  \

#define HONDA_ANGLE_TVA_ADDR_CHECK(pt_bus)                                                                                              \
  {.msg = {{0x14A, (pt_bus), 8, 100U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* STEERING_SENSORS */  \

#define HONDA_ANGLE_CARRY_ADDR_CHECKS(pt_bus)                                                                                           \
  {.msg = {{0x156, (pt_bus), 6, 100U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* STEERING_SENSORS */  \
  {.msg = {{0x18F, (pt_bus), 7, 100U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* STEER_STATUS */      \

#define HONDA_PARAM_ANGLE 4096U
#define HONDA_PARAM_ANGLE_PROFILE_SHIFT 13U
#define HONDA_PARAM_ANGLE_PROFILE_MASK 0xE000U  // bits 15:13: profile bits 2:0
#define HONDA_PARAM_ANGLE_PROFILE_HI 256U       // bit 8: profile bit 3, only with HONDA_PARAM_ANGLE
#define HONDA_ANGLE_PROFILE_TVA 8U              // 2018-22 Accord: EPS behind gateway, measured angle inverted from 0x14A
#define HONDA_ANGLE_PROFILE_CARRY 10U           // RDX TJB carry build: low byte in 0x18F, high bits from 0x156
#define HONDA_ANGLE_MEAS_TIMEOUT_US 50000U
#define HONDA_ANGLE_MAX_LINEAR 5784             // 0.1 deg: 578.4 deg rack-linear cap
#define HONDA_ANGLE_CARRY_S156_AGE_US 20000U
#define HONDA_ANGLE_CARRY_JUMP_MAX 128

#define HONDA_BTN_MAIN 1U
#define HONDA_BTN_CANCEL 2U
#define HONDA_BTN_SET 3U
#define HONDA_BTN_RESUME 4U

static unsigned int honda_get_pt_bus(void) {
  return ((safety_setup.honda_hw == HONDA_BOSCH) && !safety_setup.honda_bosch_radarless && !safety_setup.honda_bosch_canfd) ? 1U : 0U;
}

static uint32_t honda_get_checksum(const CANPacket_t *msg) {
  uint32_t checksum_byte = GET_LEN(msg) - 1U;
  return (uint32_t)msg->data[checksum_byte] & 0xFU;
}

static uint32_t honda_compute_checksum(const CANPacket_t *msg) {
  int len = (int)GET_LEN(msg);
  uint8_t checksum = 0U;
  unsigned int addr = msg->addr;
  while (addr > 0U) {
    checksum += (uint8_t)(addr & 0xFU); addr >>= 4;
  }
  for (int j = 0; j < len; j++) {
    uint8_t byte = msg->data[j];
    checksum += (uint8_t)(byte & 0xFU) + (byte >> 4U);
    if (j == (len - 1)) {
      checksum -= (byte & 0xFU);  // remove checksum in message
    }
  }
  return (uint8_t)((8U - checksum) & 0xFU);
}

static uint8_t honda_get_counter(const CANPacket_t *msg) {
  uint32_t counter_byte = GET_LEN(msg) - 1U;
  return (msg->data[counter_byte] >> 4U) & 0x3U;
}

// Angle-mode EPS (safety param HONDA_PARAM_ANGLE with a 4-bit angle profile), protocol v3 (car/honda/meps/protocol.py,
// builds 0x15 and 0x16). The modified EPS firmware reads 0xE4 bytes 0-1 as a steering-wheel angle target in its
// rack-linear angle (0.1 deg, 0x14A sign) when byte 2 = 0x4C DRIVE (bits 3:2 = 3, request 0, bit 6 set; byte 3 zero).
// YIELD (0x0C) is blocked because the EPS owns the override law; STANDBY (0x0D with target 0) is allowed when not
// steering. Profile 0 or > HONDA_ANGLE_VM_PROFILES never steers.
static const AngleSteeringParams HONDA_ANGLE_VM_PARAMS[] = {
  // measured on-center SR and understeer per platform (opendbc car/honda/meps/angle_profiles.py)
  {.slip_factor = -0.000782f, .steer_ratio = 16.28f, .wheelbase = 2.66f},   // 1: HONDA_CRV_5G; HONDA_INSIGHT
  {.slip_factor = -0.000448f, .steer_ratio = 14.99f, .wheelbase = 2.70f},   // 2: HONDA_CIVIC (Nidec)
  {.slip_factor = -0.000638f, .steer_ratio = 16.0f, .wheelbase = 2.70f},    // 3: HONDA_CIVIC_BOSCH
  {.slip_factor = -0.00035f, .steer_ratio = 17.81f, .wheelbase = 3.00f},    // 4: HONDA_ODYSSEY
  {.slip_factor = -0.00075f, .steer_ratio = 18.01f, .wheelbase = 3.18f},    // 5: HONDA_RIDGELINE
  {.slip_factor = -0.001329f, .steer_ratio = 17.47f, .wheelbase = 2.82f},   // 6: HONDA_PILOT
  {.slip_factor = -0.000973f, .steer_ratio = 17.0f, .wheelbase = 2.53f},    // 7: HONDA_FIT
  {.slip_factor = -0.0008f, .steer_ratio = 16.40f, .wheelbase = 2.83f},     // 8: HONDA_ACCORD (TVA build 0x15)
  {.slip_factor = -0.0006125f, .steer_ratio = 15.435f, .wheelbase = 2.78f}, // 9: HONDA_ACCORD_9G (T2F EPS)
  {.slip_factor = -0.00077f, .steer_ratio = 16.79f, .wheelbase = 2.75f},    // 10: ACURA_RDX_3G (TJB carry build)
  {.slip_factor = -0.00049f, .steer_ratio = 17.38f, .wheelbase = 2.75f},    // 11: HONDA_CLARITY
};

static uint16_t honda_angle_profile_of(uint16_t param) {
  uint16_t profile = (param & HONDA_PARAM_ANGLE_PROFILE_MASK) >> HONDA_PARAM_ANGLE_PROFILE_SHIFT;
  if (GET_FLAG(param, HONDA_PARAM_ANGLE_PROFILE_HI)) {
    profile |= 8U;
  }
  return profile;
}

static void honda_angle_reset(bool enabled, uint16_t param) {
  safety_setup.honda_angle_mode = enabled;
  safety_setup.honda_angle_profile = enabled ? honda_angle_profile_of(param) : 0U;
  safety.honda_angle_last = 0;
  safety.honda_angle_from_wheel = true;
  safety.honda_angle_meas_seen = false;
  safety.honda_angle_meas_ts = 0U;
  safety.honda_angle_carry_s156_seen = false;
  safety.honda_angle_carry_s156 = 0;
  safety.honda_angle_carry_s156_ts = 0U;
  safety.honda_angle_carry_prev_ok = false;
  safety.honda_angle_carry_prev = 0;
  safety.honda_angle_eps_latch = false;
}

static bool honda_angle_vm_valid(void) {
  int num_profiles = SAFETY_ARRAY_LEN(HONDA_ANGLE_VM_PARAMS);
  return (safety_setup.honda_angle_profile >= 1U) && ((int)safety_setup.honda_angle_profile <= num_profiles);
}

// x >= xs[0]: the jump table starts at 0 m/s and speed is clamped to at least 1 m/s
static float honda_angle_interp(const float *xs, const float *ys, int n, float x) {
  float ret = ys[n - 1];
  for (int i = 0; i < (n - 1); i++) {
    if (x < xs[i + 1]) {
      ret = ys[i] + ((ys[i + 1] - ys[i]) * (x - xs[i]) / (xs[i + 1] - xs[i]));
      break;
    }
  }
  return ret;
}

// 3.6 m/s^2 angle, 0.1 deg (speed m/s, >= 1); 0 without a valid row
static float honda_angle_accel_limit_vm(float speed) {
  float lim = 0.0f;
  if (honda_angle_vm_valid()) {
    const AngleSteeringParams params = HONDA_ANGLE_VM_PARAMS[safety_setup.honda_angle_profile - 1U];
    const float max_accel = ISO_LATERAL_ACCEL + (EARTH_G * AVERAGE_ROAD_ROLL);  // ~3.6 m/s^2
    const float curvature_factor = get_curvature_factor(speed, params);
    lim = get_angle_from_curvature(max_accel / (speed * speed), curvature_factor, params) * 10.0f;
  }
  return safety_min_float(lim, (float)HONDA_ANGLE_MAX_LINEAR);
}

// Floor division (b > 0) of signed ints: matches firmware arithmetic right shifts without shifting signed values
static int honda_tva_fdiv(int a, int b) {
  int q = a / b;
  if (((a % b) != 0) && (a < 0)) {
    q -= 1;
  }
  return q;
}

// TVA A160 0x14A STEER_ANGLE for motor counts d from EEPROM neutral (matches opendbc car/honda/meps/tva_angle.py)
static int honda_tva_wire_of(int d) {
  static const int X[8] = {0, 784, 1162, 1503, 1858, 2284, 4340, 11513};
  static const int Y[8] = {0, 43, 59, 69, 73, 72, 45, -52};
  const int ad = (d < 0) ? -d : d;
  const int x = (ad * 45) / 512;  // ad >= 0: firmware >> 9
  int y = Y[7];
  if (x < X[7]) {
    int i = 1;
    while ((i < 7) && (x > X[i])) {
      i++;
    }
    y = (((Y[i] - Y[i - 1]) * (x - X[i - 1])) / (X[i] - X[i - 1])) + Y[i - 1];
  }
  if (d < 0) {
    y = -y;
  }
  const int lin = honda_tva_fdiv(honda_tva_fdiv(honda_tva_fdiv(d, 8) * 1159, 256) * 900, 16384);
  return y + lin;
}

// 0x6A2 LINEAR_ANGLE for motor counts d
static int honda_tva_theta_of(int d) {
  return honda_tva_fdiv(d * 571, 16384);
}

// Binary search over motor counts: first d with wire_of(d) >= wire, or (upper) last d with wire_of(d) <= wire
static int honda_tva_search(int wire, bool upper) {
  const int HONDA_TVA_D_MAX = 160000;
  int lo = -HONDA_TVA_D_MAX;
  int hi = HONDA_TVA_D_MAX;
  while (lo < hi) {
    if (upper) {
      const int mid = honda_tva_fdiv(lo + hi + 1, 2);
      if (honda_tva_wire_of(mid) <= wire) {
        lo = mid;
      } else {
        hi = mid - 1;
      }
    } else {
      const int mid = honda_tva_fdiv(lo + hi, 2);
      if (honda_tva_wire_of(mid) >= wire) {
        hi = mid;
      } else {
        lo = mid + 1;
      }
    }
  }
  return lo;
}

// 0x14A STEER_ANGLE -> 0x6A2-equivalent linear angle (majority over matching motor counts; tie -> smaller magnitude)
static int honda_tva_linear_of(int wire) {
  const int d_lo = honda_tva_search(wire, false);
  const int d_hi = safety_max_int(honda_tva_search(wire, true), d_lo);
  int best_t = 0;
  int best_n = -1;
  const int t_lo = honda_tva_theta_of(d_lo);
  const int t_hi = honda_tva_theta_of(d_hi);
  for (int t = t_lo; t <= t_hi; t++) {
    const int s = safety_max_int(d_lo, -honda_tva_fdiv(-(t * 16384), 571));
    const int e = safety_min_int(d_hi, -honda_tva_fdiv(-((t + 1) * 16384), 571) - 1);
    const int n = e - s + 1;
    const int at = (t < 0) ? -t : t;
    const int ab = (best_t < 0) ? -best_t : best_t;
    if ((n > best_n) || ((n == best_n) && (at < ab))) {
      best_t = t;
      best_n = n;
    }
  }
  return best_t;
}

// A rack-linear sample (0x6A2, inverted 0x14A, or 0x18F carry): the first sample fills the whole window
static void honda_angle_linear_sample_value(int lin) {
  if (!safety.honda_angle_meas_seen) {
    for (int i = 0; i < MAX_SAMPLE_VALS; i++) {
      update_sample(&safety.angle_meas, lin);
    }
  } else {
    update_sample(&safety.angle_meas, lin);
  }
  safety.honda_angle_meas_seen = true;
  safety.honda_angle_meas_ts = safety_ts;
}

static void honda_angle_tva_sample(const CANPacket_t *msg) {
  const int wire = to_signed(GET_BYTES_BE(msg, 0, 2), 16);
  if (((msg->data[4] & 7U) == 7U) && (wire != 0x7FFF)) {
    honda_angle_linear_sample_value(honda_tva_linear_of(wire));
  }
}

static void honda_angle_linear_sample(const CANPacket_t *msg) {
  honda_angle_linear_sample_value(to_signed(GET_BYTES_BE(msg, 0, 2), 16));
}

// RDX rack ratio map: |0x156| raw (0.1 deg) -> |linear| raw (0.1 deg), odd-symmetric (matches meps/carry_18f.py)
static int honda_angle_carry_g(int raw156) {
  static const int BP[42] = {0, 100, 200, 300, 400, 500, 600, 700, 800, 900, 1000, 1100, 1200, 1300, 1400, 1500, 1600, 1700, 1800,
                             1900, 2000, 2100, 2200, 2300, 2400, 2500, 2600, 2700, 2800, 2900, 3000, 3100, 3200, 3300, 3400, 3500,
                             3600, 3700, 3800, 3900, 4080, 4100};
  static const int LIN[42] = {0, 99, 196, 293, 392, 493, 596, 704, 816, 933, 1052, 1173, 1294, 1415, 1534, 1651, 1767, 1881, 1995,
                              2109, 2223, 2339, 2456, 2574, 2693, 2814, 2936, 3059, 3181, 3302, 3423, 3543, 3661, 3778, 3894, 4008,
                              4123, 4238, 4353, 4470, 4687, 4712};
  const int a = (raw156 < 0) ? -raw156 : raw156;
  int i = 1;
  while ((i < 41) && (a > BP[i])) {
    i++;
  }
  const int g = LIN[i - 1] + (((LIN[i] - LIN[i - 1]) * (a - BP[i - 1])) / (BP[i] - BP[i - 1]));
  return (raw156 < 0) ? -g : g;
}

// The theta with low byte p nearest to G(0x156)
static int honda_angle_carry_resolve(int p, int raw156) {
  const int g = honda_angle_carry_g(raw156);
  const int g_lo = ((g % 256) + 256) % 256;  // two's-complement low byte of g, in 0..255
  return g + (((p - g_lo) + 384) % 256) - 128;
}

// Carry profile: one 0x18F (RX check: checksum, counter, and rate already verified)
static void honda_angle_carry_sample(const CANPacket_t *msg) {
  const bool marker = GET_BIT(msg, 55U);
  const bool s156_fresh = safety.honda_angle_carry_s156_seen &&
                          (safety_get_ts_elapsed(safety_ts, safety.honda_angle_carry_s156_ts) <= HONDA_ANGLE_CARRY_S156_AGE_US);
  if (marker && s156_fresh) {
    const uint32_t p = ((((uint32_t)msg->data[6] >> 6U) & 1U) << 7U) | (((uint32_t)msg->data[5] >> 4U) << 3U) |
                       ((uint32_t)msg->data[4] & 7U);  // P7 byte6 b6, P6..3 byte5 b7..4, P2..0 byte4 b2..0
    const int theta = honda_angle_carry_resolve((int)p, safety.honda_angle_carry_s156);
    const int jump = theta - safety.honda_angle_carry_prev;
    if (safety.honda_angle_carry_prev_ok && ((jump > HONDA_ANGLE_CARRY_JUMP_MAX) || (jump < -HONDA_ANGLE_CARRY_JUMP_MAX))) {
      safety.honda_angle_carry_prev_ok = false;  // resolution slip: drop sample, re-resolve from 0x156 next frame
    } else {
      safety.honda_angle_carry_prev = theta;
      safety.honda_angle_carry_prev_ok = true;
      honda_angle_linear_sample_value(theta);
    }
  } else {
    safety.honda_angle_carry_prev_ok = false;
  }
}

// 0x18F STEER_STATUS on powertrain bus -> EPS hard-press latch (status == 4, NO_TORQUE_ALERT_2).
// 0x18F is an RX check on the carry profile and arrives via optional_rx on all other angle profiles;
// the checksum is verified here for both.
static void honda_angle_eps_status(const CANPacket_t *msg) {
  if ((msg->addr == 0x18FU) && ((GET_LEN(msg) == 7U) || (GET_LEN(msg) == 6U)) &&
      (honda_compute_checksum(msg) == honda_get_checksum(msg))) {
    const uint8_t status = (GET_LEN(msg) == 7U) ? ((msg->data[4] >> 4U) & 0xFU) : (msg->data[4] & 0xFU);
    safety.honda_angle_eps_latch = (status == 4U);
  }
}

static void honda_angle_rx(const CANPacket_t *msg, unsigned int pt_bus) {
  if (safety_setup.honda_angle_mode && (msg->bus == pt_bus)) {
    if (msg->addr == 0x158U) {
      UPDATE_VEHICLE_SPEED((float)GET_BYTES_BE(msg, 0, 2) * 0.01f * KPH_TO_MS);  // XMISSION_SPEED, 0.01 kph
    } else if (msg->addr == 0x156U) {
      safety.honda_angle_carry_s156 = to_signed(GET_BYTES_BE(msg, 0, 2), 16);
      safety.honda_angle_carry_s156_ts = safety_ts;
      safety.honda_angle_carry_s156_seen = true;
    } else if (msg->addr == 0x18FU) {
      honda_angle_eps_status(msg);
      honda_angle_carry_sample(msg);
    } else if (msg->addr == 0x6A2U) {
      honda_angle_linear_sample(msg);
    } else if (msg->addr == 0x14AU) {
      honda_angle_tva_sample(msg);
    } else {
      // not an angle-mode message
    }
  }
}

// Every angle source is an RX check; optional_rx only observes 0x18F STEER_STATUS (hard-press latch)
// on angle cars where 0x18F is not an RX check, and never feeds a measured angle.
static void honda_angle_optional_rx(const CANPacket_t *msg) {
  if (safety_setup.honda_angle_mode && (msg->bus == honda_get_pt_bus())) {
    honda_angle_eps_status(msg);
  }
}

static bool honda_angle_tx_violation(const CANPacket_t *msg) {
  static const AngleSteeringLimits RT_LIMITS = {
    .frequency = 100U,
  };
  static const float V[9] = {0.0f, 5.0f, 8.0f, 10.0f, 12.0f, 15.0f, 20.0f, 25.0f, 30.0f};
  static const float JUMP[9] = {40.0f, 40.0f, 31.0f, 25.0f, 19.0f, 10.0f, 10.0f, 10.0f, 10.0f};  // EPS jump threshold, 0.1 deg/frame
  const int target = to_signed(GET_BYTES_BE(msg, 0, 2), 16);
  const bool request = GET_BIT(msg, 23U);
  const bool payload = GET_BIT(msg, 21U);
  // byte 2 = 0x4C is DRIVE, the only steering frame (builds 0x15/0x16 never yield: the EPS owns the override law,
  // so YIELD 0x0C is blocked); 0x0D with a zero target is STANDBY; any other byte 2 with bits 3:2 = 3 is blocked
  const uint8_t b2 = msg->data[2];
  const bool marker = (b2 & 0x0CU) == 0x0CU;
  const bool steering = (b2 == 0x4CU);
  const bool standby = (b2 == 0x0DU) && (target == 0);
  bool violation = (msg->data[3] != 0U);

  if (!safety.controls_allowed || !steering) {
    violation = violation || (target != 0) || request || payload || (marker && !standby);
    // not steering: restart the real-time rate window
    safety.rt_angle_msgs = 0U;
    safety.ts_angle_check_last = safety_ts;
  } else {
    // fudge speed down 1 m/s: both limits only widen as speed falls
    const float speed = safety_max_float(vehicle_speed_ms(safety.vehicle_speed.min) - 1.0f, 1.0f);
    const bool meas_fresh = safety.honda_angle_meas_seen &&
      (safety_get_ts_elapsed(safety_ts, safety.honda_angle_meas_ts) <= HONDA_ANGLE_MEAS_TIMEOUT_US);
    const float lim = honda_angle_accel_limit_vm(speed);
    const int angle_max = HONDA_ANGLE_MAX_LINEAR;
    // jerk limit: with lateral jerk = lateral accel = 3.6, angle rate is accel angle per second (100 Hz frames)
    const float step = safety_min_float(lim / 100.0f, honda_angle_interp(V, JUMP, 9, speed));
    const int step_can = (int)(step + 1.0f);
    const int lim_can = (int)(lim + 1.0f);
    // from wheel: within one step of the last 6 measured samples; otherwise of the last target
    const int hi = safety.honda_angle_from_wheel ? safety_clamp_int(safety.angle_meas.max, -angle_max, angle_max) : safety.honda_angle_last;
    const int lo = safety.honda_angle_from_wheel ? safety_clamp_int(safety.angle_meas.min, -angle_max, angle_max) : safety.honda_angle_last;
    const bool rt_violation = rt_angle_rate_limit_check(RT_LIMITS);  // always evaluated: counts the frame
    const bool meas_violation = !meas_fresh;
    const bool latch_violation = safety.honda_angle_eps_latch;
    const bool profile_violation = !honda_angle_vm_valid();
    const bool step_violation = safety_max_limit_check(target, hi + step_can, lo - step_can);
    const bool accel_violation = safety_max_limit_check(target, lim_can, -lim_can);
    violation = violation || meas_violation || latch_violation || profile_violation || step_violation || accel_violation || rt_violation;
  }
  safety.honda_angle_last = target;
  // not steering or a violation: the next target must be within one step of the wheel
  safety.honda_angle_from_wheel = violation || !safety.controls_allowed || !steering;
  return violation;
}

static void honda_rx_hook(const CANPacket_t *msg) {
  const bool pcm_cruise = ((safety_setup.honda_hw == HONDA_BOSCH) && !safety_setup.honda_bosch_long) || (safety_setup.honda_hw == HONDA_NIDEC);
  unsigned int pt_bus = honda_get_pt_bus();

  // sample speed
  if (safety_setup.honda_no_engine_data_msg && (msg->addr == 0x20EU)) {
    const uint8_t abs_counter = honda_get_counter(msg);
    // occasionally the car sends repeated ABS_SENSOR frames; ignore duplicates by counter
    if (abs_counter != safety.honda_abs_prev_counter) {
      safety.vehicle_moving = ((msg->data[0] != safety.honda_abs_prev_fl) || (msg->data[1] != safety.honda_abs_prev_fr) ||
                               (msg->data[2] != safety.honda_abs_prev_rl) || (msg->data[3] != safety.honda_abs_prev_rr));
    }
    safety.honda_abs_prev_fl = msg->data[0];
    safety.honda_abs_prev_fr = msg->data[1];
    safety.honda_abs_prev_rl = msg->data[2];
    safety.honda_abs_prev_rr = msg->data[3];
    safety.honda_abs_prev_counter = abs_counter;
  } else if (msg->addr == 0x158U) {
    safety.vehicle_moving = (msg->data[0] | msg->data[1]) != 0U;
  } else {
    // speed not from this message
  }
  honda_angle_rx(msg, pt_bus);

  // check ACC main state
  // 0x326 for all Bosch and some Nidec, 0x1A6 for some Nidec
  if ((msg->addr == 0x326U) || (msg->addr == 0x1A6U)) {
    safety.acc_main_on = GET_BIT(msg, ((msg->addr == 0x326U) ? 28U : 47U));
    if (!safety.acc_main_on) {
      exit_controls();
    }
  }

  // enter controls when PCM enters cruise state
  if (pcm_cruise && (msg->addr == 0x17CU)) {
    const bool cruise_engaged = GET_BIT(msg, 38U);
    // engage on rising edge
    if (cruise_engaged && !safety.cruise_engaged_prev) {
      enter_controls();
    }

    // Since some Nidec cars can brake down to 0 after the PCM disengages,
    // we don't disengage when the PCM does.
    if (!cruise_engaged && (safety_setup.honda_hw != HONDA_NIDEC)) {
      exit_controls();
    }
    safety.cruise_engaged_prev = cruise_engaged;
  }

  // state machine to enter and exit controls for button enabling
  // 0x1A6 for the ILX, 0x296 for the Civic Touring
  if (msg_matches(msg, 0x1A6U, pt_bus) || msg_matches(msg, 0x296U, pt_bus)) {
    // stock buttons act as the clock for the OP button takeover freshness (see honda_bosch_fwd_hook)
    if (safety.honda_op_buttons_fresh > 0) {
      safety.honda_op_buttons_fresh--;
    }

    uint8_t button = (msg->data[0] & 0xE0U) >> 5;

    // enter controls on the falling edge of set or resume
    bool set = (button != HONDA_BTN_SET) && (safety.cruise_button_prev == HONDA_BTN_SET);
    bool res = (button != HONDA_BTN_RESUME) && (safety.cruise_button_prev == HONDA_BTN_RESUME);
    if (safety.acc_main_on && !pcm_cruise && (set || res)) {
      enter_controls();
    }

    // exit controls once main or cancel are pressed
    if ((button == HONDA_BTN_MAIN) || (button == HONDA_BTN_CANCEL)) {
      exit_controls();
    }
    safety.cruise_button_prev = button;
  }

  // user brake signal on 0x17C reports applied brake from computer brake on accord
  // and crv, which prevents the usual brake safety from working correctly. these
  // cars have a signal on 0x1BE which only detects user's brake being applied so
  // in these cases, this is used instead.
  // most hondas: 0x17C
  // accord, crv: 0x1BE
  if (safety_setup.honda_alt_brake_msg) {
    if (msg->addr == 0x1BEU) {
      safety.brake_pressed = GET_BIT(msg, 4U);
    }
  } else {
    if (msg->addr == 0x17CU) {
      // also if brake switch is 1 for two CAN frames, as brake pressed is delayed
      const bool brake_switch = GET_BIT(msg, 32U);
      safety.brake_pressed = (GET_BIT(msg, 53U)) || (brake_switch && safety.honda_brake_switch_prev);
      safety.honda_brake_switch_prev = brake_switch;
    }
  }

  if (msg->addr == 0x17CU) {
    safety.gas_pressed = msg->data[0] != 0U;
  }

  if (msg_matches(msg, 0x1FAU, 2U)) {
    bool honda_stock_aeb = GET_BIT(msg, 29U);
    uint32_t honda_stock_brake = GET_BYTES_BE(msg, safety_setup.honda_nidec_hybrid ? 6 : 0, 2) >> 6;

    // Forward AEB when stock braking is higher than openpilot braking
    // only stop forwarding when AEB event is over
    safety.honda_fwd_brake = honda_stock_aeb && (safety.honda_fwd_brake || (honda_stock_brake >= safety.honda_brake));
  }
}

static bool honda_tx_hook(const CANPacket_t *msg) {
  const LongitudinalLimits HONDA_BOSCH_LONG_LIMITS = {
    .max_accel = 200,   // accel is used for brakes
    .min_accel = -350,

    .max_gas = 2200,
    .inactive_gas = -30000,
  };

  const LongitudinalLimits HONDA_NIDEC_LONG_LIMITS = {
    .max_gas = 198,  // 0xc6
    .max_brake = 255,

    .inactive_speed = 0,
  };

  bool tx = true;

  unsigned int bus_pt = honda_get_pt_bus();
  unsigned int bus_buttons = (safety_setup.honda_bosch_radarless) ? 2U : bus_pt;  // the camera controls ACC on radarless Bosch cars

  // ACC_HUD: safety check (nidec w/o pedal)
  if (msg_matches(msg, 0x30CU, bus_pt)) {
    uint32_t pcm_speed = GET_BYTES_BE(msg, 0, 2);
    int pcm_gas = (int)msg->data[2];

    const bool speed_violation = longitudinal_speed_checks((int)pcm_speed, HONDA_NIDEC_LONG_LIMITS);
    const bool gas_violation = longitudinal_gas_checks(pcm_gas, HONDA_NIDEC_LONG_LIMITS);
    bool violation = speed_violation || gas_violation;
    // Allow ACC_HUD with PCM_GAS while the driver is on the gas (carcontroller override path).
    if (violation && !safety.gas_pressed) {
      tx = false;
    }
  }

  // BRAKE: safety check (nidec)
  if (msg_matches(msg, 0x1FAU, bus_pt)) {
    safety.honda_brake = GET_BYTES_BE(msg, safety_setup.honda_nidec_hybrid ? 6 : 0, 2) >> 6;
    if (longitudinal_brake_checks((int)safety.honda_brake, HONDA_NIDEC_LONG_LIMITS)) {
      tx = false;
    }
    if (safety.honda_fwd_brake) {
      tx = false;
    }

    // AEB: block all actuation. stock AEB messages are forwarded from the camera instead
    bool aeb_req = GET_BIT(msg, 29U);  // AEB_REQ_1
    bool aeb_req_2 = (msg->data[3] & 0x7U) != 0U;  // AEB_REQ_2
    bool aeb_status = (msg->data[5] & 0x3U) != 0U;  // AEB_STATUS
    if (aeb_req || aeb_req_2 || aeb_status) {
      tx = false;
    }
  }

  // BRAKE/GAS: safety check (bosch)
  if (msg_matches(msg, 0x1DFU, bus_pt)) {
    int accel = to_signed(GET_BYTES_BE(msg, 3, 2) >> 5, 11);

    int gas = to_signed(GET_BYTES_BE(msg, 0, 2), 16);

    const bool accel_violation = longitudinal_accel_checks(accel, HONDA_BOSCH_LONG_LIMITS);
    const bool gas_violation = longitudinal_gas_checks(gas, HONDA_BOSCH_LONG_LIMITS);

    // AEB: block all actuation
    const bool aeb_status = GET_BIT(msg, 33U);
    const bool aeb_prepare = GET_BIT(msg, 43U);
    const bool aeb_braking = GET_BIT(msg, 47U);
    bool violation = accel_violation || gas_violation || aeb_status || aeb_prepare || aeb_braking;
    if (violation) {
      tx = false;
    }
  }

  // ACCEL: safety check (radarless)
  if (msg_matches(msg, 0x1C8U, bus_pt)) {
    int accel = to_signed(GET_BYTES_BE(msg, 0, 2) >> 4, 12);

    const bool accel_violation = longitudinal_accel_checks(accel, HONDA_BOSCH_LONG_LIMITS);

    // AEB: block all actuation
    const bool aeb_status = GET_BIT(msg, 33U);
    const bool aeb_prepare = GET_BIT(msg, 43U);
    const bool aeb_braking = GET_BIT(msg, 47U);
    bool violation = accel_violation || aeb_status || aeb_prepare || aeb_braking;
    if (violation) {
      tx = false;
    }
  }

  // STEER: safety check
  if (safety_setup.honda_angle_mode && (msg->addr == 0xE4U)) {
    if (honda_angle_tx_violation(msg)) {
      tx = false;
    }
  } else if ((msg->addr == 0xE4U) || (msg->addr == 0x194U)) {
    if (!safety.controls_allowed) {
      bool steer_applied = (msg->data[0] | msg->data[1]) != 0U;
      if (steer_applied) {
        tx = false;
      }
    }
    // torque config: never allow the modified-EPS protocol v3 angle marker (0xE4 byte 2 bits 3:2 = 3)
    if ((msg->addr == 0xE4U) && ((msg->data[2] & 0x0CU) == 0x0CU)) {
      tx = false;
    }
  } else {
    // not a steering message
  }

  // Bosch supplemental control check
  if (msg->addr == 0xE5U) {
    if ((GET_BYTES_64_LE(msg, 0, 8) & 0x00FFFFFFFFFFFFFFULL) != 0x0000000010800004ULL) {
      tx = false;
    }
  }

  // FORCE CANCEL: safety check only relevant when spamming the cancel button in Bosch HW
  // ensuring that only the cancel button press is sent (VAL 2) when controls are off.
  // This avoids unintended engagements while still allowing resume spam
  if ((msg_matches(msg, 0x296U, bus_buttons) || (safety_setup.honda_bosch_canfd && msg_matches(msg, 0x296U, 2U))) && !safety.controls_allowed) {
    if (((msg->data[0] >> 5) & 0x7U) != 2U) {
      tx = false;
    }
  }

  // Refresh OP SCM_BUTTONS freshness for honda_bosch_fwd_hook (radarless / CAN FD).
  if (tx && (msg->addr == 0x296U) && (msg->bus == 2U)) {
    safety.honda_op_buttons_fresh = 10;
  }

  // Only tester present ("\x02\x3E\x80\x00\x00\x00\x00\x00") allowed on diagnostics address
  if (msg->addr == 0x18DAB0F1U) {
    const uint64_t diag_cmd = GET_BYTES_64_LE(msg, 0, 8);
    bool allowed = (diag_cmd == 0x0000000000803E02ULL);
    if (safety_setup.honda_bosch_canfd) {
      allowed = allowed || (diag_cmd == 0x0000000000031002ULL);  // 02 10 03: extended diagnostic session
      allowed = allowed || (diag_cmd == 0x0000000003832803ULL);  // 03 28 83 03: CommunicationControl disable rx/tx
    }
    if (!allowed) {
      tx = false;
    }
  }

  return tx;
}

static safety_config honda_nidec_init(uint16_t param) {
  // 0x1FA is dynamically forwarded based on stock AEB
  // 0xE4 is steering on all cars except CRV and RDX, 0x194 for CRV and RDX,
  // 0x1FA is brake control, 0x30C is acc hud, 0x33D is lkas hud
  static const CanMsg HONDA_N_TX_MSGS[] = {
    {0xE4, 0, 5, .check_relay = true},
    {0x194, 0, 4, .check_relay = true},
    {0x1FA, 0, 8, .check_relay = false},
    {0x30C, 0, 8, .check_relay = true},
    {0x33D, 0, 5, .check_relay = true},
  };

  // RLX steer-bus bridge: the EPS and the stock LKAS camera are on a separate bus, and a bridge panda relays the
  // camera's LKAS_HUD (0x33D) onto the powertrain bus so openpilot can read LKAS_PROBLEM. A received 0x33D on bus 0
  // is therefore expected rather than a relay malfunction, and it is a checked message like the rest of the car.
  static const CanMsg HONDA_N_RLX_BRIDGE_TX_MSGS[] = {{0xE4, 0, 5, .check_relay = true}, {0x194, 0, 4, .check_relay = true}, {0x1FA, 0, 8, .check_relay = false},
                                                {0x30C, 0, 8, .check_relay = true}, {0x33D, 0, 5, .check_relay = false}};

  const uint16_t HONDA_PARAM_NIDEC_ALT = 4;
  const uint16_t HONDA_PARAM_NIDEC_HYBRID = 32;
  const uint16_t HONDA_PARAM_RLX_STEER_BRIDGE = 64;

  safety_setup.honda_hw = HONDA_NIDEC;
  safety_setup.honda_alt_brake_msg = false;
  safety_setup.honda_bosch_long = false;
  safety_setup.honda_bosch_radarless = false;
  safety_setup.honda_bosch_canfd = false;
  safety_setup.honda_no_engine_data_msg = false;
  safety.honda_op_buttons_fresh = 0;

  safety_config ret;

  bool enable_nidec_alt = GET_FLAG(param, HONDA_PARAM_NIDEC_ALT);
  safety_setup.honda_nidec_hybrid = GET_FLAG(param, HONDA_PARAM_NIDEC_HYBRID);
  const bool rlx_steer_bridge = GET_FLAG(param, HONDA_PARAM_RLX_STEER_BRIDGE);

  if (rlx_steer_bridge) {
    honda_angle_reset(false, 0U);
    // RLX uses the alternate SCM messages, plus the bridged LKAS_HUD on the powertrain bus
    static const RxCheck honda_nidec_rlx_bridge_rx_checks[] = {
      HONDA_COMMON_NO_SCM_FEEDBACK_RX_CHECKS(0)
      {.msg = {{0x1FA, 2, 8, 50U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // BRAKE_COMMAND
      {.msg = {{0x33D, 0, 5, 10U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // LKAS_HUD (stock camera, bridged)
    };

    SET_RX_CHECKS(honda_nidec_rlx_bridge_rx_checks, ret);
  } else if (enable_nidec_alt) {
    honda_angle_reset(GET_FLAG(param, HONDA_PARAM_ANGLE), param);
    // For Nidecs with main on signal on an alternate msg (missing 0x326)
    static const RxCheck honda_nidec_alt_rx_checks[] = {
      HONDA_COMMON_NO_SCM_FEEDBACK_RX_CHECKS(0)
      {.msg = {{0x1FA, 2, 8, 50U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // BRAKE_COMMAND
    };
    static const RxCheck honda_nidec_alt_angle_rx_checks[] = {
      HONDA_COMMON_NO_SCM_FEEDBACK_RX_CHECKS(0)
      {.msg = {{0x1FA, 2, 8, 50U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // BRAKE_COMMAND
      HONDA_ANGLE_LINEAR_ADDR_CHECK(0)
    };

    if (safety_setup.honda_angle_mode) {
      SET_RX_CHECKS(honda_nidec_alt_angle_rx_checks, ret);
    } else {
      SET_RX_CHECKS(honda_nidec_alt_rx_checks, ret);
    }
  } else {
    honda_angle_reset(GET_FLAG(param, HONDA_PARAM_ANGLE), param);
    // Nidec includes BRAKE_COMMAND
    static const RxCheck honda_nidec_common_rx_checks[] = {
      HONDA_COMMON_RX_CHECKS(0)
      {.msg = {{0x1FA, 2, 8, 50U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // BRAKE_COMMAND
    };
    static const RxCheck honda_nidec_common_angle_rx_checks[] = {
      HONDA_COMMON_RX_CHECKS(0)
      {.msg = {{0x1FA, 2, 8, 50U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // BRAKE_COMMAND
      HONDA_ANGLE_LINEAR_ADDR_CHECK(0)
    };

    if (safety_setup.honda_angle_mode) {
      SET_RX_CHECKS(honda_nidec_common_angle_rx_checks, ret);
    } else {
      SET_RX_CHECKS(honda_nidec_common_rx_checks, ret);
    }
  }

  if (rlx_steer_bridge) {
    SET_TX_MSGS(HONDA_N_RLX_BRIDGE_TX_MSGS, ret);
  } else {
    SET_TX_MSGS(HONDA_N_TX_MSGS, ret);
  }

  return ret;
}

static safety_config honda_bosch_init(uint16_t param) {
  // Bosch
  static const CanMsg HONDA_BOSCH_TX_MSGS[] = {
    {0xE4, 0, 5, .check_relay = true},
    {0xE5, 0, 8, .check_relay = true},
    {0x296, 1, 4, .check_relay = false},
    {0x33D, 0, 5, .check_relay = true},
    {0x33D, 0, 8, .check_relay = true},
    {0x33DA, 0, 5, .check_relay = true},
    {0x33DB, 0, 8, .check_relay = true},
  };

  // Bosch w/ gas and brakes
  static const CanMsg HONDA_BOSCH_LONG_TX_MSGS[] = {
    {0xE4, 1, 5, .check_relay = true},
    {0x1DF, 1, 8, .check_relay = true},
    {0x1EF, 1, 8, .check_relay = false},
    {0x1FA, 1, 8, .check_relay = false},
    {0x30C, 1, 8, .check_relay = false},
    {0x33D, 1, 5, .check_relay = true},
    {0x33D, 1, 8, .check_relay = true},
    {0x33DA, 1, 5, .check_relay = true},
    {0x33DB, 1, 8, .check_relay = true},
    {0x39F, 1, 8, .check_relay = false},
    {0x18DAB0F1, 1, 8, .check_relay = false},
  };

  // Bosch radarless
  static const CanMsg HONDA_RADARLESS_TX_MSGS[] = {
    {0xE4, 0, 5, .check_relay = true},
    {0x296, 2, 4, .check_relay = false},
    {0x33D, 0, 8, .check_relay = true},
    {0x6CD5554, 0, 8, .check_relay = true},
    {0xF31AA54, 0, 8, .check_relay = true},
    {0x6CD5557, 0, 8, .check_relay = true},
  };

  // Bosch radarless w/ gas and brakes
  static const CanMsg HONDA_RADARLESS_LONG_TX_MSGS[] = {
    {0xE4, 0, 5, .check_relay = true},
    {0x33D, 0, 8, .check_relay = true},
    {0x1C8, 0, 8, .check_relay = true},
    {0x30C, 0, 8, .check_relay = true},
    {0x296, 2, 4, .check_relay = false},
    {0x6CD5554, 0, 8, .check_relay = true},
    {0xF31AA54, 0, 8, .check_relay = true},
    {0x6CD5557, 0, 8, .check_relay = true},
  };

  static const CanMsg HONDA_CANFD_TX_MSGS[] = {
    {0xE4, 0, 5, .check_relay = true},
    {0x296, 0, 4, .check_relay = false},
    {0x296, 2, 4, .check_relay = false},
    {0x33D, 0, 8, .check_relay = true},
  };

  static const CanMsg HONDA_CANFD_LONG_TX_MSGS[] = {
    {0xE4, 0, 5, .check_relay = true},
    {0x1DF, 0, 8, .check_relay = true},
    {0x1EF, 0, 8, .check_relay = false},
    {0x30C, 0, 8, .check_relay = false},
    {0x33D, 0, 8, .check_relay = true},
    {0x296, 2, 4, .check_relay = false},
    {0x18DAB0F1, 0, 8, .check_relay = false},
    {0x310, 0, 8, .check_relay = false},
    {0x6CD5558, 0, 8, .check_relay = true},
    {0x6CD5559, 0, 8, .check_relay = false},
    {0xF31AA52, 0, 8, .check_relay = false},
    {0xF31AA5C, 0, 8, .check_relay = true},
    {0x1A45AA4E, 0, 8, .check_relay = false},
    {0x310, 2, 8, .check_relay = false},
    {0x6CD5558, 2, 8, .check_relay = true},
    {0x6CD5559, 2, 8, .check_relay = false},
    {0xF31AA52, 2, 8, .check_relay = false},
    {0xF31AA5C, 2, 8, .check_relay = true},
    {0x1A45AA4E, 2, 8, .check_relay = false},
  };

  const uint16_t HONDA_PARAM_ALT_BRAKE = 1;
  const uint16_t HONDA_PARAM_RADARLESS = 8;
  const uint16_t HONDA_PARAM_BOSCH_CANFD = 16;
  const uint16_t HONDA_PARAM_NO_ENGINE_DATA_MSG = 128;

  // Bosch radarless has the powertrain bus on bus 0
  static const RxCheck honda_bosch_pt0_rx_checks[] = {
    HONDA_COMMON_RX_CHECKS(0)
  };

  static const RxCheck honda_bosch_pt0_alt_brake_rx_checks[] = {
    HONDA_COMMON_RX_CHECKS(0)
    HONDA_ALT_BRAKE_ADDR_CHECK(0)
  };

  // Only used by no-engine-data radarless configurations (e.g. Integra).
  static const RxCheck honda_bosch_radarless_no_engine_data_rx_checks[] = {
    HONDA_NO_ENGINE_DATA_RX_CHECKS(0)
  };

  // Bosch has powertrain on bus 1, verified 0x1A6 does not exist
  static const RxCheck honda_bosch_pt1_rx_checks[] = {
    HONDA_COMMON_RX_CHECKS(1)
  };

  static const RxCheck honda_bosch_pt1_alt_brake_rx_checks[] = {
    HONDA_COMMON_RX_CHECKS(1)
    HONDA_ALT_BRAKE_ADDR_CHECK(1)
  };

  static const RxCheck honda_bosch_pt1_angle_rx_checks[] = {
    HONDA_COMMON_RX_CHECKS(1)
    HONDA_ANGLE_LINEAR_ADDR_CHECK(1)
  };

  static const RxCheck honda_bosch_pt1_alt_brake_angle_rx_checks[] = {
    HONDA_COMMON_RX_CHECKS(1)
    HONDA_ALT_BRAKE_ADDR_CHECK(1)
    HONDA_ANGLE_LINEAR_ADDR_CHECK(1)
  };

  static const RxCheck honda_bosch_pt1_tva_rx_checks[] = {
    HONDA_COMMON_RX_CHECKS(1)
    HONDA_ANGLE_TVA_ADDR_CHECK(1)
  };

  static const RxCheck honda_bosch_pt1_alt_brake_tva_rx_checks[] = {
    HONDA_COMMON_RX_CHECKS(1)
    HONDA_ALT_BRAKE_ADDR_CHECK(1)
    HONDA_ANGLE_TVA_ADDR_CHECK(1)
  };

  static const RxCheck honda_bosch_pt1_carry_rx_checks[] = {
    HONDA_COMMON_RX_CHECKS(1)
    HONDA_ANGLE_CARRY_ADDR_CHECKS(1)
  };

  static const RxCheck honda_bosch_pt1_alt_brake_carry_rx_checks[] = {
    HONDA_COMMON_RX_CHECKS(1)
    HONDA_ALT_BRAKE_ADDR_CHECK(1)
    HONDA_ANGLE_CARRY_ADDR_CHECKS(1)
  };

  safety_setup.honda_hw = HONDA_BOSCH;
  safety.honda_op_buttons_fresh = 0;
  safety_setup.honda_bosch_radarless = GET_FLAG(param, HONDA_PARAM_RADARLESS);
  safety_setup.honda_bosch_canfd = GET_FLAG(param, HONDA_PARAM_BOSCH_CANFD);
  safety_setup.honda_no_engine_data_msg = GET_FLAG(param, HONDA_PARAM_NO_ENGINE_DATA_MSG);
  safety.honda_abs_prev_fl = 0U;
  safety.honda_abs_prev_fr = 0U;
  safety.honda_abs_prev_rl = 0U;
  safety.honda_abs_prev_rr = 0U;
  safety.honda_abs_prev_counter = 0xFFU;
  // Checking for alternate brake override from safety parameter
  safety_setup.honda_alt_brake_msg = GET_FLAG(param, HONDA_PARAM_ALT_BRAKE);

  // radar disabled so allow gas/brakes
#ifdef ALLOW_DEBUG
  const uint16_t HONDA_PARAM_BOSCH_LONG = 2;
  safety_setup.honda_bosch_long = GET_FLAG(param, HONDA_PARAM_BOSCH_LONG);
#endif

  safety_config ret;
  if (safety_setup.honda_no_engine_data_msg && safety_setup.honda_bosch_radarless) {
    honda_angle_reset(false, 0U);
    SET_RX_CHECKS(honda_bosch_radarless_no_engine_data_rx_checks, ret);
  } else if (safety_setup.honda_bosch_radarless || safety_setup.honda_bosch_canfd) {
    honda_angle_reset(false, 0U);
    if (safety_setup.honda_alt_brake_msg) {
      SET_RX_CHECKS(honda_bosch_pt0_alt_brake_rx_checks, ret);
    } else {
      SET_RX_CHECKS(honda_bosch_pt0_rx_checks, ret);
    }
  } else {
    honda_angle_reset(GET_FLAG(param, HONDA_PARAM_ANGLE), param);
    if (safety_setup.honda_angle_mode) {
      if (safety_setup.honda_angle_profile == HONDA_ANGLE_PROFILE_TVA) {
        if (safety_setup.honda_alt_brake_msg) {
          SET_RX_CHECKS(honda_bosch_pt1_alt_brake_tva_rx_checks, ret);
        } else {
          SET_RX_CHECKS(honda_bosch_pt1_tva_rx_checks, ret);
        }
      } else if (safety_setup.honda_angle_profile == HONDA_ANGLE_PROFILE_CARRY) {
        if (safety_setup.honda_alt_brake_msg) {
          SET_RX_CHECKS(honda_bosch_pt1_alt_brake_carry_rx_checks, ret);
        } else {
          SET_RX_CHECKS(honda_bosch_pt1_carry_rx_checks, ret);
        }
      } else {
        if (safety_setup.honda_alt_brake_msg) {
          SET_RX_CHECKS(honda_bosch_pt1_alt_brake_angle_rx_checks, ret);
        } else {
          SET_RX_CHECKS(honda_bosch_pt1_angle_rx_checks, ret);
        }
      }
    } else if (safety_setup.honda_alt_brake_msg) {
      SET_RX_CHECKS(honda_bosch_pt1_alt_brake_rx_checks, ret);
    } else {
      SET_RX_CHECKS(honda_bosch_pt1_rx_checks, ret);
    }
  }

  if (safety_setup.honda_bosch_radarless) {
    if (safety_setup.honda_bosch_long) {
      SET_TX_MSGS(HONDA_RADARLESS_LONG_TX_MSGS, ret);
    } else {
      SET_TX_MSGS(HONDA_RADARLESS_TX_MSGS, ret);
    }
  } else if (safety_setup.honda_bosch_canfd) {
    if (safety_setup.honda_bosch_long) {
      SET_TX_MSGS(HONDA_CANFD_LONG_TX_MSGS, ret);
    } else {
      SET_TX_MSGS(HONDA_CANFD_TX_MSGS, ret);
    }
  } else {
    if (safety_setup.honda_bosch_long) {
      SET_TX_MSGS(HONDA_BOSCH_LONG_TX_MSGS, ret);
    } else {
      SET_TX_MSGS(HONDA_BOSCH_TX_MSGS, ret);
    }
  }
  return ret;
}

static bool honda_nidec_fwd_hook(int bus_num, int addr) {
  bool block_msg = false;

  if (bus_num == 2) {
    // forwarded if stock AEB is active
    bool is_brake_msg = addr == 0x1FA;
    block_msg = is_brake_msg && !safety.honda_fwd_brake;
  }

  return block_msg;
}

static const safety_hooks honda_nidec_hooks = {
  .init = honda_nidec_init,
  .rx = honda_rx_hook,
  .optional_rx = honda_angle_optional_rx,
  .tx = honda_tx_hook,
  .fwd = honda_nidec_fwd_hook,
  .get_counter = honda_get_counter,
  .get_checksum = honda_get_checksum,
  .compute_checksum = honda_compute_checksum,
};

static bool honda_bosch_fwd_hook(int bus_num, int addr) {
  bool block_msg = false;

  // On radarless and CAN FD, OP takes over SCM_BUTTONS (0x296) towards the camera when engaged, to
  // auto-disable stock LKAS and block the driver's LKAS button (the touch-steering-wheel timer would
  // otherwise force a disengagement). Only block the stock buttons while OP's replacement stream is
  // actually flowing (honda_op_buttons_fresh): the camera needs SCM_BUTTONS content beyond the buttons
  // (it raises an adaptive high beam error when the message goes missing), so a bare safety.controls_allowed
  // gate would starve it whenever the panda allows controls but OP refuses to engage.
  if ((safety_setup.honda_bosch_radarless || safety_setup.honda_bosch_canfd) && safety.controls_allowed && (safety.honda_op_buttons_fresh > 0) &&
      (bus_num == 0) && (addr == 0x296)) {
    block_msg = true;
  }

  // CAN FD: the radar disable handshake happens after the relay is open, so block the radar's UDS
  // responses from forwarding to the camera (the camera doesn't need them)
  if (safety_setup.honda_bosch_canfd && (bus_num == 0) && (addr == 0x18DAF1B0)) {
    block_msg = true;
  }

  return block_msg;
}

static const safety_hooks honda_bosch_hooks = {
  .init = honda_bosch_init,
  .rx = honda_rx_hook,
  .optional_rx = honda_angle_optional_rx,
  .tx = honda_tx_hook,
  .fwd = honda_bosch_fwd_hook,
  .get_counter = honda_get_counter,
  .get_checksum = honda_get_checksum,
  .compute_checksum = honda_compute_checksum,
};

#endif  // SAFETY_MODES_HONDA_H
