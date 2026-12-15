#pragma once

#include "opendbc/safety/declarations.h"

#define GWM_ADAS_ACTIVATION      0xA1U // RX from STEER_AND_AP_STALK
#define GWM_GAS                  0x60U // RX from CAR_OVERALL_SIGNALS
#define GWM_BRAKE               0x120U // RX from BRAKE2
#define GWM_SPEED               0x13BU // RX from WHEEL_SPEEDS
#define GWM_RX_STEER_RELATED    0x147U // RX from EPS to CAMERA
#define GWM_STEER_CMD           0x12BU // TX from OP to EPS
#define GWM_CRUISE              0x2ABU
#define GWM_LONG_CONTROL        0x143U // TX from OP to PCM
#define GWM_BLIND_SPOT          0x16FU
#define GWM_HUD                 0x23DU
#define GWM_GEAR_STALK          0xC7U // RX, MK4 op-cruise: gentle/further DOWN lever gesture (arms controls)

// CAN bus
#define GWM_MAIN_BUS 0U
#define GWM_CAMERA_BUS  2U

// openpilot 1.0 safety core (h6-flex-v10): the mode's flags live in safety_setup and its message state in safety
// (both copies of the redundant safety run every hook, so no mutable file-level globals here).
// safety_setup.gwm_op_cruise: MK4 owns its own cruise loop, arms controls on the gentle-DOWN stalk gesture
//   (GWM_GEAR_STALK) instead of the FURTHER_DOWN-only msg 161 bit47.
// safety_setup.gwm_angle_control: MK4 STEER_CMD carries a 14-bit angle at bytes 17-18 instead of MK3 torque.

static uint8_t gwm_get_counter(const CANPacket_t *msg) {
  uint8_t cnt = 0;
  if ((msg->addr == GWM_SPEED) || (msg->addr == GWM_ADAS_ACTIVATION)) {
    cnt = msg->data[7] & 0xFU;
  } else {
  }
  return cnt;
}

// 64-byte messages carry an independent CRC8 (poly 0x1D) per 8-byte block. GWM_RX_STEER_RELATED and
// GWM_GAS validate block B (bytes 8-15), where the EPS torque / gas signals used below live.
static uint32_t gwm_get_checksum(const CANPacket_t *msg) {
  uint8_t chksum = 0;
  if ((msg->addr == GWM_SPEED) || (msg->addr == GWM_ADAS_ACTIVATION)) {
    chksum = msg->data[0] & 0xFFU;
  } else if ((msg->addr == GWM_RX_STEER_RELATED) || (msg->addr == GWM_GAS)) {
    chksum = msg->data[8] & 0xFFU;
  } else {
  }
  return chksum;
}


static uint32_t gwm_compute_checksum(const CANPacket_t *msg) {
  // CRC-8 poly 0x1D (MSB-first)
  static const uint8_t gwm_crc8_lut_1d[256] = {
    0x00U, 0x1DU, 0x3AU, 0x27U, 0x74U, 0x69U, 0x4EU, 0x53U, 0xE8U, 0xF5U, 0xD2U, 0xCFU, 0x9CU, 0x81U, 0xA6U, 0xBBU,
    0xCDU, 0xD0U, 0xF7U, 0xEAU, 0xB9U, 0xA4U, 0x83U, 0x9EU, 0x25U, 0x38U, 0x1FU, 0x02U, 0x51U, 0x4CU, 0x6BU, 0x76U,
    0x87U, 0x9AU, 0xBDU, 0xA0U, 0xF3U, 0xEEU, 0xC9U, 0xD4U, 0x6FU, 0x72U, 0x55U, 0x48U, 0x1BU, 0x06U, 0x21U, 0x3CU,
    0x4AU, 0x57U, 0x70U, 0x6DU, 0x3EU, 0x23U, 0x04U, 0x19U, 0xA2U, 0xBFU, 0x98U, 0x85U, 0xD6U, 0xCBU, 0xECU, 0xF1U,
    0x13U, 0x0EU, 0x29U, 0x34U, 0x67U, 0x7AU, 0x5DU, 0x40U, 0xFBU, 0xE6U, 0xC1U, 0xDCU, 0x8FU, 0x92U, 0xB5U, 0xA8U,
    0xDEU, 0xC3U, 0xE4U, 0xF9U, 0xAAU, 0xB7U, 0x90U, 0x8DU, 0x36U, 0x2BU, 0x0CU, 0x11U, 0x42U, 0x5FU, 0x78U, 0x65U,
    0x94U, 0x89U, 0xAEU, 0xB3U, 0xE0U, 0xFDU, 0xDAU, 0xC7U, 0x7CU, 0x61U, 0x46U, 0x5BU, 0x08U, 0x15U, 0x32U, 0x2FU,
    0x59U, 0x44U, 0x63U, 0x7EU, 0x2DU, 0x30U, 0x17U, 0x0AU, 0xB1U, 0xACU, 0x8BU, 0x96U, 0xC5U, 0xD8U, 0xFFU, 0xE2U,
    0x26U, 0x3BU, 0x1CU, 0x01U, 0x52U, 0x4FU, 0x68U, 0x75U, 0xCEU, 0xD3U, 0xF4U, 0xE9U, 0xBAU, 0xA7U, 0x80U, 0x9DU,
    0xEBU, 0xF6U, 0xD1U, 0xCCU, 0x9FU, 0x82U, 0xA5U, 0xB8U, 0x03U, 0x1EU, 0x39U, 0x24U, 0x77U, 0x6AU, 0x4DU, 0x50U,
    0xA1U, 0xBCU, 0x9BU, 0x86U, 0xD5U, 0xC8U, 0xEFU, 0xF2U, 0x49U, 0x54U, 0x73U, 0x6EU, 0x3DU, 0x20U, 0x07U, 0x1AU,
    0x6CU, 0x71U, 0x56U, 0x4BU, 0x18U, 0x05U, 0x22U, 0x3FU, 0x84U, 0x99U, 0xBEU, 0xA3U, 0xF0U, 0xEDU, 0xCAU, 0xD7U,
    0x35U, 0x28U, 0x0FU, 0x12U, 0x41U, 0x5CU, 0x7BU, 0x66U, 0xDDU, 0xC0U, 0xE7U, 0xFAU, 0xA9U, 0xB4U, 0x93U, 0x8EU,
    0xF8U, 0xE5U, 0xC2U, 0xDFU, 0x8CU, 0x91U, 0xB6U, 0xABU, 0x10U, 0x0DU, 0x2AU, 0x37U, 0x64U, 0x79U, 0x5EU, 0x43U,
    0xB2U, 0xAFU, 0x88U, 0x95U, 0xC6U, 0xDBU, 0xFCU, 0xE1U, 0x5AU, 0x47U, 0x60U, 0x7DU, 0x2EU, 0x33U, 0x14U, 0x09U,
    0x7FU, 0x62U, 0x45U, 0x58U, 0x0BU, 0x16U, 0x31U, 0x2CU, 0x97U, 0x8AU, 0xADU, 0xB0U, 0xE3U, 0xFEU, 0xD9U, 0xC4U
  };
  uint8_t crc = 0x00;
  uint8_t xor_out = 0x00;
  int start = 1;

  // xor_out constants derived from logged frames (routes 075b.../00000163 MK3, 04219e.../000000c3 MK4);
  // 0x61 and 0x95 are constant across both platforms
  if (msg->addr == GWM_ADAS_ACTIVATION) {
    xor_out = 0x2DU;
  } else if (msg->addr == GWM_SPEED) {
    xor_out = 0x7FU;
  } else if (msg->addr == GWM_RX_STEER_RELATED) {
    // block B: CRC at byte 8 covers bytes 9-15
    xor_out = 0x61U;
    start = 9;
  } else if (msg->addr == GWM_GAS) {
    // block B: CRC at byte 8 covers bytes 9-15 (GAS_POSITION)
    xor_out = 0x95U;
    start = 9;
  } else {
  }

  for (int i = start; i < (start + 7); i++) {
    crc = gwm_crc8_lut_1d[crc ^ msg->data[i]];
  }
  uint8_t chksum = crc ^ xor_out;
  return chksum;
}

static void gwm_rx_hook(const CANPacket_t *msg) {
  if (msg->bus == GWM_MAIN_BUS) {
    // GAS_POSITION
    if (msg->addr == GWM_GAS) {
      safety.gas_pressed = msg->data[9] > 0U;
    }

    if (msg->addr == GWM_SPEED) {
      uint32_t fl = ((msg->data[1] << 8) | msg->data[2]) & 0x1FFFU;
      uint32_t fr = ((msg->data[3] << 8) | msg->data[4]) & 0x1FFFU;
      uint32_t rl = ((msg->data[41] << 8) | msg->data[42]) & 0x1FFFU;
      uint32_t rr = ((msg->data[43] << 8) | msg->data[44]) & 0x1FFFU;
      float speed = (float)((fr + rr + rl + fl) / 4.0f * 0.05924739 * KPH_TO_MS);
      safety.vehicle_moving = speed > 0.0f;
      UPDATE_VEHICLE_SPEED(speed);
    }

    if (msg->addr == GWM_BRAKE) {
      safety.brake_pressed = GET_BIT(msg, 11U);
    }

    if (msg->addr == GWM_RX_STEER_RELATED) {
      int torque_meas_new = ((msg->data[13] & 0x7U) << 8) | (msg->data[14]);
      torque_meas_new = to_signed(torque_meas_new, 11) + 548;
      update_sample(&safety.torque_meas, torque_meas_new);

      // increase safety.torque_meas by 1 to be conservative on rounding
      safety.torque_meas.min--;
      safety.torque_meas.max++;
    }

    // state machine to enter and exit controls for button enabling
    if (msg->addr == GWM_ADAS_ACTIVATION) {
      if (safety_setup.gwm_angle_control) {
        // STEERING_ANGLE (13|13@0+, 0.1 deg) is an unsigned magnitude; STEERING_DIRECTION (bit 16) gives the side.
        // Stored in 0.1 deg units to match the STEER_CMD angle command scale.
        uint32_t angle_raw = (((uint32_t)msg->data[1] & 0x3FU) << 7) | ((uint32_t)msg->data[2] >> 1);
        int angle_meas_new = (int)angle_raw;
        if ((msg->data[2] & 0x01U) != 0U) {
          angle_meas_new = -angle_meas_new;
        }
        update_sample(&safety.angle_meas, angle_meas_new);
      }

      bool cruise_button = GET_BIT(msg, 47U);
      // enter controls on the rising edge of the FURTHER_DOWN stalk gesture (MK3 / non-op-cruise only;
      // MK4 op-cruise arms off the gentle-DOWN gesture on GWM_GEAR_STALK below)
      if (!safety_setup.gwm_op_cruise && cruise_button && !safety.cruise_button_prev) {
        safety.acc_main_on = true;
      }
      // Cancel (UP / lateral button) always disarms. Brake disarms stock/MK3 cruise only.
      // MK4 OP_CRUISE: generic_rx_checks also skips brake (safety_setup.gwm_keep_controls_on_brake) so
      // safety.controls_allowed survives the pedal. gwm_tx_hook still rejects active long while
      // safety.brake_pressed. If selfdrived dies: heartbeat timeout; UP still disarms.
      bool cancel_button = GET_BIT(msg, 46U);
      if (cancel_button || (!safety_setup.gwm_op_cruise && safety.brake_pressed)) {
        safety.acc_main_on = false;
      }
      pcm_cruise_check(safety.acc_main_on);
      safety.cruise_button_prev =  cruise_button ? 1 : 0;
    }

    // MK4 op-cruise: enter controls on the rising edge of the gentle-or-further DOWN stalk gesture.
    // Cancel still disarms via GWM_ADAS_ACTIVATION above; brake does not.
    if (safety_setup.gwm_op_cruise && (msg->addr == GWM_GEAR_STALK)) {
      // Cancel is the only thing that clears safety.acc_main_on on this path, but safety.controls_allowed can also
      // drop without it: heartbeat-engaged mismatch (openpilot declined the gesture, e.g. wrong gear
      // or standstill), an rx check failure, or relay malfunction. safety.acc_main_on would stay latched
      // true, and pcm_cruise_check() only arms on a rising edge -- so every later stalk press would
      // be silently ignored until the driver happened to cancel. Drop the stale latch while controls
      // are off; re-arming still needs a fresh DOWN edge, so this cannot arm on its own.
      if (!safety.controls_allowed) {
        safety.acc_main_on = false;
      }
      bool stalk_down = GET_BIT(msg, 14U);
      if (stalk_down && !safety.gwm_gear_stalk_down_prev) {
        safety.acc_main_on = true;
      }
      pcm_cruise_check(safety.acc_main_on);
      safety.gwm_gear_stalk_down_prev = stalk_down;
    }
  }
}

static bool gwm_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits GWM_TORQUE_STEERING_LIMITS = {
    .max_torque = 253,
    .max_rate_up = 4,
    .max_rate_down = 6,
    .max_torque_error = 80,
    .max_rt_delta = 100,
    .type = TorqueMotorLimited,
  };

  const LongitudinalLimits GWM_LONG_LIMITS = {
    .max_gas = 4577,
    .min_gas = -10,
    .inactive_gas = 0,
    .max_brake = 107,
  };

  const AngleSteeringLimits GWM_ANGLE_STEERING_LIMITS = {
    .max_angle = 3600,  // 360 deg, matches CarControllerParams.ANGLE_LIMITS.STEER_ANGLE_MAX
    .angle_deg_to_can = 10,
    .frequency = 50U,
  };

  // NOTE: based off GWM_HAVAL_H6_MK4 CarSpecs to match openpilot
  const AngleSteeringParams GWM_ANGLE_STEERING_PARAMS = {
    .slip_factor = -0.00061259397,  // calc_slip_factor(VM)
    .steer_ratio = 18.0,
    .wheelbase = 2.738,
  };

  bool tx = true;
  bool violation = false;

  if (msg->bus == GWM_MAIN_BUS) {
    if (msg->addr == GWM_STEER_CMD) {
      if (safety_setup.gwm_angle_control) {
        // MK4: 14-bit angle command (STEER_REQUEST 143|14@0+, factor 0.1, offset -779.6 deg).
        // Kept in 0.1 deg units; -7796 recenters the DBC offset so 0 = straight ahead.
        uint32_t desired_angle_raw = (((uint32_t)msg->data[17] << 6) | ((uint32_t)msg->data[18] >> 2)) & 0x3FFFU;
        int desired_angle = (int)desired_angle_raw - 7796;
        // EPS_LKAS_ANGLE_ENABLE (byte 21): 0x3F commands the EPS to execute the angle
        bool steer_control_enabled = msg->data[21] == 0x3FU;
        violation |= steer_angle_cmd_checks_vm(desired_angle, steer_control_enabled, GWM_ANGLE_STEERING_LIMITS, GWM_ANGLE_STEERING_PARAMS);
      } else {
        int desired_torque = (((msg->data[12] & 0x7FU) << 3) | ((msg->data[13] & 0xE0U) >> 5));
        desired_torque = to_signed(desired_torque, 10) + 1;
        bool steer_req = GET_BIT(msg, 125U);
        violation |= steer_torque_cmd_checks(desired_torque, steer_req, GWM_TORQUE_STEERING_LIMITS);
      }
    }

    if (msg->addr == GWM_LONG_CONTROL) {
      int brake_raw = msg->data[13];
      brake_raw = 181 - brake_raw;
      int gas_raw = ((msg->data[27] & 0x1FU) << 8) | (msg->data[28]);
      gas_raw = gas_raw - 192;
      // OP_CRUISE + user brake: keep lat (safety.controls_allowed) but reject active ACC.
      // Expect a 1-2 frame rejection burst on every brake application: this fires the moment
      // safety.brake_pressed goes high, while CC.longActive only drops after the selfdrived->controlsd
      // round trip, so in-flight active frames (gas mode sends BRAKE_CMD=-41, i.e. brake_raw=41)
      // are still on the wire. Benign, not a fault.
      if (safety_setup.gwm_op_cruise && safety.brake_pressed) {
        violation |= (gas_raw != GWM_LONG_LIMITS.inactive_gas);
        violation |= (brake_raw != 0);
      } else {
        violation |= longitudinal_brake_checks(brake_raw, GWM_LONG_LIMITS);
        violation |= longitudinal_gas_checks(gas_raw, GWM_LONG_LIMITS);
      }
    }
  }

  if (violation) {
    tx = false;
  }
  return tx;
}

static safety_config gwm_init(uint16_t param) {
  static const CanMsg GWM_TX_MSGS[] = {
    {GWM_ADAS_ACTIVATION, GWM_CAMERA_BUS, 8, .check_relay = false}, // Cancel command
    {GWM_RX_STEER_RELATED, GWM_CAMERA_BUS, 64, .check_relay = true}, // EPS steering feedback to camera
    {GWM_STEER_CMD, GWM_MAIN_BUS, 64, .check_relay = true}, // Steering command
    {GWM_HUD, GWM_MAIN_BUS, 64, .check_relay = true}, // HUD and dashboard
  };

  // GWM_CRUISE (0x2AB ACC): MK4 OP_CRUISE re-TXes the camera frame onto main with openpilot set
  // speed so the OEM cluster tracks VCruiseHelper (stock freezes ACC_SPEED_SELECTION under OP long).
  static const CanMsg GWM_LONG_TX_MSGS[] = {
    {GWM_ADAS_ACTIVATION, GWM_CAMERA_BUS, 8, .check_relay = false}, // Cancel command
    {GWM_RX_STEER_RELATED, GWM_CAMERA_BUS, 64, .check_relay = true}, // EPS steering feedback to camera
    {GWM_STEER_CMD, GWM_MAIN_BUS, 64, .check_relay = true}, // Steering command
    {GWM_LONG_CONTROL, GWM_MAIN_BUS, 64, .check_relay = true}, // Longitudinal control message from camera
    {GWM_HUD, GWM_MAIN_BUS, 64, .check_relay = true}, // HUD and dashboard
    {GWM_CRUISE, GWM_MAIN_BUS, 64, .check_relay = true}, // ACC cluster set-speed / follow dashes
  };

  // Shared RX checks (hyundai-style macro so the two arrays can't diverge).
  // BRAKE2 checksum stays ignored: its block-A xor is 0xEE on MK3 but not constant on MK4, and this safety
  // mode is shared. Counters on GAS/BRAKE2/RX_STEER_RELATED ignored: logs show a systematic ~1/15 counter
  // irregularity. GAS and RX_STEER_RELATED carry a block-B checksum (see gwm_compute_checksum).
  #define GWM_COMMON_RX_CHECKS                                                                                                                             \
    {.msg = {{GWM_ADAS_ACTIVATION, GWM_MAIN_BUS, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* cruise state, angle */     \
    {.msg = {{GWM_SPEED, GWM_MAIN_BUS, 64, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* speed */                             \
    {.msg = {{GWM_GAS, GWM_MAIN_BUS, 64, 50U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* gas pedal */                       \
    {.msg = {{GWM_BRAKE, GWM_MAIN_BUS, 64, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* brake2 */ \
    {.msg = {{GWM_RX_STEER_RELATED, GWM_MAIN_BUS, 64, 50U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* eps feedback */       \
    {.msg = {{GWM_STEER_CMD, GWM_CAMERA_BUS, 64, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* stock steering cmd */ \
    {.msg = {{GWM_CRUISE, GWM_CAMERA_BUS, 64, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* CRUISE_STATE, ACC */     \
    {.msg = {{GWM_LONG_CONTROL, GWM_CAMERA_BUS, 64, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* long control */    \
    {.msg = {{GWM_BLIND_SPOT, GWM_MAIN_BUS, 64, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* blind spot */          \
    {.msg = {{GWM_HUD, GWM_CAMERA_BUS, 64, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* HUD */

  static const RxCheck gwm_rx_checks[] = {
    GWM_COMMON_RX_CHECKS
  };

  // MK4 op-cruise needs GWM_GEAR_STALK whitelisted so the rx hook is called for it (the arm lives there).
  // 20 Hz periodic on the main bus; checksum/counter algorithm not reverse-engineered, so ignore both.
  // Separate array so MK3 (which has no 0xC7) doesn't fault on a missing message.
  static const RxCheck gwm_op_cruise_rx_checks[] = {
    GWM_COMMON_RX_CHECKS
    {.msg = {{GWM_GEAR_STALK, GWM_MAIN_BUS, 8, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, // MK4: gentle-DOWN engage gesture
  };

  bool gwm_longitudinal = false;
  safety_setup.gwm_op_cruise = false;
  safety_setup.gwm_angle_control = false;
  safety_setup.gwm_keep_controls_on_brake = false;
#ifdef ALLOW_DEBUG
  const int FLAG_GWM_LONG_CONTROL = 1;
  const int FLAG_GWM_OP_CRUISE = 2;
  const int FLAG_GWM_ANGLE_CONTROL = 4;
  gwm_longitudinal = GET_FLAG(param, FLAG_GWM_LONG_CONTROL);
  safety_setup.gwm_op_cruise = GET_FLAG(param, FLAG_GWM_OP_CRUISE);
  safety_setup.gwm_angle_control = GET_FLAG(param, FLAG_GWM_ANGLE_CONTROL);
  safety_setup.gwm_keep_controls_on_brake = safety_setup.gwm_op_cruise;
#else
  SAFETY_UNUSED(param);
#endif

  // FIXME: cppcheck thinks that gwm_longitudinal is always false. This is not true
  // if ALLOW_DEBUG is defined but cppcheck is run without ALLOW_DEBUG
  // cppcheck-suppress knownConditionTrueFalse
  safety_config ret = gwm_longitudinal ? BUILD_SAFETY_CFG(gwm_rx_checks, GWM_LONG_TX_MSGS) : \
                                          BUILD_SAFETY_CFG(gwm_rx_checks, GWM_TX_MSGS);
  // cppcheck-suppress knownConditionTrueFalse
  if (safety_setup.gwm_op_cruise) {
    SET_RX_CHECKS(gwm_op_cruise_rx_checks, ret);
  }
  return ret;
}

const safety_hooks gwm_hooks = {
  .init = gwm_init,
  .rx = gwm_rx_hook,
  .tx = gwm_tx_hook,
  .get_counter = gwm_get_counter,
  .get_checksum = gwm_get_checksum,
  .compute_checksum = gwm_compute_checksum,
};
