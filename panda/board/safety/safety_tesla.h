const SteeringLimits TESLA_STEERING_LIMITS = {
  .angle_deg_to_can = 10,
  .angle_rate_up_lookup = {
    {0., 5., 15.},
    {10., 1.6, .3}
  },
  .angle_rate_down_lookup = {
    {0., 5., 15.},
    {10., 7.0, .8}
  },
};

const LongitudinalLimits TESLA_LONG_LIMITS = {
  .max_accel = 425,       // 2. m/s^2
  .min_accel = 287,       // -3.52 m/s^2  // TODO: limit to -3.48
  .inactive_accel = 375,  // 0. m/s^2
};


const int TESLA_FLAG_POWERTRAIN = 1;
const int TESLA_FLAG_LONGITUDINAL_CONTROL = 2;
const int TESLA_FLAG_RAVEN = 4;
const int TESLA_FLAG_PREAP = 8;

const CanMsg TESLA_TX_MSGS[] = {
  {0x488, 0, 4},  // DAS_steeringControl
  {0x214, 0, 3},  // EPB_epasControl
  {0x45, 0, 8},   // STW_ACTN_RQ
  {0x45, 2, 8},   // STW_ACTN_RQ
  {0x2b9, 0, 8},  // DAS_control
};

const CanMsg TESLA_PT_TX_MSGS[] = {
  {0x2bf, 0, 8},  // DAS_control
};

RxCheck tesla_rx_checks[] = {
  {.msg = {{0x2b9, 2, 8, .frequency = 25U}, { 0 }, { 0 }}},   // DAS_control
  {.msg = {{0x370, 0, 8, .frequency = 25U}, { 0 }, { 0 }}},   // EPAS_sysStatus
  {.msg = {{0x108, 0, 8, .frequency = 100U}, { 0 }, { 0 }}},  // DI_torque1
  {.msg = {{0x118, 0, 6, .frequency = 100U}, { 0 }, { 0 }}},  // DI_torque2
  {.msg = {{0x20a, 0, 8, .frequency = 50U}, { 0 }, { 0 }}},   // BrakeMessage
  {.msg = {{0x368, 0, 8, .frequency = 10U}, { 0 }, { 0 }}},   // DI_state
  {.msg = {{0x318, 0, 8, .frequency = 10U}, { 0 }, { 0 }}},   // GTW_carState
};

RxCheck tesla_preap_rx_checks[] = {
  {.msg = {{0x370, 0, 8, .frequency = 25U}, { 0 }, { 0 }}},   // EPAS_sysStatus
  {.msg = {{0x108, 0, 8, .frequency = 100U}, { 0 }, { 0 }}},  // DI_torque1
  {.msg = {{0x118, 0, 6, .frequency = 100U}, { 0 }, { 0 }}},  // DI_torque2
  {.msg = {{0x20a, 0, 8, .frequency = 50U}, { 0 }, { 0 }}},   // BrakeMessage
  {.msg = {{0x368, 0, 8, .frequency = 10U}, { 0 }, { 0 }}},   // DI_state
  {.msg = {{0x318, 0, 8, .frequency = 10U}, { 0 }, { 0 }}},   // GTW_carState
  {.msg = {{0x45, 0, 8, .frequency = 10U}, { 0 }, { 0 }}},    // STW_ACTN_RQ
  {.msg = {{0x155, 0, 8, .frequency = 50U}, { 0 }, { 0 }}},   // ESP_B
};

RxCheck tesla_raven_rx_checks[] = {
  {.msg = {{0x2b9, 2, 8, .frequency = 25U}, { 0 }, { 0 }}},   // DAS_control
  {.msg = {{0x131, 2, 8, .frequency = 100U}, { 0 }, { 0 }}},  // EPAS3P_sysStatus
  {.msg = {{0x108, 0, 8, .frequency = 100U}, { 0 }, { 0 }}},  // DI_torque1
  {.msg = {{0x118, 0, 6, .frequency = 100U}, { 0 }, { 0 }}},  // DI_torque2
  {.msg = {{0x20a, 0, 8, .frequency = 50U}, { 0 }, { 0 }}},   // BrakeMessage
  {.msg = {{0x368, 0, 8, .frequency = 10U}, { 0 }, { 0 }}},   // DI_state
  {.msg = {{0x318, 0, 8, .frequency = 10U}, { 0 }, { 0 }}},   // GTW_carState
};

RxCheck tesla_pt_rx_checks[] = {
  {.msg = {{0x106, 0, 8, .frequency = 100U}, { 0 }, { 0 }}},  // DI_torque1
  {.msg = {{0x116, 0, 6, .frequency = 100U}, { 0 }, { 0 }}},  // DI_torque2
  {.msg = {{0x1f8, 0, 8, .frequency = 50U}, { 0 }, { 0 }}},   // BrakeMessage
  {.msg = {{0x2bf, 2, 8, .frequency = 25U}, { 0 }, { 0 }}},   // DAS_control
  {.msg = {{0x256, 0, 8, .frequency = 10U}, { 0 }, { 0 }}},   // DI_state
};

bool tesla_longitudinal = false;
bool tesla_powertrain = false;  // Are we the second panda intercepting the powertrain bus?
bool tesla_raven = false;
bool tesla_preap = false;
int tesla_preap_gear = -1;
bool tesla_preap_gear_seen = false;
bool tesla_preap_doors_open = false;
bool tesla_preap_doors_seen = false;
bool tesla_preap_stalk_ready = false;
bool tesla_preap_spoof_cancel_pending = false;
uint8_t tesla_preap_spoof_cancel_counter = 0U;
uint8_t tesla_preap_spoof_cancel_crc = 0U;
uint32_t tesla_preap_spoof_cancel_ts = 0U;
bool tesla_preap_epas_inactive_timer_running = false;
uint32_t tesla_preap_epas_inactive_ts = 0U;

bool tesla_stock_aeb = false;

static void tesla_rx_hook(const CANPacket_t *to_push) {
  int bus = GET_BUS(to_push);
  int addr = GET_ADDR(to_push);

  if (!tesla_powertrain) {
    if((!tesla_raven && (addr == 0x370) && (bus == 0)) || (tesla_raven && (addr == 0x131) && (bus == 2))) {
      // Steering angle: (0.1 * val) - 819.2 in deg.
      // Store it 1/10 deg to match steering request
      int angle_meas_new = (((GET_BYTE(to_push, 4) & 0x3FU) << 8) | GET_BYTE(to_push, 5)) - 8192U;
      update_sample(&angle_meas, angle_meas_new);

      if (tesla_preap) {
        int hands_on_level = GET_BYTE(to_push, 4) >> 6;
        int eac_status = GET_BYTE(to_push, 6) >> 5;
        int eac_error_code = GET_BYTE(to_push, 2) >> 4;
        bool epas_rejecting = (eac_status == 0) && (eac_error_code >= 6) && (eac_error_code <= 9);
        if ((hands_on_level >= 3) || epas_rejecting) {
          pcm_cruise_check(false);
          tesla_preap_epas_inactive_timer_running = false;
        } else if (controls_allowed && ((eac_status == 2) || brake_pressed || !vehicle_moving)) {
          tesla_preap_epas_inactive_timer_running = false;
        } else if (controls_allowed) {
          if (!tesla_preap_epas_inactive_timer_running) {
            tesla_preap_epas_inactive_ts = microsecond_timer_get();
            tesla_preap_epas_inactive_timer_running = true;
          } else if (get_ts_elapsed(microsecond_timer_get(), tesla_preap_epas_inactive_ts) >= 750000U) {
            pcm_cruise_check(false);
            tesla_preap_epas_inactive_timer_running = false;
          }
        } else {
          tesla_preap_epas_inactive_timer_running = false;
        }
      }
    }
  }

  if(bus == 0) {
    if(tesla_preap && (addr == 0x155)) {
      float speed = (((GET_BYTE(to_push, 5) << 8) | GET_BYTE(to_push, 6)) * 0.01) / 3.6;
      vehicle_moving = speed > (0.5 / 3.6);
      UPDATE_VEHICLE_SPEED(speed);
    } else if(addr == (tesla_powertrain ? 0x116 : 0x118)) {
      // Vehicle speed: ((0.05 * val) - 25) * MPH_TO_MPS
      float speed = (((((GET_BYTE(to_push, 3) & 0x0FU) << 8) | (GET_BYTE(to_push, 2))) * 0.05) - 25) * 0.447;
      vehicle_moving = ABS(speed) > 0.1;
      UPDATE_VEHICLE_SPEED(speed);
    }

    if(addr == (tesla_powertrain ? 0x106 : 0x108)) {
      // Gas pressed
      gas_pressed = (GET_BYTE(to_push, 6) != 0U);
    }

    if(addr == (tesla_powertrain ? 0x1f8 : 0x20a)) {
      // Brake pressed
      brake_pressed = (((GET_BYTE(to_push, 0) & 0x0CU) >> 2) != 1U);
    }

    if(addr == (tesla_powertrain ? 0x256 : 0x368)) {
      // Cruise state
      int cruise_state = (GET_BYTE(to_push, 1) >> 4);

      acc_main_on = (cruise_state == 1) ||  // STANDBY
        (cruise_state == 2) ||  // ENABLED
        (cruise_state == 3) ||  // STANDSTILL
        (cruise_state == 4) ||  // OVERRIDE
        (cruise_state == 6) ||  // PRE_FAULT
        (cruise_state == 7);    // PRE_CANCEL

      bool cruise_engaged = (cruise_state == 2) ||  // ENABLED
                            (cruise_state == 3) ||  // STANDSTILL
                            (cruise_state == 4) ||  // OVERRIDE
                            (cruise_state == 6) ||  // PRE_FAULT
                            (cruise_state == 7);    // PRE_CANCEL
      if (!tesla_preap) {
        pcm_cruise_check(cruise_engaged);
      }
    }

    if (tesla_preap && (addr == 0x118)) {
      tesla_preap_gear = (GET_BYTE(to_push, 1) >> 4) & 0x07;
      tesla_preap_gear_seen = true;
      if (tesla_preap_gear != 4) {
        pcm_cruise_check(false);
        tesla_preap_epas_inactive_timer_running = false;
      }
    }

    if (tesla_preap && (addr == 0x318)) {
      int d_fl = (GET_BYTE(to_push, 1) >> 4) & 0x03;
      int d_fr = (GET_BYTE(to_push, 1) >> 6) & 0x03;
      int d_rl = (GET_BYTE(to_push, 2) >> 6) & 0x03;
      int d_rr = (GET_BYTE(to_push, 3) >> 5) & 0x03;
      int d_ft = (GET_BYTE(to_push, 6) >> 2) & 0x03;
      int d_tr = (GET_BYTE(to_push, 5) >> 6) & 0x03;
      tesla_preap_doors_open = (d_fl == 1) || (d_fr == 1) || (d_rl == 1) ||
                                (d_rr == 1) || (d_ft == 1) || (d_tr == 1);
      tesla_preap_doors_seen = true;
      if (tesla_preap_doors_open) {
        pcm_cruise_check(false);
        tesla_preap_epas_inactive_timer_running = false;
      }
    }

    if (tesla_preap && (addr == 0x45)) {
      int lever = GET_BYTE(to_push, 0) & 0x3F;
      if (lever == 0) {
        tesla_preap_stalk_ready = true;
      } else if (lever == 2) {
        if (tesla_preap_stalk_ready && tesla_preap_gear_seen && tesla_preap_doors_seen &&
            (tesla_preap_gear == 4) && !tesla_preap_doors_open && !brake_pressed) {
          pcm_cruise_check(true);
          tesla_preap_epas_inactive_ts = microsecond_timer_get();
          tesla_preap_epas_inactive_timer_running = true;
        }
      } else if (lever == 1) {
        uint8_t counter = (GET_BYTE(to_push, 6) >> 4) & 0x0F;
        uint8_t crc = GET_BYTE(to_push, 7);
        bool spoof_echo = tesla_preap_spoof_cancel_pending &&
                          (counter == tesla_preap_spoof_cancel_counter) &&
                          (crc == tesla_preap_spoof_cancel_crc) &&
                          (get_ts_elapsed(microsecond_timer_get(), tesla_preap_spoof_cancel_ts) <= 100000U);
        if (spoof_echo) {
          tesla_preap_spoof_cancel_pending = false;
        } else {
          pcm_cruise_check(false);
          tesla_preap_epas_inactive_timer_running = false;
        }
      }
    }
  }

  if (bus == 2) {
    int das_control_addr = (tesla_powertrain ? 0x2bf : 0x2b9);
    if (tesla_longitudinal && (addr == das_control_addr)) {
      // "AEB_ACTIVE"
      tesla_stock_aeb = ((GET_BYTE(to_push, 2) & 0x03U) == 1U);
    }
  }

  if (tesla_preap) {
    // Brake cancels stock cruise but does not revoke an existing lateral
    // authorization. It still blocks a new stalk engagement above.
    bool preap_brake_pressed = brake_pressed;
    brake_pressed = false;
    generic_rx_checks(false);
    brake_pressed = preap_brake_pressed;
    brake_pressed_prev = preap_brake_pressed;
  } else if (tesla_powertrain) {
    // 0x2bf: DAS_control should not be received on bus 0
    generic_rx_checks((addr == 0x2bf) && (bus == 0));
  } else {
    // 0x488: DAS_steeringControl should not be received on bus 0
    generic_rx_checks(!tesla_preap && (addr == 0x488) && (bus == 0));
  }

}


static bool tesla_tx_hook(const CANPacket_t *to_send) {
  bool tx = true;
  int addr = GET_ADDR(to_send);
  bool violation = false;

  if(!tesla_powertrain && (addr == 0x488)) {
    // Steering control: (0.1 * val) - 1638.35 in deg.
    // We use 1/10 deg as a unit here
    int raw_angle_can = (((GET_BYTE(to_send, 0) & 0x7FU) << 8) | GET_BYTE(to_send, 1));
    int desired_angle = raw_angle_can - 16384;
    int steer_control_type = GET_BYTE(to_send, 2) >> 6;
    bool steer_control_enabled = (steer_control_type != 0) &&  // NONE
                                 (steer_control_type != 3);    // DISABLED

    if (steer_angle_cmd_checks(desired_angle, steer_control_enabled, TESLA_STEERING_LIMITS)) {
      violation = true;
    }
  }

  if (!tesla_powertrain && (addr == 0x45)) {
    // No button other than cancel can be sent by us
    int control_lever_status = (GET_BYTE(to_send, 0) & 0x3FU);
    if (control_lever_status != 1) {
      violation = true;
    } else if (tesla_preap) {
      tesla_preap_spoof_cancel_counter = (GET_BYTE(to_send, 6) >> 4) & 0x0F;
      tesla_preap_spoof_cancel_crc = GET_BYTE(to_send, 7);
      tesla_preap_spoof_cancel_ts = microsecond_timer_get();
      tesla_preap_spoof_cancel_pending = true;
    }
  }

  if (tesla_preap && (addr == 0x214)) {
    int epas_control_type = GET_BYTE(to_send, 0) & 0x07;
    if (epas_control_type > 1) {
      violation = true;
    }
  }

  if(addr == (tesla_powertrain ? 0x2bf : 0x2b9)) {
    // DAS_control: longitudinal control message
    if (tesla_longitudinal) {
      // No AEB events may be sent by openpilot
      int aeb_event = GET_BYTE(to_send, 2) & 0x03U;
      if (aeb_event != 0) {
        violation = true;
      }

      // Don't send messages when the stock AEB system is active
      if (tesla_stock_aeb) {
        violation = true;
      }

      // Don't allow any acceleration limits above the safety limits
      int raw_accel_max = ((GET_BYTE(to_send, 6) & 0x1FU) << 4) | (GET_BYTE(to_send, 5) >> 4);
      int raw_accel_min = ((GET_BYTE(to_send, 5) & 0x0FU) << 5) | (GET_BYTE(to_send, 4) >> 3);
      violation |= longitudinal_accel_checks(raw_accel_max, TESLA_LONG_LIMITS);
      violation |= longitudinal_accel_checks(raw_accel_min, TESLA_LONG_LIMITS);
    } else {
      violation = true;
    }
  }

  if (violation) {
    tx = false;
  }

  return tx;
}

static int tesla_fwd_hook(int bus_num, int addr) {
  int bus_fwd = -1;

  if (tesla_preap) {
    return bus_fwd;
  }

  if(bus_num == 0) {
    // Chassis/PT to autopilot
    bus_fwd = 2;
  }

  if(bus_num == 2) {
    // Autopilot to chassis/PT
    int das_control_addr = (tesla_powertrain ? 0x2bf : 0x2b9);

    bool block_msg = false;
    if (!tesla_powertrain && (addr == 0x488)) {
      block_msg = true;
    }

    if (tesla_longitudinal && (addr == das_control_addr) && !tesla_stock_aeb) {
      block_msg = true;
    }

    if(!block_msg) {
      bus_fwd = 0;
    }
  }

  return bus_fwd;
}

static safety_config tesla_init(uint16_t param) {
  tesla_powertrain = GET_FLAG(param, TESLA_FLAG_POWERTRAIN);
  tesla_longitudinal = GET_FLAG(param, TESLA_FLAG_LONGITUDINAL_CONTROL);
  tesla_raven = GET_FLAG(param, TESLA_FLAG_RAVEN);
  tesla_preap = GET_FLAG(param, TESLA_FLAG_PREAP);

  tesla_preap_gear = -1;
  tesla_preap_gear_seen = false;
  tesla_preap_doors_open = false;
  tesla_preap_doors_seen = false;
  tesla_preap_stalk_ready = false;
  tesla_preap_spoof_cancel_pending = false;
  tesla_preap_epas_inactive_timer_running = false;

  tesla_stock_aeb = false;

  safety_config ret;
  if (tesla_powertrain) {
    ret = BUILD_SAFETY_CFG(tesla_pt_rx_checks, TESLA_PT_TX_MSGS);
  } else if (tesla_preap) {
    ret = BUILD_SAFETY_CFG(tesla_preap_rx_checks, TESLA_TX_MSGS);
  } else if (tesla_raven) {
    ret = BUILD_SAFETY_CFG(tesla_raven_rx_checks, TESLA_TX_MSGS);
  } else {
    ret = BUILD_SAFETY_CFG(tesla_rx_checks, TESLA_TX_MSGS);
  }
  return ret;
}

const safety_hooks tesla_hooks = {
  .init = tesla_init,
  .rx = tesla_rx_hook,
  .tx = tesla_tx_hook,
  .fwd = tesla_fwd_hook,
};
