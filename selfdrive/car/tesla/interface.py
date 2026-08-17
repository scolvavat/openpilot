#!/usr/bin/env python3
from cereal import car
from panda import Panda
from openpilot.selfdrive.car.tesla.values import CANBUS, CAR
from openpilot.selfdrive.car import get_safety_config
from openpilot.selfdrive.car.interfaces import CarInterfaceBase


class CarInterface(CarInterfaceBase):
  @staticmethod
  def _get_params(ret, candidate, fingerprint, car_fw, experimental_long, docs, frogpilot_toggles):
    ret.carName = "tesla"

    # The custom pre-AP integration has dedicated stalk engagement and Panda
    # authorization. Other Tesla platforms retain the upstream passive mode.
    ret.dashcamOnly = candidate != CAR.TESLA_MODEL_S_PREAP

    ret.steerControlType = car.CarParams.SteerControlType.angle

    ret.longitudinalActuatorDelay = 0.5 # s
    ret.radarTimeStep = (1.0 / 8) # 8Hz

    # Check if we have messages on an auxiliary panda, and that 0x2bf (DAS_control) is present on the AP powertrain bus
    # If so, we assume that it is connected to the longitudinal harness.
    flags = (Panda.FLAG_TESLA_RAVEN if candidate == CAR.TESLA_MODELS_RAVEN else 0)
    if candidate == CAR.TESLA_MODEL_S_PREAP:
      ret.openpilotLongitudinalControl = False
      ret.pcmCruise = False
      ret.radarUnavailable = True
      flags |= 8
      ret.safetyConfigs = [get_safety_config(car.CarParams.SafetyModel.tesla, flags)]
    elif (CANBUS.autopilot_powertrain in fingerprint.keys()) and (0x2bf in fingerprint[CANBUS.autopilot_powertrain].keys()):
      ret.openpilotLongitudinalControl = not frogpilot_toggles.disable_openpilot_long
      flags |= Panda.FLAG_TESLA_LONG_CONTROL
      ret.safetyConfigs = [
        get_safety_config(car.CarParams.SafetyModel.tesla, flags),
        get_safety_config(car.CarParams.SafetyModel.tesla, flags | Panda.FLAG_TESLA_POWERTRAIN),
      ]
    else:
      ret.openpilotLongitudinalControl = False
      ret.safetyConfigs = [get_safety_config(car.CarParams.SafetyModel.tesla, flags)]

    ret.steerLimitTimer = 1.0
    ret.steerActuatorDelay = 0.25
    return ret

  def _update(self, c, frogpilot_toggles):
    ret, fp_ret = self.CS.update(self.cp, self.cp_cam, frogpilot_toggles)

    if self.CP.carFingerprint == CAR.TESLA_MODEL_S_PREAP:
      ret.events = self.create_common_events(ret, pcm_enable=False, enable_buttons=(car.CarState.ButtonEvent.Type.setCruise,)).to_msg()
    else:
      ret.events = self.create_common_events(ret).to_msg()

    return ret, fp_ret
