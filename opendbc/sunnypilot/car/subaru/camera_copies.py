"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

import numpy as np

from opendbc.car import structs, DT_CTRL
from opendbc.car.can_definitions import CanData
from opendbc.car.subaru.values import CAR, CanBus, CarControllerParams, SubaruFlags

from opendbc.sunnypilot.car.subaru import subarucan_ext
from opendbc.sunnypilot.car.subaru.values_ext import SubaruFlagsSP

# The camera's ACC stays engaged under openpilot longitudinal (it reads the cruise switch by a path the
# harness never sees) and faults about half a second after the car's response stops matching its
# command: the brake module's ES_Brake echo, and the ECM's cruise throttle. Each copy below replaces
# that car message on the camera bus (the safety model blocks the real one) so the camera sees the
# response its own command would have produced. The driver's pedals in the copies stay real.
BRAKE_STATUS_STEP = 2  # 50 Hz
THROTTLE_STEP = 1      # 100 Hz

# The ECM's Throttle_Cruise against the camera's Cruise_Throttle, medians of 703k steady stock
# frames on the Forester
THROTTLE_CRUISE_BP = [808, 1818, 2000, 2200, 2400, 2600, 2800, 3000, 3200, 3450, 3900]
THROTTLE_CRUISE_V = [0, 2, 15, 20, 23, 28, 35, 45, 56, 63, 87]

# Each engine answers the same camera command with its own number: the median car of comma's public
# segments, pedal up, at the breakpoints above (the 2.0 and 2.5 Crosstrek part above 3000)
THROTTLE_CRUISE_V_BY_CAR = {
  CAR.SUBARU_IMPREZA_2020: [0, 0, 20, 28, 41, 48, 55, 64, 85, 136, 136],
  CAR.SUBARU_IMPREZA: [0, 0, 13, 23, 40, 47, 56, 64, 86, 134, 134],
  CAR.SUBARU_ASCENT: [0, 0, 3, 14, 21, 26, 31, 37, 43, 52, 70],
  # 2020-22 Outback/Legacy 2.5L NA (25 public cars, FW bytes 22 60 / 22 61)
  CAR.SUBARU_OUTBACK: [0, 0, 24, 32, 41, 49, 56, 63, 76, 113, 161],
  CAR.SUBARU_OUTBACK_2023: [0, 0, 24, 32, 41, 49, 56, 63, 76, 113, 161],
  CAR.SUBARU_LEGACY: [0, 0, 24, 32, 41, 49, 56, 63, 76, 113, 161],
  # a 2025 Impreza, a 2025 Crosstrek within 5 of it
  CAR.SUBARU_CROSSTREK_2025: [0, 0, 27, 36, 43, 50, 57, 63, 76, 105, 105],
  # a 2023 Ascent (stock cruise, pedal up)
  CAR.SUBARU_ASCENT_2023: [0, 1, 14, 35, 40, 46, 51, 52, 60, 73, 95],
}

# 2020-22 Outback/Legacy 2.4L Turbo XT (22 public cars, FW bytes 2c a0 / 2c a2)
OUTBACK_XT_THROTTLE_CRUISE_V = [0, 0, 18, 29, 36, 42, 50, 57, 65, 77, 100]

# The camera holds the car at a standstill on its own brake until the driver taps the gas or RESUME;
# openpilot pulling away under that hold is the one disagreement the copies cannot hide, so the copy
# carries the stock stop-and-go gas tap first and the camera releases the hold itself.
#
# The tap only goes out once openpilot is really leaving: its own brake released and real throttle
# commanded. A tap with nothing behind it is a frame the camera can tell is false, and it faults on
# it about a quarter second later (2026-09-22): the driver's own press moves Throttle_Combo and the
# engine with the pedal, so the copy carries all three, and the tap holds until the car is moving
# rather than for a fixed time.
GAS_TAP_PEDAL = 5
GAS_TAP_MAX_FRAMES = int(2.0 / DT_CTRL)


class CameraCopiesController:
  brake_last: int
  throttle_last: int

  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    self.camera_echo = bool(CP_SP.flags & SubaruFlagsSP.CAMERA_ECHO)
    dual_panda = bool(CP.flags & SubaruFlags.DUAL_PANDA)
    self.echo_bus = CanBus.alt if dual_panda else CanBus.camera
    self.brake_msg_name = "ES_Bridge_Echo_Brake" if dual_panda else "Brake_Status"
    self.throttle_msg_name = "ES_Bridge_Echo_Throttle" if dual_panda else "Throttle"
    if CP.carFingerprint in (CAR.SUBARU_OUTBACK, CAR.SUBARU_OUTBACK_2023, CAR.SUBARU_LEGACY) and CP.flags & SubaruFlags.ENGINE_TURBO:
      self.throttle_cruise_v = OUTBACK_XT_THROTTLE_CRUISE_V
    else:
      self.throttle_cruise_v = THROTTLE_CRUISE_V_BY_CAR.get(CP.carFingerprint, THROTTLE_CRUISE_V)
    self.gas_tap_frames = 0

  def create_camera_copies(self, packer, CC: structs.CarControl, CS, frame: int) -> list[CanData]:
    can_sends = []
    if not self.camera_echo:
      return can_sends

    cam_brake_active = CS.es_brake_msg["Cruise_Brake_Active"]
    if frame % BRAKE_STATUS_STEP == 0:
      can_sends.append(subarucan_ext.create_brake_status(packer, frame // BRAKE_STATUS_STEP, CS.brake_status_msg, cam_brake_active,
                                                         bus=self.echo_bus, msg_name=self.brake_msg_name))

    leaving_the_hold = CC.longActive and CS.out.standstill and cam_brake_active and \
                       self.brake_last == 0 and self.throttle_last > CarControllerParams.THROTTLE_INACTIVE
    self.gas_tap_frames = min(self.gas_tap_frames + 1, GAS_TAP_MAX_FRAMES) if leaving_the_hold else 0
    gas_tap = 0 < self.gas_tap_frames < GAS_TAP_MAX_FRAMES

    throttle_cruise = int(round(np.interp(CS.es_distance_msg["Cruise_Throttle"], THROTTLE_CRUISE_BP, self.throttle_cruise_v)))
    can_sends.append(subarucan_ext.create_throttle_echo(packer, frame, CS.throttle_msg, throttle_cruise,
                                                        GAS_TAP_PEDAL if gas_tap else 0,
                                                        bus=self.echo_bus, msg_name=self.throttle_msg_name))

    return can_sends
