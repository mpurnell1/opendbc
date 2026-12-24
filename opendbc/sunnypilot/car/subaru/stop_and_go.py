"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

import copy
from enum import StrEnum

from opendbc.car import Bus, structs, DT_CTRL
from opendbc.car.can_definitions import CanData
from opendbc.car.subaru.values import SubaruFlags, subaru_bus_config

from opendbc.sunnypilot.car.subaru import subarucan_ext
from opendbc.sunnypilot.car.subaru.values_ext import SubaruFlagsSP
from opendbc.can.parser import CANParser

_SNG_ACC_MIN_DIST = 3
_SNG_ACC_MAX_DIST = 4.5


class SnGCarController:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    self.CP = CP
    self.CP_SP = CP_SP
    # The pedal spoofs wake stock ACC from its standstill hold. Under openpilot longitudinal the stop and the
    # pull-away are openpilot's own, except that a manual parking brake car's camera cancels cruise about four
    # seconds into a stop it made itself: that car keeps the Brake_Pedal keep-alive, and nothing else.
    self.manual_parking_brake = CP_SP.flags & SubaruFlagsSP.STOP_AND_GO_MANUAL_PARKING_BRAKE
    self.long = CP.openpilotLongitudinalControl
    self.enabled = CP_SP.flags & (SubaruFlagsSP.STOP_AND_GO | SubaruFlagsSP.STOP_AND_GO_MANUAL_PARKING_BRAKE) \
                   and (not self.long or self.manual_parking_brake)

    self.last_standstill_frame = 0
    self.epb_resume_frames_remaining = -1
    self.prev_close_distance = 0.0

  def update_epb_resume_sequence(self, should_resume: bool) -> bool:
    if self.manual_parking_brake:
      return False

    if should_resume:
      self.epb_resume_frames_remaining = 15

    send_resume = self.epb_resume_frames_remaining > 0
    if self.epb_resume_frames_remaining > 0:
      self.epb_resume_frames_remaining -= 1

    return send_resume

  def update_stop_and_go(self, CC: structs.CarControl, CS, frame: int) -> bool:
    """
    Manages stop-and-go functionality for adaptive cruise control (ACC).

    Args:
        CC: Car control data
        CS: Car state data
        frame: Current frame number

    Returns:
        bool: True if resume command should be sent, False otherwise
    """

    # under openpilot longitudinal the camera stops for a lead of its own, seen or not by openpilot
    if not CC.enabled or not (CC.hudControl.leadVisible or self.long):
      return False

    close_distance = CS.es_distance_msg["Close_Distance"]
    in_standstill = CS.out.standstill

    if not in_standstill:
      self.last_standstill_frame = frame

    # Check if we've been in standstill long enough
    mpb_standstill_timers = (0.75, 0.8) if self.CP.flags & SubaruFlags.PREGLOBAL else (0.5, 0.55)
    standstill_duration = (frame - self.last_standstill_frame) * DT_CTRL
    in_standstill_hold = standstill_duration > mpb_standstill_timers[0]
    if (frame - self.last_standstill_frame) * DT_CTRL >= mpb_standstill_timers[1]:
      self.last_standstill_frame = frame

    # Car state distance-based conditions (EPB only)
    in_resume_distance = _SNG_ACC_MIN_DIST < close_distance < _SNG_ACC_MAX_DIST
    distance_increasing = close_distance > self.prev_close_distance
    distance_resume_allowed = in_resume_distance and distance_increasing

    if self.manual_parking_brake:
      # Manual parking brake: Direct resume when the standstill hold threshold is reached to prevent ACC fault
      send_resume = in_standstill_hold
    else:
      # EPB: Resume sequence with trigger on distance with lead car increasing
      should_resume = CS.out.standstill and distance_resume_allowed
      send_resume = self.update_epb_resume_sequence(should_resume)

    self.prev_close_distance = close_distance

    return send_resume

  def create_stop_and_go(self, packer, CC: structs.CarControl, CS, frame: int) -> list[CanData]:
    can_sends = []

    if not self.enabled:
      return can_sends

    send_resume = self.update_stop_and_go(CC, CS, frame)

    # under openpilot longitudinal the camera's Throttle is camera_copies.py's
    if not self.long:
      can_sends.append(subarucan_ext.create_throttle(packer, self.CP, CS.throttle_msg, send_resume and not self.manual_parking_brake))

    if frame % 2 == 0:
      # the car sends Brake_Pedal a little under 50 Hz: a counter taken from its last frame repeats or skips against ours
      counter = frame // 2 if self.long else None
      can_sends.append(subarucan_ext.create_brake_pedal(packer, self.CP, CS.brake_pedal_msg, send_resume and self.manual_parking_brake, counter))

    return can_sends


class SnGCarState:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    self.CP = CP
    self.CP_SP = CP_SP
    self._sng_pt_bus = subaru_bus_config(CP.flags).pt_bus

    self.brake_pedal_msg: dict[str, float] = {}
    self.throttle_msg: dict[str, float] = {}
    self.brake_status_msg: dict[str, float] = {}

  def update_sng(self, ret: structs.CarState, can_parsers: dict[StrEnum, CANParser]) -> None:
    cp = can_parsers[Bus.pt]

    self.brake_pedal_msg = copy.copy(cp.vl["Brake_Pedal"])
    # only the camera copies echo Brake_Status, under openpilot longitudinal on global gen1, where it
    # rides the main bus; the parser adds a message on first read and stays invalid until one arrives,
    # so gen2 (alt bus) and pre-global (no such message) must never ask for it here
    if self.CP.openpilotLongitudinalControl and not self.CP.flags & SubaruFlags.PREGLOBAL:
      cp_brakes = can_parsers[self._sng_pt_bus]
      self.brake_status_msg = copy.copy(cp_brakes.vl["Brake_Status"])

    if not self.CP.flags & SubaruFlags.HYBRID:
      self.throttle_msg = copy.copy(cp.vl["Throttle"])
