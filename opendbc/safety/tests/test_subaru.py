#!/usr/bin/env python3
import enum
import unittest

import numpy as np

from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.subaru.carcontroller import get_safety_CP
from opendbc.car.subaru.values import CAR, CarControllerParams, SubaruSafetyFlags, long_tune
from opendbc.car.subaru.interface import CarInterface
from opendbc.sunnypilot.car.subaru.values_ext import SubaruSafetyFlagsSP
from opendbc.car.structs import CarParams, CarControl, CarControlSP, CarState
from opendbc.car.vehicle_model import VehicleModel
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.common as common
from functools import partial
class SubaruMsg(enum.IntEnum):
  Brake_Status      = 0x13c
  CruiseControl     = 0x240
  Throttle          = 0x40
  Brake_Pedal       = 0x139
  Steering_Torque   = 0x119
  Wheel_Speeds      = 0x13a
  ES_LKAS           = 0x122
  ES_LKAS_ANGLE     = 0x124
  ES_Brake          = 0x220
  ES_Distance       = 0x221
  ES_Status         = 0x222
  ES_Bridge_Cam_Brake = 0x223
  ES_Bridge_Cam_Status = 0x225
  ES_Bridge_Echo_Brake = 0x226
  ES_Bridge_Echo_Throttle = 0x227
  ES_Distance_2     = 0x22c
  ES_Bridge_Heartbeat = 0x22e
  ES_Bridge_Status  = 0x22f
  ES_DashStatus     = 0x321
  ES_LKAS_State     = 0x322
  ES_Infotainment   = 0x323
  ES_UDS_Request    = 0x787
  ES_HighBeamAssist = 0x22A
  ES_STATIC_1       = 0x325
  ES_STATIC_2       = 0x121
SUBARU_MAIN_BUS = 0
SUBARU_ALT_BUS  = 1
SUBARU_CAM_BUS  = 2


def lkas_tx_msgs(alt_bus, lkas_msg=SubaruMsg.ES_LKAS):
  return [[lkas_msg,                    SUBARU_MAIN_BUS],
          [SubaruMsg.ES_Distance,       alt_bus],
          [SubaruMsg.ES_DashStatus,     SUBARU_MAIN_BUS],
          [SubaruMsg.ES_LKAS_State,     SUBARU_MAIN_BUS],
          [SubaruMsg.ES_Infotainment,   SUBARU_MAIN_BUS]]


def long_tx_msgs(alt_bus):
  return [[SubaruMsg.ES_Brake,          alt_bus],
          [SubaruMsg.ES_Status,         alt_bus]]


def gen2_long_additional_tx_msgs():
  return [[SubaruMsg.ES_UDS_Request,    SUBARU_CAM_BUS],
          [SubaruMsg.ES_HighBeamAssist, SUBARU_MAIN_BUS],
          [SubaruMsg.ES_STATIC_1,       SUBARU_MAIN_BUS],
          [SubaruMsg.ES_STATIC_2,       SUBARU_MAIN_BUS]]


def dual_panda_tx_msgs(lkas_msg=SubaruMsg.ES_LKAS, camera_brake=False):
  base = [[lkas_msg,                  SUBARU_MAIN_BUS],
          [SubaruMsg.ES_DashStatus,   SUBARU_MAIN_BUS],
          [SubaruMsg.ES_LKAS_State,   SUBARU_MAIN_BUS],
          [SubaruMsg.ES_Infotainment, SUBARU_MAIN_BUS]]
  alt_long = [[SubaruMsg.ES_Distance, SUBARU_ALT_BUS],
              [SubaruMsg.ES_Distance_2 if camera_brake else SubaruMsg.ES_Brake, SUBARU_ALT_BUS],
              [SubaruMsg.ES_Status, SUBARU_ALT_BUS],
              [SubaruMsg.ES_Bridge_Echo_Brake, SUBARU_ALT_BUS],
              [SubaruMsg.ES_Bridge_Echo_Throttle, SUBARU_ALT_BUS],
              [SubaruMsg.ES_Bridge_Heartbeat, SUBARU_ALT_BUS]]
  return base + alt_long


LINK_TO_CAR = 0x1FFF2000
LINK_FROM_CAM = 0x1FFF1000
LINK_ADDRS = [*range(LINK_FROM_CAM, LINK_FROM_CAM + 0x800), *range(LINK_TO_CAR, LINK_TO_CAR + 0x800)]


def steering_panda_tx_msgs():
  return [[LINK_TO_CAR | addr, SUBARU_ALT_BUS] for addr in (0, SubaruMsg.ES_LKAS, SubaruMsg.ES_LKAS_ANGLE, SubaruMsg.ES_DashStatus,
                                                            SubaruMsg.ES_LKAS_State, SubaruMsg.ES_Infotainment)]


def fwd_blacklisted_addr(lkas_msg=SubaruMsg.ES_LKAS):
  return {SUBARU_CAM_BUS: [lkas_msg, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State, SubaruMsg.ES_Infotainment]}


class TestSubaruSafetyBase(common.CarSafetyTest):
  DBC = "subaru_global_2017_generated"
  SAFETY_MODEL = CarParams.SafetyModel.subaru

  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                                               SubaruMsg.ES_Infotainment)}
  FWD_BLACKLISTED_ADDRS = fwd_blacklisted_addr()

  MAX_RT_DELTA = 940

  DRIVER_TORQUE_ALLOWANCE = 60
  DRIVER_TORQUE_FACTOR = 50

  ALT_MAIN_BUS = SUBARU_MAIN_BUS

  INACTIVE_GAS = 1818

  def _torque_driver_msg(self, torque):
    values = {"Steer_Torque_Sensor": torque}
    return self.packer.make_can_msg_safety("Steering_Torque", 0, values)

  def _speed_msg(self, speed):
    values = {s: speed for s in ["FR", "FL", "RR", "RL"]}
    return self.packer.make_can_msg_safety("Wheel_Speeds", self.ALT_MAIN_BUS, values)

  def _user_brake_msg(self, brake):
    values = {"Brake": brake}
    return self.packer.make_can_msg_safety("Brake_Status", self.ALT_MAIN_BUS, values)

  def _user_gas_msg(self, gas):
    values = {"Throttle_Pedal": gas}
    return self.packer.make_can_msg_safety("Throttle", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"Cruise_Activated": enable}
    return self.packer.make_can_msg_safety("CruiseControl", self.ALT_MAIN_BUS, values)

  def _lkas_button_msg(self, lkas_pressed=False, lkas_hud=0):
    values = {"LKAS_Dash_State": 2 if lkas_pressed else lkas_hud}
    return self.packer.make_can_msg_safety("ES_LKAS_State", SUBARU_CAM_BUS, values)

  def test_enable_control_allowed_with_mads_button(self):
    for enable_mads in (True, False):
      with self.subTest("enable_mads", mads_enabled=enable_mads):
        for mads_button_press in range(4):
          with self.subTest("mads_button_press", button_state=mads_button_press):
            self.safety.set_mads_params(enable_mads, False, False)

            self._rx(self._lkas_button_msg(False, mads_button_press))
            self.assertEqual(enable_mads and mads_button_press in range(1, 4),
                             self.safety.get_controls_allowed_lateral())

  def test_lkas_button_reengages_after_a_heartbeat_disengage(self):
    self.safety.set_mads_params(True, False, False)
    for _ in range(3):
      self.assertTrue(self._rx(self._lkas_button_msg(False, 0)))
      self.assertFalse(self.safety.get_controls_allowed_lateral())
      self.assertTrue(self._rx(self._lkas_button_msg(False, 1)))
      self.assertTrue(self.safety.get_controls_allowed_lateral())

      self.safety.set_heartbeat_engaged_mads(False)
      for _ in range(3):
        self.safety.mads_heartbeat_check()
      self.assertFalse(self.safety.get_controls_allowed_lateral())


class TestSubaruStockLongitudinalSafetyBase(TestSubaruSafetyBase):
  def _cancel_msg(self, cancel, cruise_throttle=0):
    values = {"Cruise_Cancel": cancel, "Cruise_Throttle": cruise_throttle}
    return self.packer.make_can_msg_safety("ES_Distance", self.ALT_MAIN_BUS, values)

  def test_cancel_message(self):
    # test that we can only send the cancel message (ES_Distance) with inactive throttle (1818) and Cruise_Cancel=1
    for cancel in [True, False]:
      self._generic_limit_safety_check(partial(self._cancel_msg, cancel), self.INACTIVE_GAS, self.INACTIVE_GAS, 0, 2**12, 1, self.INACTIVE_GAS, cancel)

  def test_epb_blocked_while_moving(self):
    self._rx(self._speed_msg(0))
    epb_msg = self.packer.make_can_msg_safety("ES_Distance", self.ALT_MAIN_BUS,
                                              {"Cruise_Throttle": self.INACTIVE_GAS, "Cruise_Cancel": 1, "Cruise_EPB": 1})
    self.assertTrue(self._tx(epb_msg))
    self._rx(self._speed_msg(5))
    self.assertFalse(self._tx(epb_msg))
class TestSubaruLongitudinalSafetyBase(TestSubaruSafetyBase, common.LongitudinalGasBrakeSafetyTest):
  MIN_GAS = 808
  INACTIVE_GAS = 1818
  MAX_POSSIBLE_GAS = 2**13

  # Mirrors SUBARU_MAX_GAS_LOOKUP in opendbc/safety/modes/subaru.h. The gas ceiling is speed
  # dependent, so there is no single MAX_GAS: the generic limit test gets whatever the curve allows
  # at the speed that test runs at, which is a standstill.
  MAX_GAS_BP = [0., 15., 29.]
  MAX_GAS_V = [2618., 3514., 4250.]
  ABSOLUTE_MAX_GAS = 4100

  MIN_BRAKE = 0
  MAX_BRAKE = 600
  MAX_POSSIBLE_BRAKE = 2**16

  MIN_RPM = 0
  MAX_RPM = 3600
  MAX_POSSIBLE_RPM = 2**13

  FWD_BLACKLISTED_ADDRS = {2: [SubaruMsg.ES_LKAS, SubaruMsg.ES_Brake, SubaruMsg.ES_Distance,
                               SubaruMsg.ES_Status, SubaruMsg.ES_DashStatus,
                               SubaruMsg.ES_LKAS_State, SubaruMsg.ES_Infotainment]}

  @classmethod
  def _max_gas_at(cls, speed):
    """What the safety model should allow at `speed` m/s, including its 1 m/s upward fudge."""
    # the speed the panda decodes: wheel speeds in 0.057 km/h counts, kept to the mm/s
    seen = round(round(speed * CV.MS_TO_KPH / 0.057) * 0.057 * CV.KPH_TO_MS * 1000) / 1000
    y = np.interp(seen + 1., cls.MAX_GAS_BP, cls.MAX_GAS_V)
    return min(int(y), cls.ABSOLUTE_MAX_GAS)

  def setUp(self):
    super().setUp()
    # The generic gas test sweeps a flat range, so pin it to the ceiling at the speed it runs at.
    self.MAX_GAS = self._max_gas_at(0.)

  def _set_speed(self, speed):
    # vehicle_speed keeps the last 6 samples and the hook reads .max, so flush the whole window
    for _ in range(6):
      self.assertTrue(self._rx(self._speed_msg(speed * CV.MS_TO_KPH)))

  def test_gas_ceiling_follows_speed(self):
    """The ceiling tracks the measured 2.0 m/s^2 envelope rather than a flat count."""
    self.safety.set_controls_allowed(True)
    for speed in (0., 5., 10., 15., 20., 25., 29., 35.):
      with self.subTest(speed=speed):
        self._set_speed(speed)
        limit = self._max_gas_at(speed)
        self.assertTrue(self._tx(self._send_gas_msg(limit)), f"{limit} should be allowed at {speed} m/s")
        self.assertFalse(self._tx(self._send_gas_msg(limit + 1)), f"{limit + 1} should be refused at {speed} m/s")

  def test_gas_ceiling_never_exceeds_absolute(self):
    """However fast the car is going, 4100 is the end of it."""
    self.safety.set_controls_allowed(True)
    self._set_speed(60.)                       # far beyond the last breakpoint
    self.assertTrue(self._tx(self._send_gas_msg(self.ABSOLUTE_MAX_GAS)))
    self.assertFalse(self._tx(self._send_gas_msg(self.ABSOLUTE_MAX_GAS + 1)))

  def test_gas_ceiling_is_tightest_at_a_standstill(self):
    """The curve binds hardest from rest, where a given count buys the most acceleration: 3400
    counts is inside the absolute ceiling but well above what 2.0 m/s^2 needs at 0 m/s."""
    self.safety.set_controls_allowed(True)
    self._set_speed(0.)
    self.assertFalse(self._tx(self._send_gas_msg(3400)))

  def test_epb_blocked_while_moving(self):
    self.safety.set_controls_allowed(True)
    self._set_speed(0.)
    epb_msg = self.packer.make_can_msg_safety("ES_Distance", self.ALT_MAIN_BUS, {"Cruise_Throttle": self.INACTIVE_GAS, "Cruise_EPB": 1})
    self.assertTrue(self._tx(epb_msg))
    self._set_speed(5.)
    self.assertFalse(self._tx(epb_msg))

  def test_rpm_safety_check(self):
    self._generic_limit_safety_check(self._send_rpm_msg, self.MIN_RPM, self.MAX_RPM, 0, self.MAX_POSSIBLE_RPM, 1)

  def _send_brake_msg(self, brake, aeb_status=0):
    values = {"Brake_Pressure": brake, "AEB_Status": aeb_status}
    return self.packer.make_can_msg_safety("ES_Brake", self.ALT_MAIN_BUS, values)

  def _send_gas_msg(self, gas):
    values = {"Cruise_Throttle": gas}
    return self.packer.make_can_msg_safety("ES_Distance", self.ALT_MAIN_BUS, values)

  def _send_rpm_msg(self, rpm):
    values = {"Cruise_RPM": rpm}
    return self.packer.make_can_msg_safety("ES_Status", self.ALT_MAIN_BUS, values)

  def _cam_brake_msg(self, aeb_status, brake, active=0):
    # its own packer: the camera's counter sequence is independent of openpilot's ES_Brake
    if not hasattr(self, "cam_packer"):
      self.cam_packer = common.CANPackerSafety("subaru_global_2017_generated")
    values = {"AEB_Status": aeb_status, "Brake_Pressure": brake, "Cruise_Brake_Active": active}
    return self.cam_packer.make_can_msg_safety("ES_Brake", SUBARU_CAM_BUS, values)


class TestSubaruTorqueSafetyBase(TestSubaruSafetyBase, common.DriverTorqueSteeringSafetyTest, common.SteerRequestCutSafetyTest):
  MAX_RATE_UP = 50
  MAX_RATE_DOWN = 70
  MAX_TORQUE_LOOKUP = [0], [2047]

  # Safety around steering req bit
  MIN_VALID_STEERING_FRAMES = 7
  MAX_INVALID_STEERING_FRAMES = 1
  STEER_STEP = 2

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"LKAS_Output": torque, "LKAS_Request": steer_req}
    return self.packer.make_can_msg_safety("ES_LKAS", SUBARU_MAIN_BUS, values)
class TestSubaruGen1TorqueStockLongitudinalSafety(TestSubaruStockLongitudinalSafetyBase, TestSubaruTorqueSafetyBase):
  TX_MSGS = lkas_tx_msgs(SUBARU_MAIN_BUS)
class TestSubaruGen1TorqueStopAndGoSafety(TestSubaruGen1TorqueStockLongitudinalSafety):
  _safety_param_sp = SubaruSafetyFlagsSP.STOP_AND_GO

  TX_MSGS = lkas_tx_msgs(SUBARU_MAIN_BUS) + [[SubaruMsg.Throttle, SUBARU_CAM_BUS], [SubaruMsg.Brake_Pedal, SUBARU_CAM_BUS]]
  RELAY_MALFUNCTION_ADDRS = {**TestSubaruSafetyBase.RELAY_MALFUNCTION_ADDRS, SUBARU_CAM_BUS: (SubaruMsg.Throttle, SubaruMsg.Brake_Pedal)}
  FWD_BLACKLISTED_ADDRS = {**fwd_blacklisted_addr(), SUBARU_MAIN_BUS: [SubaruMsg.Throttle, SubaruMsg.Brake_Pedal]}


class TestSubaruGen2TorqueSafetyBase(TestSubaruTorqueSafetyBase):
  ALT_MAIN_BUS = SUBARU_ALT_BUS

  MAX_RATE_UP = 35
  MAX_RATE_DOWN = 50
  MAX_TORQUE_LOOKUP = [0], [1500]
class TestSubaruGen2TorqueStockLongitudinalSafety(TestSubaruStockLongitudinalSafetyBase, TestSubaruGen2TorqueSafetyBase):
  SAFETY_PARAM = SubaruSafetyFlags.GEN2

  TX_MSGS = lkas_tx_msgs(SUBARU_ALT_BUS)
class TestSubaruGen1LongitudinalSafety(TestSubaruLongitudinalSafetyBase, TestSubaruTorqueSafetyBase):
  SAFETY_PARAM = SubaruSafetyFlags.LONG
  TX_MSGS = lkas_tx_msgs(SUBARU_MAIN_BUS) + long_tx_msgs(SUBARU_MAIN_BUS)

  def _cam_brake_forwarded(self):
    return self.safety.safety_fwd_hook(SUBARU_CAM_BUS, SubaruMsg.ES_Brake) == SUBARU_MAIN_BUS

  def _cam_status_forwarded(self):
    return self.safety.safety_fwd_hook(SUBARU_CAM_BUS, SubaruMsg.ES_Status) == SUBARU_MAIN_BUS

  def _cam_distance_forwarded(self):
    return self.safety.safety_fwd_hook(SUBARU_CAM_BUS, SubaruMsg.ES_Distance) == SUBARU_MAIN_BUS

  def test_stock_aeb_passthrough(self):
    """The camera's ES_Distance, ES_Brake and ES_Status are forwarded and openpilot's refused, from the
    camera claiming AEB with at least openpilot's brake until its event has ended and it asks no more
    than openpilot."""
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._send_brake_msg(100)))

    self.assertTrue(self._rx(self._cam_brake_msg(0, 0)))
    self.assertFalse(self._cam_brake_forwarded())
    self.assertFalse(self._cam_status_forwarded())
    self.assertFalse(self._cam_distance_forwarded())
    self.assertTrue(self._tx(self._send_brake_msg(100)))
    self.assertTrue(self._tx(self._send_rpm_msg(1000)))
    self.assertTrue(self._tx(self._send_gas_msg(self.INACTIVE_GAS + 1)))

    # a weaker stock request never replaces a stronger one of ours
    self.assertTrue(self._rx(self._cam_brake_msg(8, 50)))
    self.assertFalse(self._cam_brake_forwarded())
    self.assertTrue(self._tx(self._send_brake_msg(100)))

    # nor does a status without pressure, even against no brake of ours
    self.assertTrue(self._tx(self._send_brake_msg(0)))
    self.assertTrue(self._rx(self._cam_brake_msg(8, 0)))
    self.assertFalse(self._cam_brake_forwarded())
    # a single count of pressure with AEB active opens the latch against zero brake of ours
    self.assertTrue(self._rx(self._cam_brake_msg(8, 1)))
    self.assertTrue(self._cam_brake_forwarded())
    self.assertTrue(self._rx(self._cam_brake_msg(0, 0)))
    self.assertFalse(self._cam_brake_forwarded())
    self.assertTrue(self._tx(self._send_brake_msg(100)))

    # unrelated alternative experience bits leave stock AEB passthrough enabled
    self.safety.set_alternative_experience(1)
    self.assertTrue(self._rx(self._cam_brake_msg(8, 300)))
    self.assertTrue(self._cam_brake_forwarded())
    self.assertTrue(self._rx(self._cam_brake_msg(0, 0)))
    self.assertFalse(self._cam_brake_forwarded())
    self.safety.set_alternative_experience(0)

    for aeb_status in (8, 4, 12):
      with self.subTest(aeb_status=aeb_status):
        self.assertTrue(self._rx(self._cam_brake_msg(aeb_status, 300)))
        self.assertTrue(self._cam_brake_forwarded())
        self.assertTrue(self._cam_status_forwarded())
        self.assertTrue(self._cam_distance_forwarded())
        self.assertFalse(self._tx(self._send_brake_msg(100)))
        self.assertFalse(self._tx(self._send_rpm_msg(0)))
        self.assertFalse(self._tx(self._send_gas_msg(self.INACTIVE_GAS)))
        # latched: the camera easing off mid-event does not hand the brake back
        self.assertTrue(self._rx(self._cam_brake_msg(aeb_status, 10)))
        self.assertTrue(self._cam_brake_forwarded())
        self.assertFalse(self._tx(self._send_brake_msg(100)))
        # nor does the event ending while the camera still asks for more than we do
        self.assertTrue(self._rx(self._cam_brake_msg(0, 150)))
        self.assertTrue(self._cam_brake_forwarded())
        self.assertFalse(self._tx(self._send_brake_msg(100)))
        self.assertTrue(self._rx(self._cam_brake_msg(0, 100)))
        self.assertFalse(self._cam_brake_forwarded())
        self.assertFalse(self._cam_status_forwarded())
        self.assertFalse(self._cam_distance_forwarded())
        self.assertTrue(self._tx(self._send_brake_msg(100)))
        self.assertTrue(self._tx(self._send_rpm_msg(1000)))
        self.assertTrue(self._tx(self._send_gas_msg(self.INACTIVE_GAS + 1)))

  def _cam_warning_msg(self, lkas_alert=0, lkas_alert_msg=0):
    values = {"LKAS_Alert": lkas_alert, "LKAS_Alert_Msg": lkas_alert_msg}
    return self.packer.make_can_msg_safety("ES_LKAS_State", SUBARU_CAM_BUS, values)

  def test_collision_warning_forwards_the_precharge(self):
    """The camera brakes during its warning stage with AEB_Status still 0, and the brake module acts
    on it, so the warning opens the latch on the same terms as the status."""
    self.safety.set_controls_allowed(True)
    for alert, alert_msg in ((1, 0), (2, 0), (5, 0), (0, 6)):
      with self.subTest(alert=alert, alert_msg=alert_msg):
        self.assertTrue(self._tx(self._send_brake_msg(0)))
        self.assertTrue(self._rx(self._cam_warning_msg()))
        self.assertTrue(self._rx(self._cam_brake_msg(0, 100)))
        self.assertFalse(self._cam_brake_forwarded())

        self.assertTrue(self._rx(self._cam_warning_msg(alert, alert_msg)))
        self.assertTrue(self._rx(self._cam_brake_msg(0, 100)))
        self.assertTrue(self._cam_brake_forwarded())
        self.assertFalse(self._tx(self._send_brake_msg(100)))

        # the warning ending releases it only once the camera asks no more than openpilot
        self.assertTrue(self._rx(self._cam_warning_msg()))
        self.assertTrue(self._rx(self._cam_brake_msg(0, 100)))
        self.assertFalse(self._cam_brake_forwarded())
        self.assertTrue(self._tx(self._send_brake_msg(0)))

  def test_ordinary_camera_braking_is_not_forwarded(self):
    # the camera's own ACC braking carries no warning, whatever it asks for
    self.assertTrue(self._rx(self._pcm_status_msg(True)))
    self.assertTrue(self._rx(self._cam_warning_msg()))
    for brake in (100, 346, 579):
      self.assertTrue(self._rx(self._cam_brake_msg(0, brake, active=1)))
      self.assertFalse(self._cam_brake_forwarded(), brake)

  def test_precharge_with_cruise_off_is_forwarded(self):
    """The camera's pre-charge can arrive after its warning has cleared, with AEB_Status still 0; with
    the car's cruise off a brake of its own is pre-collision and opens the latch on the same terms."""
    self.assertTrue(self._rx(self._pcm_status_msg(False)))
    self.assertTrue(self._rx(self._cam_warning_msg()))
    self.assertTrue(self._rx(self._cam_brake_msg(0, 100)))
    self.assertFalse(self._cam_brake_forwarded())

    self.assertTrue(self._rx(self._cam_brake_msg(0, 100, active=1)))
    self.assertTrue(self._cam_brake_forwarded())
    self.assertTrue(self._cam_status_forwarded())
    self.assertTrue(self._cam_distance_forwarded())
    self.assertFalse(self._tx(self._send_brake_msg(0)))

    # released once it stops asking
    self.assertTrue(self._rx(self._cam_brake_msg(0, 0)))
    self.assertFalse(self._cam_brake_forwarded())
    self.assertTrue(self._tx(self._send_brake_msg(0)))

  def test_no_aeb_claim(self):
    # only the camera claims AEB
    self.safety.set_controls_allowed(True)
    for aeb_status in (4, 8, 12):
      self.assertFalse(self._tx(self._send_brake_msg(100, aeb_status)))
    self.assertTrue(self._tx(self._send_brake_msg(100, 0)))

  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                                               SubaruMsg.ES_Infotainment, SubaruMsg.ES_Brake, SubaruMsg.ES_Status,
                                               SubaruMsg.ES_Distance)}


class TestSubaruGen1LongitudinalCameraEchoSafety(TestSubaruGen1LongitudinalSafety):
  """Gen1 long feeding the camera the response its own command expects: openpilot's copies of
  Brake_Status and Throttle replace the car's on the camera bus, free to say anything about ES braking
  and cruise throttle, honest about the driver's pedals, except the standstill gas tap."""
  _safety_param_sp = SubaruSafetyFlagsSP.CAMERA_ECHO
  TX_MSGS = lkas_tx_msgs(SUBARU_MAIN_BUS) + long_tx_msgs(SUBARU_MAIN_BUS) + \
            [[SubaruMsg.Brake_Status, SUBARU_CAM_BUS], [SubaruMsg.Throttle, SUBARU_CAM_BUS]]
  FWD_BLACKLISTED_ADDRS = {2: TestSubaruLongitudinalSafetyBase.FWD_BLACKLISTED_ADDRS[2], 0: [SubaruMsg.Brake_Status, SubaruMsg.Throttle]}
  RELAY_MALFUNCTION_ADDRS = {**TestSubaruGen1LongitudinalSafety.RELAY_MALFUNCTION_ADDRS,
                             SUBARU_CAM_BUS: (SubaruMsg.Brake_Status, SubaruMsg.Throttle)}

  def _cam_brake_status_msg(self, es_brake, brake):
    values = {"ES_Brake": es_brake, "Brake": brake}
    return self.packer.make_can_msg_safety("Brake_Status", SUBARU_CAM_BUS, values)

  def _cam_throttle_msg(self, pedal, cruise):
    values = {"Throttle_Pedal": pedal, "Throttle_Cruise": cruise}
    return self.packer.make_can_msg_safety("Throttle", SUBARU_CAM_BUS, values)

  def test_brake_status_copy_keeps_the_pedal_honest(self):
    for pedal in (0, 1):
      for _ in range(10):
        self._rx(self._user_brake_msg(pedal))
      for es_brake in (0, 1):
        self.assertTrue(self._tx(self._cam_brake_status_msg(es_brake, pedal)))
        self.assertFalse(self._tx(self._cam_brake_status_msg(es_brake, 1 - pedal)))

  def test_brake_status_lag(self):
    for _ in range(10):
      self._rx(self._user_brake_msg(0))
    self._rx(self._user_brake_msg(1))
    self.assertTrue(self._tx(self._cam_brake_status_msg(0, 0)))
    self.assertTrue(self._tx(self._cam_brake_status_msg(0, 1)))
    for _ in range(9):
      self._rx(self._user_brake_msg(1))
    self.assertFalse(self._tx(self._cam_brake_status_msg(0, 0)))
    self.assertTrue(self._tx(self._cam_brake_status_msg(0, 1)))

  def test_throttle_copy_keeps_the_pedal_honest(self):
    for pedal in (0, 30, 5):
      for _ in range(10):
        self._rx(self._user_gas_msg(pedal))
      for cruise in (0, 45, 87):
        self.assertTrue(self._tx(self._cam_throttle_msg(pedal, cruise)))
        self.assertFalse(self._tx(self._cam_throttle_msg(pedal + 1, cruise)))

  def test_copies_may_lag_the_car_by_100ms(self):
    # a pedal moving fast leaves the copy a frame or two behind; a refused copy is one the camera
    # never gets, and it faults on the gap
    ramp = [0, 4, 11, 17, 19, 22, 30, 41, 55, 60]
    for pedal in ramp:
      self._rx(self._user_gas_msg(pedal))
    for pedal in ramp:
      self.assertTrue(self._tx(self._cam_throttle_msg(pedal, 45)), pedal)
    self.assertFalse(self._tx(self._cam_throttle_msg(61, 45)))
    # and no further back than that
    for pedal in range(70, 80):
      self._rx(self._user_gas_msg(pedal))
    for pedal in ramp:
      self.assertFalse(self._tx(self._cam_throttle_msg(pedal, 45)), pedal)

  def test_throttle_copy_gas_tap_only_below_walking_pace_while_engaged(self):
    self._rx(self._user_gas_msg(0))
    for controls_allowed in (False, True):
      for v_ms in (0.0, 1.0, 5.0):
        self.safety.set_controls_allowed(controls_allowed)
        self._reset_speed_measurement(v_ms * CV.MS_TO_KPH)
        self.assertEqual(controls_allowed and v_ms < 2., self._tx(self._cam_throttle_msg(5, 0)), (controls_allowed, v_ms))


class TestSubaruGen1LongitudinalStockAebOffSafety(TestSubaruGen1LongitudinalCameraEchoSafety):
  """ALT_EXP_DISABLE_STOCK_AEB: the camera's ES burst stays openpilot's through its AEB claim, its warning and
  its pre-charge, as stock openpilot does."""

  def setUp(self):
    super().setUp()
    self.safety.set_alternative_experience(common.ALTERNATIVE_EXPERIENCE.DISABLE_STOCK_AEB)

  def _burst_stays_ours(self, cam_frames):
    self.safety.set_controls_allowed(True)
    for frame in cam_frames:
      self.assertTrue(self._rx(frame))
    self.assertFalse(self._cam_brake_forwarded())
    self.assertFalse(self._cam_status_forwarded())
    self.assertFalse(self._cam_distance_forwarded())
    self.assertTrue(self._tx(self._send_brake_msg(100)))
    self.assertTrue(self._tx(self._send_rpm_msg(1000)))
    self.assertTrue(self._tx(self._send_gas_msg(self.INACTIVE_GAS + 1)))

  def test_stock_aeb_passthrough(self):
    for aeb_status in (8, 4, 12):
      with self.subTest(aeb_status=aeb_status):
        self._burst_stays_ours([self._cam_brake_msg(aeb_status, 300)])

  def test_collision_warning_forwards_the_precharge(self):
    for alert, alert_msg in ((1, 0), (2, 0), (5, 0), (0, 6)):
      with self.subTest(alert=alert, alert_msg=alert_msg):
        self._burst_stays_ours([self._cam_warning_msg(alert, alert_msg), self._cam_brake_msg(0, 100)])

  def test_precharge_with_cruise_off_is_forwarded(self):
    self.assertTrue(self._rx(self._pcm_status_msg(False)))
    self._burst_stays_ours([self._cam_brake_msg(0, 100, active=1)])


class TestSubaruGen1AscentLongitudinalSafety(TestSubaruGen1LongitudinalCameraEchoSafety):
  """The Ascent's gas ceiling and brake cap are the ones its car code clips to."""
  SAFETY_PARAM = SubaruSafetyFlags.LONG | SubaruSafetyFlags.ASCENT
  MAX_BRAKE = long_tune(CAR.SUBARU_ASCENT)["BRAKE_MAX"]
  MAX_GAS_BP = long_tune(CAR.SUBARU_ASCENT)["THROTTLE_MAX_BP"]
  MAX_GAS_V = long_tune(CAR.SUBARU_ASCENT)["THROTTLE_MAX_V"]
  ABSOLUTE_MAX_GAS = long_tune(CAR.SUBARU_ASCENT)["THROTTLE_MAX"]


class TestSubaruGen2LongitudinalSafety(TestSubaruLongitudinalSafetyBase, TestSubaruGen2TorqueSafetyBase):
  SAFETY_PARAM = SubaruSafetyFlags.LONG | SubaruSafetyFlags.GEN2
  TX_MSGS = lkas_tx_msgs(SUBARU_ALT_BUS) + long_tx_msgs(SUBARU_ALT_BUS) + gen2_long_additional_tx_msgs()
  FWD_BLACKLISTED_ADDRS = {2: [SubaruMsg.ES_LKAS, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                               SubaruMsg.ES_Infotainment]}
  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                                               SubaruMsg.ES_Infotainment),
                             SUBARU_ALT_BUS: (SubaruMsg.ES_Brake, SubaruMsg.ES_Status, SubaruMsg.ES_Distance)}

  def _rdbi_msg(self, did: int):
    return b'\x03\x22' + did.to_bytes(2) + b'\x00\x00\x00\x00'

  def _es_uds_msg(self, msg: bytes):
    return libsafety_py.make_CANPacket(SubaruMsg.ES_UDS_Request, 2, msg)

  def test_es_uds_message(self):
    tester_present = b'\x02\x3E\x80\x00\x00\x00\x00\x00'
    not_tester_present = b"\x03\xAA\xAA\x00\x00\x00\x00\x00"

    button_did = 0x1130

    # Tester present is allowed for gen2 long to keep eyesight disabled
    self.assertTrue(self._tx(self._es_uds_msg(tester_present)))
    self.assertFalse(self._tx(self._es_uds_msg(b'\x02\x3E\x80\x00\x01\x00\x00\x00')))

    # Non-Tester present is not allowed
    self.assertFalse(self._tx(self._es_uds_msg(not_tester_present)))

    # Only button_did is allowed to be read via UDS
    for did in range(0xFFFF):
      should_tx = (did == button_did)
      self.assertEqual(self._tx(self._es_uds_msg(self._rdbi_msg(did))), should_tx)
    self.assertFalse(self._tx(self._es_uds_msg(b'\x03\x22\x11\x30\x01\x00\x00\x00')))

    # any other msg is not allowed
    for sid in range(0xFF):
      msg = b'\x03' + sid.to_bytes(1) + b'\x00' * 6
      self.assertFalse(self._tx(self._es_uds_msg(msg)))


class TestSubaruAngleSafetyBase(TestSubaruSafetyBase, common.AngleSteeringSafetyTest):
  ANGLE_CRUISE_BUS: int
  FLAGS: int = 0
  STEER_ANGLE_MAX = 190
  DEG_TO_CAN = 100

  LATERAL_FREQUENCY = 50

  def setUp(self):
    self.cnt_angle_cmd = 0
    super().setUp()
    cp = get_safety_CP()
    self.VM = VehicleModel(cp)
    self.limits = CarControllerParams(cp)

  def _speed_msg(self, speed):
    speed_kph = speed * 3.6
    values = {s: speed_kph for s in ["FR", "FL", "RR", "RL"]}
    return self.packer.make_can_msg_safety("Wheel_Speeds", self.ALT_MAIN_BUS, values)

  def _angle_cmd_msg(self, angle, enabled, increment_timer=True):
    values = {"LKAS_Output": angle, "LKAS_Request": enabled, "SET_3": 3}
    if increment_timer:
      self.safety.set_timer(self.cnt_angle_cmd * int(1e6 / self.LATERAL_FREQUENCY))
      self.cnt_angle_cmd += 1
    return self.packer.make_can_msg_safety("ES_LKAS_ANGLE", SUBARU_MAIN_BUS, values)

  def _angle_meas_msg(self, angle):
    values = {"Steering_Angle": angle}
    return self.packer.make_can_msg_safety("Steering_2", SUBARU_MAIN_BUS, values)

  def _steering_packet(self, addr, bus, data):
    return libsafety_py.make_CANPacket(addr, bus, data)

  def _pcm_status_msg(self, enable):
    values = {"Cruise_Activated": enable}
    return self.packer.make_can_msg_safety("ES_Status", self.ANGLE_CRUISE_BUS, values)

  def test_rx_wrong_bus(self):
    for make_msg, get_value in ((self._angle_meas_msg, self.safety.get_angle_meas_max),
                                (self._pcm_status_msg, self.safety.get_controls_allowed)):
      for bus in range(3):
        with self.subTest(message=make_msg.__name__, bus=bus):
          self.setUp()
          msg = make_msg(1)
          if bus != msg[0].bus:
            msg[0].bus = bus
            self._rx(msg)
            self.assertEqual(get_value(), 0)

  def test_stale_es_brake_cannot_engage(self):
    self._rx(self._speed_msg(0))
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._user_brake_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._pcm_status_msg(False))
    self._rx(self._user_brake_msg(False))
    # ES_Brake may remain high after ACC cancels at a stop.
    self._rx(self.packer.make_can_msg_safety("ES_Brake", self.ALT_MAIN_BUS, {"Cruise_Activated": 1}))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_controller_angle_continuity(self):
    platform = CAR.SUBARU_CROSSTREK_2025 if self.FLAGS & SubaruSafetyFlags.GEN2 else CAR.SUBARU_FORESTER_2022
    # Engagement above the nominal bound, and a speed increase that lowers the bound.
    for start_speed, end_speed, measured, desired in ((13.24, 13.24, 51.59, 46.21), (13.0, 13.5, 46.75, 46.75)):
      for sign in (-1, 1):
        with self.subTest(sign=sign, start_speed=start_speed, end_speed=end_speed):
          self.setUp()
          cp = CarInterface.get_non_essential_params(platform)
          ci = CarInterface(cp, CarInterface.get_non_essential_params_sp(cp, platform))
          ci.update([])
          angle = sign * measured
          for _ in range(6):
            self._rx(self._angle_meas_msg(angle))
          cc = CarControl()
          cc.actuators.steeringAngleDeg = sign * desired
          angle_messages = 0
          for frame in range(100):
            speed = start_speed if frame < 20 else end_speed
            ci.CS.out = CarState(vEgo=speed, vEgoRaw=speed, steeringAngleDeg=angle)
            self._reset_speed_measurement(speed)
            cc.latActive = frame not in (0, 50)
            self.safety.set_controls_allowed(cc.latActive)
            self.safety.set_timer(frame * 10000)
            _, messages = ci.CC.update(cc.as_reader(), CarControlSP(), ci.CS, frame * 10000000)
            for addr, data, bus in messages:
              if addr == SubaruMsg.ES_LKAS_ANGLE:
                angle_messages += 1
                # The first frame after engaging is inactive
                self.assertEqual(bool(data[1] & 0x10), cc.latActive and frame not in (2, 52))
                self.assertTrue(self._tx(self._steering_packet(addr, bus, data)), f"frame {frame}")
          self.assertEqual(angle_messages, 50)

  def test_engage_while_steering(self):
    # Panda receives each Steering_2 sample before openpilot's CarState does. When the driver is turning while
    # engaging, panda's latest angle is one sample ahead of the angle openpilot rate limits from.
    platform = CAR.SUBARU_CROSSTREK_2025 if self.FLAGS & SubaruSafetyFlags.GEN2 else CAR.SUBARU_FORESTER_2022
    engage_frame, total_frames = 51, 150
    for speed in (5., 15., 26., 35.):
      for rate in (-100., -16., 16., 100.):
        with self.subTest(speed=speed, rate=rate):
          self.setUp()
          cp = CarInterface.get_non_essential_params(platform)
          ci = CarInterface(cp, CarInterface.get_non_essential_params_sp(cp, platform))
          ci.update([])
          self._reset_speed_measurement(speed)
          cc = CarControl()
          # The driver turns for 0.1 s up to the engage, crossing center to stay within the lateral accel limit
          angle = angle_prev = -rate * 0.05
          for frame in range(total_frames):
            # Steering_2 is 50 Hz
            if frame % 2 == 0:
              angle_prev = angle
              if engage_frame - 10 <= frame < engage_frame:
                angle += rate * 0.02
              self._rx(self._angle_meas_msg(angle))
            ci.CS.out = CarState(vEgo=speed, vEgoRaw=speed, steeringAngleDeg=angle_prev)
            # openpilot engages on the same ES_Status edge panda does
            cc.latActive = frame >= engage_frame
            cc.actuators.steeringAngleDeg = angle_prev
            self.safety.set_controls_allowed(cc.latActive)
            self.safety.set_timer(frame * 10000)
            _, messages = ci.CC.update(cc.as_reader(), CarControlSP(), ci.CS, frame * 10000000)
            for addr, data, bus in messages:
              if addr == SubaruMsg.ES_LKAS_ANGLE:
                self.assertTrue(self._tx(self._steering_packet(addr, bus, data)), f"frame {frame}")

  def test_angle_cmd_when_enabled(self):
    for speed in np.linspace(0, 50, 101):
      self._reset_speed_measurement(speed)
      # Use the decoded wheel speed, including safety's 1 m/s tolerance.
      limit_speed = max(self.safety.get_vehicle_speed_min() - 1, 1)
      for sign in (-1, 1):
        for jerk in (False, True):
          get_limit = get_max_angle_delta_vm if jerk else get_max_angle_vm
          limit = get_limit(limit_speed, self.VM, self.limits)
          # Bracket the boundary with room for C float rounding and the one CAN-unit tolerance.
          for offset, allowed in ((-1, True), (2, False)):
            angle_can = int(limit * self.DEG_TO_CAN) + offset
            if angle_can > self.STEER_ANGLE_MAX * self.DEG_TO_CAN:
              continue
            with self.subTest(speed=speed, sign=sign, jerk=jerk, offset=offset):
              self.safety.set_controls_allowed(True)
              self.safety.set_desired_angle_last(0 if jerk else angle_can * sign)
              self.assertEqual(allowed, self._tx(self._angle_cmd_msg(angle_can / self.DEG_TO_CAN * sign, True)))


class TestSubaruGen1AngleStockLongitudinalSafety(TestSubaruStockLongitudinalSafetyBase, TestSubaruAngleSafetyBase):
  ANGLE_CRUISE_BUS = SUBARU_CAM_BUS
  FLAGS = SubaruSafetyFlags.LKAS_ANGLE
  SAFETY_PARAM = FLAGS
  TX_MSGS = lkas_tx_msgs(SUBARU_MAIN_BUS, SubaruMsg.ES_LKAS_ANGLE)
  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS_ANGLE, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                                               SubaruMsg.ES_Infotainment)}
  FWD_BLACKLISTED_ADDRS = fwd_blacklisted_addr(SubaruMsg.ES_LKAS_ANGLE)


class TestSubaruGen2AngleStockLongitudinalSafety(TestSubaruStockLongitudinalSafetyBase, TestSubaruAngleSafetyBase):
  ALT_MAIN_BUS = SUBARU_ALT_BUS
  ANGLE_CRUISE_BUS = SUBARU_ALT_BUS
  FLAGS = SubaruSafetyFlags.GEN2 | SubaruSafetyFlags.LKAS_ANGLE
  SAFETY_PARAM = FLAGS
  TX_MSGS = lkas_tx_msgs(SUBARU_ALT_BUS, SubaruMsg.ES_LKAS_ANGLE)
  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS_ANGLE, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                                               SubaruMsg.ES_Infotainment)}
  FWD_BLACKLISTED_ADDRS = fwd_blacklisted_addr(SubaruMsg.ES_LKAS_ANGLE)


class TestSubaruGen1AngleLongitudinalSafety(TestSubaruLongitudinalSafetyBase, TestSubaruAngleSafetyBase):
  ANGLE_CRUISE_BUS = SUBARU_CAM_BUS
  FLAGS = SubaruSafetyFlags.LKAS_ANGLE | SubaruSafetyFlags.LONG
  SAFETY_PARAM = FLAGS
  TX_MSGS = lkas_tx_msgs(SUBARU_MAIN_BUS, SubaruMsg.ES_LKAS_ANGLE) + long_tx_msgs(SUBARU_MAIN_BUS)
  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS_ANGLE, SubaruMsg.ES_Brake, SubaruMsg.ES_Distance, SubaruMsg.ES_Status,
                                               SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State, SubaruMsg.ES_Infotainment)}
  FWD_BLACKLISTED_ADDRS = {SUBARU_CAM_BUS: [SubaruMsg.ES_LKAS_ANGLE, SubaruMsg.ES_Brake, SubaruMsg.ES_Distance, SubaruMsg.ES_Status,
                                            SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State, SubaruMsg.ES_Infotainment]}

  def _set_speed(self, speed):
    # the angle tests' _speed_msg takes m/s
    for _ in range(6):
      self.assertTrue(self._rx(self._speed_msg(speed)))


class TestSubaruGen1AngleLongitudinalCameraEchoSafety(TestSubaruGen1AngleLongitudinalSafety):
  _safety_param_sp = SubaruSafetyFlagsSP.CAMERA_ECHO
  TX_MSGS = TestSubaruGen1AngleLongitudinalSafety.TX_MSGS + [[SubaruMsg.Brake_Status, SUBARU_CAM_BUS], [SubaruMsg.Throttle, SUBARU_CAM_BUS]]
  RELAY_MALFUNCTION_ADDRS = {**TestSubaruGen1AngleLongitudinalSafety.RELAY_MALFUNCTION_ADDRS,
                             SUBARU_CAM_BUS: (SubaruMsg.Brake_Status, SubaruMsg.Throttle)}
  FWD_BLACKLISTED_ADDRS = {**TestSubaruGen1AngleLongitudinalSafety.FWD_BLACKLISTED_ADDRS,
                           SUBARU_MAIN_BUS: [SubaruMsg.Brake_Status, SubaruMsg.Throttle]}


class TestSubaruGen2SwappedHarnessStockLongitudinalSafety(TestSubaruStockLongitudinalSafetyBase):
  SAFETY_PARAM = SubaruSafetyFlags.GEN2 | SubaruSafetyFlags.SWAPPED_HARNESS
  TX_MSGS = [[SubaruMsg.ES_Distance, SUBARU_MAIN_BUS]]
  RELAY_MALFUNCTION_ADDRS = {}
  FWD_BLACKLISTED_ADDRS = {}

  def _lkas_button_msg(self, lkas_pressed=False, lkas_hud=0):
    values = {"LKAS_Dash_State": 2 if lkas_pressed else lkas_hud}
    return self.packer.make_can_msg_safety("ES_LKAS_State", SUBARU_ALT_BUS, values)


class TestSubaruGen2SwappedHarnessLongitudinalSafety(TestSubaruLongitudinalSafetyBase):
  """A gen2 car with the harness's CAN pairs swapped: the powertrain bus crosses the relay where gen1's main bus does,
  and the steering bus is the tap."""
  SAFETY_PARAM = SubaruSafetyFlags.GEN2 | SubaruSafetyFlags.LONG | SubaruSafetyFlags.SWAPPED_HARNESS
  _safety_param_sp = SubaruSafetyFlagsSP.CAMERA_ECHO
  TX_MSGS = [[SubaruMsg.ES_Distance, SUBARU_MAIN_BUS]] + long_tx_msgs(SUBARU_MAIN_BUS) + \
            [[SubaruMsg.Brake_Status, SUBARU_CAM_BUS], [SubaruMsg.Throttle, SUBARU_CAM_BUS]]
  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_Brake, SubaruMsg.ES_Distance, SubaruMsg.ES_Status),
                             SUBARU_CAM_BUS: (SubaruMsg.Brake_Status, SubaruMsg.Throttle)}
  FWD_BLACKLISTED_ADDRS = {SUBARU_CAM_BUS: [SubaruMsg.ES_Brake, SubaruMsg.ES_Distance, SubaruMsg.ES_Status],
                           SUBARU_MAIN_BUS: [SubaruMsg.Brake_Status, SubaruMsg.Throttle]}
  RX_CHECK_MSGS = (("Throttle", SUBARU_MAIN_BUS), ("Steering_Torque", SUBARU_ALT_BUS), ("Wheel_Speeds", SUBARU_MAIN_BUS),
                   ("Brake_Status", SUBARU_MAIN_BUS), ("CruiseControl", SUBARU_MAIN_BUS), ("ES_LKAS_State", SUBARU_ALT_BUS),
                   ("ES_Brake", SUBARU_CAM_BUS))

  def _lkas_button_msg(self, lkas_pressed=False, lkas_hud=0):
    values = {"LKAS_Dash_State": 2 if lkas_pressed else lkas_hud}
    return self.packer.make_can_msg_safety("ES_LKAS_State", SUBARU_ALT_BUS, values)

  def _car_frame(self, name, bus, values):
    return self.packer.make_can_msg_safety(name, bus, values)

  def test_the_cars_own_frames_satisfy_every_rx_check(self):
    for counter in range(2):
      for name, bus in self.RX_CHECK_MSGS:
        self.assertTrue(self._rx(self._car_frame(name, bus, {"COUNTER": counter})), name)
    self.assertTrue(self.safety.safety_config_valid())


class TestSubaruGen2SwappedHarnessLongitudinalNoEchoSafety(TestSubaruGen2SwappedHarnessLongitudinalSafety):
  _safety_param_sp = 0
  TX_MSGS = [[SubaruMsg.ES_Distance, SUBARU_MAIN_BUS]] + long_tx_msgs(SUBARU_MAIN_BUS)
  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_Brake, SubaruMsg.ES_Distance, SubaruMsg.ES_Status)}
  FWD_BLACKLISTED_ADDRS = {SUBARU_CAM_BUS: [SubaruMsg.ES_Brake, SubaruMsg.ES_Distance, SubaruMsg.ES_Status]}


class TestSubaruGen2SwappedHarnessTurboGasSafety(TestSubaruGen2SwappedHarnessLongitudinalSafety):
  """Outback/Legacy 2.4T XT shares the FA24F gas ceiling with Ascent while keeping the 600-count brake cap."""
  SAFETY_PARAM = SubaruSafetyFlags.GEN2 | SubaruSafetyFlags.LONG | SubaruSafetyFlags.SWAPPED_HARNESS | SubaruSafetyFlags.TURBO_GAS
  MAX_BRAKE = 600
  MAX_GAS_BP = long_tune(CAR.SUBARU_ASCENT)["THROTTLE_MAX_BP"]
  MAX_GAS_V = long_tune(CAR.SUBARU_ASCENT)["THROTTLE_MAX_V"]
  ABSOLUTE_MAX_GAS = long_tune(CAR.SUBARU_ASCENT)["THROTTLE_MAX"]


class TestSubaruGen2SwappedHarnessAngleLongitudinalSafety(TestSubaruGen2SwappedHarnessLongitudinalSafety):
  SAFETY_PARAM = SubaruSafetyFlags.GEN2 | SubaruSafetyFlags.LONG | SubaruSafetyFlags.SWAPPED_HARNESS | SubaruSafetyFlags.LKAS_ANGLE
  RX_CHECK_MSGS = (("Throttle", SUBARU_MAIN_BUS), ("Steering_Torque", SUBARU_ALT_BUS), ("Wheel_Speeds", SUBARU_MAIN_BUS),
                   ("Brake_Status", SUBARU_MAIN_BUS), ("ES_Status", SUBARU_CAM_BUS), ("ES_LKAS_State", SUBARU_ALT_BUS),
                   ("Steering_2", SUBARU_ALT_BUS), ("ES_Brake", SUBARU_CAM_BUS))

  def _pcm_status_msg(self, enable):
    values = {"Cruise_Activated": enable}
    return self.packer.make_can_msg_safety("ES_Status", SUBARU_CAM_BUS, values)


class TestSubaruGen2SwappedHarnessCameraBrakeSafety(TestSubaruGen2SwappedHarnessAngleLongitudinalSafety):
  """The newer cars authenticate the camera's brake command, so its ES_Brake goes through and openpilot replaces
  ES_Distance, its second copy and ES_Status."""
  SAFETY_PARAM = TestSubaruGen2SwappedHarnessAngleLongitudinalSafety.SAFETY_PARAM | SubaruSafetyFlags.CAMERA_BRAKE
  TX_MSGS = [[SubaruMsg.ES_Distance, SUBARU_MAIN_BUS], [SubaruMsg.ES_Distance_2, SUBARU_MAIN_BUS], [SubaruMsg.ES_Status, SUBARU_MAIN_BUS],
             [SubaruMsg.Brake_Status, SUBARU_CAM_BUS], [SubaruMsg.Throttle, SUBARU_CAM_BUS]]
  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_Distance, SubaruMsg.ES_Distance_2, SubaruMsg.ES_Status),
                             SUBARU_CAM_BUS: (SubaruMsg.Brake_Status, SubaruMsg.Throttle)}
  FWD_BLACKLISTED_ADDRS = {SUBARU_CAM_BUS: [SubaruMsg.ES_Distance, SubaruMsg.ES_Distance_2, SubaruMsg.ES_Status],
                           SUBARU_MAIN_BUS: [SubaruMsg.Brake_Status, SubaruMsg.Throttle]}

  @unittest.skip("openpilot sends no ES_Brake here")
  def test_brake_safety_check(self):
    pass

  def test_the_second_distance_message_has_the_same_gas_ceiling(self):
    self.safety.set_controls_allowed(True)
    self._set_speed(0.)
    for gas, allowed in ((self.MAX_GAS, True), (self.MAX_GAS + 1, False)):
      msg = self.packer.make_can_msg_safety("ES_Distance_2", SUBARU_MAIN_BUS, {"Cruise_Throttle": gas})
      self.assertEqual(allowed, self._tx(msg))


class TestSubaruGen2SwappedHarnessCameraBrakeNoEchoSafety(TestSubaruGen2SwappedHarnessCameraBrakeSafety):
  _safety_param_sp = 0
  TX_MSGS = [[SubaruMsg.ES_Distance, SUBARU_MAIN_BUS], [SubaruMsg.ES_Distance_2, SUBARU_MAIN_BUS], [SubaruMsg.ES_Status, SUBARU_MAIN_BUS]]
  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_Distance, SubaruMsg.ES_Distance_2, SubaruMsg.ES_Status)}
  FWD_BLACKLISTED_ADDRS = {SUBARU_CAM_BUS: [SubaruMsg.ES_Distance, SubaruMsg.ES_Distance_2, SubaruMsg.ES_Status]}


class TestSubaruSteeringPandaLinkBase(TestSubaruSafetyBase):
  """A second panda across the steering bus steers: openpilot's steering frames go to it over the tap as link frames,
  and the camera's ES_LKAS_State comes back the same way."""
  ALT_MAIN_BUS = SUBARU_MAIN_BUS
  SCANNED_ADDRS = [*common.SafetyTest.SCANNED_ADDRS, *LINK_ADDRS]

  def _to_car(self, name, values):
    addr, dat, _ = self.packer.make_can_msg(name, SUBARU_ALT_BUS, values)
    return libsafety_py.make_CANPacket(LINK_TO_CAR | addr, SUBARU_ALT_BUS, dat)

  def _lkas_button_msg(self, lkas_pressed=False, lkas_hud=0):
    return self.packer.make_can_msg_safety("ES_Cam_LKAS_State", SUBARU_ALT_BUS, {"LKAS_Dash_State": 2 if lkas_pressed else lkas_hud})

  def _car_frame(self, name, bus, values):
    return self.packer.make_can_msg_safety("ES_Cam_LKAS_State" if name == "ES_LKAS_State" else name, bus, values)

  def _torque_driver_msg(self, torque):
    return self.packer.make_can_msg_safety("Steering_Torque", SUBARU_ALT_BUS, {"Steer_Torque_Sensor": torque})

  def test_tap_lkas_state(self):
    # on the tap the real ID is openpilot's own copy
    self.safety.set_mads_params(True, False, False)
    self._rx(self.packer.make_can_msg_safety("ES_LKAS_State", SUBARU_ALT_BUS, {"LKAS_Dash_State": 1}))
    self.assertFalse(self.safety.get_controls_allowed_lateral())


class TestSubaruGen2SteeringPandaStockSafety(TestSubaruGen2TorqueStockLongitudinalSafety):
  """The steering panda's own mode is the stock gen2 one, and it keeps the link frames off the camera's side."""
  SCANNED_ADDRS = [*common.SafetyTest.SCANNED_ADDRS, *LINK_ADDRS]
  FWD_BLACKLISTED_ADDRS = {**fwd_blacklisted_addr(), SUBARU_MAIN_BUS: LINK_ADDRS}


class TestSubaruGen2SteeringPandaTorqueSafety(TestSubaruSteeringPandaLinkBase, TestSubaruGen2SwappedHarnessLongitudinalSafety, TestSubaruGen2TorqueSafetyBase):
  SAFETY_PARAM = TestSubaruGen2SwappedHarnessLongitudinalSafety.SAFETY_PARAM | SubaruSafetyFlags.STEERING_PANDA
  TX_MSGS = TestSubaruGen2SwappedHarnessLongitudinalSafety.TX_MSGS + steering_panda_tx_msgs()
  FWD_BLACKLISTED_ADDRS = {**TestSubaruGen2SwappedHarnessLongitudinalSafety.FWD_BLACKLISTED_ADDRS,
                           SUBARU_MAIN_BUS: TestSubaruGen2SwappedHarnessLongitudinalSafety.FWD_BLACKLISTED_ADDRS[SUBARU_MAIN_BUS] + LINK_ADDRS}

  def _torque_cmd_msg(self, torque, steer_req=1):
    return self._to_car("ES_LKAS", {"LKAS_Output": torque, "LKAS_Request": steer_req})

  def test_angle_steering_refused(self):
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._to_car("ES_LKAS_ANGLE", {"LKAS_Output": 0, "LKAS_Request": 0, "SET_3": 3})))

  def test_collision_warning_from_link(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._send_brake_msg(0)))
    # on the tap the real ID is openpilot's own copy, and the camera's warning comes over the link
    for name, forwarded in (("ES_LKAS_State", False), ("ES_Cam_LKAS_State", True)):
      self.assertTrue(self._rx(self.packer.make_can_msg_safety(name, SUBARU_ALT_BUS, {"LKAS_Alert": 1})))
      self.assertTrue(self._rx(self._cam_brake_msg(0, 100)))
      self.assertEqual(forwarded, self.safety.safety_fwd_hook(SUBARU_CAM_BUS, SubaruMsg.ES_Brake) == SUBARU_MAIN_BUS)


class TestSubaruGen2SteeringPandaAngleSafety(TestSubaruSteeringPandaLinkBase, TestSubaruGen2SwappedHarnessCameraBrakeSafety, TestSubaruAngleSafetyBase):
  SAFETY_PARAM = TestSubaruGen2SwappedHarnessCameraBrakeSafety.SAFETY_PARAM | SubaruSafetyFlags.STEERING_PANDA
  TX_MSGS = TestSubaruGen2SwappedHarnessCameraBrakeSafety.TX_MSGS + steering_panda_tx_msgs()
  FWD_BLACKLISTED_ADDRS = {**TestSubaruGen2SwappedHarnessCameraBrakeSafety.FWD_BLACKLISTED_ADDRS,
                           SUBARU_MAIN_BUS: TestSubaruGen2SwappedHarnessCameraBrakeSafety.FWD_BLACKLISTED_ADDRS[SUBARU_MAIN_BUS] + LINK_ADDRS}
  ANGLE_CRUISE_BUS = SUBARU_CAM_BUS

  def _angle_cmd_msg(self, angle, enabled, increment_timer=True):
    if increment_timer:
      self.safety.set_timer(self.cnt_angle_cmd * int(1e6 / self.LATERAL_FREQUENCY))
      self.cnt_angle_cmd += 1
    return self._to_car("ES_LKAS_ANGLE", {"LKAS_Output": angle, "LKAS_Request": enabled, "SET_3": 3})

  def _angle_meas_msg(self, angle):
    return self.packer.make_can_msg_safety("Steering_2", SUBARU_ALT_BUS, {"Steering_Angle": angle})

  def _steering_packet(self, addr, bus, data):
    return libsafety_py.make_CANPacket(LINK_TO_CAR | addr, SUBARU_ALT_BUS, data)

  def _set_speed(self, speed):
    # the angle tests' _speed_msg takes m/s
    for _ in range(6):
      self.assertTrue(self._rx(self._speed_msg(speed)))

  def test_torque_steering_refused(self):
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._to_car("ES_LKAS", {"LKAS_Output": 0, "LKAS_Request": 0})))


class TestSubaruGen2SteeringPandaTorqueNoEchoSafety(TestSubaruGen2SteeringPandaTorqueSafety):
  _safety_param_sp = 0
  TX_MSGS = TestSubaruGen2SwappedHarnessLongitudinalNoEchoSafety.TX_MSGS + steering_panda_tx_msgs()
  RELAY_MALFUNCTION_ADDRS = TestSubaruGen2SwappedHarnessLongitudinalNoEchoSafety.RELAY_MALFUNCTION_ADDRS
  FWD_BLACKLISTED_ADDRS = {**TestSubaruGen2SwappedHarnessLongitudinalNoEchoSafety.FWD_BLACKLISTED_ADDRS, SUBARU_MAIN_BUS: LINK_ADDRS}


class TestSubaruGen2SteeringPandaAngleNoEchoSafety(TestSubaruGen2SteeringPandaAngleSafety):
  _safety_param_sp = 0
  TX_MSGS = TestSubaruGen2SwappedHarnessCameraBrakeNoEchoSafety.TX_MSGS + steering_panda_tx_msgs()
  RELAY_MALFUNCTION_ADDRS = TestSubaruGen2SwappedHarnessCameraBrakeNoEchoSafety.RELAY_MALFUNCTION_ADDRS
  FWD_BLACKLISTED_ADDRS = {**TestSubaruGen2SwappedHarnessCameraBrakeNoEchoSafety.FWD_BLACKLISTED_ADDRS, SUBARU_MAIN_BUS: LINK_ADDRS}


class TestSubaruGen2SteeringPandaStockLongitudinalSafety(TestSubaruSteeringPandaLinkBase, TestSubaruGen2SwappedHarnessStockLongitudinalSafety,
                                                         TestSubaruGen2TorqueSafetyBase):
  SAFETY_PARAM = TestSubaruGen2SwappedHarnessStockLongitudinalSafety.SAFETY_PARAM | SubaruSafetyFlags.STEERING_PANDA
  TX_MSGS = TestSubaruGen2SwappedHarnessStockLongitudinalSafety.TX_MSGS + steering_panda_tx_msgs()
  FWD_BLACKLISTED_ADDRS = {SUBARU_MAIN_BUS: LINK_ADDRS}

  def _torque_cmd_msg(self, torque, steer_req=1):
    return self._to_car("ES_LKAS", {"LKAS_Output": torque, "LKAS_Request": steer_req})


class TestSubaruGen2DualPandaStockLongitudinalSafety(TestSubaruGen2TorqueStockLongitudinalSafety):
  SAFETY_PARAM = SubaruSafetyFlags.GEN2 | SubaruSafetyFlags.DUAL_PANDA


class TestSubaruGen2DualPandaTorqueSafety(TestSubaruLongitudinalSafetyBase, TestSubaruGen2TorqueSafetyBase):
  SAFETY_PARAM = SubaruSafetyFlags.GEN2 | SubaruSafetyFlags.LONG | SubaruSafetyFlags.DUAL_PANDA
  TX_MSGS = dual_panda_tx_msgs()
  RELAY_MALFUNCTION_ADDRS = TestSubaruSafetyBase.RELAY_MALFUNCTION_ADDRS
  FWD_BLACKLISTED_ADDRS = fwd_blacklisted_addr()

  def _bridge_heartbeat_msg(self, camera_brake=0, controls_allowed=0):
    return self.packer.make_can_msg_safety("ES_Bridge_Heartbeat", SUBARU_ALT_BUS, {
      "Proto_Ver": 1, "Engage_Relay": 1, "Camera_Brake": camera_brake, "Controls_Allowed": controls_allowed,
    })

  def _bridge_status_msg(self, aeb_latched=0):
    return self.packer.make_can_msg_safety("ES_Bridge_Status", SUBARU_ALT_BUS, {
      "Fw_Ver": 1, "Relay_Open": 1, "AEB_Latched": aeb_latched,
    })

  def _bridge_cam_brake_msg(self, aeb_status, brake, active=0):
    return self.packer.make_can_msg_safety("ES_Bridge_Cam_Brake", SUBARU_ALT_BUS, {
      "AEB_Status": aeb_status, "Brake_Pressure": brake, "Cruise_Brake_Active": active,
    })

  def test_bridge_heartbeat(self):
    camera_brake_req = bool(self.SAFETY_PARAM & SubaruSafetyFlags.CAMERA_BRAKE)
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      for hb_cb in (0, 1):
        for hb_ca in (0, 1):
          expected = (not camera_brake_req or bool(hb_cb)) and (not hb_ca or controls_allowed)
          self.assertEqual(expected, self._tx(self._bridge_heartbeat_msg(hb_cb, hb_ca)),
                           (controls_allowed, hb_cb, hb_ca))

  def test_bridge_echo_pedals(self):
    for pedal in (1, 0):
      for _ in range(10):
        self._rx(self._user_brake_msg(pedal))
      self.assertTrue(self._tx(self.packer.make_can_msg_safety("ES_Bridge_Echo_Brake", SUBARU_ALT_BUS, {"Brake": pedal})))
      self.assertFalse(self._tx(self.packer.make_can_msg_safety("ES_Bridge_Echo_Brake", SUBARU_ALT_BUS, {"Brake": 1 - pedal})))

    for _ in range(10):
      self._rx(self._user_gas_msg(0))
    for controls_allowed in (False, True):
      for v_ms in (0.0, 1.0, 5.0):
        self.safety.set_controls_allowed(controls_allowed)
        self._reset_speed_measurement(v_ms * CV.MS_TO_KPH)
        msg = self.packer.make_can_msg_safety("ES_Bridge_Echo_Throttle", SUBARU_ALT_BUS, {"Throttle_Pedal": 5})
        self.assertEqual(controls_allowed and v_ms < 2., self._tx(msg), (controls_allowed, v_ms))

  def test_bridge_aeb_latch(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._rx(self._bridge_cam_brake_msg(8, 200)))
    if self.SAFETY_PARAM & SubaruSafetyFlags.CAMERA_BRAKE:
      self.assertTrue(self._tx(self._send_gas_msg(self.INACTIVE_GAS + 1)))
    else:
      self.assertFalse(self._tx(self._send_gas_msg(self.INACTIVE_GAS + 1)))
      self.assertTrue(self._rx(self._bridge_cam_brake_msg(0, 0)))
      self.assertTrue(self._tx(self._send_gas_msg(self.INACTIVE_GAS + 1)))

    # Bridge status AEB_Latched bit immediately blocks openpilot long on B-cars unless DISABLE_STOCK_AEB is set
    self.assertTrue(self._rx(self._bridge_status_msg(aeb_latched=1)))
    if self.SAFETY_PARAM & SubaruSafetyFlags.CAMERA_BRAKE:
      self.assertTrue(self._tx(self._send_gas_msg(self.INACTIVE_GAS + 1)))
    else:
      self.assertFalse(self._tx(self._send_gas_msg(self.INACTIVE_GAS + 1)))
      self.setUp()
      self.safety.set_alternative_experience(1)
      self.safety.set_controls_allowed(True)
      self.assertTrue(self._rx(self._bridge_status_msg(aeb_latched=1)))
      self.assertFalse(self._tx(self._send_gas_msg(self.INACTIVE_GAS + 1)))
      self.setUp()
      self.safety.set_alternative_experience(common.ALTERNATIVE_EXPERIENCE.DISABLE_STOCK_AEB)
      self.safety.set_controls_allowed(True)
      self.assertTrue(self._rx(self._bridge_status_msg(aeb_latched=1)))
      self.assertTrue(self._tx(self._send_gas_msg(self.INACTIVE_GAS + 1)))


class TestSubaruGen2DualPandaTorqueCameraBrakeSafety(TestSubaruGen2DualPandaTorqueSafety):
  SAFETY_PARAM = TestSubaruGen2DualPandaTorqueSafety.SAFETY_PARAM | SubaruSafetyFlags.CAMERA_BRAKE
  TX_MSGS = dual_panda_tx_msgs(camera_brake=True)

  @unittest.skip("openpilot sends no ES_Brake here")
  def test_brake_safety_check(self):
    pass


class TestSubaruGen2DualPandaAngleSafety(TestSubaruLongitudinalSafetyBase, TestSubaruAngleSafetyBase):
  ALT_MAIN_BUS = SUBARU_ALT_BUS
  ANGLE_CRUISE_BUS = SUBARU_ALT_BUS
  FLAGS = SubaruSafetyFlags.GEN2 | SubaruSafetyFlags.LKAS_ANGLE | SubaruSafetyFlags.LONG | SubaruSafetyFlags.DUAL_PANDA
  SAFETY_PARAM = FLAGS
  TX_MSGS = dual_panda_tx_msgs(SubaruMsg.ES_LKAS_ANGLE)
  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS_ANGLE, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                                               SubaruMsg.ES_Infotainment)}
  FWD_BLACKLISTED_ADDRS = fwd_blacklisted_addr(SubaruMsg.ES_LKAS_ANGLE)

  def _set_speed(self, speed):
    for _ in range(6):
      self.assertTrue(self._rx(self._speed_msg(speed)))

  def test_bridge_cam_status_engages_cruise(self):
    self.assertTrue(self._rx(self.packer.make_can_msg_safety("ES_Bridge_Cam_Status", SUBARU_ALT_BUS, {"Cruise_Activated": 1})))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._rx(self.packer.make_can_msg_safety("ES_Bridge_Cam_Status", SUBARU_ALT_BUS, {"Cruise_Activated": 0})))
    self.assertFalse(self.safety.get_controls_allowed())


class TestSubaruGen2DualPandaAngleCameraBrakeSafety(TestSubaruGen2DualPandaAngleSafety):
  FLAGS = TestSubaruGen2DualPandaAngleSafety.FLAGS | SubaruSafetyFlags.CAMERA_BRAKE
  SAFETY_PARAM = FLAGS
  TX_MSGS = dual_panda_tx_msgs(SubaruMsg.ES_LKAS_ANGLE, camera_brake=True)

  @unittest.skip("openpilot sends no ES_Brake here")
  def test_brake_safety_check(self):
    pass

class TestSubaruReleaseSafety(unittest.TestCase):
  def test_angle_commands_blocked(self):
    safety = libsafety_py.ffi.dlopen(libsafety_py._build_libsafety(release=True))
    for gen2 in (0, SubaruSafetyFlags.GEN2):
      with self.subTest(gen2=bool(gen2)):
        self.assertEqual(safety.set_safety_hooks(CarParams.SafetyModel.subaru, gen2 | SubaruSafetyFlags.LKAS_ANGLE), 0)
        safety.init_tests()
        safety.set_controls_allowed(True)
        self.assertFalse(safety.safety_tx_hook(libsafety_py.make_CANPacket(SubaruMsg.ES_LKAS_ANGLE, SUBARU_MAIN_BUS, b"\x00" * 8)))


if __name__ == "__main__":
  unittest.main()
