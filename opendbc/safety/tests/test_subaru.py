#!/usr/bin/env python3
import enum
import itertools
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
  ES_Distance_2     = 0x22c
  ES_DashStatus     = 0x321
  ES_LKAS_State     = 0x322
  ES_Infotainment   = 0x323
  ES_UDS_Request    = 0x787
  ES_HighBeamAssist = 0x22A
  ES_STATIC_1       = 0x325
  ES_STATIC_2       = 0x121

ES_BURST = (SubaruMsg.ES_Brake, SubaruMsg.ES_Distance, SubaruMsg.ES_Status, SubaruMsg.ES_Distance_2)
STEER_TIMEOUT = 160000  # us
REPLACED_TIMEOUT = 250000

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


STEERING_PANDA_HEARTBEAT = 0x1FFF2000
STEERING_PANDA_COPY = 0x1FFF1000
STEERING_PANDA_ADDRS = [*range(STEERING_PANDA_COPY, STEERING_PANDA_COPY + 0x800), STEERING_PANDA_HEARTBEAT]


def steering_panda_tx_msgs():
  return [[addr, SUBARU_ALT_BUS] for addr in (STEERING_PANDA_HEARTBEAT, *CAMERA_STEERING_ADDRS)]


CAMERA_STEERING_ADDRS: list[int] = [SubaruMsg.ES_LKAS, SubaruMsg.ES_LKAS_ANGLE, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State, SubaruMsg.ES_Infotainment]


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

  def _at(self, us):
    self.safety.set_timer(us)
    self._rx(self._speed_msg(0))  # the panda reads its clock on a received frame

  def test_replaced_frames_return(self):
    for bus in (SUBARU_MAIN_BUS, SUBARU_CAM_BUS):
      for addr in set(self.RELAY_MALFUNCTION_ADDRS.get(bus, ())) - set(ES_BURST):
        with self.subTest(addr=hex(addr), bus=bus):
          self.setUp()
          timeout = STEER_TIMEOUT if addr in (SubaruMsg.ES_LKAS, SubaruMsg.ES_LKAS_ANGLE) else REPLACED_TIMEOUT
          source = SUBARU_CAM_BUS if bus == SUBARU_MAIN_BUS else SUBARU_MAIN_BUS
          self._at(2 * timeout)
          self.assertEqual(-1, self.safety.safety_fwd_hook(source, addr))
          self.assertTrue(self._tx(common.make_msg(bus, addr, 8)))
          self._at(3 * timeout - 1)
          self.assertEqual(-1, self.safety.safety_fwd_hook(source, addr))
          self._at(3 * timeout)
          self.assertEqual(bus, self.safety.safety_fwd_hook(source, addr))


class TestSubaruAngleCruiseMainBase(TestSubaruSafetyBase):
  """The 2023 and later cars leave CruiseControl's Cruise_On at zero; the camera's dash message has the main switch."""
  CAMERA_DASH: tuple[str, int] = ("ES_DashStatus", SUBARU_CAM_BUS)

  def test_mads_with_cruise_main(self):
    for enable_mads in (True, False):
      with self.subTest(enable_mads=enable_mads):
        self.safety.set_mads_params(enable_mads, False, False)
        for main in (False, True, False, True):
          self.assertTrue(self._rx(self.packer.make_can_msg_safety(*self.CAMERA_DASH, {"Cruise_On": main})))
          self.assertEqual(enable_mads and main, self.safety.get_controls_allowed_lateral())
          self._rx(self.packer.make_can_msg_safety("CruiseControl", self.ALT_MAIN_BUS, {"Cruise_On": 0}))
          self.assertEqual(enable_mads and main, self.safety.get_controls_allowed_lateral())
        self.assertFalse(self.safety.get_controls_allowed())


class TestSubaruStockLongitudinalSafetyBase(TestSubaruSafetyBase):
  def _cancel_msg(self, cancel, cruise_throttle=0, signal2=1):
    values = {"Cruise_Cancel": cancel, "Cruise_Throttle": cruise_throttle, "Signal2": signal2}
    return self.packer.make_can_msg_safety("ES_Distance", self.ALT_MAIN_BUS, values)

  def test_cancel_message(self):
    # test that we can only send the cancel message (ES_Distance) with inactive throttle (1818) and Cruise_Cancel=1
    for cancel in [True, False]:
      self._generic_limit_safety_check(partial(self._cancel_msg, cancel), self.INACTIVE_GAS, self.INACTIVE_GAS, 0, 2**12, 1, self.INACTIVE_GAS, cancel)

  def test_cancel_signal2(self):
    for signal2 in range(8):
      self.assertEqual(signal2 == 1, self._tx(self._cancel_msg(True, self.INACTIVE_GAS, signal2)), signal2)

  def test_epb_blocked_while_moving(self):
    self._rx(self._speed_msg(0))
    epb_msg = self.packer.make_can_msg_safety("ES_Distance", self.ALT_MAIN_BUS,
                                              {"Cruise_Throttle": self.INACTIVE_GAS, "Signal2": 1, "Cruise_Cancel": 1, "Cruise_EPB": 1})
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
    epb_msg = self.packer.make_can_msg_safety("ES_Distance", self.ALT_MAIN_BUS,
                                              {"Cruise_Throttle": self.INACTIVE_GAS, "Signal2": 1, "Cruise_EPB": 1})
    self.assertTrue(self._tx(epb_msg))
    self._set_speed(5.)
    self.assertFalse(self._tx(epb_msg))

  def test_rpm_safety_check(self):
    self._generic_limit_safety_check(self._send_rpm_msg, self.MIN_RPM, self.MAX_RPM, 0, self.MAX_POSSIBLE_RPM, 1)

  def test_gas_signal2(self):
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      gases = (self.INACTIVE_GAS, self.MAX_GAS) if controls_allowed else (self.INACTIVE_GAS,)
      for gas in gases:
        for signal2 in range(8):
          self.assertEqual(signal2 == 1, self._tx(self._send_gas_msg(gas, signal2)), (controls_allowed, gas, signal2))

  def _send_brake_msg(self, brake, aeb_status=0):
    values = {"Brake_Pressure": brake, "AEB_Status": aeb_status}
    return self.packer.make_can_msg_safety("ES_Brake", self.ALT_MAIN_BUS, values)

  def _send_gas_msg(self, gas, signal2=1):
    values = {"Cruise_Throttle": gas, "Signal2": signal2}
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

  def _replaced_burst(self):
    burst = set(self.RELAY_MALFUNCTION_ADDRS.get(SUBARU_MAIN_BUS, ())) & set(ES_BURST)
    if not burst:
      self.skipTest("the camera's burst does not cross the relay")
    return burst

  def _camera_burst(self, throttle, brake=0):
    for _ in range(2):  # ES_Brake opens a burst, so it is judged on the throttle of the one before
      self._rx(self.packer.make_can_msg_safety("ES_Brake", SUBARU_CAM_BUS, {"Brake_Pressure": brake}))
      self._rx(self.packer.make_can_msg_safety("ES_Distance", SUBARU_CAM_BUS, {"Cruise_Throttle": throttle, "Signal2": 1}))
    return {self.safety.safety_fwd_hook(SUBARU_CAM_BUS, addr) == SUBARU_MAIN_BUS for addr in self._replaced_burst()}

  def _openpilot_gas(self, us, gas):
    self._at(us)
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._send_gas_msg(gas)))

  def test_burst_returns_with_cruise_off(self):
    self._replaced_burst()
    self._at(REPLACED_TIMEOUT)
    self.assertEqual({False}, self._camera_burst(4000))
    self._openpilot_gas(REPLACED_TIMEOUT, self.INACTIVE_GAS)
    self._rx(self._pcm_status_msg(False))
    self._at(2 * REPLACED_TIMEOUT - 1)
    self.assertEqual({False}, self._camera_burst(4000))
    self._at(2 * REPLACED_TIMEOUT)
    self.assertEqual({True}, self._camera_burst(4000))

  def test_burst_gas_with_cruise_on(self):
    self._replaced_burst()
    for openpilot, camera, brake, passes in ((2400, 2400, 0, True), (2400, 2401, 0, False), (self.MIN_GAS, 1818, 0, True), (self.MIN_GAS, 1819, 0, False),
                                             (2400, 8191, 0, False), (2400, 808, 300, True)):
      with self.subTest(openpilot=openpilot, camera=camera, brake=brake):
        self.setUp()
        self._rx(self._pcm_status_msg(True))
        self._camera_burst(camera, brake)
        self._openpilot_gas(1, openpilot)
        self._at(1 + REPLACED_TIMEOUT)
        self.assertEqual({passes}, self._camera_burst(camera, brake))
        if passes:  # the camera drives from here
          self.assertEqual({True}, self._camera_burst(camera + 500))
          self._openpilot_gas(REPLACED_TIMEOUT + 2, openpilot)
          self.assertEqual({False}, self._camera_burst(camera))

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
  """Gen1 long feeds the camera the response its own command expects: openpilot's copies of
  Brake_Status and Throttle replace the car's on the camera bus, free to say anything about ES braking
  and cruise throttle, honest about the driver's pedals, except the standstill gas tap."""
  SAFETY_PARAM = SubaruSafetyFlags.LONG
  TX_MSGS = lkas_tx_msgs(SUBARU_MAIN_BUS) + long_tx_msgs(SUBARU_MAIN_BUS) + \
            [[SubaruMsg.Brake_Status, SUBARU_CAM_BUS], [SubaruMsg.Throttle, SUBARU_CAM_BUS]]
  FWD_BLACKLISTED_ADDRS = {2: TestSubaruLongitudinalSafetyBase.FWD_BLACKLISTED_ADDRS[2], 0: [SubaruMsg.Brake_Status, SubaruMsg.Throttle]}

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
                                               SubaruMsg.ES_Distance),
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


class TestSubaruGen1LongitudinalStopAndGoSafety(TestSubaruGen1LongitudinalSafety):
  _safety_param_sp = SubaruSafetyFlagsSP.STOP_AND_GO

  TX_MSGS = TestSubaruGen1LongitudinalSafety.TX_MSGS + [[SubaruMsg.Brake_Pedal, SUBARU_CAM_BUS]]
  RELAY_MALFUNCTION_ADDRS = {**TestSubaruGen1LongitudinalSafety.RELAY_MALFUNCTION_ADDRS,
                             SUBARU_CAM_BUS: (*TestSubaruGen1LongitudinalSafety.RELAY_MALFUNCTION_ADDRS[SUBARU_CAM_BUS], SubaruMsg.Brake_Pedal)}
  FWD_BLACKLISTED_ADDRS = {**TestSubaruGen1LongitudinalSafety.FWD_BLACKLISTED_ADDRS,
                           SUBARU_MAIN_BUS: [*TestSubaruGen1LongitudinalSafety.FWD_BLACKLISTED_ADDRS[SUBARU_MAIN_BUS], SubaruMsg.Brake_Pedal]}


class TestSubaruGen1LongitudinalStockAebOffSafety(TestSubaruGen1LongitudinalSafety):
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


class TestSubaruGen1AscentLongitudinalSafety(TestSubaruGen1LongitudinalSafety):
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


class TestSubaruAngleSafetyBase(TestSubaruAngleCruiseMainBase, common.AngleSteeringSafetyTest):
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
  TX_MSGS = lkas_tx_msgs(SUBARU_MAIN_BUS, SubaruMsg.ES_LKAS_ANGLE) + long_tx_msgs(SUBARU_MAIN_BUS) + \
            [[SubaruMsg.Brake_Status, SUBARU_CAM_BUS], [SubaruMsg.Throttle, SUBARU_CAM_BUS]]
  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS_ANGLE, SubaruMsg.ES_Brake, SubaruMsg.ES_Distance, SubaruMsg.ES_Status,
                                               SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State, SubaruMsg.ES_Infotainment),
                             SUBARU_CAM_BUS: (SubaruMsg.Brake_Status, SubaruMsg.Throttle)}
  FWD_BLACKLISTED_ADDRS = {SUBARU_CAM_BUS: [SubaruMsg.ES_LKAS_ANGLE, SubaruMsg.ES_Brake, SubaruMsg.ES_Distance, SubaruMsg.ES_Status,
                                            SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State, SubaruMsg.ES_Infotainment],
                           SUBARU_MAIN_BUS: [SubaruMsg.Brake_Status, SubaruMsg.Throttle]}

  def _set_speed(self, speed):
    # the angle tests' _speed_msg takes m/s
    for _ in range(6):
      self.assertTrue(self._rx(self._speed_msg(speed)))


class TestSubaruEsDistance2SafetyBase(TestSubaruLongitudinalSafetyBase):
  def test_distance_2_gas_limit(self):
    self.safety.set_controls_allowed(True)
    self._set_speed(0.)
    for gas, allowed in ((self.MAX_GAS, True), (self.MAX_GAS + 1, False)):
      msg = self.packer.make_can_msg_safety("ES_Distance_2", SUBARU_MAIN_BUS, {"Cruise_Throttle": gas, "Signal2": 1})
      self.assertEqual(allowed, self._tx(msg))
    for signal2 in range(8):
      msg = self.packer.make_can_msg_safety("ES_Distance_2", SUBARU_MAIN_BUS, {"Cruise_Throttle": self.INACTIVE_GAS, "Signal2": signal2})
      self.assertEqual(signal2 == 1, self._tx(msg), signal2)


class TestSubaruGen1AngleLongitudinalEsDistance2Safety(TestSubaruEsDistance2SafetyBase, TestSubaruGen1AngleLongitudinalSafety):
  FLAGS = TestSubaruGen1AngleLongitudinalSafety.FLAGS | SubaruSafetyFlags.ES_DISTANCE_2
  SAFETY_PARAM = FLAGS
  TX_MSGS = TestSubaruGen1AngleLongitudinalSafety.TX_MSGS + [[SubaruMsg.ES_Distance_2, SUBARU_MAIN_BUS]]
  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (*TestSubaruGen1AngleLongitudinalSafety.RELAY_MALFUNCTION_ADDRS[SUBARU_MAIN_BUS], SubaruMsg.ES_Distance_2),
                             SUBARU_CAM_BUS: TestSubaruGen1AngleLongitudinalSafety.RELAY_MALFUNCTION_ADDRS[SUBARU_CAM_BUS]}
  FWD_BLACKLISTED_ADDRS = {SUBARU_CAM_BUS: [*TestSubaruGen1AngleLongitudinalSafety.FWD_BLACKLISTED_ADDRS[SUBARU_CAM_BUS], SubaruMsg.ES_Distance_2],
                           SUBARU_MAIN_BUS: TestSubaruGen1AngleLongitudinalSafety.FWD_BLACKLISTED_ADDRS[SUBARU_MAIN_BUS]}

  def test_distance_2_angle_long_only(self):
    self.assertEqual(self.safety.set_safety_hooks(CarParams.SafetyModel.subaru, SubaruSafetyFlags.LONG | SubaruSafetyFlags.ES_DISTANCE_2), 0)
    self.assertEqual(SUBARU_MAIN_BUS, self.safety.safety_fwd_hook(SUBARU_CAM_BUS, SubaruMsg.ES_Distance_2))

  def test_fwd_matches_tx_msgs(self):
    flags = (SubaruSafetyFlags.GEN2, SubaruSafetyFlags.LONG, SubaruSafetyFlags.LKAS_ANGLE,
             SubaruSafetyFlags.ASCENT, SubaruSafetyFlags.SWAPPED_HARNESS, SubaruSafetyFlags.CAMERA_BRAKE,
             SubaruSafetyFlags.TURBO_GAS, SubaruSafetyFlags.ES_DISTANCE_2, SubaruSafetyFlags.STEERING_PANDA)
    msg_22c = self.packer.make_can_msg_safety("ES_Distance_2", SUBARU_MAIN_BUS, {"Cruise_Throttle": self.INACTIVE_GAS, "Signal2": 1})
    msg_220 = self.packer.make_can_msg_safety("ES_Brake", SUBARU_MAIN_BUS, {"Brake_Pressure": 0})
    for bits in itertools.product((0, 1), repeat=len(flags)):
      param = sum(f.value for b, f in zip(bits, flags, strict=True) if b)
      self.assertEqual(self.safety.set_safety_hooks(CarParams.SafetyModel.subaru, param), 0)
      self.safety.init_tests()
      self.safety.set_controls_allowed(True)
      self.assertEqual(self.safety.safety_fwd_hook(SUBARU_CAM_BUS, SubaruMsg.ES_Distance_2) == -1, bool(self._tx(msg_22c)), param)
      pt_on_alt = bool(param & SubaruSafetyFlags.GEN2) and not bool(param & SubaruSafetyFlags.SWAPPED_HARNESS)
      if not pt_on_alt:
        self.assertEqual(self.safety.safety_fwd_hook(SUBARU_CAM_BUS, SubaruMsg.ES_Brake) == -1, bool(self._tx(msg_220)), param)


class TestSubaruGen2SwappedHarnessStockLongitudinalSafety(TestSubaruStockLongitudinalSafetyBase):
  SAFETY_PARAM = SubaruSafetyFlags.GEN2 | SubaruSafetyFlags.SWAPPED_HARNESS
  TX_MSGS = [[SubaruMsg.ES_Distance, SUBARU_MAIN_BUS]]
  RELAY_MALFUNCTION_ADDRS = {}
  FWD_BLACKLISTED_ADDRS = {}

  def _lkas_button_msg(self, lkas_pressed=False, lkas_hud=0):
    values = {"LKAS_Dash_State": 2 if lkas_pressed else lkas_hud}
    return self.packer.make_can_msg_safety("ES_LKAS_State", SUBARU_ALT_BUS, values)


class TestSubaruGen2SwappedHarnessLongitudinalSafety(TestSubaruLongitudinalSafetyBase):
  SAFETY_PARAM = SubaruSafetyFlags.GEN2 | SubaruSafetyFlags.LONG | SubaruSafetyFlags.SWAPPED_HARNESS
  TX_MSGS = [[SubaruMsg.ES_Distance, SUBARU_MAIN_BUS]] + long_tx_msgs(SUBARU_MAIN_BUS) + \
            [[SubaruMsg.Brake_Status, SUBARU_CAM_BUS], [SubaruMsg.Throttle, SUBARU_CAM_BUS]]
  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_Brake, SubaruMsg.ES_Distance, SubaruMsg.ES_Status),
                             SUBARU_CAM_BUS: (SubaruMsg.Brake_Status, SubaruMsg.Throttle)}
  FWD_BLACKLISTED_ADDRS = {SUBARU_CAM_BUS: [SubaruMsg.ES_Brake, SubaruMsg.ES_Distance, SubaruMsg.ES_Status],
                           SUBARU_MAIN_BUS: [SubaruMsg.Brake_Status, SubaruMsg.Throttle]}
  RX_CHECK_MSGS = (("Throttle", SUBARU_MAIN_BUS), ("Steering_Torque", SUBARU_ALT_BUS), ("Wheel_Speeds", SUBARU_MAIN_BUS),
                   ("Brake_Status", SUBARU_MAIN_BUS), ("CruiseControl", SUBARU_MAIN_BUS), ("ES_LKAS_State", SUBARU_ALT_BUS),
                   ("ES_Brake", SUBARU_CAM_BUS), ("ES_Distance", SUBARU_CAM_BUS))

  def _lkas_button_msg(self, lkas_pressed=False, lkas_hud=0):
    values = {"LKAS_Dash_State": 2 if lkas_pressed else lkas_hud}
    return self.packer.make_can_msg_safety("ES_LKAS_State", SUBARU_ALT_BUS, values)

  def _car_frame(self, name, bus, values):
    return self.packer.make_can_msg_safety(name, bus, values)

  def test_steering_panda_heartbeat(self):
    steering_panda = bool(self.SAFETY_PARAM & SubaruSafetyFlags.STEERING_PANDA)
    self.assertEqual(steering_panda, self._tx(libsafety_py.make_CANPacket(STEERING_PANDA_HEARTBEAT, SUBARU_ALT_BUS, bytes(8))))

  def test_rx_checks_valid(self):
    for counter in range(2):
      for name, bus in self.RX_CHECK_MSGS:
        self.assertTrue(self._rx(self._car_frame(name, bus, {"COUNTER": counter})), name)
    self.assertTrue(self.safety.safety_config_valid())


class TestSubaruGen2SwappedHarnessTurboGasSafety(TestSubaruGen2SwappedHarnessLongitudinalSafety):
  SAFETY_PARAM = SubaruSafetyFlags.GEN2 | SubaruSafetyFlags.LONG | SubaruSafetyFlags.SWAPPED_HARNESS | SubaruSafetyFlags.TURBO_GAS
  MAX_BRAKE = 600
  MAX_GAS_BP = long_tune(CAR.SUBARU_ASCENT)["THROTTLE_MAX_BP"]
  MAX_GAS_V = long_tune(CAR.SUBARU_ASCENT)["THROTTLE_MAX_V"]
  ABSOLUTE_MAX_GAS = long_tune(CAR.SUBARU_ASCENT)["THROTTLE_MAX"]


class TestSubaruGen2SwappedHarnessAngleLongitudinalSafety(TestSubaruAngleCruiseMainBase, TestSubaruGen2SwappedHarnessLongitudinalSafety):
  CAMERA_DASH = ("ES_DashStatus", SUBARU_ALT_BUS)
  SAFETY_PARAM = SubaruSafetyFlags.GEN2 | SubaruSafetyFlags.LONG | SubaruSafetyFlags.SWAPPED_HARNESS | SubaruSafetyFlags.LKAS_ANGLE
  RX_CHECK_MSGS = (("Throttle", SUBARU_MAIN_BUS), ("Steering_Torque", SUBARU_ALT_BUS), ("Wheel_Speeds", SUBARU_MAIN_BUS),
                   ("Brake_Status", SUBARU_MAIN_BUS), ("ES_Status", SUBARU_CAM_BUS), ("ES_LKAS_State", SUBARU_ALT_BUS),
                   ("ES_DashStatus", SUBARU_ALT_BUS), ("Steering_2", SUBARU_ALT_BUS), ("ES_Brake", SUBARU_CAM_BUS), ("ES_Distance", SUBARU_CAM_BUS))

  def _pcm_status_msg(self, enable):
    values = {"Cruise_Activated": enable}
    return self.packer.make_can_msg_safety("ES_Status", SUBARU_CAM_BUS, values)


class TestSubaruGen2SwappedHarnessAngleEsDistance2Safety(TestSubaruEsDistance2SafetyBase, TestSubaruGen2SwappedHarnessAngleLongitudinalSafety):
  SAFETY_PARAM = TestSubaruGen2SwappedHarnessAngleLongitudinalSafety.SAFETY_PARAM | SubaruSafetyFlags.ES_DISTANCE_2
  TX_MSGS = TestSubaruGen2SwappedHarnessAngleLongitudinalSafety.TX_MSGS + [[SubaruMsg.ES_Distance_2, SUBARU_MAIN_BUS]]
  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (*TestSubaruGen2SwappedHarnessAngleLongitudinalSafety.RELAY_MALFUNCTION_ADDRS[SUBARU_MAIN_BUS],
                                               SubaruMsg.ES_Distance_2),
                             SUBARU_CAM_BUS: TestSubaruGen2SwappedHarnessAngleLongitudinalSafety.RELAY_MALFUNCTION_ADDRS[SUBARU_CAM_BUS]}
  FWD_BLACKLISTED_ADDRS = {SUBARU_CAM_BUS: [*TestSubaruGen2SwappedHarnessAngleLongitudinalSafety.FWD_BLACKLISTED_ADDRS[SUBARU_CAM_BUS],
                                            SubaruMsg.ES_Distance_2],
                           SUBARU_MAIN_BUS: TestSubaruGen2SwappedHarnessAngleLongitudinalSafety.FWD_BLACKLISTED_ADDRS[SUBARU_MAIN_BUS]}


class TestSubaruGen2SwappedHarnessCameraBrakeSafety(TestSubaruEsDistance2SafetyBase, TestSubaruGen2SwappedHarnessAngleLongitudinalSafety):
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

  def test_camera_brake_swapped_only(self):
    self.assertEqual(self.safety.set_safety_hooks(CarParams.SafetyModel.subaru, SubaruSafetyFlags.LONG | SubaruSafetyFlags.CAMERA_BRAKE), 0)
    self.assertEqual(-1, self.safety.safety_fwd_hook(SUBARU_CAM_BUS, SubaruMsg.ES_Brake))
    self.assertEqual(SUBARU_MAIN_BUS, self.safety.safety_fwd_hook(SUBARU_CAM_BUS, SubaruMsg.ES_Distance_2))


class TestSubaruSteeringPandaBase(TestSubaruSafetyBase):
  ALT_MAIN_BUS = SUBARU_MAIN_BUS
  SCANNED_ADDRS = [*common.SafetyTest.SCANNED_ADDRS, *STEERING_PANDA_ADDRS]
  TAP_RELAY_MALFUNCTION_ADDRS = {SUBARU_ALT_BUS: tuple(CAMERA_STEERING_ADDRS)}

  def _to_car(self, name, values):
    return self.packer.make_can_msg_safety(name, SUBARU_ALT_BUS, values)

  def _lkas_button_msg(self, lkas_pressed=False, lkas_hud=0):
    return self.packer.make_can_msg_safety("ES_Cam_LKAS_State", SUBARU_ALT_BUS, {"LKAS_Dash_State": 2 if lkas_pressed else lkas_hud})

  def _car_frame(self, name, bus, values):
    copies = {"ES_LKAS_State": "ES_Cam_LKAS_State", "ES_DashStatus": "ES_Cam_DashStatus"}
    return self.packer.make_can_msg_safety(copies.get(name, name), bus, values)

  def _torque_driver_msg(self, torque):
    return self.packer.make_can_msg_safety("Steering_Torque", SUBARU_ALT_BUS, {"Steer_Torque_Sensor": torque})


class TestSubaruSteeringBlockSafety(common.SafetyTest):
  DBC = "subaru_global_2017_generated"
  SAFETY_MODEL = CarParams.SafetyModel.subaru
  SAFETY_PARAM = SubaruSafetyFlags.STEERING_BLOCK
  TX_MSGS: list[list[int]] = []
  SCANNED_ADDRS = [*common.SafetyTest.SCANNED_ADDRS, *STEERING_PANDA_ADDRS]
  FWD_BUS_LOOKUP = {SUBARU_MAIN_BUS: SUBARU_CAM_BUS, SUBARU_CAM_BUS: SUBARU_MAIN_BUS}
  FWD_BLACKLISTED_ADDRS = {SUBARU_CAM_BUS: CAMERA_STEERING_ADDRS, SUBARU_MAIN_BUS: STEERING_PANDA_ADDRS}


class TestSubaruSteeringBlockOtherFlagsSafety(TestSubaruSteeringBlockSafety):
  SAFETY_PARAM = SubaruSafetyFlags.STEERING_BLOCK | SubaruSafetyFlags.GEN2


class TestSubaruGen2SteeringPandaTorqueSafety(TestSubaruSteeringPandaBase, TestSubaruGen2SwappedHarnessLongitudinalSafety, TestSubaruGen2TorqueSafetyBase):
  SAFETY_PARAM = TestSubaruGen2SwappedHarnessLongitudinalSafety.SAFETY_PARAM | SubaruSafetyFlags.STEERING_PANDA
  TX_MSGS = TestSubaruGen2SwappedHarnessLongitudinalSafety.TX_MSGS + steering_panda_tx_msgs()
  RELAY_MALFUNCTION_ADDRS = {**TestSubaruGen2SwappedHarnessLongitudinalSafety.RELAY_MALFUNCTION_ADDRS,
                             **TestSubaruSteeringPandaBase.TAP_RELAY_MALFUNCTION_ADDRS}

  def _torque_cmd_msg(self, torque, steer_req=1):
    return self._to_car("ES_LKAS", {"LKAS_Output": torque, "LKAS_Request": steer_req})

  def test_angle_steering_refused(self):
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._to_car("ES_LKAS_ANGLE", {"LKAS_Output": 0, "LKAS_Request": 0, "SET_3": 3})))

  def test_collision_warning_from_copy(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._send_brake_msg(0)))
    self.assertTrue(self._rx(self.packer.make_can_msg_safety("ES_Cam_LKAS_State", SUBARU_ALT_BUS, {"LKAS_Alert": 1})))
    self.assertTrue(self._rx(self._cam_brake_msg(0, 100)))
    self.assertEqual(SUBARU_MAIN_BUS, self.safety.safety_fwd_hook(SUBARU_CAM_BUS, SubaruMsg.ES_Brake))


class TestSubaruSteeringPandaAngleBase(TestSubaruSteeringPandaBase, TestSubaruAngleSafetyBase):
  CAMERA_DASH = ("ES_Cam_DashStatus", SUBARU_ALT_BUS)
  ANGLE_CRUISE_BUS = SUBARU_CAM_BUS

  def _angle_cmd_msg(self, angle, enabled, increment_timer=True):
    if increment_timer:
      self.safety.set_timer(self.cnt_angle_cmd * int(1e6 / self.LATERAL_FREQUENCY))
      self.cnt_angle_cmd += 1
    return self._to_car("ES_LKAS_ANGLE", {"LKAS_Output": angle, "LKAS_Request": enabled, "SET_3": 3})

  def _angle_meas_msg(self, angle):
    return self.packer.make_can_msg_safety("Steering_2", SUBARU_ALT_BUS, {"Steering_Angle": angle})

  def _steering_packet(self, addr, bus, data):
    return libsafety_py.make_CANPacket(addr, SUBARU_ALT_BUS, data)

  def _set_speed(self, speed):
    # the angle tests' _speed_msg takes m/s
    for _ in range(6):
      self.assertTrue(self._rx(self._speed_msg(speed)))

  def test_torque_steering_refused(self):
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._to_car("ES_LKAS", {"LKAS_Output": 0, "LKAS_Request": 0})))


class TestSubaruGen2SteeringPandaAngleSafety(TestSubaruSteeringPandaAngleBase, TestSubaruGen2SwappedHarnessCameraBrakeSafety):
  SAFETY_PARAM = TestSubaruGen2SwappedHarnessCameraBrakeSafety.SAFETY_PARAM | SubaruSafetyFlags.STEERING_PANDA
  TX_MSGS = TestSubaruGen2SwappedHarnessCameraBrakeSafety.TX_MSGS + steering_panda_tx_msgs()
  RELAY_MALFUNCTION_ADDRS = {**TestSubaruGen2SwappedHarnessCameraBrakeSafety.RELAY_MALFUNCTION_ADDRS,
                             **TestSubaruSteeringPandaBase.TAP_RELAY_MALFUNCTION_ADDRS}


class TestSubaruGen2SteeringPandaAngleEsDistance2Safety(TestSubaruSteeringPandaAngleBase, TestSubaruGen2SwappedHarnessAngleEsDistance2Safety):
  SAFETY_PARAM = TestSubaruGen2SwappedHarnessAngleEsDistance2Safety.SAFETY_PARAM | SubaruSafetyFlags.STEERING_PANDA
  TX_MSGS = TestSubaruGen2SwappedHarnessAngleEsDistance2Safety.TX_MSGS + steering_panda_tx_msgs()
  RELAY_MALFUNCTION_ADDRS = {**TestSubaruGen2SwappedHarnessAngleEsDistance2Safety.RELAY_MALFUNCTION_ADDRS,
                             **TestSubaruSteeringPandaBase.TAP_RELAY_MALFUNCTION_ADDRS}


class TestSubaruGen2SteeringPandaStockLongitudinalSafety(TestSubaruSteeringPandaBase, TestSubaruGen2SwappedHarnessStockLongitudinalSafety,
                                                         TestSubaruGen2TorqueSafetyBase):
  SAFETY_PARAM = TestSubaruGen2SwappedHarnessStockLongitudinalSafety.SAFETY_PARAM | SubaruSafetyFlags.STEERING_PANDA
  TX_MSGS = TestSubaruGen2SwappedHarnessStockLongitudinalSafety.TX_MSGS + steering_panda_tx_msgs()
  RELAY_MALFUNCTION_ADDRS = TestSubaruSteeringPandaBase.TAP_RELAY_MALFUNCTION_ADDRS

  def _torque_cmd_msg(self, torque, steer_req=1):
    return self._to_car("ES_LKAS", {"LKAS_Output": torque, "LKAS_Request": steer_req})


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
