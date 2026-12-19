import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.values import CAR, DBC, SubaruFlags
from opendbc.sunnypilot.car.subaru.subarucan_ext import create_brake_pedal, create_throttle


class TestSubaruFingerprint(unittest.TestCase):
  def test_fw_version_format(self):
    for platform, fws_per_ecu in FW_VERSIONS.items():
      for (ecu, _, _), fws in fws_per_ecu.items():
        fw_size = len(fws[0])
        for fw in fws:
          assert len(fw) == fw_size, f"{platform} {ecu}: {len(fw)} {fw_size}"


class TestSubaruPreglobalSngParity(unittest.TestCase):
  def test_preglobal_sng_odd_parity(self):
    packer = CANPacker(DBC[CAR.SUBARU_OUTBACK_PREGLOBAL_2018][Bus.pt])
    cp = structs.CarParams(flags=int(SubaruFlags.PREGLOBAL))
    thr_base = {
      "Throttle_Pedal": 0, "COUNTER": 0, "Signal1": 0, "Not_Full_Throttle": 1,
      "Signal2": 0, "Engine_RPM": 800, "Off_Throttle": 1, "Signal3": 0,
      "Throttle_Cruise": 0, "Throttle_Combo": 0, "Throttle_Body": 0,
      "Off_Throttle_2": 1, "Signal4": 0,
    }
    for cnt in range(16):
      thr_base["COUNTER"] = cnt
      for send_resume in (False, True):
        _, dat, _ = create_throttle(packer, cp, thr_base, send_resume)
        self.assertEqual(int.from_bytes(dat, "little").bit_count() % 2, 1, (cnt, send_resume))
    bp_base = {"Speed": 0, "Brake_Pedal": 0, "Signal1": 0}
    for send_resume in (False, True):
      _, dat, _ = create_brake_pedal(packer, cp, bp_base, send_resume)
      self.assertEqual(int.from_bytes(dat, "little").bit_count() % 2, 1, send_resume)
