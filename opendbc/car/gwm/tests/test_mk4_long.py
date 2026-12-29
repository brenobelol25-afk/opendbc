import unittest
import numpy as np
from opendbc.car.gwm.mk4_long import mk4_accel_comp


def test_never_amplifies_and_keeps_sign():
  for v in (0., 5., 10., 15., 20., 30.):
    for a in np.linspace(-3.5, 2.0, 551):
      o = mk4_accel_comp(float(a), v)
      assert abs(o) <= abs(a) + 1e-9
      assert o == 0.0 or np.sign(o) == np.sign(a)


def test_gas_scaled_by_speed():
  assert abs(mk4_accel_comp(0.4, 15 / 3.6) - 0.4 / 1.7) < 1e-6   # town: car over-delivers 1.7x
  assert abs(mk4_accel_comp(0.4, 80 / 3.6) - 0.4 / 1.35) < 1e-6  # highway: still ~1.35x (v15)


def test_monotonic():
  xs = np.linspace(-3.5, 2.0, 551)
  ys = [mk4_accel_comp(float(x), 10.) for x in xs]
  assert all(b >= a - 1e-9 for a, b in zip(ys, ys[1:]))


def test_hard_braking_unchanged():
  assert abs(mk4_accel_comp(-2.0) - -2.0) < 0.1
  assert mk4_accel_comp(-3.5) == -3.5


def test_small_brake_becomes_coast():
  # -0.16 used to cross the -0.15 brake-request threshold; now it stays in the coast band
  assert mk4_accel_comp(-0.16) > -0.15


def test_standstill_hold_uses_stock_hold_request():
  # h6-flex-v20: at a standstill the MK4 holds like the camera's ACC: REQ 25, STANDSTILL, brake down to -81
  from opendbc.can.packer import CANPacker
  from opendbc.can.parser import CANParser  # noqa: F401
  from opendbc.car.gwm import gwmcan
  from opendbc.car.gwm.gwmcan import CanBus
  from opendbc.can.dbc import DBC
  packer = CANPacker('gwm_haval_h6_mk4_generated')
  can = CanBus(None, fingerprint={0: {}, 1: {}, 2: {}})
  M = DBC('gwm_haval_h6_mk4_generated').addr_to_msg[0x143]
  stock = {n: 0 for n in M.sigs}
  stock["BRAKE_OR_GAS_REQ"] = 8
  dat = gwmcan.create_longitudinal_command(packer, can, stock, -0.2, True, True, True, regen=True, braking=True,
                                           longitudinal_stock_raw=bytes(64), hold_counts=40.)[1]
  assert dat[9] & 0x1F == 25 and dat[13] - 181 == -81 and (dat[12] >> 5) & 1 == 1
  dat = gwmcan.create_longitudinal_command(packer, can, stock, -0.2, True, True, True, regen=True, braking=True,
                                           longitudinal_stock_raw=bytes(64))[1]
  assert dat[9] & 0x1F == 13

class TestMk4AccDropout(unittest.TestCase):
  # byte18 of camera ACC (0x2AB): CRUISE_STATE_2 = bits 5..3, ACC_STATUS_BITS = bits 2..0
  @staticmethod
  def _split(b):
    return (b >> 3) & 7, b & 7

  def _drop(self, prev, now):
    from opendbc.car.gwm.carstate import mk4_acc_dropout
    return mk4_acc_dropout(self._split(prev)[0], *self._split(now))

  def test_active_to_0x08_is_a_dropout(self):
    # route ac05687abc min 89: 0x1a -> 0x08 with a lead braking, the car then ignored -3.4 m/s2
    self.assertTrue(self._drop(0x1a, 0x08))
    self.assertTrue(self._drop(0x12, 0x08))

  def test_normal_cancel_and_boot_are_not(self):
    self.assertFalse(self._drop(0x1a, 0x0a))  # driver cancel
    self.assertFalse(self._drop(0x12, 0x0a))
    self.assertFalse(self._drop(0x00, 0x08))  # boot transient
    self.assertFalse(self._drop(0x08, 0x08))
    self.assertFalse(self._drop(0x1a, 0x12))
    self.assertFalse(self._drop(0x1a, 0x2a))  # gas override



class TestMk4AccCmdPerFrame(unittest.TestCase):
  def test_decoder_matches_the_dbc(self):
    # h6-flex-v24: each camera frame's own counters go into the ACC_CMD sent for it
    from opendbc.can import CANPacker, CANParser
    from opendbc.car.gwm.gwmcan import MK4_ACC_CMD_FIELDS, mk4_acc_cmd_values
    packer = CANPacker('gwm_haval_h6_mk4_generated')
    parser = CANParser('gwm_haval_h6_mk4_generated', [("ACC_CMD", 0)], 0)
    for i, ctr in enumerate((0, 7, 14)):
      vals = {"BRAKE_OR_GAS_REQ": 13, "BRAKE_GAS_STATE_2": 131068, "STANDSTILL": 1, "SPEED_REAL": 88,
              "COUNTER_BRAKE": ctr, "BYPASS_ACC1": 300001, "BRAKE_GAS_STATE": 524288, "COUNTER_ACC": (ctr + 3) % 15}
      dat = packer.make_can_msg("ACC_CMD", 0, vals)[1]
      parser.update([(i * 20_000_000, [(0x143, dat, 0)])])
      got = mk4_acc_cmd_values(dat)
      for k in MK4_ACC_CMD_FIELDS:
        if k != "BYPASSME_2":
          self.assertEqual(got[k], int(parser.vl["ACC_CMD"][k]), k)
      self.assertEqual(got["COUNTER_ACC"], (ctr + 3) % 15)
