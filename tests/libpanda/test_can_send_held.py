#!/usr/bin/env python3
"""can_send with a held frame: a frame the safety mode allows and holds (CanMsg.held, the Hyundai CAN-FD SPAS2 blinker
piggyback) is never queued. The safety mode sends its own frame right behind the next stock one (safety_rx_tx_hook,
called from the FDCAN RX interrupt, which this host build does not compile: that call site is checked on the car only)."""
import ctypes
import unittest

from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.structs import CarParams
from panda import DLC_TO_LEN
from panda.tests.libpanda import libpanda_py

lpp = libpanda_py.libpanda
TIMER = ctypes.c_uint32.in_dll(lpp, "timer")
SAFETY_TX_BLOCKED = ctypes.c_uint32.in_dll(lpp, "safety_tx_blocked")

SPAS2 = 0x16A
IONIQ_9 = int(HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC | HyundaiSafetyFlags.CANFD_ANGLE_STEERING)
PIGGYBACK = int(HyundaiSafetyFlags.CANFD_SPAS_PIGGYBACK)
IDLE = bytes.fromhex("0101000000000000000000000303000000001000") + bytes(9)


def spas2(counter, body, blink=0):
  dat = bytearray(3) + bytearray(body)
  dat[2] = counter % 256
  dat[16] |= blink << 5
  dat[0:2] = hkg_can_fd_checksum(SPAS2, None, dat).to_bytes(2, "little")
  return bytes(dat)


def drain(q):
  out = []
  pkt = libpanda_py.CANPacket()
  while lpp.can_pop(q, ctypes.byref(pkt)):
    out.append((pkt.addr, bytes(pkt.data[:DLC_TO_LEN[pkt.data_len_code]]), pkt.bus, pkt.rejected))
  return out


class TestCanSendHeld(unittest.TestCase):
  def setUp(self):
    lpp.comms_can_reset()
    for q in (lpp.rx_q, lpp.tx1_q, lpp.tx2_q, lpp.tx3_q):
      drain(q)
    TIMER.value = 1_000_000
    self.counter = 0

  def stock(self):
    """a stock SPAS2 on bus 0, as the RX interrupt handles it: the frame sent behind it, or None"""
    TIMER.value += 20_000
    self.counter += 1
    msg = libpanda_py.make_CANPacket(SPAS2, 0, spas2(self.counter, IDLE))
    lpp.safety_rx_hook(msg)
    out = libpanda_py.CANPacket()
    return out if lpp.safety_rx_tx_hook(msg, ctypes.byref(out)) else None

  def send(self, dat, addr=SPAS2, bus=0):
    lpp.can_send(libpanda_py.make_CANPacket(addr, bus, dat), bus, False)

  def test_held_frame_is_not_queued(self):
    lpp.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, IONIQ_9 | PIGGYBACK)
    for _ in range(10):
      self.assertIsNone(self.stock())
    blocked = SAFETY_TX_BLOCKED.value
    self.send(spas2(0, bytes(29), blink=3))
    self.assertEqual([], drain(lpp.tx1_q))  # allowed but held: not queued
    self.assertEqual([], drain(lpp.rx_q))   # not rejected either
    self.assertEqual(blocked, SAFETY_TX_BLOCKED.value)

    # the safety mode's own frame, as fdcan.h queues it behind the stock one
    out = self.stock()
    self.assertIsNotNone(out)
    lpp.can_set_checksum(ctypes.byref(out))
    lpp.can_send(ctypes.byref(out), 0, True)
    self.assertEqual([(SPAS2, spas2(self.counter + 1, IDLE, blink=3), 0, 0)], drain(lpp.tx1_q))

  def test_other_allowed_frames_are_queued(self):
    lpp.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, IONIQ_9 | PIGGYBACK)
    self.send(bytes(16), addr=0x12A)  # LFA, allowed unengaged with no steer request
    self.assertEqual([(0x12A, bytes(16), 0, 0)], drain(lpp.tx1_q))

  def test_refused_without_the_stock_stream(self):
    # without the RX-side call (or the stock stream) the request is refused, never queued
    for param in (IONIQ_9 | PIGGYBACK, IONIQ_9):
      self.setUp()
      lpp.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, param)
      blocked = SAFETY_TX_BLOCKED.value
      self.send(spas2(0, bytes(29), blink=3))
      self.assertEqual([], drain(lpp.tx1_q))
      rx = drain(lpp.rx_q)
      self.assertEqual(1, len(rx))
      self.assertEqual(1, rx[0][3])  # returned to the host as rejected
      self.assertEqual(blocked + 1, SAFETY_TX_BLOCKED.value)

  def test_all_output_unchanged(self):
    lpp.set_safety_hooks(CarParams.SafetyModel.allOutput, 0)
    self.send(spas2(0, bytes(29), blink=3))
    self.assertEqual([(SPAS2, spas2(0, bytes(29), blink=3), 0, 0)], drain(lpp.tx1_q))


if __name__ == "__main__":
  unittest.main()
