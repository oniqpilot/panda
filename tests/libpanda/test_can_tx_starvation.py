#!/usr/bin/env python3
"""One backed-up TX queue must not stop host CAN TX on the other buses (P0 2026-12-18, drive 0000000f--a5e20c612b seg 30).

There, bus 0 -> 2 forwarding fell behind a slow bus 2, the bus-2 queue filled, and SPI endpoint 3 refused every host
write for ~1 s because it waits until every queue can take a full write (can_tx_check_min_slots_free). The car's control
frames on bus 0 stopped with it. This drives the real queues (can_common.h), the real host write path (can_comms.h) and
the real SPI endpoint 3 handler (spi.h, spi_can_tx_write in panda.c); the TX interrupt is not compiled here, so a queue
only drains when a test pops it.

Forwarding goes through can_forward; on a build from before it existed, through can_send(..., true) as fdcan.h did
then, so the same tests run against that build and show the stall.
"""
import ctypes
import unittest

from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.structs import CarParams
from panda import pack_can_buffer
from panda.tests.libpanda import libpanda_py

lpp = libpanda_py.libpanda
TX_QUEUES = (lpp.tx1_q, lpp.tx2_q, lpp.tx3_q)  # by bus number
SAFETY_TX_BLOCKED = ctypes.c_uint32.in_dll(lpp, "safety_tx_blocked")
TX_BUFFER_OVERFLOW = ctypes.c_uint32.in_dll(lpp, "tx_buffer_overflow")
SPI_NACKS = ctypes.c_uint32.in_dll(lpp, "spi_can_tx_nack_count") if hasattr(lpp, "spi_can_tx_nack_count") else None

SPI_WRITE = 170              # MAX_CAN_MSGS_PER_SPI_BULK_TRANSFER: the gate's "full write"
CAPACITY = 415               # CAN_TX_BUFFER_SIZE - 1
HOST_RESERVE = SPI_WRITE + 16
FWD_MAX = CAPACITY - HOST_RESERVE  # 229: deepest a queue gets from forwarding alone

FD = bytes(range(32))  # a CAN-FD payload


def drain(q):
  out = []
  pkt = libpanda_py.CANPacket()
  while lpp.can_pop(q, ctypes.byref(pkt)):
    out.append((pkt.addr, pkt.bus))
  return out


def depth(bus):
  return CAPACITY - lpp.can_slots_empty(TX_QUEUES[bus])


def forward(addr, bus, dat=FD):
  """a received frame forwarded to bus, as fdcan.h can_rx does"""
  pkt = libpanda_py.make_CANPacket(addr, bus, dat)
  if hasattr(lpp, "can_forward"):
    lpp.can_forward(pkt, bus)
  else:
    lpp.can_send(pkt, bus, True)


def spi_write(frames):
  """one host write, (addr, dat, bus) each, through SPI endpoint 3: True if ACKed (queued), False if NACKed"""
  buf = bytes(pack_can_buffer(frames)[0])
  return lpp.spi_can_tx_write(buf, len(buf))


def fill(bus, leave=0):
  """host writes of one frame for bus until `leave` slots are free. False if the panda refused one that fit"""
  addr = 0xEA if bus == 2 else 0x1A0
  while lpp.can_slots_empty(TX_QUEUES[bus]) > leave:
    if not spi_write([(addr, FD, bus)]):
      return False
  return True


def stats():
  s = libpanda_py.CanTxStats()
  lpp.can_tx_stats_take(ctypes.byref(s))
  return s


def control_write():
  """what pandad sends every 10 ms on the Ioniq 9: control frames on bus 0, the MDPS copy to the camera on bus 2"""
  return [(0x1A0, FD, 0), (0xCB, FD, 0), (0x12A, FD, 0), (0xEA, FD, 2)]


class TestCanTxStarvation(unittest.TestCase):
  def setUp(self):
    lpp.set_safety_hooks(CarParams.SafetyModel.allOutput, 0)
    lpp.comms_can_reset()
    for q in (lpp.rx_q, *TX_QUEUES):
      drain(q)
    lpp.refresh_can_tx_slots_available()  # as can_clear does at init
    if hasattr(lpp, "can_tx_stats_take"):
      self.base = stats()

  def test_forwarding_backlog_keeps_host_tx_flowing(self):
    # the camera bus falls behind: far more is forwarded to it than it sends
    for i in range(1000):
      forward(0x100 + (i % 0x80), 2)
    self.assertGreater(depth(2), 0)
    self.assertTrue(lpp.can_tx_check_min_slots_free(SPI_WRITE))  # forwarding alone never closes the gate
    # the host's write goes in: bus-0 control frames and the bus-2 MDPS copy
    for _ in range(10):
      self.assertTrue(spi_write(control_write()))
    self.assertEqual([(0x1A0, 0), (0xCB, 0), (0x12A, 0)] * 10, drain(lpp.tx1_q))
    self.assertEqual([(0xEA, 2)] * 10, drain(lpp.tx3_q)[-10:])  # behind the forwarded frames, none lost

  def test_forwarding_is_capped_and_counted(self):
    for i in range(1000):
      forward(0x100 + (i % 0x80), 2)
    self.assertEqual(FWD_MAX, depth(2))
    s = stats()
    self.assertEqual(1000 - FWD_MAX, s.fwd_drop[2] - self.base.fwd_drop[2])
    self.assertEqual(FWD_MAX, s.max_depth[2])
    self.assertEqual(FWD_MAX, s.depth[2])
    self.assertEqual(0, s.fwd_drop[0] - self.base.fwd_drop[0])
    # a frame popped makes room for one more forwarded frame, not more
    drain_one = libpanda_py.CANPacket()
    self.assertTrue(lpp.can_pop(lpp.tx3_q, ctypes.byref(drain_one)))
    forward(0x100, 2)
    forward(0x101, 2)
    self.assertEqual(FWD_MAX, depth(2))

  def test_other_queues_unaffected(self):
    for i in range(1000):
      forward(0x100 + (i % 0x80), 2)
    forward(0x200, 0)
    self.assertEqual([(0x200, 0)], drain(lpp.tx1_q))

  def test_host_frames_still_use_the_whole_queue(self):
    # the host fills bus 2 itself (a bus that doesn't drain): its own frames take every slot, forwarding none
    self.assertTrue(fill(2))
    self.assertEqual(CAPACITY, depth(2))
    forward(0x100, 2)
    self.assertEqual(CAPACITY, depth(2))

  def test_full_bus_does_not_hold_up_other_buses(self):
    # bus 2 doesn't drain at all (camera gone): the host's own copies fill it
    self.assertTrue(fill(2))
    self.assertFalse(lpp.can_tx_check_min_slots_free(SPI_WRITE))
    overflow = TX_BUFFER_OVERFLOW.value
    nacks = SPI_NACKS.value
    # a write for bus 2 alone is still held back: the host retries, nothing is lost
    self.assertFalse(spi_write([(0xEA, FD, 2)]))
    # a write with bus-0 frames goes in; its bus-2 copy is dropped and counted
    self.assertTrue(spi_write(control_write()))
    self.assertEqual([(0x1A0, 0), (0xCB, 0), (0x12A, 0)], drain(lpp.tx1_q))
    self.assertEqual(CAPACITY, depth(2))
    self.assertEqual(overflow + 1, TX_BUFFER_OVERFLOW.value)
    s = stats()
    self.assertEqual(1, s.host_drop[2] - self.base.host_drop[2])
    self.assertEqual(nacks + 1, SPI_NACKS.value)

  def test_frame_for_a_full_queue_never_reaches_the_safety_hook(self):
    self.assertTrue(fill(2))
    flags = int(HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC | HyundaiSafetyFlags.CANFD_ANGLE_STEERING)
    lpp.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, flags)
    blocked = SAFETY_TX_BLOCKED.value
    # 0x123 is not an allowed address: the hook would block and echo it. With bus 2 full it's dropped first
    lpp.can_send(libpanda_py.make_CANPacket(0x123, 2, bytes(8)), 2, False)
    self.assertEqual(blocked, SAFETY_TX_BLOCKED.value)
    self.assertEqual([], drain(lpp.rx_q))
    # with room, the hook still sees and blocks it
    lpp.can_send(libpanda_py.make_CANPacket(0x123, 0, bytes(8)), 0, False)
    self.assertEqual(blocked + 1, SAFETY_TX_BLOCKED.value)

  def test_write_to_a_full_bus_alone_is_refused(self):
    self.assertTrue(fill(0))
    self.assertFalse(spi_write([(0x1A0, FD, 0)]))
    self.assertFalse(spi_write([(0x1A0, FD, 0), (0x1A0, FD, 0)]))
    drain_one = libpanda_py.CANPacket()
    self.assertTrue(lpp.can_pop(lpp.tx1_q, ctypes.byref(drain_one)))
    self.assertFalse(spi_write([(0x1A0, FD, 0), (0x1A0, FD, 0)]))  # room for one of its two frames: not enough
    self.assertTrue(spi_write([(0x1A0, FD, 0)]))

  def test_admission_counts_frames_split_across_writes(self):
    # bus 0 is full; bus 2 has room for exactly one frame
    self.assertTrue(fill(0))
    self.assertTrue(fill(2, leave=1))
    one_bus2 = bytes(pack_can_buffer([(0xEA, FD, 2)])[0])
    one_bus0 = bytes(pack_can_buffer([(0x1A0, FD, 0)])[0])
    # nothing completes in a write that's only the start of a frame: no bus has room for "its" frames
    self.assertFalse(lpp.can_tx_write_admissible(one_bus2[:10], 10))
    # the first part of a bus-2 frame goes in only together with something that fits; here, nothing does
    self.assertFalse(lpp.spi_can_tx_write(one_bus0 + one_bus2[:10], len(one_bus0) + 10))
    # a bus-2 frame that fits, then the start of the next one
    self.assertTrue(lpp.spi_can_tx_write(one_bus2 + one_bus2[:10], len(one_bus2) + 10))
    self.assertEqual(CAPACITY, depth(2))
    # the rest of that frame completes in the next write: it counts for bus 2, which is now full
    rest = one_bus2[10:]
    self.assertFalse(lpp.can_tx_write_admissible(rest, len(rest)))
    drain_one = libpanda_py.CANPacket()
    self.assertTrue(lpp.can_pop(lpp.tx3_q, ctypes.byref(drain_one)))
    self.assertTrue(lpp.can_tx_write_admissible(rest, len(rest)))
    self.assertTrue(lpp.spi_can_tx_write(rest, len(rest)))
    self.assertEqual(CAPACITY, depth(2))

  def test_frames_for_other_buses_need_no_room(self):
    # bus 3 does not exist: its frames need no slot (can_send drops them), and a write of only those goes in
    self.assertTrue(fill(0))
    buf = bytes(pack_can_buffer([(0x1A0, FD, 3)])[0])
    self.assertFalse(lpp.can_tx_write_admissible(buf, len(buf)))
    buf = bytes(pack_can_buffer([(0x1A0, FD, 3), (0x2A0, FD, 1)])[0])
    self.assertTrue(lpp.can_tx_write_admissible(buf, len(buf)))

  def test_max_depth_window(self):
    for i in range(50):
      forward(0x100 + i, 1)
    for _ in range(40):
      drain_one = libpanda_py.CANPacket()
      lpp.can_pop(lpp.tx2_q, ctypes.byref(drain_one))
    s = stats()
    self.assertEqual(50, s.max_depth[1])
    self.assertEqual(10, s.depth[1])
    s = stats()
    self.assertEqual(10, s.max_depth[1])  # a new window starts at the depth it was read at


class Seg30LoadModel:
  """The seg-30 load with the real queues and SPI endpoint: 3320 fr/s forwarded 0 -> 2; bus 2 sends 3350 fr/s, 2850 fr/s
  for 1.2 s (the slowdown), then 3990 fr/s; the host writes control_write() every 10 ms. pandad's send thread: the
  oldest message first, retried every 0.2 ms while NACKed. max_age_ms None: as before (no stale drop under 1 s)."""
  DT = 1e-4

  def __init__(self, max_age_ms=None):
    self.max_age = None if max_age_ms is None else max_age_ms / 1e3
    self.nacks = 0
    self.bus0_ages = []      # age of each bus-0 frame's message when the panda took it
    self.copy_waits = []     # bus-2 MDPS copy: message time to leaving the bus-2 queue
    self.stale_msgs = 0
    self.stall = 0.0         # longest time the oldest message waited for an ACK

  def bus2_rate(self, t):
    return 3350 if t < 0.5 else (2850 if t < 1.7 else 3990)

  def run(self, seconds=3.0):
    pending = []  # message times, oldest first
    copies = []   # times of host copies in the bus-2 queue, in order
    rx_acc = drain_acc = 0.0
    next_msg = 0.0
    refused_since = None  # start of the current run of NACKs
    pkt = libpanda_py.CANPacket()
    for step in range(int(seconds / self.DT)):
      t = step * self.DT
      rx_acc += 3320 * self.DT
      while rx_acc >= 1.0:
        forward(0x100 + (step % 0x80), 2)
        rx_acc -= 1.0
      drain_acc = min(drain_acc + self.bus2_rate(t) * self.DT, 2.0)
      while drain_acc >= 1.0 and lpp.can_pop(lpp.tx3_q, ctypes.byref(pkt)):
        drain_acc -= 1.0
        if pkt.addr == 0xEA:
          self.copy_waits.append(t - copies.pop(0))
      drain(lpp.tx1_q)
      lpp.refresh_can_tx_slots_available()  # process_can does after each frame it sends
      if t >= next_msg:
        pending.append(t)
        next_msg += 0.01
      if self.max_age is not None:
        while pending and t - pending[0] > self.max_age:
          pending.pop(0)
          self.stale_msgs += 1
      if pending and step % 2 == 0:
        if spi_write(control_write()):
          self.bus0_ages += [t - pending[0]] * 3
          copies.append(pending[0])
          pending.pop(0)
          if refused_since is not None:
            self.stall = max(self.stall, t - refused_since)
          refused_since = None
        else:
          self.nacks += 1
          refused_since = t if refused_since is None else refused_since
    if refused_since is not None:
      self.stall = max(self.stall, seconds - refused_since)
    return self


class TestSeg30Load(unittest.TestCase):
  def setUp(self):
    TestCanTxStarvation.setUp(self)
    self.overflow = TX_BUFFER_OVERFLOW.value

  def test_seg30_load(self):
    m = Seg30LoadModel(max_age_ms=40).run()
    late = sum(a > 0.040 for a in m.bus0_ages)
    print("\nseg30 model: " + ", ".join([
      f"NACKs {m.nacks}",
      f"longest NACK run {m.stall * 1e3:.1f} ms",
      f"bus-0 frames {len(m.bus0_ages)} (max age {max(m.bus0_ages) * 1e3:.1f} ms, >40 ms: {late})",
      f"stale messages dropped {m.stale_msgs}",
      f"MDPS copy max wait in the bus-2 queue {max(m.copy_waits) * 1e3:.1f} ms",
      f"tx overflow {TX_BUFFER_OVERFLOW.value - self.overflow}",
    ]))
    if hasattr(lpp, "can_tx_stats_take"):
      s = stats()
      host_drop = [a - b for a, b in zip(s.host_drop, self.base.host_drop, strict=True)]
      print(f"seg30 model: forwarded frames dropped on bus 2 {s.fwd_drop[2] - self.base.fwd_drop[2]}, host frames dropped {host_drop}")
    self.assertEqual(0, m.nacks)
    self.assertEqual(0, late)
    self.assertEqual(300, len(m.bus0_ages) // 3)  # every message, on time
    self.assertEqual(0, m.stale_msgs)
    self.assertEqual(0, TX_BUFFER_OVERFLOW.value - self.overflow)  # no host frame lost


if __name__ == "__main__":
  unittest.main()
