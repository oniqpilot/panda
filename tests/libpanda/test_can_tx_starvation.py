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
from unittest import mock

from opendbc.can import CANPacker
from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.structs import CarParams
from panda import DLC_TO_LEN, Panda, pack_can_buffer
from panda.python.spi import PandaSpiNackResponse
from panda.tests.libpanda import libpanda_py

lpp = libpanda_py.libpanda
TX_QUEUES = (lpp.tx1_q, lpp.tx2_q, lpp.tx3_q)  # the host lanes, by bus number
FWD_QUEUES = (lpp.fwd1_q, lpp.fwd2_q, lpp.fwd3_q)  # the forwarding lanes
SAFETY_TX_BLOCKED = ctypes.c_uint32.in_dll(lpp, "safety_tx_blocked")
TX_BUFFER_OVERFLOW = ctypes.c_uint32.in_dll(lpp, "tx_buffer_overflow")
SPI_NACKS = ctypes.c_uint32.in_dll(lpp, "spi_can_tx_nack_count") if hasattr(lpp, "spi_can_tx_nack_count") else None
TIMER_US = ctypes.c_uint32.in_dll(lpp, "timer")  # board/fake_stm.h: microsecond_timer_get()
MAX_CAN_MSGS_PER_USB_BULK_TRANSFER = 51  # config.h
MAX_HEAD_WAIT_US = 10000     # CAN_TX_MAX_HEAD_WAIT_US

SPI_WRITE = 170              # MAX_CAN_MSGS_PER_SPI_BULK_TRANSFER: the gate's "full write"
HOST_CAPACITY = SPI_WRITE + 16  # CAN_TX_HOST_SIZE - 1: a host lane's usable slots
FWD_MAX = 229                # CAN_TX_FWD_SIZE - 1: a forwarding lane's usable slots

FD = bytes(range(32))  # a CAN-FD payload


def drain(q):
  out = []
  pkt = libpanda_py.CANPacket()
  while lpp.can_pop(q, ctypes.byref(pkt)):
    out.append((pkt.addr, pkt.bus))
  return out


def depth(bus):
  """frames queued for bus, both lanes"""
  return (HOST_CAPACITY - lpp.can_slots_empty(TX_QUEUES[bus])) + (FWD_MAX - lpp.can_slots_empty(FWD_QUEUES[bus]))


def forward(addr, bus, dat=FD):
  """a received frame forwarded to bus, as fdcan.h can_rx does"""
  pkt = libpanda_py.make_CANPacket(addr, bus, dat)
  if hasattr(lpp, "can_forward"):
    lpp.can_forward(pkt, bus)
  else:
    lpp.can_send(pkt, bus, True)


def packed(frames):
  """(addr, dat, bus) frames as one host write"""
  return b"".join(bytes(c) for c in pack_can_buffer(frames))


def spi_write(frames):
  """one host write, (addr, dat, bus) each, through SPI endpoint 3: True if ACKed (queued), False if NACKed"""
  buf = packed(frames)
  return lpp.spi_can_tx_write(buf, len(buf))


def addrs(q):
  return [a for a, _ in drain(q)]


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


def control_write(msg=0):
  """what pandad sends every 10 ms on the Ioniq 9: control frames on bus 0, the MDPS copy to the camera on bus 2.
  The first 4 data bytes carry the message number, so a frame leaving a queue tells which message it came from"""
  dat = msg.to_bytes(4, "little") + FD[4:]
  return [(0x1A0, dat, 0), (0xCB, dat, 0), (0x12A, dat, 0), (0xEA, dat, 2)]


def msg_of(pkt):
  return int.from_bytes(bytes(pkt.data[:4]), "little")


def tx_pop(bus):
  """the TX interrupt taking the next frame for a bus (process_can's can_tx_next: host lane first): None if none"""
  pkt = libpanda_py.CANPacket()
  return pkt if lpp.can_tx_next(bus, ctypes.byref(pkt)) else None


def hold(bus):
  """a frame of the panda's own (no safety hook) at the head of bus's host lane, waited past the bound"""
  lpp.can_send(libpanda_py.make_CANPacket(0x7FF, bus, bytes(8)), bus, True)
  TIMER_US.value += MAX_HEAD_WAIT_US + 1
  assert lpp.can_tx_head_waited_too_long(bus)


class TestCanTxStarvation(unittest.TestCase):
  def setUp(self):
    lpp.set_safety_hooks(CarParams.SafetyModel.allOutput, 0)
    lpp.comms_can_reset()
    for q in (lpp.rx_q, *TX_QUEUES, *FWD_QUEUES):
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
    # round 4: the copies have their own lane and go out ahead of the forwarded backlog
    self.assertEqual([0xEA] * 10, [tx_pop(2).addr for _ in range(10)])
    self.assertEqual(0x100, tx_pop(2).addr)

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
    self.assertTrue(lpp.can_pop(lpp.fwd3_q, ctypes.byref(drain_one)))
    forward(0x100, 2)
    forward(0x101, 2)
    self.assertEqual(FWD_MAX, depth(2))

  def test_other_queues_unaffected(self):
    for i in range(1000):
      forward(0x100 + (i % 0x80), 2)
    forward(0x200, 0)
    self.assertEqual([(0x200, 0)], drain(lpp.fwd1_q))

  def test_host_and_forwarding_lanes_are_separate(self):
    # the host fills its bus-2 lane itself (a bus that doesn't drain): forwarding still has its own lane
    self.assertTrue(fill(2))
    self.assertEqual(HOST_CAPACITY, depth(2))
    forward(0x100, 2)
    self.assertEqual(HOST_CAPACITY + 1, depth(2))
    self.assertEqual(0xEA, tx_pop(2).addr)  # host lane first

  def test_host_frame_keeps_forwarded_frames_still_forwarded(self):
    # round 5: a host frame removes queued forwarded frames of its address only where the safety mode no longer forwards
    # them from the bus they came from; passthrough forwards 0 <-> 2 throughout, so all of them stay, in order
    lpp.set_safety_hooks(CarParams.SafetyModel.allOutput, 1)
    for i in range(3):
      lpp.can_forward(libpanda_py.make_CANPacket(0x300, 0, bytes([i]) * 8), 2)
    self.assertTrue(spi_write([(0x300, bytes(8), 2)]))
    self.assertEqual([0x300] * 4, [tx_pop(2).addr for _ in range(4)])
    self.assertIsNone(tx_pop(2))

  def test_a_bus_is_idle_only_with_both_lanes_empty(self):
    # can_send_behind (fdcan.h) puts the panda's held frame straight into the TX FIFO only on an idle bus
    self.assertTrue(lpp.can_tx_lanes_empty(2))
    forward(0x100, 2)
    self.assertFalse(lpp.can_tx_lanes_empty(2))  # a forwarded frame alone keeps the bus busy
    self.assertTrue(lpp.can_tx_lanes_empty(0))
    self.assertEqual(0x100, tx_pop(2).addr)
    self.assertTrue(lpp.can_tx_lanes_empty(2))
    self.assertTrue(spi_write([(0xEA, FD, 2)]))
    self.assertFalse(lpp.can_tx_lanes_empty(2))  # and so does a host frame alone
    self.assertEqual(0xEA, tx_pop(2).addr)
    self.assertTrue(lpp.can_tx_lanes_empty(2))

  def test_write_with_a_frame_for_a_full_bus_is_refused_whole(self):
    # bus 2 doesn't drain at all (camera gone): the host's own copies fill it
    self.assertTrue(fill(2))
    self.assertFalse(lpp.can_tx_check_min_slots_free(SPI_WRITE))
    overflow = TX_BUFFER_OVERFLOW.value
    nacks = SPI_NACKS.value
    # the control write carries a bus-2 copy: refused whole, so its bus-0 frames are never ACKed and then lost
    self.assertFalse(spi_write([(0xEA, FD, 2)]))
    self.assertFalse(spi_write(control_write()))
    self.assertEqual([], drain(lpp.tx1_q))
    self.assertEqual(HOST_CAPACITY, depth(2))
    self.assertEqual(overflow, TX_BUFFER_OVERFLOW.value)
    self.assertEqual(nacks + 2, SPI_NACKS.value)
    s = stats()
    self.assertEqual(0, sum(s.host_drop) - sum(self.base.host_drop))
    # a write for bus 0 alone still goes in: the full bus 2 holds up only writes with frames for it
    self.assertTrue(spi_write(control_write()[:3]))
    self.assertEqual([(0x1A0, 0), (0xCB, 0), (0x12A, 0)], drain(lpp.tx1_q))

  def test_mixed_write_is_never_acked_while_dropping_control_frames(self):
    # review r1: one slot left on bus 0, room on bus 2. The bus-2 copy used to make the write admissible, the first
    # bus-0 frame took the last slot and the other two were dropped, behind an ACK, so the host never resent them
    self.assertTrue(fill(0, leave=1))
    overflow = TX_BUFFER_OVERFLOW.value
    self.assertFalse(spi_write(control_write()))
    self.assertEqual(HOST_CAPACITY - 1, depth(0))
    self.assertEqual(0, depth(2))
    self.assertEqual(overflow, TX_BUFFER_OVERFLOW.value)
    # bus 0 drains two frames: now all three fit, and the retried write goes in whole
    pkt = libpanda_py.CANPacket()
    for _ in range(2):
      self.assertTrue(lpp.can_pop(lpp.tx1_q, ctypes.byref(pkt)))
    self.assertTrue(spi_write(control_write()))
    self.assertEqual([0x1A0, 0xCB, 0x12A], addrs(lpp.tx1_q)[-3:])
    self.assertEqual([0xEA], addrs(lpp.tx3_q))
    self.assertEqual(overflow, TX_BUFFER_OVERFLOW.value)

  def test_write_larger_than_a_queue_has_room_for_is_refused(self):
    # every queue has room for a full write (the old fast path), but this write has more frames than bus 0 has room
    # for: small frames, so one SPI write holds more than MAX_CAN_MSGS_PER_SPI_BULK_TRANSFER of them
    self.assertTrue(fill(0, leave=SPI_WRITE))
    self.assertTrue(lpp.can_tx_check_min_slots_free(SPI_WRITE))
    overflow = TX_BUFFER_OVERFLOW.value
    self.assertFalse(spi_write([(0x100 + i, b"", 0) for i in range(SPI_WRITE + 1)]))
    self.assertEqual(HOST_CAPACITY - SPI_WRITE, depth(0))
    self.assertTrue(spi_write([(0x100 + i, b"", 0) for i in range(SPI_WRITE)]))
    self.assertEqual(HOST_CAPACITY, depth(0))
    self.assertEqual(overflow, TX_BUFFER_OVERFLOW.value)

  def test_start_of_a_split_frame_goes_in_while_another_bus_is_full(self):
    # review r1: bus 0 full, bus 2 empty. The first part of a bus-2 frame completes no frame; it used to be NACKed
    # for as long as bus 0 stayed full, and the host can't send the rest before it's ACKed
    self.assertTrue(fill(0))
    one_bus2 = packed([(0xEA, FD, 2)])
    self.assertTrue(lpp.spi_can_tx_write(one_bus2[:10], 10))
    self.assertTrue(lpp.spi_can_tx_write(one_bus2[10:], len(one_bus2) - 10))
    self.assertEqual([0xEA], addrs(lpp.tx3_q))

  def test_split_frame_for_a_full_bus_waits_for_room(self):
    self.assertTrue(fill(2))
    one_bus2 = packed([(0xEA, FD, 2)])
    self.assertTrue(lpp.spi_can_tx_write(one_bus2[:10], 10))       # only buffered, takes no slot
    self.assertFalse(lpp.spi_can_tx_write(one_bus2[10:], len(one_bus2) - 10))  # completes a frame bus 2 can't take
    pkt = libpanda_py.CANPacket()
    self.assertTrue(lpp.can_pop(lpp.tx3_q, ctypes.byref(pkt)))
    self.assertTrue(lpp.spi_can_tx_write(one_bus2[10:], len(one_bus2) - 10))
    self.assertEqual(0xEA, addrs(lpp.tx3_q)[-1])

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
    # nothing completes in a write that's only the start of a frame: it needs no room
    self.assertTrue(lpp.can_tx_write_admissible(one_bus2[:10], 10))
    # with a bus-0 frame in front, it needs room on bus 0
    self.assertFalse(lpp.spi_can_tx_write(one_bus0 + one_bus2[:10], len(one_bus0) + 10))
    # a bus-2 frame that fits, then the start of the next one
    self.assertTrue(lpp.spi_can_tx_write(one_bus2 + one_bus2[:10], len(one_bus2) + 10))
    self.assertEqual(HOST_CAPACITY, depth(2))
    # the rest of that frame completes in the next write: it counts for bus 2, which is now full
    rest = one_bus2[10:]
    self.assertFalse(lpp.can_tx_write_admissible(rest, len(rest)))
    drain_one = libpanda_py.CANPacket()
    self.assertTrue(lpp.can_pop(lpp.tx3_q, ctypes.byref(drain_one)))
    self.assertTrue(lpp.can_tx_write_admissible(rest, len(rest)))
    self.assertTrue(lpp.spi_can_tx_write(rest, len(rest)))
    self.assertEqual(HOST_CAPACITY, depth(2))

  def test_frames_for_other_buses_need_no_room(self):
    # bus 3 does not exist: its frames need no slot (can_send drops them, as it always has)
    self.assertTrue(fill(0))
    for frames, ok in (([(0x1A0, FD, 3)], True), ([(0x1A0, FD, 3), (0x2A0, FD, 1)], True),
                       ([(0x1A0, FD, 3), (0x2A0, FD, 0)], False)):
      buf = packed(frames)
      self.assertEqual(ok, lpp.can_tx_write_admissible(buf, len(buf)), frames)

  def test_write_refused_while_its_queue_head_waits_too_long(self):
    # review r2 (b), PM ruling (2): bus 0 held (losing arbitration): the frames in its queue stay, however long, and a
    # new bus-0 write is refused once the head has waited past the bound, before the safety hook sees it
    TIMER_US.value = 5_000_000
    self.assertTrue(spi_write(control_write(1)[:3]))
    TIMER_US.value += MAX_HEAD_WAIT_US
    self.assertTrue(spi_write(control_write(2)[:3]))     # the head has waited exactly the bound: admitted
    TIMER_US.value += 1                                  # the head has waited 10.001 ms
    self.assertTrue(lpp.can_tx_head_waited_too_long(0))
    self.assertFalse(spi_write(control_write(3)[:3]))    # refused whole
    self.assertFalse(spi_write(control_write(3)))        # with the bus-2 copy too: one write, one bus held
    self.assertTrue(spi_write(control_write(3)[3:]))     # the bus-2 copy on its own goes
    s = stats()
    self.assertEqual([2, 0, 0], [a - b for a, b in zip(s.wait_nack, self.base.wait_nack, strict=True)])
    # the frames that went in are taken 100 ms late. allOutput's hook keeps no state, so accepting them changed nothing:
    # they are dropped, as if refused at admission (review op-r2 B1). A frame whose acceptance changed state is never
    # dropped (TestAcceptedCopiesReachTheBus)
    TIMER_US.value += 100_000
    self.assertIsNone(tx_pop(0))
    self.assertEqual([6, 0, 0], [a - b for a, b in zip(stats().age_drop, self.base.age_drop, strict=True)])
    self.assertFalse(lpp.can_tx_head_waited_too_long(0))
    self.assertTrue(spi_write(control_write(4)[:3]))     # drained: admitted again

  def test_forwarded_backlog_never_holds_up_the_host(self):
    # round 4: a forwarded backlog that has waited however long refuses nothing, and the copy goes out next
    TIMER_US.value = 6_000_000
    for i in range(20):
      forward(0x100 + i, 2)
    TIMER_US.value += 10 * MAX_HEAD_WAIT_US
    self.assertFalse(lpp.can_tx_head_waited_too_long(2))
    self.assertTrue(spi_write(control_write(1)[3:]))
    self.assertEqual(0xEA, tx_pop(2).addr)
    self.assertEqual([0x100 + i for i in range(20)], [tx_pop(2).addr for _ in range(20)])

  def test_held_host_head_refuses_only_its_bus(self):
    TIMER_US.value = 6_500_000
    hold(2)
    self.assertFalse(spi_write(control_write(1)[3:]))    # a copy would wait behind a host frame held 10 ms
    self.assertTrue(spi_write(control_write(1)[:3]))     # bus 0 is not held up

  def test_refused_write_never_reaches_the_safety_hook(self):
    flags = int(HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC | HyundaiSafetyFlags.CANFD_ANGLE_STEERING)
    lpp.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, flags)
    TIMER_US.value = 7_000_000
    hold(0)
    blocked = SAFETY_TX_BLOCKED.value
    # 0x123 is not an allowed address: the hook would block and echo it. Behind the held head it never gets there
    self.assertFalse(spi_write([(0x123, bytes(8), 0)]))
    self.assertEqual(blocked, SAFETY_TX_BLOCKED.value)
    self.assertEqual([], drain(lpp.rx_q))

  def test_max_depth_window(self):
    for i in range(50):
      forward(0x100 + i, 1)
    for _ in range(40):
      drain_one = libpanda_py.CANPacket()
      lpp.can_pop(lpp.fwd2_q, ctypes.byref(drain_one))
    s = stats()
    self.assertEqual(50, s.max_depth[1])
    self.assertEqual(10, s.depth[1])
    s = stats()
    self.assertEqual(10, s.max_depth[1])  # a new window starts at the depth it was read at


def write_buses(w):
  """the buses of the frames in one host write"""
  pos, buses = 0, set()
  while pos < len(w):
    buses.add((w[pos] >> 1) & 7)
    pos += 6 + DLC_TO_LEN[w[pos] >> 4]
  return buses


class SpiCanHandle:
  """a Panda handle whose CAN writes (endpoint 3) go to the real SPI endpoint handler in libpanda: a NACK raises
  PandaSpiNackResponse, as python/spi.py does"""
  def __init__(self):
    self.writes = []

  def bulkWrite(self, endpoint, data, timeout=0):
    assert endpoint == 3
    data = bytes(data)
    self.writes.append(data)
    if not lpp.spi_can_tx_write(data, len(data)):
      raise PandaSpiNackResponse
    return len(data)


class TestPythonCanSend(unittest.TestCase):
  """Panda.can_send_many over SPI: one write per bus, so a full bus refuses only its own frames"""
  def setUp(self):
    TestCanTxStarvation.setUp(self)
    self.panda = Panda.__new__(Panda)  # no device: only the handle is used
    self.panda.can_version = Panda.CAN_PACKET_VERSION
    self.panda._handle = SpiCanHandle()

  def test_full_bus_refuses_only_its_own_frames(self):
    # review r2: bus 2 full, bus 0 empty. One mixed write would be NACKed whole until the timeout, bus 0 included
    self.assertTrue(fill(2))
    with self.assertRaises(PandaSpiNackResponse):
      self.panda.can_send_many([[a, d, b] for a, d, b in control_write()], timeout=10)
    self.assertEqual([0x1A0, 0xCB, 0x12A], addrs(lpp.tx1_q))
    self.assertEqual(HOST_CAPACITY, depth(2))
    self.assertEqual({0}, write_buses(self.panda._handle.writes[0]))
    self.assertTrue(all(write_buses(w) == {2} for w in self.panda._handle.writes[1:]))

  def test_every_bus_goes_in_its_own_write(self):
    self.panda.can_send_many([[a, d, b] for a, d, b in control_write()])
    self.assertEqual([0x1A0, 0xCB, 0x12A], addrs(lpp.tx1_q))
    self.assertEqual([0xEA], addrs(lpp.tx3_q))
    self.assertEqual([{0}, {2}], [write_buses(w) for w in self.panda._handle.writes])

  def test_one_shot_iterable_is_sent_whole(self):
    # review panda-r3 B1: the frames were read once to find the buses and again per bus, so a generator sent nothing
    self.panda.can_send_many(iter([[a, d, b] for a, d, b in control_write()]))
    self.assertEqual([0x1A0, 0xCB, 0x12A], addrs(lpp.tx1_q))
    self.assertEqual([0xEA], addrs(lpp.tx3_q))

  def test_buses_take_turns_by_chunk(self):
    # review panda-r4 B4: 20 eight-byte frames per bus are two chunks each; bus 2's first chunk goes before bus 0's second
    frames = [(0x100 + i, bytes(8), bus) for bus in (0, 2) for i in range(20)]
    self.panda.can_send_many(frames)
    order = [next(iter(write_buses(w))) for w in self.panda._handle.writes if write_buses(w)]
    self.assertEqual([0, 2, 0, 2], order)
    self.assertEqual(20, len(addrs(lpp.tx1_q)))
    self.assertEqual(20, len(addrs(lpp.tx3_q)))

  def test_no_empty_write(self):
    # review panda-r4 note: 19 eight-byte frames fill a chunk exactly; the packer's empty chunk after it isn't written
    self.panda.can_send_many([(0x100 + i, bytes(8), 0) for i in range(19)])
    self.assertEqual([266], [len(w) for w in self.panda._handle.writes])

  def timed(self, frames, timeout, **handle):
    """can_send_many on a fake clock from t = 0: (the handle's results with times in ms, raised, when it returned in ms)"""
    clock = [100.0]
    h = self.panda._handle = TimedHandle(clock, **{k: {b: 100.0 + t if k == "refuse_until" else t for b, t in v.items()}
                                                   for k, v in handle.items()})
    raised = False
    with mock.patch("time.monotonic", lambda: clock[0]), mock.patch("time.sleep", lambda s: clock.__setitem__(0, clock[0] + s)):
      try:
        self.panda.can_send_many([(0x100 + b, bytes(8), b) for b in frames], timeout=timeout)
      except PandaSpiNackResponse:
        raised = True
    def ms(t):
      return round((t - 100.0) * 1e3, 3)
    return [(b, ok, ms(at)) for b, ok, at in h.results], raised, ms(clock[0])

  def test_refused_bus_never_retried_past_the_deadline(self):
    # review panda-r4 B1: timeout 5 ms; bus 0 refuses until 6 ms, the bus-1 and bus-2 writes take 3 ms each. Bus 0's
    # turn comes back at 6 ms, past the deadline: it is given up, and the refusal raised once the others are sent
    results, raised, _ = self.timed((0, 1, 2), 5, refuse_until={0: 0.006}, takes={1: 0.003, 2: 0.003})
    self.assertEqual([(0, False, 0.0), (1, True, 0.0), (2, True, 3.0)], results)
    self.assertTrue(raised)

  def test_refused_bus_retried_on_its_next_turn_before_the_deadline(self):
    # review panda-r5 B1: timeout 5 ms; bus 0 refuses until 4.2 ms, bus 1's write takes 4.5 ms: bus 0 is retried at
    # 4.5 ms with no extra wait, still before the deadline, and goes
    results, raised, _ = self.timed((0, 1), 5, refuse_until={0: 0.0042}, takes={1: 0.0045})
    self.assertEqual([(0, False, 0.0), (1, True, 0.0), (0, True, 4.5)], results)
    self.assertFalse(raised)

  def test_no_wait_when_no_retry_fits(self):
    # review panda-r5 B1: one bus, timeout 1 ms, its refusal takes 0.3 ms: a retry after one retry period would start
    # past the deadline, so it raises at 0.3 ms without waiting
    results, raised, returned = self.timed((0,), 1, refuse_until={0: 1.0}, takes={}, nack_takes={0: 0.0003})
    self.assertEqual([(0, False, 0.0)], results)
    self.assertTrue(raised)
    self.assertEqual(0.3, returned)

  def test_retry_after_the_wait_when_it_fits(self):
    # review op-r4 B1: one bus, timeout 2 ms, its first refusal takes 0.25 ms and the next write is taken: it waits
    # one retry period and goes at 1.25 ms
    results, raised, _ = self.timed((0,), 2, refuse_until={0: 0.0002}, takes={}, nack_takes={0: 0.00025})
    self.assertEqual([(0, False, 0.0), (0, True, 1.25)], results)
    self.assertFalse(raised)

  def test_partly_taken_chunk_is_finished_before_the_next_bus(self):
    # the rest of a chunk the handle took only part of goes next, before another bus's write
    handle = self.panda._handle = HalfWriteHandle()
    self.panda.can_send_many([[a, d, b] for a, d, b in control_write()])
    self.assertEqual([0x1A0, 0xCB, 0x12A], addrs(lpp.tx1_q))
    self.assertEqual([0xEA], addrs(lpp.tx3_q))
    first = handle.given[0]
    self.assertEqual({0}, write_buses(first))
    self.assertEqual(first[len(first) // 2:], handle.given[1])  # the rest of bus 0's chunk
    self.assertEqual({2}, write_buses(handle.given[2]))
    self.assertEqual(3, len(handle.given))

  def test_refused_bus_never_holds_up_another_with_no_deadline(self):
    # review panda-r3 B1: with timeout 0 a refused bus is retried until it takes its frames; the other buses must not
    # wait for that. Bus 0 full and drained by its TX interrupt only after 3 refusals
    self.assertTrue(fill(0))
    handle = self.panda._handle = DrainingHandle(bus=0, after=3)
    self.panda.can_send_many([[a, d, b] for a, d, b in control_write()], timeout=0)
    self.assertEqual([0xEA], addrs(lpp.tx3_q))
    self.assertEqual([0x1A0, 0xCB, 0x12A], addrs(lpp.tx1_q))
    self.assertEqual([(0, False), (2, True), (0, False), (0, False), (0, True)], handle.results)


class TimedHandle:
  """a handle on a fake clock: bus b refuses until refuse_until[b], a write for bus b takes takes[b] seconds and a
  refusal nack_takes[b]. results: (bus, taken, at)"""
  def __init__(self, clock, refuse_until, takes, nack_takes=None):
    self.clock, self.refuse_until, self.takes, self.nack_takes, self.results = clock, refuse_until, takes, nack_takes or {}, []

  def bulkWrite(self, endpoint, data, timeout=0):
    bus, = write_buses(bytes(data))
    at = self.clock[0]
    if at < self.refuse_until.get(bus, 0):
      self.clock[0] += self.nack_takes.get(bus, 0)
      self.results.append((bus, False, round(at, 6)))
      raise PandaSpiNackResponse
    self.clock[0] += self.takes.get(bus, 0)
    self.results.append((bus, True, round(at, 6)))
    return len(data)


class HalfWriteHandle(SpiCanHandle):
  """SpiCanHandle that takes only the first half of its first write (a short USB bulk write). given: what it was asked"""
  def __init__(self):
    super().__init__()
    self.given = []

  def bulkWrite(self, endpoint, data, timeout=0):
    data = bytes(data)
    self.given.append(data)
    if len(self.given) == 1:
      return super().bulkWrite(endpoint, data[:len(data) // 2], timeout)
    return super().bulkWrite(endpoint, data, timeout)


class DrainingHandle(SpiCanHandle):
  """SpiCanHandle whose bus `bus` is emptied by its TX interrupt after `after` refused writes. results: (bus, taken)"""
  def __init__(self, bus, after):
    super().__init__()
    self.bus, self.after, self.results = bus, after, []

  def bulkWrite(self, endpoint, data, timeout=0):
    bus, = write_buses(bytes(data))
    try:
      n = super().bulkWrite(endpoint, data, timeout)
    except PandaSpiNackResponse:
      self.results.append((bus, False))
      if bus == self.bus and sum(1 for b, ok in self.results if b == bus and not ok) == self.after:
        while tx_pop(bus) is not None:
          pass
      raise
    self.results.append((bus, True))
    return n


IONIQ_9 = int(HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC | HyundaiSafetyFlags.CANFD_ANGLE_STEERING)
MDPS_FWD_UNBLOCK_FRAMES = 5  # hyundai_canfd.h: real MDPS frames with no accepted copy before the real one is forwarded
CLUSTER = 0x161
CLUSTER_PERIOD_US = 50000    # the camera's CCNC_0x161, 20 Hz


class TestAcceptedCopiesReachTheBus(unittest.TestCase):
  """PM ruling (2): a frame safety_tx_hook accepted reaches the bus, or the hook never saw it. The Hyundai CAN-FD copies
  are where that matters: accepting the MDPS copy (0xEA, to the camera) keeps the real MDPS from the camera, and accepting
  the cluster copy (0x161, to the cluster) keeps the camera's next 0x161 from the cluster. Dropping an accepted copy
  would leave the receiver with neither; refusing it at admission leaves it the OEM frame."""
  def setUp(self):
    TestCanTxStarvation.setUp(self)
    TIMER_US.value = 20_000_000
    self.packer = CANPacker("hyundai_canfd_generated")
    self.cluster_counter = 0

  def rx(self, name, bus, values):
    addr, dat, _ = self.packer.make_can_msg(name, bus, values)
    self.assertTrue(lpp.safety_rx_hook(libpanda_py.make_CANPacket(addr, bus, dat)), name)
    return bytes(dat)

  def hold(self, bus):
    """a host-lane frame for bus that has waited past the bound at its head (the bus is stalled)"""
    hold(bus)

  def queued(self, bus):
    """everything in bus's queue, as (addr, data)"""
    out = []
    while (pkt := tx_pop(bus)) is not None:
      out.append((pkt.addr, bytes(pkt.data[:DLC_TO_LEN[pkt.data_len_code]])))
    return out

  # MDPS copy (0xEA, bus 2): every angle-steering car, stock longitudinal included
  def mdps(self):
    """the camera asks for Lv2 1 and the real MDPS (bus 0) arrives: openpilot's copy of it for the camera"""
    self.rx("LFA_ALT", 2, {"ADAS_ActvACILvl2Sta": 1})
    dat = bytearray(self.rx("MDPS", 0, {"MDPS_ADASAciActvSta_Lv2": 1, "MDPS_EstStrAnglVal": 0}))
    dat[18] = (dat[18] & 0xF0) | 1
    dat[0:2] = hkg_can_fd_checksum(0xEA, None, dat).to_bytes(2, "little")
    return bytes(dat)

  def camera_gets_real_mdps(self):
    return lpp.safety_fwd_hook(0, 0xEA) == 2

  def test_mdps_copy_refused_behind_a_held_head_leaves_the_camera_the_real_frame(self):
    lpp.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, IONIQ_9)
    self.hold(2)
    for _ in range(MDPS_FWD_UNBLOCK_FRAMES + 1):
      self.assertFalse(spi_write([(0xEA, self.mdps(), 2)]))
    self.assertTrue(self.camera_gets_real_mdps())  # no copy was accepted: the real MDPS reaches the camera
    # the same copy with the queue moving: accepted, and the real MDPS is kept from the camera again
    self.queued(2)
    self.assertTrue(spi_write([(0xEA, copy := self.mdps(), 2)]))
    self.assertFalse(self.camera_gets_real_mdps())
    self.assertEqual([(0xEA, copy)], self.queued(2))

  # review op-r2 B1 / PM (d): a host frame taken past the bound is dropped only if accepting it changed no safety state
  def late(self, bus, frames):
    """frames written, then taken 20 ms later: (what left, how many were dropped as late)"""
    before = stats().age_drop[bus]
    self.assertTrue(spi_write(frames))
    TIMER_US.value += 2 * MAX_HEAD_WAIT_US
    return [p.addr for p in iter(lambda: tx_pop(bus), None)], stats().age_drop[bus] - before

  def feed(self):
    """the car moving at 10 m/s, the camera asking for Lv2 1, the real MDPS at 0 deg"""
    self.rx("WHEEL_SPEEDS", 0, {f"WHL_Spd{p}Val": 36 for p in ("FL", "FR", "RL", "RR")})
    self.rx("LFA_ALT", 2, {"ADAS_ActvACILvl2Sta": 1})
    self.rx("MDPS", 0, {"MDPS_ADASAciActvSta_Lv2": 1, "MDPS_EstStrAnglVal": 0})

  def lfa_alt(self, steering, angle=0.0):
    _, dat, _ = self.packer.make_can_msg("LFA_ALT", 0, {"ADAS_StrAnglReqVal": angle, "ADAS_ActvACILvl2Sta": 2 if steering else 1,
                                                        "ADAS_ACIAnglTqRedcGainVal": 1.0 if steering else 0})
    return (0xCB, bytes(dat), 0)

  def test_late_frame_whose_acceptance_kept_no_state_is_dropped(self):
    lpp.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, IONIQ_9)
    _, lfa, _ = self.packer.make_can_msg("LFA", 0, {})
    for frame in ((0x12A, bytes(lfa), 0), self.lfa_alt(steering=False)):   # not steering: the hook keeps nothing
      blocked = SAFETY_TX_BLOCKED.value
      self.assertEqual(([], 1), self.late(0, [frame]))
      self.assertEqual(blocked, SAFETY_TX_BLOCKED.value)                    # accepted, then dropped late
    self.assertEqual([0xCB], self.queued_now(0, [self.lfa_alt(steering=False)]))  # in time: it goes

  def test_late_means_past_the_bound(self):
    # taken exactly MAX_HEAD_WAIT_US after it was queued: still in time; 1 us later: late
    lpp.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, IONIQ_9)
    for wait_us, left in ((MAX_HEAD_WAIT_US, [0xCB]), (MAX_HEAD_WAIT_US + 1, [])):
      self.assertTrue(spi_write([self.lfa_alt(steering=False)]))
      TIMER_US.value += wait_us
      self.assertEqual(left, [p.addr for p in iter(lambda: tx_pop(0), None)])

  def queued_now(self, bus, frames):
    """frames written and taken at once: what left"""
    self.assertTrue(spi_write(frames))
    return [p.addr for p in iter(lambda: tx_pop(bus), None)]

  def test_late_steering_command_is_sent(self):
    # steering moves the safety mode's angle baseline (desired_angle_last) and keeps the real MDPS from the camera
    # (hyundai_op_lfa_active): dropped, the MDPS would get a step past the rate limit, so it goes however late
    lpp.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, IONIQ_9)
    for _ in range(10):
      self.feed()
    lpp.test_set_controls_allowed(True)
    for angle in (0.1, 0.2):
      self.feed()
      blocked = SAFETY_TX_BLOCKED.value
      self.assertEqual(([0xCB], 0), self.late(0, [self.lfa_alt(steering=True, angle=angle)]))
      self.assertEqual(blocked, SAFETY_TX_BLOCKED.value)

  def test_bus0_stall_with_the_real_control_set(self):
    # openpilot longitudinal, steering engaged: of the control set queued before a bus-0 stall, the accel command
    # (0x1A0) and LFA (0x12A) changed no safety state and are dropped when taken late; the steering command goes
    lpp.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, IONIQ_9 | int(HyundaiSafetyFlags.LONG))
    for _ in range(10):
      self.feed()
    for angle in (0.1, 0.2):
      self.feed()
      lpp.test_set_controls_allowed(True)
      _, scc, _ = self.packer.make_can_msg("SCC_CONTROL", 0, {"aReqValue": 0.0, "aReqRaw": 0.0})
      _, lfa, _ = self.packer.make_can_msg("LFA", 0, {})
      blocked = SAFETY_TX_BLOCKED.value
      frames = [(0x1A0, bytes(scc), 0), self.lfa_alt(steering=True, angle=angle), (0x12A, bytes(lfa), 0)]
      self.assertEqual(([0xCB], 2), self.late(0, frames))
      self.assertEqual(blocked, SAFETY_TX_BLOCKED.value)

  def pop_all(self, bus, step_us=0):
    """every frame the TX interrupt takes now, step_us apart"""
    left = []
    while (pkt := tx_pop(bus)) is not None:
      left.append(pkt.addr)
      TIMER_US.value += step_us
    return left

  def test_stall_and_lateness_bounds(self):
    lpp.set_safety_hooks(CarParams.SafetyModel.allOutput, 0)
    # a stall's backlog: the frame queued 1 ms after the stalled head is exactly at the bound when taken, and goes
    self.assertTrue(spi_write([(0x100, bytes(8), 0)]))
    TIMER_US.value += 1000
    self.assertTrue(spi_write([(0x101, bytes(8), 0)]))
    TIMER_US.value += MAX_HEAD_WAIT_US
    self.assertEqual([0x101], self.pop_all(0))
    # no stall: the second frame went in with the first, but waited at the head exactly the bound after the first left
    self.assertTrue(spi_write([(0x102, bytes(8), 0), (0x103, bytes(8), 0)]))
    TIMER_US.value += 1
    self.assertEqual(0x102, tx_pop(0).addr)
    TIMER_US.value += MAX_HEAD_WAIT_US
    self.assertEqual([0x103], self.pop_all(0))

  def test_clear_ends_a_stall_backlog(self):
    # a stall whose backlog starts with the panda's own frame (never dropped), so the backlog outlives the first take;
    # the queue cleared (0xf1, safety mode change) ends it: a deep queue after that is sent whole
    lpp.set_safety_hooks(CarParams.SafetyModel.allOutput, 0)
    lpp.can_send(libpanda_py.make_CANPacket(0x7FF, 0, bytes(8)), 0, True)
    self.assertTrue(spi_write([(0x100, bytes(8), 0)] * 60))
    TIMER_US.value += 2 * MAX_HEAD_WAIT_US
    self.assertEqual(0x7FF, tx_pop(0).addr)
    lpp.can_tx_clear(0)
    self.assertTrue(spi_write([(0x200 + i, bytes(8), 0) for i in range(100)]))
    self.assertEqual([0x200 + i for i in range(100)], self.pop_all(0, 250))

  def test_late_drop_that_empties_the_lane_resumes_usb(self):
    # review panda-r4 B1: 140 frames leave fewer free slots than a USB bulk write needs, so USB endpoint 3 NAKs; a stall
    # drops them all and nothing is sent, so the drop itself must let USB write again
    lpp.set_safety_hooks(CarParams.SafetyModel.allOutput, 0)
    self.assertTrue(spi_write([(0x100, bytes(8), 0)] * 140))
    self.assertFalse(lpp.can_tx_check_min_slots_free(MAX_CAN_MSGS_PER_USB_BULK_TRANSFER))
    TIMER_US.value += 2 * MAX_HEAD_WAIT_US
    resumed = lpp.test_resume_usb_count()
    self.assertIsNone(tx_pop(0))
    self.assertEqual(resumed + 1, lpp.test_resume_usb_count())

  def test_deep_queue_on_a_sending_bus_is_sent_whole(self):
    # review: lateness is counted from a stall, not from the queue's depth. A stall first (its backlog dropped), then
    # 100 frames in one write on a bus that keeps sending, one frame per 250 us: the last waits 25 ms, all go
    lpp.set_safety_hooks(CarParams.SafetyModel.allOutput, 0)
    self.assertEqual(([], 1), self.late(0, [(0x100, bytes(8), 0)]))
    before = stats().age_drop[0]
    self.assertTrue(spi_write([(0x200 + i, bytes(8), 0) for i in range(100)]))
    self.assertEqual([0x200 + i for i in range(100)], self.pop_all(0, 250))
    self.assertEqual(before, stats().age_drop[0])

  def test_late_copies_are_sent(self):
    lpp.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, IONIQ_9 | int(HyundaiSafetyFlags.LONG))
    self.assertEqual(([0xEA], 0), self.late(2, [(0xEA, self.mdps(), 2)]))
    cam, _ = self.camera_cluster()
    self.assertEqual(([CLUSTER], 0), self.late(0, [(CLUSTER, cam, 0)]))

  def test_accepted_mdps_copy_is_sent_however_late(self):
    lpp.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, IONIQ_9)
    self.assertTrue(spi_write([(0xEA, copy := self.mdps(), 2)]))
    self.assertFalse(self.camera_gets_real_mdps())
    for i in range(50):                 # bus 2 held 200 ms, forwarding piling up behind the copy
      forward(0x100 + i, 2)
    TIMER_US.value += 200_000
    self.assertFalse(spi_write([(0xEA, self.mdps(), 2)]))  # the next copy is refused, not queued behind it
    self.assertEqual((0xEA, copy), self.queued(2)[0])      # the accepted one still goes, first

  # round 5: the first accepted copy removes the queued forwarded frames of its address, so the receiver never gets an
  # older counter after the copy (the host lane goes first)
  def real_mdps(self, counter):
    """a real MDPS (bus 0) through the RX path: the fwd hook decides, the RX hook sees it, forwarded to bus 2 if allowed"""
    _, dat, _ = self.packer.make_can_msg("MDPS", 0, {"MDPS_ADASAciActvSta_Lv2": 1, "MDPS_EstStrAnglVal": 0,
                                                     "COUNTER": counter})
    fwd = lpp.safety_fwd_hook(0, 0xEA)
    self.assertTrue(lpp.safety_rx_hook(libpanda_py.make_CANPacket(0xEA, 0, dat)))
    if fwd == 2:
      lpp.can_forward(libpanda_py.make_CANPacket(0xEA, 0, dat), 2)
    return bytes(dat), fwd == 2

  def mdps_backlog(self):
    """bus 2 backed up with real MDPS frames 11-15 (forwarded, no copy yet) between other forwarded frames"""
    lpp.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, IONIQ_9)
    self.rx("LFA_ALT", 2, {"ADAS_ActvACILvl2Sta": 1})
    for i in range(MDPS_FWD_UNBLOCK_FRAMES + 1):     # the real MDPS is kept from the camera until it has run copy-free
      self.real_mdps(i)
    self.queued(2)
    for i in range(5):
      forward(0x100 + i, 2)
      self.rx("LFA_ALT", 2, {"ADAS_ActvACILvl2Sta": 1})  # the camera's request stays fresh
      last, fwd = self.real_mdps(11 + i)
      self.assertTrue(fwd)
    self.assertEqual(10, depth(2))
    return last

  def test_first_mdps_copy_removes_the_queued_real_frames(self):
    copy = self.mdps_backlog()                         # the copy of real frame 15: the real frame, counter 15
    self.assertTrue(spi_write([(0xEA, copy, 2)]))
    self.assertFalse(self.camera_gets_real_mdps())
    # the camera gets the copy, then the rest of the backlog without the older real frames (counters 11-15)
    self.assertEqual([(0xEA, copy)] + [(0x100 + i, FD) for i in range(5)],
                     [(a, d[:len(FD)] if a != 0xEA else d) for a, d in self.queued(2)])
    self.rx("LFA_ALT", 2, {"ADAS_ActvACILvl2Sta": 1})
    real6, fwd = self.real_mdps(16)
    self.assertFalse(fwd)                              # blocked from now on: only copies reach the camera
    self.assertTrue(spi_write([(0xEA, real6, 2)]))
    self.assertEqual([(0xEA, real6)], self.queued(2))

  def test_refused_mdps_copy_removes_nothing(self):
    copy = self.mdps_backlog()
    self.hold(2)
    self.assertFalse(spi_write([(0xEA, copy, 2)]))      # refused before the hook: the real frames stay, in order
    self.assertEqual([0x7FF] + [a for i in range(5) for a in (0x100 + i, 0xEA)], [a for a, _ in self.queued(2)])

  def test_first_cluster_copy_removes_the_queued_camera_frames(self):
    lpp.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, IONIQ_9 | int(HyundaiSafetyFlags.LONG))
    for i in range(3):                                 # bus 0 backed up with the camera's 0x161 frames
      forward(0x200 + i, 0)
      cam, fwd = self.camera_cluster()
      self.assertTrue(fwd)
      lpp.can_forward(libpanda_py.make_CANPacket(CLUSTER, 2, cam), 0)
    self.assertEqual(6, depth(0))
    self.assertTrue(spi_write([(CLUSTER, cam, 0)]))     # the copy of the newest camera frame
    q = self.queued(0)
    self.assertEqual([CLUSTER, 0x200, 0x201, 0x202], [a for a, _ in q])
    self.assertEqual(cam, q[0][1])

  # cluster copy (0x161, bus 0): openpilot longitudinal with angle steering only
  def camera_cluster(self):
    """the camera's next CCNC_0x161 (bus 2) as the RX interrupt handles it: its bytes, and whether it is forwarded"""
    TIMER_US.value += CLUSTER_PERIOD_US
    self.cluster_counter += 1
    values = {"FCA_ICON": 1, "LKA_ICON": 3, "ALERTS_1": 11, "SOUNDS_1": 3, "SETSPEED": 1, "SETSPEED_HUD": 1,
              "SETSPEED_SPEED": 30, "LFA_ICON": 3, "COUNTER": self.cluster_counter % 256}
    _, dat, _ = self.packer.make_can_msg("CCNC_0x161", 2, values)
    msg = libpanda_py.make_CANPacket(CLUSTER, 2, dat)
    fwd = lpp.safety_fwd_hook(2, CLUSTER)
    lpp.safety_rx_hook(msg)
    self.assertFalse(lpp.safety_rx_tx_hook(msg, ctypes.byref(libpanda_py.CANPacket())))
    return bytes(dat), fwd != -1

  def test_cluster_copy_refused_behind_a_held_head_leaves_the_cluster_the_camera_frame(self):
    lpp.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, IONIQ_9 | int(HyundaiSafetyFlags.LONG))
    cam, fwd = self.camera_cluster()
    self.assertTrue(fwd)
    self.hold(0)
    self.assertFalse(spi_write([(CLUSTER, cam, 0)]))  # the copy (the camera's own display) is refused at admission
    cam, fwd = self.camera_cluster()
    self.assertTrue(fwd)                                # so the camera's next frame, warnings and all, reaches the cluster
    # the same copy with the queue moving: accepted, and the camera's next frame is kept from the cluster for it
    self.queued(0)
    self.assertTrue(spi_write([(CLUSTER, cam, 0)]))
    _, fwd = self.camera_cluster()
    self.assertFalse(fwd)
    self.assertEqual([(CLUSTER, cam)], self.queued(0))

  def test_accepted_cluster_copy_is_sent_however_late(self):
    lpp.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, IONIQ_9 | int(HyundaiSafetyFlags.LONG))
    cam, _ = self.camera_cluster()
    self.assertTrue(spi_write([(CLUSTER, cam, 0)]))
    _, fwd = self.camera_cluster()
    self.assertFalse(fwd)                     # the cluster gets this frame only through the copy
    TIMER_US.value += 200_000                 # bus 0 held 200 ms
    self.assertEqual([(CLUSTER, cam)], self.queued(0))  # the copy still goes


class Seg30LoadModel:
  """The seg-30 load with the real lanes, SPI endpoint (admission by room and head wait) and TX order (can_tx_next):
  3320 fr/s forwarded 0 -> 2; bus 2 sends 3350 fr/s, 2850 fr/s for 1.2 s (the slowdown), then 3990 fr/s; bus 0 sends
  whatever is queued; the host sends control_write() every 10 ms. pandad's send thread (Panda::can_send): the oldest
  message first, each bus's frames as their own write, retried every 0.2 ms while NACKed; a bus write is given up after
  BUS_NACK_BUDGET (sendcan_age.h) or once its message is max_age old. max_age_ms None: no stale drop (under 1 s).
  Every frame the panda ACKed is counted, so a test can check that each one left its queue (none dropped after the
  safety hook). Forwarded frames carry their forwarding time and cycle through 128 addresses (one every ~39 ms each,
  a stand-in for the car's periodic frames the camera reads), so the camera's view of them can be measured."""
  FWD_ADDRS = 0x80
  DT = 1e-4
  BUS_NACK_BUDGET = 5e-3

  def __init__(self, max_age_ms=None):
    self.max_age = None if max_age_ms is None else max_age_ms / 1e3
    self.nacks = 0
    self.acked = [0, 0, 0]   # host frames the panda took (SPI ACK), by bus
    self.bus0_ages = []      # age of each bus-0 frame's message when the panda took it (SPI ACK)
    self.bus0_left = []      # ... and when it left the bus-0 queue for the TX FIFO
    self.copy_waits = []     # bus-2 MDPS copy: message time to leaving the bus-2 queue
    self.stale_msgs = 0
    self.given_up = [0, 0, 0]  # bus writes the host gave up on, by bus
    self.stall = 0.0         # longest run of NACKs
    self.msg_time = {}
    self.copy_left = []      # when each MDPS copy left the bus-2 queue
    self.fwd_lat = []        # forwarded frame: forwarding to leaving the bus-2 queue
    self.fwd_last = {}       # forwarded address -> when it last left the queue
    self.fwd_gap = 0.0       # longest time between two frames of one forwarded address leaving the queue
    self.n_fwd = 0

  def bus2_rate(self, t):
    return 3350 if t < 0.5 else (2850 if t < 1.7 else 3990)

  def bus0_sends(self, t):
    return True

  def left_bus2(self, t, pkt):
    if pkt.addr == 0xEA:
      self.copy_waits.append(t - self.msg_time[msg_of(pkt)])
      self.copy_left.append(t)
    else:
      self.fwd_lat.append(t - (msg_of(pkt) - 1_000_000) / 1e6)
      if pkt.addr in self.fwd_last:
        self.fwd_gap = max(self.fwd_gap, t - self.fwd_last[pkt.addr])
      self.fwd_last[pkt.addr] = t

  def run(self, seconds=3.0):
    pending = []  # message numbers, oldest first
    rx_acc = drain_acc = 0.0
    next_msg, msg_n = 0.0, 0
    part = 0           # bus write of the oldest message being sent: index into buses
    part_start = None  # when it was first tried
    refused_since = None
    buses = sorted({bus for _, _, bus in control_write()})
    for step in range(int(seconds / self.DT)):
      t = step * self.DT
      TIMER_US.value = 1_000_000 + int(round(t * 1e6))
      rx_acc += 3320 * self.DT
      while rx_acc >= 1.0:
        forward(0x100 + (self.n_fwd % self.FWD_ADDRS), 2, TIMER_US.value.to_bytes(4, "little") + FD[4:])
        self.n_fwd += 1
        rx_acc -= 1.0
      drain_acc = min(drain_acc + self.bus2_rate(t) * self.DT, 2.0)
      while drain_acc >= 1.0 and (pkt := tx_pop(2)) is not None:
        drain_acc -= 1.0
        self.left_bus2(t, pkt)
      while self.bus0_sends(t) and (pkt := tx_pop(0)) is not None:
        self.bus0_left.append(t - self.msg_time[msg_of(pkt)])
      lpp.refresh_can_tx_slots_available()  # process_can does after each frame it sends
      if t >= next_msg:
        self.msg_time[msg_n] = t
        pending.append(msg_n)
        next_msg, msg_n = next_msg + 0.01, msg_n + 1
      if self.max_age is not None and part == 0 and part_start is None:
        while pending and t - self.msg_time[pending[0]] > self.max_age:  # dropped when dequeued
          pending.pop(0)
          self.stale_msgs += 1
      if pending and step % 2 == 0:
        bus = buses[part]
        msg = pending[0]
        part_start = t if part_start is None else part_start
        frames = [f for f in control_write(msg) if f[2] == bus]
        if spi_write(frames):
          self.acked[bus] += len(frames)
          if bus == 0:
            self.bus0_ages += [t - self.msg_time[msg]] * len(frames)
          done = True
          if refused_since is not None:
            self.stall = max(self.stall, t - refused_since)
          refused_since = None
        else:
          self.nacks += 1
          refused_since = t if refused_since is None else refused_since
          too_old = self.max_age is not None and t - self.msg_time[msg] > self.max_age
          done = (t - part_start > self.BUS_NACK_BUDGET) or too_old
          self.given_up[bus] += 1 if done else 0
        if done:
          part, part_start = part + 1, None
          if part == len(buses):
            part = 0
            pending.pop(0)
    if refused_since is not None:
      self.stall = max(self.stall, seconds - refused_since)
    # what is still queued when the run ends leaves later; count the host frames among it
    host = {0: (0x1A0, 0xCB, 0x12A), 1: (), 2: (0xEA,)}  # forwarded frames to bus 2 use 0x100-0x17F
    self.still_queued = [sum(1 for a, _ in drain(TX_QUEUES[b]) if a in host[b]) for b in range(3)]
    return self


class Bus2StuckModel(Seg30LoadModel):
  """bus 2 stops sending at 0.5 s (the camera stops ACKing): forwarding fills its 229 slots and its head stops moving"""
  def bus2_rate(self, t):
    return 3350 if t < 0.5 else 0


class Bus0StalledModel(Seg30LoadModel):
  """bus 0's TX FIFO is held for 100 ms from 1.0 s (losing arbitration the whole time): the frames already queued wait
  it out, and once the head has waited 10 ms the panda refuses new bus-0 writes until bus 0 sends again"""
  def bus0_sends(self, t):
    return not (1.0 <= t < 1.1)


class TestSeg30Load(unittest.TestCase):
  def setUp(self):
    TestCanTxStarvation.setUp(self)
    self.overflow = TX_BUFFER_OVERFLOW.value

  def report(self, name, m):
    late = sum(a > 0.040 for a in m.bus0_ages)
    print(f"\n{name}: " + ", ".join([
      f"NACKs {m.nacks}",
      f"longest NACK run {m.stall * 1e3:.1f} ms",
      f"bus-0 frames ACKed {len(m.bus0_ages)} (max age {max(m.bus0_ages) * 1e3:.1f} ms, >40 ms: {late})",
      f"bus-0 frames sent {len(m.bus0_left)} (max age when leaving the queue {max(m.bus0_left) * 1e3:.1f} ms)",
      f"stale messages dropped {m.stale_msgs}",
      f"bus writes given up {m.given_up}",
      f"MDPS copies ACKed {m.acked[2]}, sent {len(m.copy_waits)}" +
      (f" (max wait {max(m.copy_waits) * 1e3:.1f} ms, longest gap {self.copy_gap(m) * 1e3:.1f} ms)" if m.copy_waits else ""),
      f"forwarded to bus 2: max latency {max(m.fwd_lat) * 1e3:.1f} ms, longest gap per address {m.fwd_gap * 1e3:.1f} ms",
      f"tx overflow {TX_BUFFER_OVERFLOW.value - self.overflow}",
    ]))
    s = stats()
    self.delta = {k: [a - b for a, b in zip(getattr(s, k), getattr(self.base, k), strict=True)]
                  for k in ("fwd_drop", "host_drop", "wait_nack", "age_drop")}
    print(" ".join([f"{name}: forwarded frames dropped {self.delta['fwd_drop']}, host frames dropped for a full queue",
                    f"{self.delta['host_drop']}, writes refused behind a held head {self.delta['wait_nack']},",
                    f"host frames dropped when taken late {self.delta['age_drop']}"]))
    return late

  @staticmethod
  def copy_gap(m):
    return max((b - a for a, b in zip(m.copy_left, m.copy_left[1:])), default=0.0)

  def assert_every_acked_frame_left(self, m):
    # nothing the safety hook accepted is dropped: every ACKed host frame left its queue or is still in it
    # allOutput's hook keeps no state, so a frame taken past the bound may be dropped (age_drop); nothing else is
    self.assertEqual(m.acked[0], len(m.bus0_left) + m.still_queued[0] + self.delta["age_drop"][0])
    self.assertEqual(m.acked[2], len(m.copy_waits) + m.still_queued[2] + self.delta["age_drop"][2])
    self.assertEqual([0, 0, 0], self.delta["host_drop"])
    self.assertEqual(0, TX_BUFFER_OVERFLOW.value - self.overflow)

  def test_seg30_load(self):
    m = Seg30LoadModel(max_age_ms=40).run()
    late = self.report("seg30 model", m)
    self.assert_every_acked_frame_left(m)
    self.assertEqual(0, late)
    self.assertEqual(900, len(m.bus0_ages))       # every message's control frames, on time
    self.assertEqual(900, len(m.bus0_left))
    self.assertLess(max(m.bus0_left), 0.001)
    self.assertEqual(0, m.stale_msgs)
    self.assertEqual([0, 0, 0], m.given_up)
    self.assertEqual([0, 0, 0], self.delta["wait_nack"])
    # round 4: every MDPS copy goes in and out ahead of the forwarded backlog, one frame slot behind at most
    self.assertEqual(300, m.acked[2])
    self.assertEqual(300, len(m.copy_waits))
    self.assertLess(max(m.copy_waits), 0.001)
    self.assertLess(self.copy_gap(m), 0.011)       # one every 10 ms, never a gap
    # forwarding pays for it with at most one frame slot per copy: its lane is still capped at 229 frames
    self.assertLess(max(m.fwd_lat), (FWD_MAX + 1) / 2850 + 0.005)

  def test_bus2_stuck(self):
    # the car's control frames on bus 0 keep going: only the bus-2 writes are refused, and the host gives those up
    m = Bus2StuckModel(max_age_ms=40).run(seconds=4.0)
    late = self.report("bus-2 stuck model", m)
    self.assert_every_acked_frame_left(m)
    self.assertEqual(1200, len(m.bus0_ages))
    self.assertEqual(1200, len(m.bus0_left))
    self.assertEqual(0, late)
    self.assertLess(max(m.bus0_left), 0.001)
    self.assertEqual(0, m.stale_msgs)
    self.assertEqual(0, m.given_up[0])
    self.assertGreater(m.given_up[2], 300)
    # the bus-2 host lane is refused only once its own head (a copy) has waited 10 ms, not for the forwarded backlog
    self.assertLess(max(m.copy_waits), 0.001)
    self.assertLess(self.copy_gap(m), 0.011)

  def test_bus0_stalled(self):
    # new bus-0 writes are refused once the head has waited 10 ms, and the host gives them up; the frames queued before
    # that (two messages: the second at the bound) are taken late when bus 0 resumes. allOutput's hook keeps no state,
    # so they are dropped then rather than sent late (review op-r2 B1); a frame whose acceptance changed safety state
    # would still go, late (TestAcceptedCopiesReachTheBus)
    m = Bus0StalledModel(max_age_ms=40).run()
    self.report("bus-0 stalled model", m)
    self.assert_every_acked_frame_left(m)
    self.assertGreater(m.given_up[0], 0)
    self.assertGreater(self.delta["wait_nack"][0], 0)
    self.assertEqual([2 * 3, 0, 0], self.delta["age_drop"])
    self.assertLess(max(m.bus0_left), MAX_HEAD_WAIT_US / 1e6)  # no bus-0 frame left late
    # the copies to the camera are only delayed by the host spending its NACK budget on bus 0 first, never refused
    self.assertEqual(0, m.given_up[2])
    self.assertEqual(0, self.delta["wait_nack"][2])
    self.assertEqual(300, len(m.copy_waits))
    self.assertLess(self.copy_gap(m), 0.010 + Seg30LoadModel.BUS_NACK_BUDGET + 0.001)


if __name__ == "__main__":
  unittest.main()
