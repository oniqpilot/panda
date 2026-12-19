#!/usr/bin/env python3
"""Control requests answered by the real comms_control_handler (board/main_comms.h), compiled for the host: harness.c.

The 0xc7 reply the compiled handler sends is decoded with Panda.can_tx_stats(), so the request number, the switch case,
the reply length and the Python decoding are checked together. Linux runs it natively; elsewhere in an alpine container.
"""
import platform
import shutil
import struct
import subprocess
import unittest
from pathlib import Path

import opendbc
from panda import Panda

HERE = Path(__file__).parent


class ReplayHandle:
  """a Panda handle answering control reads with replies the compiled handler sent"""
  def __init__(self, replies):
    self.replies = replies

  def controlRead(self, request_type, request, value, index, length, timeout=0):
    assert request_type == Panda.REQUEST_IN
    return self.replies[request][:length]


@unittest.skipUnless(platform.system() == "Linux" or shutil.which("docker"), "needs Linux or docker")
class TestMainComms(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    r = subprocess.run([str(HERE / "run.sh"), opendbc.INCLUDE_PATH], capture_output=True, text=True, timeout=600)
    cls.out = r.stdout + r.stderr
    cls.returncode = r.returncode
    cls.replies = {}
    for line in r.stdout.splitlines():
      if line.startswith("RESP "):
        _, req, n, hexdat = (line.split() + [""])[:4]
        cls.replies[int(req, 16)] = bytes.fromhex(hexdat)
        assert len(cls.replies[int(req, 16)]) == int(n)

  def test_harness(self):
    self.assertIn("PASS can_tx_stats_request", self.out.splitlines(), self.out)
    self.assertIn("PASS clear_request_empties_both_lanes", self.out.splitlines(), self.out)
    self.assertEqual(self.returncode, 0, self.out)

  def test_can_tx_stats_decodes_the_compiled_reply(self):
    p = Panda.__new__(Panda)  # no device: only the handle is used
    p._handle = ReplayHandle(self.replies)
    self.assertEqual(Panda.CAN_TX_STATS_SIZE, len(self.replies[0xc7]))
    full = {
      "depth": [186, 40, 229],
      "max_depth": [186, 40, 229],
      "fwd_drop": [0, 0, 71],
      "host_drop": [5, 0, 0],
      "spi_nack": 7,
      "wait_nack": [0, 2, 0],
      "age_drop": [0, 3, 0],
    }
    self.assertEqual(full, p.can_tx_stats())
    # the released firmware's 40-byte reply is this one's first 40 bytes: only the fields it has
    first = {k: full[k] for k in ("depth", "max_depth", "fwd_drop", "host_drop", "spi_nack")}
    p._handle = ReplayHandle({0xc7: self.replies[0xc7][:40]})
    self.assertEqual(first, p.can_tx_stats())
    # review panda-r4 / PM ruling: the unreleased 52-byte layout (wait_nack before spi_nack, a5d59a1e) is never decoded,
    # nor is any other length
    unreleased = struct.pack("<3H3H3I3I3II", *[0] * 12, 1, 2, 3, 7)
    for reply in (unreleased, self.replies[0xc7][:52], self.replies[0xc7][:63], b""):
      p._handle = ReplayHandle({0xc7: reply})
      with self.assertRaises(ValueError):
        p.can_tx_stats()


if __name__ == "__main__":
  unittest.main()
