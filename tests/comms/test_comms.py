#!/usr/bin/env python3
"""Control requests answered by the real comms_control_handler (board/main_comms.h), compiled for the host: harness.c.

The 0xc7 reply the compiled handler sends is decoded with Panda.can_tx_stats(), so the request number, the switch case,
the reply length and the Python decoding are checked together. Linux runs it natively; elsewhere in an alpine container.
"""
import platform
import shutil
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
    self.assertEqual(Panda.CAN_TX_STATS_STRUCT.size, len(self.replies[0xc7]))
    self.assertEqual({
      "depth": [0, 40, 229],
      "max_depth": [0, 40, 229],
      "fwd_drop": [0, 0, 71],
      "host_drop": [0, 0, 0],
      "wait_nack": [0, 2, 0],
      "spi_nack": 7,
    }, p.can_tx_stats())


if __name__ == "__main__":
  unittest.main()
