#!/usr/bin/env python3
"""The FDCAN RX interrupt (board/drivers/fdcan.h can_rx and process_can) with the real opendbc safety: harness.c.

Linux runs it natively; elsewhere it runs in an alpine container (docker), since it maps the STM32H725 FDCAN
addresses with mmap MAP_FIXED.
"""
import platform
import shutil
import subprocess
import unittest
from pathlib import Path

import opendbc

HERE = Path(__file__).parent
SCENARIOS = (
  "forwarding_unchanged",
  "released_on_the_same_bus",
  "busy_fifo_drops_it",
  "backlog_drops_it",
  "newer_frame_received_drops_it",
  "cancelled_at_the_next_stock_frame",
  "cancelled_after_the_deadline",
  "never_cancels_a_later_frame",
  "deadline_without_a_received_frame",
  "deadline_spares_a_later_frame",
  "release_is_not_split",
  "cancel_is_not_split",
  "nothing_cancelled_once_it_went_out",
  "deadline_on_a_flipped_harness",
  "ignored_cancel_goes_out_once",
  "late_deadline_frame_on_the_wire",
  "late_frame_done_before_the_deadline_runs",
  "no_second_copy_after_a_late_one",
  "in_time_frame_seen_late_latches",
  "forwarding_backlog_leaves_host_room",
  "stateless_host_frame_dropped_when_late", "accepted_mdps_copy_sent_however_late", "host_copy_ahead_of_forwarding_backlog",
  "copy_removes_queued_real_mdps",
  "cluster_cars_replaces_only_the_forward",
)


@unittest.skipUnless(platform.system() == "Linux" or shutil.which("docker"), "needs Linux or docker")
class TestFdcanRx(unittest.TestCase):
  def test_scenarios(self):
    r = subprocess.run([str(HERE / "run.sh"), opendbc.INCLUDE_PATH], capture_output=True, text=True, timeout=600)
    lines = r.stdout.splitlines()
    for name in SCENARIOS:
      with self.subTest(name):
        self.assertIn(f"PASS {name}", lines, r.stdout + r.stderr)
    self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
    self.assertEqual(len(lines), len(SCENARIOS), r.stdout)


if __name__ == "__main__":
  unittest.main()
