"""The strong independent check also runs on a successful panorama match."""

from dataclasses import replace
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import time
import unittest
from unittest.mock import Mock, patch

from map_library import AlignmentInvalidated, MapLibrary, NeedsSeed
from map_sweep import SweepMatch


class MatchedTurn(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        lib = MapLibrary(Path(tmp.name), threading.RLock(), Mock(), lambda action: "", Mock())
        lib.instance = "ros"
        lib.selected_id = lib.operation["id"] = "selected"
        lib.reference_id = Mock(return_value="ancestor")
        lib.preview = Mock(return_value="trusted")
        lib.sweep = Mock()
        lib.verify_sweep = Mock()
        views = tuple((i * math.pi / 4, {"id": i, "points": []}) for i in range(9))
        self.turn = SweepMatch([4, 2, 0.2], {}, {}, views[-1][1], [0, 0, 0], time.monotonic() - 1, views)
        lib.sweep.run.return_value = self.turn
        now = round(time.time() * 1000)
        packet = dict(
            pose=[0, 0, 0],
            odom_pose=[0, 0, 0],
            wheels_online=True,
            pose_stamp_ms=now,
            pose_received_ms=now,
            odom_stamp_ms=now,
            map_odom_stamp_ms=now,
        )
        lib.fresh_scan = Mock(return_value=("raw", packet, dict(id=11, stamp=now / 1000), {}))
        lib.snapshot.return_value = ("raw", packet, {}, {})
        self.lib = lib
        self.verified = ([4.02, 2, 0.21], object())
        for key, value in [
            ("map_alignment.turn_cloud", {"turn_points": "measured"}),
            ("map_matching.prepare_map", None),
            ("floor_consensus.resolve", self.verified),
        ]:
            p = patch(key, return_value=value)
            mock = p.start()
            self.addCleanup(p.stop)
            setattr(self, key.split(".")[1], mock)
        self.prepare_map.side_effect = lambda tile: tile

    def test_original_grid_and_refinement_used_without_more_motion(self):
        self.assertIs(self.lib.find_position("selected", None, True), self.verified)
        self.lib.verify_sweep.assert_called_once()
        self.lib.sweep.run.assert_called_once()
        self.assertEqual(self.resolve.call_args.args[:3], ("trusted", "selected", "raw"))

    def test_loaded_or_recovery_graph_cannot_validate_itself(self):
        for active in (True, False):
            self.lib.active_id = "selected" if active else None
            if not active:
                self.lib.recovery.touch()
            self.assertIs(self.lib.find_position("selected", None, True), self.verified)
            self.assertEqual(self.resolve.call_args.args[2], {"turn_points": "measured"})

    def test_conflicting_consensus_does_not_use_legacy_result(self):
        self.resolve.return_value = ([5, 2, 0.2], object())
        with self.assertRaises(AlignmentInvalidated):
            self.lib.find_position("selected", None, True)
        self.lib.sweep.run.assert_called_once()

    def test_stale_or_moved_disallows_restore(self):
        self.lib.sweep.run.return_value = replace(self.turn, finished=time.monotonic() - 31)
        with self.assertRaises(AlignmentInvalidated):
            self.lib.find_position("selected", None, True)
        self.resolve.assert_not_called()

    def test_sparse_turn_keeps_original_verification(self):
        self.resolve.side_effect = NeedsSeed("Too few walls")
        self.assertEqual(self.lib.find_position("selected", None, True), (self.turn.pose, self.turn))
        self.lib.verify_sweep.assert_called_once()

    def test_no_reference_remains_standard(self):
        self.lib.reference_id.side_effect = lambda k: k
        self.lib.find_position("selected", None, True)
        self.resolve.assert_not_called()
        self.lib.verify_sweep.assert_called_once()
