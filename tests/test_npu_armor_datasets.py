"""NPU 装甲数据拆分边界与确定性回归。"""

import importlib.util
from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]
DATASET_SCRIPT = ROOT / "scripts" / "npu_armor_datasets.py"
SPEC = importlib.util.spec_from_file_location("npu_armor_datasets", DATASET_SCRIPT)
DATASETS = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(DATASETS)


class CalibrationSelectionTests(unittest.TestCase):
    def test_actual_selection_is_exact_deterministic_and_time_guarded(self):
        first = DATASETS.select_calibration_frames(frame_count=1684, calibration_count=64)
        second = DATASETS.select_calibration_frames(frame_count=1684, calibration_count=64)

        self.assertEqual(first, second)
        self.assertEqual(len(first), 64)
        self.assertEqual(len(set(first)), 64)
        self.assertEqual(first, sorted(first))
        self.assertGreaterEqual(first[0], 0)
        self.assertLess(first[-1], 1684)

        heldout = (*DATASETS.VALIDATION_FRAMES, DATASETS.VALIDATION_FRAME)
        minimum_distance = min(abs(frame - center) for frame in first for center in heldout)
        self.assertGreater(minimum_distance, DATASETS.VALIDATION_GUARD)

    def test_each_guard_is_closed_at_both_boundaries(self):
        intervals = DATASETS.exclusion_intervals(
            frame_count=200,
            validation_frames=(100,),
            timing_frame=150,
            guard=10,
        )
        self.assertEqual(
            [(item["start"], item["end"]) for item in intervals],
            [(90, 110), (140, 160)],
        )

        selected = DATASETS.select_calibration_frames(
            frame_count=200,
            calibration_count=20,
            validation_frames=(100,),
            timing_frame=150,
            guard=10,
        )
        self.assertEqual(len(selected), 20)
        self.assertFalse(any(90 <= frame <= 110 or 140 <= frame <= 160 for frame in selected))

    def test_video_endpoints_are_clipped_and_out_of_range_heldout_fails(self):
        intervals = DATASETS.exclusion_intervals(
            frame_count=1684,
            validation_frames=DATASETS.VALIDATION_FRAMES,
            timing_frame=DATASETS.VALIDATION_FRAME,
            guard=DATASETS.VALIDATION_GUARD,
        )
        self.assertEqual(intervals[0], {"frame": 6, "start": 0, "end": 66})
        self.assertEqual(intervals[-1], {"frame": 1600, "start": 1540, "end": 1660})

        with self.assertRaisesRegex(ValueError, "outside video range"):
            DATASETS.select_calibration_frames(frame_count=1600, calibration_count=64)

    def test_insufficient_usable_frames_fail_instead_of_shrinking(self):
        with self.assertRaisesRegex(
            ValueError, r"only \d+ usable frames.*need exactly 64"
        ):
            DATASETS.select_calibration_frames(
                frame_count=200,
                calibration_count=64,
                validation_frames=(50, 100, 150),
                timing_frame=175,
                guard=20,
            )

    def test_single_calibration_frame_has_no_consecutive_spacing(self):
        self.assertIsNone(DATASETS.minimum_consecutive_spacing([100]))
        self.assertEqual(DATASETS.minimum_consecutive_spacing([100, 113, 130]), 13)


if __name__ == "__main__":
    unittest.main()
