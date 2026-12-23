import io
import queue
import unittest
from contextlib import redirect_stdout
from copy import deepcopy
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import Mock

import numpy as np

from acquisition_sdk import BlockData, InsideData, OutsideData, SubInsideData
from control.DataProcessingProcess import DataProcessingProcess
from model.preprogram.CabinetTypeRecognizer import CabinetTypeRecognizer


OUTER = [10, 510, 1000, 2000, 0, 900]
INSIDE = [[20, 450, 1010, 1900, 10, 300], [30, 450, 1110, 1700, 400, 700]]


def cabinet_config():
    return {
        "matching": {"tolerance_x_mm": 5, "tolerance_y_mm": 10, "tolerance_z_mm": 20},
        "cabinet_types": [{"type": 8, "enabled": False}, {"type": 15, "outside_bounds_mm": OUTER.copy(), "inside_bounds_mm": deepcopy(INSIDE)}],
    }


def workpiece():
    inside = [InsideData(subinside_datalist=[SubInsideData(index, *box)]) for index, box in enumerate(reversed(INSIDE))]
    return BlockData(outside_data=[OutsideData(*OUTER)], inside_data=inside, fifo_frame_pos=900)


class CabinetRecognitionTests(unittest.TestCase):
    def test_absolute_bounds_use_independent_inclusive_tolerances_and_spatial_sorting(self):
        recognizer = CabinetTypeRecognizer(cabinet_config())
        block = workpiece()
        assert block.outside_data and block.inside_data and block.inside_data[0].subinside_datalist
        block.outside_data[0].outside_x_min = 15
        block.outside_data[0].outside_y_min = 990
        block.inside_data[0].subinside_datalist[0].subinside_z_max = 720
        self.assertEqual((15, "matched"), recognizer.recognize(block))
        block.inside_data[0].subinside_datalist[0].subinside_z_max = 721
        self.assertEqual((0, "unmatched"), recognizer.recognize(block))
        block.inside_data.pop()
        self.assertEqual((0, "unmatched"), recognizer.recognize(block))

    def test_invalid_and_ambiguous_are_distinct_from_unmatched_plate(self):
        config = cabinet_config()
        config["cabinet_types"].append({**config["cabinet_types"][1], "type": 20})
        recognizer = CabinetTypeRecognizer(config)
        self.assertEqual((0, "ambiguous"), recognizer.recognize(workpiece()))
        self.assertEqual((0, "unmatched"), recognizer.recognize(BlockData(outside_data=[OutsideData(*OUTER)])))
        for block in (BlockData(), BlockData(outside_data=[OutsideData()]), BlockData(outside_data=[OutsideData(*OUTER)], inside_data=[InsideData()])):
            self.assertEqual((0, "invalid"), recognizer.recognize(block))

    def test_invalid_enabled_profiles_do_not_silently_turn_cabinets_into_plates(self):
        for key, value in (("type", True), ("type", 0), ("enabled", 1), ("outside_bounds_mm", [0]), ("inside_bounds_mm", [[1, 0, 2, 3, 4, 5]])):
            config = cabinet_config()
            config["cabinet_types"][1][key] = value
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                CabinetTypeRecognizer(config)
        duplicate = cabinet_config()
        duplicate["cabinet_types"].append(duplicate["cabinet_types"][1])
        with self.assertRaises(ValueError):
            CabinetTypeRecognizer(duplicate)
        for tolerance in (-1, float("inf"), float("nan"), True, "1"):
            config = cabinet_config()
            config["matching"]["tolerance_x_mm"] = tolerance
            with self.subTest(tolerance=tolerance), self.assertRaises(ValueError):
                CabinetTypeRecognizer(config)


class PreprogramPacketTests(unittest.TestCase):
    def setUp(self):
        self.config_dir = Path(self.enterContext(TemporaryDirectory()))
        self.read_config = self.config_dir / "ReadDataConfig.toml"
        self.read_config.write_text('translate_data_origin = 1\nworkpiece_origin_side = "right"\nworkpiece_origin_reference_x = 1000\n', encoding="utf-8")
        (self.config_dir / "ProcessConfig.toml").write_text("find_boundary_type = 2\n", encoding="utf-8")
        self.output = queue.Queue()
        self.process = DataProcessingProcess(queue.Queue(), self.output, config_dir=self.config_dir, cabinet_config=cabinet_config())
        self.block = workpiece()
        self.partition = Mock(return_value=self.block)
        self.process._partition_points = self.partition
        self.feedback = {"lidar_status": 0, "lidar_occlusion_counts": [1, 0], "plc_generation": 2, "preprogram_epoch": 5}
        self.packet = {**self.feedback, "translate_data_origin": 1, "all_stop_pulse": 98, "left_stop_pulse": 0, "all_data": np.array([[100, 200, 300]])}

    def process_packet(self, packet):
        with redirect_stdout(io.StringIO()):
            self.process._process_data(packet)
        result = self.output.get_nowait()
        self.assertTrue(self.output.empty())
        return result

    def test_single_partition_and_match_dispatched_to_both_sides_with_true_zero_pulse(self):
        result = self.process_packet(self.packet)
        self.partition.assert_called_once()
        np.testing.assert_array_equal(self.partition.call_args.args[0], [[900, 200, 300]])
        for side, pulse in (("left", 0), ("right", 98)):
            self.assertEqual({"stop_pulse": pulse, "data": self.block, "program_number": 15, "match_status": "matched"}, result[side])
        self.assertEqual(self.feedback, {key: result[key] for key in self.feedback})

    def test_unmatched_plate_and_feedback_only_packet(self):
        self.assertEqual(self.feedback, self.process_packet(self.feedback))
        self.partition.assert_not_called()
        self.block.inside_data = None
        result = self.process_packet({**self.packet, "right_stop_pulse": None, "all_stop_pulse": 0})
        for side in ("left", "right"):
            self.assertEqual({"stop_pulse": 0, "data": self.block, "program_number": 0, "match_status": "unmatched"}, result[side])

    def test_invalid_split_or_ambiguous_packets_keep_feedback_and_dispatch_neither_side(self):
        malformed = ({"translate_data_origin": 2}, {"all_stop_pulse": None}, {"all_data": []}, {"all_data": [[1, np.nan, 3]]})
        for change in malformed:
            with self.subTest(change=change):
                result = self.process_packet({**self.packet, **change})
                self.assertTrue(result.pop("preprogram_error"))
                self.assertEqual(self.feedback, result)
        self.partition.assert_not_called()
        config = cabinet_config()
        config["cabinet_types"].append({**config["cabinet_types"][1], "type": 16})
        self.process.cabinet_recognizer = CabinetTypeRecognizer(config)
        for response in (self.block, BlockData(), None, RuntimeError("partition failed")):
            self.partition.side_effect = [response]
            result = self.process_packet(self.packet)
            self.assertTrue(result.pop("preprogram_error"))
            self.assertEqual(self.feedback, result)

    def test_missing_conveyor_position_is_not_treated_as_zero(self):
        self.block.fifo_frame_pos = None
        result = self.process_packet(self.packet)
        self.assertIn("输送位置", result.pop("preprogram_error"))
        self.assertEqual(self.feedback, result)

    def test_split_origin_configuration_is_only_rejected_in_preprogram_mode(self):
        self.read_config.write_text("translate_data_origin = 2\n", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "translate_data_origin"):
            DataProcessingProcess(queue.Queue(), self.output, config_dir=self.config_dir, cabinet_config=cabinet_config())
        self.process = DataProcessingProcess(queue.Queue(), self.output, config_dir=self.config_dir)
        self.process._partition_points = self.partition
        result = self.process_packet({"translate_data_origin": 2, "left_data": self.packet["all_data"], "left_stop_pulse": 12})
        self.assertEqual({"lidar_status": 0, "left": {"data": self.block, "stop_pulse": 12}}, result)
