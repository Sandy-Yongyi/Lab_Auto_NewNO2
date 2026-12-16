import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from acquisition_sdk._internal.formats.complete_workpiece.BlockDataFormat import BlockData, OutsideData
from acquisition_sdk._internal.formats.frame_by_frame.AxisFrameDataFormat import AxisData as CloudRow, AxisFrameData
from acquisition_sdk import FrameQueueManager
from model.MovingFrameData import ReceiveMovingFrameData, SendMovingFrameData
from model.motionplan.complete_workpiece.MotionCompleteWorkpiecePlanning import MotionCompleteWorkpiecePlanning
from model.motionplan.continuous_bidirectional.MotionContinuousBidirectionalPlanning import MotionContinuousBidirectionalPlanning
from model.motionplan.frame_by_frame.MotionFrameByFramePlanning import MotionFrameByFramePlanning


class QueueControlWordTests(unittest.TestCase):
    def build(self, planner, frame_stack=None, queues=None, **overrides):
        manager = SimpleNamespace(frame_stack=frame_stack or {}, queues=queues or {}, update_continuous_stations=lambda status: 0,
                                  continuous_slot_empty=lambda index: True)
        scan = SimpleNamespace(stage="waiting", update=lambda *args, **kwargs: SendMovingFrameData(Status=-32766))
        proc = SimpleNamespace(machine_config={}, num_devices=0, runtime_machine_config={}, device_enable_mask=1, plc_data=ReceiveMovingFrameData(Status=1),
                               last_operate_state=0, device_returning_to_origin={}, device_origin_complete={}, frame_queue_manager=manager,
                               mode_config={"spray_mode": 0}, lidar_status=0, raw_data_timeout_active=False, continuous_scan=scan,
                               continuous_scan_pending=False, continuous_lidar_ready=True)
        proc.__dict__.update(overrides)
        return planner.build_moving_frame(proc)

    def test_empty_queues_clear_workpiece_status(self):
        for kind in (MotionFrameByFramePlanning, MotionCompleteWorkpiecePlanning, MotionContinuousBidirectionalPlanning):
            with self.subTest(planner=kind.__name__):
                self.assertEqual(0, self.build(kind()).Status)

    def test_frame_scans_every_direction_and_the_last_frame_for_any_nonzero_coordinate(self):
        planner = MotionFrameByFramePlanning()
        zeros = AxisFrameData([CloudRow(0, 0, 0)])
        stacks = {"left": [zeros] * 20, "right": [zeros] * 20, "right_upper": [zeros] * 20}
        self.assertEqual(0, self.build(planner, stacks).Status)
        for row in (CloudRow(100, 0, 0), CloudRow(0, 10, 0), CloudRow(0, 0, -10)):
            with self.subTest(row=row):
                stacks["right_upper"][-1] = AxisFrameData([row])
                frame = self.build(planner, stacks)
                restored, _ = SendMovingFrameData.from_bytes(frame.to_bytes())
                self.assertEqual(1, restored.Status)

    def test_data_bit_is_independent_of_enable_faults_manual_and_cleaning(self):
        stacks = {"right": [AxisFrameData([CloudRow(100, 20, 10)])]}
        for override in ({"device_enable_mask": 0}, {"plc_data": ReceiveMovingFrameData(Status=0)}, {"lidar_status": 1},
                         {"raw_data_timeout_active": True}, {"mode_config": {"spray_mode": 1}}, {"device_enable_mask": 32769}):
            with self.subTest(override=override):
                self.assertEqual(1, self.build(MotionFrameByFramePlanning(), stacks, **override).Status)

    def test_cleaning_and_workpiece_status_share_one_queue_check(self):
        for occupied in (False, True):
            with self.subTest(occupied=occupied):
                planner = MotionFrameByFramePlanning()
                with patch.object(planner.cleaning_planner, "has_any_frame_data", return_value=occupied) as occupancy, \
                        patch.object(planner.cleaning_planner, "log_clean_mode_blocked"), \
                        patch.object(planner, "_build_clean_mode_enable_and_axes", return_value=0) as build_cleaning:
                    frame = self.build(planner, plc_data=ReceiveMovingFrameData(Status=1, Operate=-32768))
                occupancy.assert_called_once()
                self.assertIs(not occupied, build_cleaning.call_args.args[1])
                self.assertEqual(int(occupied), frame.Status)

    def test_frame_occupancy_tracks_insertion_eviction_overwrite_and_clear(self):
        manager = FrameQueueManager("model/tomls/SystemConfig.toml", stack_size=3, y_min=0, y_max=20, x_min=0, x_max=20)
        empty = AxisFrameData([CloudRow(0, 0, 0)])
        occupied = AxisFrameData([CloudRow(0, 0, -1)])
        self.assertFalse(manager.has_any_frame_data())
        manager.push_frame("left", occupied, repeat_count=2)
        manager.push_frame("left", empty, repeat_count=2)
        self.assertTrue(manager.has_any_frame_data())
        manager.push_frame("left", empty)
        self.assertFalse(manager.has_any_frame_data())
        self.assertTrue(manager.replace_frame_range("right", 1, occupied, repeat_count=8))
        manager.clear("left")
        self.assertTrue(manager.has_any_frame_data())
        self.assertFalse(manager.replace_frame_range("right", 3, empty))
        self.assertTrue(manager.replace_frame_range("right", 1, empty, repeat_count=2))
        self.assertFalse(manager.has_any_frame_data())
        manager.push_frame("right", occupied, repeat_count=8)
        manager.clear("right")
        self.assertFalse(manager.has_any_frame_data())

    def test_moving_frame_reads_maintained_occupancy_without_scanning_rows(self):
        manager = FrameQueueManager("model/tomls/SystemConfig.toml", stack_size=3, y_min=0, y_max=20, x_min=0, x_max=20)
        planner = MotionFrameByFramePlanning()
        with patch("model.motionplan.motionutil.MotionCleaningPlanning.frame_has_data", side_effect=AssertionError("unexpected full scan")):
            self.assertEqual(0, self.build(planner, frame_queue_manager=manager).Status)
            manager.push_frame("left", AxisFrameData([CloudRow(4, 0, 0)]))
            self.assertEqual(1, self.build(planner, frame_queue_manager=manager).Status)

    def test_plc_cycle_sends_one_planned_motion_frame(self):
        from queue import Queue
        from control.PlcCommunicationProcess import PlcCommunicationProcess

        proc = PlcCommunicationProcess(Queue(), Queue(), Queue())
        proc.simulation_mode = False
        proc.plc = SimpleNamespace(send_frame=None)
        frame = SendMovingFrameData(Status=1)
        with patch("control.PlcCommunicationProcess.time.sleep", side_effect=[None, SystemExit]), \
                patch("control.PlcCommunicationProcess.check_and_rotate_log"), patch.object(proc, "_update_plc_data", return_value=True), \
                patch.object(proc, "_process_pending_scan_data"), patch.object(proc, "_update_enable_value"), \
                patch.object(proc, "_axis_to_moving_frame", return_value=frame), patch.object(proc.plc, "send_frame") as send:
            with self.assertRaises(SystemExit):
                proc._run_main_loop()
        send.assert_called_once_with(frame)

    def test_complete_workpiece_scans_all_device_queues_and_ignores_metadata(self):
        planner = MotionCompleteWorkpiecePlanning()
        queues = {"left": {0: [None]}, "right": {5: [None, {"data": None, "sn": 5}]}}
        self.assertEqual(0, self.build(planner, queues=queues).Status)
        queues["right"][5][-1] = {"data": BlockData(outside_data=[OutsideData(outside_y_min=2000)]), "sn": 5}
        self.assertEqual(1, self.build(planner, queues=queues, device_enable_mask=0).Status)
        queues["right"][5][-1] = {"data": None, "sn": 5}
        self.assertEqual(0, self.build(planner, queues=queues).Status)

    def test_complete_workpiece_retains_existing_nonempty_block_rule(self):
        queues = {"right": {5: [{"data": BlockData(outside_data=[OutsideData(outside_x_min=0)]), "sn": 5}]}}
        self.assertEqual(1, self.build(MotionCompleteWorkpiecePlanning(), queues=queues).Status)

    def test_continuous_retains_existing_station_occupancy_rule(self):
        stacks: dict[str, list[np.ndarray | None]] = {"left": [None, None, None], "right": [None, None, None]}
        planner = MotionContinuousBidirectionalPlanning()
        self.assertEqual(0, self.build(planner, stacks).Status)
        stacks["right"][2] = np.zeros((3, 3))
        self.assertEqual(1, self.build(planner, stacks).Status)
        stacks["right"][2] = None
        self.assertEqual(0, self.build(planner, stacks).Status)


if __name__ == "__main__":
    unittest.main()
