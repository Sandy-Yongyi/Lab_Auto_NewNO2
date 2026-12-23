import copy
import queue
from pathlib import Path
import unittest
from types import SimpleNamespace

from model.motionplan.motionutil.MachineAxisMap import get_axis_map, get_axis_safe_pos
from model.motionplan.continuous_bidirectional.MotionContinuousBidirectionalPlanning import MotionContinuousBidirectionalPlanning
from model.MovingFrameData import AxisData, ReceiveMovingFrameData, SendMovingFrameData
from model.utils.TomlLoader import TomlLoader
from control.PlcCommunicationProcess import PlcCommunicationProcess


AUTO = 1 << 14
ALL_ENABLED = 0x1FF


class _FakeContinuousScan:
    def __init__(self):
        self.stage = "waiting"
        self.last_allow_scan = None

    def update(self, feedback, ready=True, allow_scan=True):
        self.last_allow_scan = allow_scan
        frame = SendMovingFrameData()
        frame.Status = int(feedback.Status) & 0x01
        frame.Operate = 1 if (int(feedback.Status) & 0x01 and int(feedback.Operate) & 0x01) else 0
        frame.HeartBeat = feedback.HeartBeat
        frame.AxisList = [AxisData(Pos=axis.Pos, Speed=0, Status=0) for axis in feedback.AxisList]
        frame.LidarList[8].OcclPointCount = 777
        return frame


class _FakeFrameQueueManager:
    def __init__(self, occupied=False, release_status=0):
        value = object() if occupied else None
        self.frame_stack = {"left": [value, None, None], "right": [value, None, None]}
        self.release_status = release_status
        self.update_count = 0

    def update_continuous_stations(self, plc_status):
        self.update_count += 1
        return self.release_status

    def continuous_slot_empty(self, index):
        return all(stack[index] is None for stack in self.frame_stack.values())


def _build_proc(status=1, mask=1, occupied=False):
    machine_config = TomlLoader.load(str(Path(__file__).resolve().parents[1] / "model" / "tomls" / "MachineConfig3.toml"))
    feedback = ReceiveMovingFrameData(Status=status, HeartBeat=9)
    for cfg in machine_config.values():
        for name, index in get_axis_map(cfg["type"], cfg["install_orietation"]).items():
            feedback.AxisList[index].Pos = get_axis_safe_pos(cfg, name)
    return SimpleNamespace(
        plc_data=feedback,
        pc_auto_mode=True,
        device_enable_mask=mask,
        machine_config=machine_config,
        runtime_machine_config={int(sn): copy.deepcopy(cfg) for sn, cfg in machine_config.items()},
        num_devices=len(machine_config),
        device_origin_complete=dict.fromkeys(range(len(machine_config)), False),
        device_returning_to_origin=dict.fromkeys(range(len(machine_config)), False),
        last_operate_state=0,
        lidar_status=0,
        continuous_scan=_FakeContinuousScan(),
        continuous_scan_pending=False,
        continuous_lidar_ready=True,
        frame_queue_manager=_FakeFrameQueueManager(occupied=occupied),
    )


class MotionContinuousBidirectionalPlanningTest(unittest.TestCase):
    def test_continuous_runtime_initializes_all_machine_motion_state(self):
        proc = PlcCommunicationProcess(queue.Queue(), queue.Queue(), queue.Queue(), strategy_name="continuous_bidirectional")

        proc._initialize_runtime_state()

        self.assertEqual(proc.num_devices, 8)
        self.assertEqual(set(proc.runtime_machine_config), set(range(8)))
        self.assertEqual(proc.device_returning_to_origin, dict.fromkeys(range(8), False))
        self.assertEqual(0, proc.device_enable_mask)
        self.assertFalse(proc.pc_auto_mode)
        self.assertFalse(proc.cleaning_mode)

    def test_jog_ignores_status_bit_one_and_reserved_operate(self):
        proc = _build_proc(status=3, mask=ALL_ENABLED)
        proc.pc_auto_mode = False
        proc.plc_data.Operate = -1
        frame = MotionContinuousBidirectionalPlanning().build_moving_frame(proc)
        self.assertEqual(0, frame.Operate)
        self.assertFalse(any(axis.Speed or axis.Status for axis in frame.AxisList))

    def test_builds_all_device_safe_commands_without_overwriting_lidar_counts(self):
        proc = _build_proc()
        safe_positions = [axis.Pos for axis in proc.plc_data.AxisList]
        for index in (1, 6, 31, 37, 40, 45, 70, 76):
            proc.plc_data.AxisList[index].Pos += 100
        proc.device_returning_to_origin = dict.fromkeys(range(8), True)

        frame = MotionContinuousBidirectionalPlanning().build_moving_frame(proc)

        self.assertEqual(AUTO | ALL_ENABLED, frame.Operate)
        self.assertEqual(78, len(frame.AxisList))
        self.assertEqual(safe_positions, [axis.Pos for axis in frame.AxisList])
        self.assertFalse(any(axis.Status for axis in frame.AxisList))
        self.assertEqual(777, frame.LidarList[8].OcclPointCount)

    def test_servo_alarm_uses_status_bit_zero_and_keeps_only_master_enable_when_safe(self):
        proc = _build_proc(status=2, mask=ALL_ENABLED)

        frame = MotionContinuousBidirectionalPlanning().build_moving_frame(proc)

        self.assertEqual(AUTO | 1, frame.Operate)
        self.assertFalse(any(axis.Speed or axis.Status for axis in frame.AxisList))

    def test_enabled_devices_keep_their_operate_bits_after_reaching_safe_position(self):
        proc = _build_proc(mask=0x10B)
        proc.plc_data.Operate = -1

        frame = MotionContinuousBidirectionalPlanning().build_moving_frame(proc)

        self.assertEqual(AUTO | 0x10B, frame.Operate)
        self.assertTrue(proc.continuous_scan.last_allow_scan)
        self.assertEqual(1, proc.frame_queue_manager.update_count)

    def test_occupied_station_or_pending_data_prevents_a_new_lidar_scan(self):
        for occupied in (False, True):
            with self.subTest(occupied=occupied):
                proc = _build_proc(occupied=occupied)
                proc.continuous_scan_pending = not occupied
                proc.frame_queue_manager.release_status = 0x0E
                frame = MotionContinuousBidirectionalPlanning().build_moving_frame(proc)
                self.assertFalse(proc.continuous_scan.last_allow_scan)
                self.assertEqual(1, proc.frame_queue_manager.update_count)
                self.assertEqual(9, frame.HeartBeat)
                self.assertEqual(int(occupied), frame.Status)

    def test_closing_device_retracts_x_before_releasing_it(self):
        proc = _build_proc(mask=0x101)
        planner = MotionContinuousBidirectionalPlanning()
        planner.build_moving_frame(proc)
        proc.plc_data.AxisList[77].Pos = 810
        proc.device_enable_mask = 1
        returning = planner.build_moving_frame(proc)
        self.assertEqual(AUTO | 0x101, returning.Operate)
        self.assertEqual(0, returning.AxisList[77].Pos)
        self.assertGreater(returning.AxisList[77].Speed, 0)
        proc.plc_data.AxisList[77].Pos = 0
        self.assertEqual(AUTO | 1, planner.build_moving_frame(proc).Operate)


if __name__ == "__main__":
    unittest.main()
