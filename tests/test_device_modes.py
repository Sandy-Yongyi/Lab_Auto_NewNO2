import queue
import time
import unittest
from unittest.mock import patch

from acquisition_sdk import AxisFrameData, FrameAxisData, FrameQueueManager
from control.ControlCenter import ControlCenter
from control.PipelineRuntime import PipelineRuntime
from control.PlcCommunicationProcess import PlcCommunicationProcess
from model.MovingFrameData import ReceiveMovingFrameData, SendMovingFrameData
from model.motionplan.motionutil.MachineAxisMap import get_axis_map, get_axis_safe_pos
from model.utils.QueueUtil import DropOldestQueue
from model.utils.StrategyUtil import STRATEGY_CODE_MAP
from model.utils.UiTelemetry import UiStatusPublisher


AUTO = 1 << 14
CLEAN = 1 << 15


class DeviceModeTests(unittest.TestCase):
    def worker(self, strategy="frame_by_frame"):
        proc = PlcCommunicationProcess(queue.Queue(), queue.Queue(), queue.Queue(), strategy_name=strategy)
        with patch("control.PlcCommunicationProcess.PlcManager"), patch.object(proc, "_create_frame_queue_manager"):
            proc._initialize_runtime_state()
        proc.frame_queue_manager = FrameQueueManager(proc.system_config_path, y_max=1120, x_max=10, machine_config=proc.machine_config, strategy_name=strategy)
        proc.plc_data = ReceiveMovingFrameData(Status=1, Operate=-1, HeartBeat=132)
        proc.plc_connected = True
        proc.lidar_status_queue = DropOldestQueue(1)
        for cfg in proc.machine_config.values():
            for name, index in get_axis_map(cfg["type"], cfg["install_orietation"]).items():
                proc.plc_data.AxisList[index].Pos = get_axis_safe_pos(cfg, name)
        for _ in range(5):
            proc._record_manual_chain_feedback()
        if strategy == "continuous_bidirectional":
            proc.continuous_scan.update(proc.plc_data)
        return proc

    def mode(self, proc, **changes):
        message = dict(plc_generation=proc.plc_connection_generation, mode_request_id=proc.mode_request_id + 1, requested_at=time.monotonic())
        proc.control_queue.put({**message, **changes})
        proc._update_enable_value()

    def test_end_to_end_mode_acknowledgement_master_and_exclusive_control(self):
        proc = self.worker()
        runtime = PipelineRuntime()
        runtime.ui_status_queue = queue.Queue()
        runtime.control_queue = proc.control_queue
        runtime.plc_handler = proc
        self.enterContext(patch.object(proc, "is_alive", return_value=True))
        proc.ui_status = UiStatusPublisher(runtime.ui_status_queue, "plc")
        center = ControlCenter(runtime, proc.strategy_name, send_control=runtime.send_control)
        with patch.object(runtime, "start_pipeline"):
            center.start()

        def cycle():
            proc._update_enable_value()
            frame = proc._axis_to_moving_frame()
            proc._publish_ui_status(True, force=True)
            center.poll_once()
            return frame.Operate

        proc.plc_data.Status = 3
        self.assertEqual(0, cycle())
        with self.assertRaises(ValueError):
            center.set_device_enable_mask(1)
        proc.plc_data.Status = 1
        request = center.set_pc_auto_mode(True)
        with self.assertRaises(RuntimeError):
            center.set_device_enable_mask(1)
        self.assertEqual(AUTO, cycle())
        self.assertEqual(request, center.build_ui_state().mode_request_id)
        center.set_device_enable_mask(1)
        self.assertEqual(AUTO | 1, cycle())
        with self.assertRaises(RuntimeError):
            center.set_pc_auto_mode(False)
        center.set_device_enable_mask(0x101)
        center.set_cleaning_mode(True)
        with self.assertRaises(RuntimeError):
            center.set_base_adjustment(True)
        self.assertEqual(AUTO | CLEAN | 1, cycle())
        self.assertEqual((1, 5), (center.build_ui_state().device_enable_mask, center.build_ui_state().manual_chain_control))
        for action in (lambda: center.set_device_enable_mask(0), lambda: center.set_device_enable_mask(511), lambda: center.set_base_adjustment(True)):
            with self.assertRaises(RuntimeError):
                action()
        for command in ("forward", "reverse", "close", "select_forward", "set_speed"):
            with self.assertRaises(RuntimeError):
                center.set_manual_chain_control(command)
        center.set_manual_chain_control("stop")
        proc.plc_data.AxisList[78].Pos = 367
        center.set_cleaning_mode(False)
        self.assertEqual(AUTO | 1, cycle())
        self.assertTrue(center.build_ui_state().cleaning_returning)
        self.assertFalse(center.mode_pending)
        with self.assertRaises(RuntimeError):
            center.set_cleaning_mode(True)
        proc.plc_data.AxisList[78].Pos = proc.runtime_spray_config["spray_pos_tolerance"]
        self.assertEqual(AUTO | 1, cycle())
        self.assertFalse(center.build_ui_state().cleaning_mode)
        self.assertTrue(center.build_ui_state().cleaning_return_complete)
        self.assertEqual(0, center.build_ui_state().manual_chain_control)
        self.assertEqual(AUTO | 1, cycle())
        self.assertTrue(center.build_ui_state().cleaning_return_complete)
        center.set_cleaning_mode(True)
        self.assertEqual(AUTO | CLEAN | 1, cycle())
        self.assertFalse(center.build_ui_state().cleaning_return_complete)
        proc.plc_data.ChainSpeed = 1
        self.assertEqual(AUTO | 1, cycle())
        self.assertIn("链条", center.build_ui_state().cleaning_error)
        center.set_cleaning_mode(False)
        self.assertEqual(AUTO | 1, cycle())
        self.assertFalse(center.build_ui_state().cleaning_return_complete)
        self.assertEqual(1, center.build_ui_state().device_enable_mask)
        center.set_device_enable_mask(0)
        self.assertEqual(AUTO, cycle())
        center.set_pc_auto_mode(False)
        self.assertEqual(0, cycle())

    def test_cleaning_all_x_only_and_latch_interruption_in_every_strategy(self):
        for strategy in STRATEGY_CODE_MAP.values():
            with self.subTest(strategy=strategy):
                proc = self.worker(strategy)
                proc.pc_auto_mode = True
                proc.device_enable_mask = 0x101
                proc.manual_chain_control = 5
                proc.manual_chain_speed = 44
                proc.last_operate_state = 0x101
                proc.device_returning_to_origin[7] = True
                proc.machine_config["7"]["max_limit_speed"][1] = 71
                expected = {}
                for cfg in proc.machine_config.values():
                    proc.runtime_machine_config[cfg["sn"]]["x_pos_speed"] = 98
                    offset = 1 if cfg["type"] == "H2D_XYservo" else 2
                    for name, index in get_axis_map(cfg["type"], cfg["install_orietation"]).items():
                        feedback = proc.plc_data.AxisList[index]
                        feedback.Pos = index + 1
                        feedback.Status = 1
                        if name.startswith("x"):
                            expected[index] = (cfg["max_limit_pos"][offset], min(98, cfg["max_limit_speed"][offset]))
                self.assertEqual(24, len(expected))
                self.mode(proc, cleaning_mode=True)
                self.assertTrue(proc.cleaning_mode)
                self.assertEqual(0, proc.last_operate_state)
                self.assertFalse(any(proc.device_returning_to_origin.values()))
                for command in ("forward", "reverse", "close", "select_reverse", "set_speed"):
                    proc.control_queue.put({"manual_chain_action": command, "manual_chain_speed": 9, "plc_generation": 0})
                proc.control_queue.put({"base_adjustment": True, "base_mode_request_id": 1, "plc_generation": 0, "requested_at": time.monotonic()})
                proc.control_queue.put({"device_enable_mask": 0})
                proc.control_queue.put({"device_enable_mask": 511})
                self.mode(proc, pc_auto_mode=False)
                self.assertFalse(proc.base_planner.state.adjusting)
                self.assertIn("清理模式", proc.base_planner.state.message)
                self.assertEqual((1, 5, 44), (proc.device_enable_mask, proc.manual_chain_control, proc.manual_chain_speed))
                with patch.object(proc, "_strategy_frame", side_effect=AssertionError("清理期间不应自动规划")):
                    frame, _ = SendMovingFrameData.from_bytes(proc._axis_to_moving_frame().to_bytes())
                    self.assertEqual((AUTO | CLEAN | 1, 5, 0, 132), (frame.Operate, frame.ChainControl, frame.ChainSpeed, frame.HeartBeat))
                    for index, axis in enumerate(frame.AxisList):
                        self.assertEqual(expected.get(index, (index + 1, 0)), (axis.Pos, axis.Speed), index)
                        self.assertEqual(0, axis.Status)
                    self.occupy(proc, True)
                    frame = proc._axis_to_moving_frame()
                    self.assertEqual((AUTO | 1, 1, 5, 0), (frame.Operate, frame.Status, frame.ChainControl, frame.ChainSpeed))
                    self.assertFalse(any(axis.Speed or axis.Status for axis in frame.AxisList))
                    self.occupy(proc, False)
                    self.assertEqual(AUTO | 1, proc._axis_to_moving_frame().Operate)
                self.mode(proc, cleaning_mode=False)
                self.assertEqual(1, proc.device_enable_mask)
                frame = proc._axis_to_moving_frame()
                self.assertEqual(AUTO | 1, frame.Operate)
                self.assertEqual((39, 0, 5, 44), (frame.AxisList[38].Pos, frame.AxisList[38].Speed, frame.ChainControl, frame.ChainSpeed))

    def test_master_only_cleaning_retracts_only_x_and_waits_for_all_feedback_before_unlock(self):
        proc = self.worker()
        proc.pc_auto_mode = True
        proc.device_enable_mask = 1
        proc.plc_data.AxisList[3].Pos = -70
        proc.machine_config["7"]["safe_pos"][1] = 9
        self.mode(proc, cleaning_mode=True)
        with patch.object(proc, "_strategy_frame", side_effect=AssertionError("收回期间不能自动规划")):
            extend = proc._axis_to_moving_frame()
            self.assertEqual((AUTO | CLEAN | 1, 5, 0), (extend.Operate, extend.ChainControl, extend.ChainSpeed))
            moving = {i for i, axis in enumerate(extend.AxisList) if axis.Speed}
            self.assertEqual(24, len(moving))
            for i in moving:
                proc.plc_data.AxisList[i].Pos = extend.AxisList[i].Pos
            self.assertFalse(any(axis.Speed for axis in proc._axis_to_moving_frame().AxisList))
            self.mode(proc, cleaning_mode=False)
            retract = proc._axis_to_moving_frame()
            self.assertTrue(proc.cleaning_returning)
            self.assertEqual((AUTO | 1, 5, 0), (retract.Operate, retract.ChainControl, retract.ChainSpeed))
            self.assertEqual(moving, {i for i, axis in enumerate(retract.AxisList) if axis.Speed})
            self.assertEqual(9, retract.AxisList[78].Pos)
            for i, axis in enumerate(retract.AxisList):
                if i in moving:
                    proc.plc_data.AxisList[i].Pos = axis.Pos
                else:
                    self.assertEqual((proc.plc_data.AxisList[i].Pos, 0, 0), (axis.Pos, axis.Speed, axis.Status))
            proc.plc_data.AxisList[78].Speed = 1
            proc.control_queue.put({"manual_chain_action": "forward", "plc_generation": 0})
            self.mode(proc, cleaning_mode=True)
            self.assertEqual(5, proc._axis_to_moving_frame().ChainControl)
            self.assertTrue(proc.cleaning_mode and proc.cleaning_returning)
            proc.plc_data.AxisList[78].Speed = 0
            self.assertEqual(AUTO | 1, proc._axis_to_moving_frame().Operate)
            self.assertFalse(proc.cleaning_mode or proc.cleaning_returning)
        frame = proc._axis_to_moving_frame()
        self.assertEqual((AUTO | 1, 0, 0), (frame.Operate, frame.ChainControl, frame.ChainSpeed))

    def test_cleaning_return_requires_every_x_within_configured_tolerance_and_stopped(self):
        for strategy in STRATEGY_CODE_MAP.values():
            with self.subTest(strategy=strategy):
                proc = self.worker(strategy)
                proc.runtime_spray_config["spray_pos_tolerance"] = 7
                proc.pc_auto_mode = True
                proc.device_enable_mask = 1
                proc.machine_config["7"]["safe_pos"][1] = 50
                self.mode(proc, cleaning_mode=True)
                extend = proc._axis_to_moving_frame()
                for i, axis in enumerate(extend.AxisList):
                    if axis.Speed:
                        proc.plc_data.AxisList[i].Pos = axis.Pos
                self.mode(proc, cleaning_mode=False)
                retract = proc._axis_to_moving_frame()
                for i, axis in enumerate(retract.AxisList):
                    if axis.Speed:
                        proc.plc_data.AxisList[i].Pos = axis.Pos + 7
                last = proc.plc_data.AxisList[78]
                last.Pos = 42
                frame = proc._axis_to_moving_frame()
                self.assertEqual([78], [i for i, axis in enumerate(frame.AxisList) if axis.Speed])
                self.assertEqual(50, frame.AxisList[78].Pos)
                self.assertTrue(proc.cleaning_returning)
                last.Pos, last.Speed = 43, -1
                frame = proc._axis_to_moving_frame()
                self.assertEqual((5, 0), (frame.ChainControl, frame.AxisList[78].Speed))
                self.assertTrue(proc.cleaning_returning)
                self.assertFalse(proc.cleaning_return_complete)
                last.Speed = 0
                frame = proc._axis_to_moving_frame()
                self.assertFalse(proc.cleaning_mode or proc.cleaning_returning)
                self.assertTrue(proc.cleaning_return_complete)
                self.assertFalse(any(axis.Speed or axis.Status for axis in frame.AxisList))
                self.assertEqual(43, frame.AxisList[78].Pos)
                proc._mark_plc_disconnected()
                self.assertFalse(proc.cleaning_return_complete)

    def test_cleaning_extension_and_return_use_same_tolerance_and_invalid_values_block_entry(self):
        proc = self.worker()
        proc.pc_auto_mode = True
        proc.device_enable_mask = 1
        for value in (True, -1, "20", float("inf"), float("nan")):
            proc.runtime_spray_config["spray_pos_tolerance"] = value
            self.mode(proc, cleaning_mode=True)
            self.assertFalse(proc.cleaning_mode)
            self.assertIn("spray_pos_tolerance", proc._cleaning_error())
        proc.runtime_spray_config["spray_pos_tolerance"] = 7
        self.mode(proc, cleaning_mode=True)
        limit = proc.machine_config["7"]["max_limit_pos"][1]
        proc.plc_data.AxisList[78].Pos = limit - 8
        self.assertEqual(limit, proc._axis_to_moving_frame().AxisList[78].Pos)
        proc.plc_data.AxisList[78].Pos = limit - 7
        held = proc._axis_to_moving_frame().AxisList[78]
        self.assertEqual((limit - 7, 0), (held.Pos, held.Speed))
        self.assertFalse(proc.cleaning_return_complete)

    def test_zero_tolerance_requires_exact_return_and_completion_clears_on_new_motion(self):
        proc = self.worker()
        proc.runtime_spray_config["spray_pos_tolerance"] = 0
        proc.pc_auto_mode = True
        proc.device_enable_mask = 1
        self.mode(proc, cleaning_mode=True)
        proc.plc_data.AxisList[2].Pos = 1
        self.mode(proc, cleaning_mode=False)
        self.assertGreater(proc._axis_to_moving_frame().AxisList[2].Speed, 0)
        self.assertTrue(proc.cleaning_returning)
        proc.plc_data.AxisList[2].Pos = 0
        proc._axis_to_moving_frame()
        self.assertTrue(proc.cleaning_return_complete)
        proc._apply_device_enable({"device_enable_mask": 3})
        self.assertFalse(proc.cleaning_return_complete)

    def test_invalid_x_limits_speed_or_incomplete_feedback_never_send_partial_cleaning(self):
        for fault in ("limit", "speed", "mapping", "feedback"):
            with self.subTest(fault=fault):
                proc = self.worker()
                proc.pc_auto_mode = True
                proc.device_enable_mask = 1
                self.mode(proc, cleaning_mode=True)
                if fault == "limit":
                    del proc.machine_config["7"]["max_limit_pos"][1:]
                elif fault == "speed":
                    proc.runtime_machine_config[7]["x_pos_speed"] = 0
                elif fault == "mapping":
                    del proc.machine_config["7"]
                else:
                    proc.plc_data.AxisList.pop()
                frame = proc._axis_to_moving_frame()
                self.assertTrue(proc._cleaning_interruption)
                self.assertEqual((AUTO | 1, 5, 0, 80), (frame.Operate, frame.ChainControl, frame.ChainSpeed, len(frame.AxisList)))
                self.assertFalse(any(axis.Status or axis.Speed for axis in frame.AxisList))

    def test_chain_motion_during_retraction_holds_x_and_never_restarts_on_its_own(self):
        proc = self.worker()
        proc.pc_auto_mode = True
        proc.device_enable_mask = 1
        self.mode(proc, cleaning_mode=True)
        proc.plc_data.AxisList[78].Pos = 111
        self.mode(proc, cleaning_mode=False)
        self.assertGreater(proc._axis_to_moving_frame().AxisList[78].Speed, 0)
        for speed in (2, 0):
            proc.plc_data.ChainSpeed = speed
            frame = proc._axis_to_moving_frame()
            self.assertTrue(proc.cleaning_mode)
            self.assertFalse(proc.cleaning_returning)
            self.assertIn("链条", proc._cleaning_interruption)
            self.assertEqual((AUTO | 1, 5, 0, 111), (frame.Operate, frame.ChainControl, frame.ChainSpeed, frame.AxisList[78].Pos))
            self.assertFalse(any(axis.Status or axis.Speed for axis in frame.AxisList))
        proc.manual_chain_shutdown.set()
        frame = proc._axis_to_moving_frame()
        self.assertEqual((0, 5, 0), (frame.Operate, frame.ChainControl, frame.ChainSpeed))
        self.assertFalse(any(axis.Status or axis.Speed for axis in frame.AxisList))

    def test_chain_ownership_is_temporary_for_both_modes_and_preserves_direction(self):
        for clean in (True, False):
            for control in (0, 1, 5):
                with self.subTest(clean=clean, control=control):
                    proc = self.worker()
                    proc.pc_auto_mode = True
                    proc.device_enable_mask = 511
                    proc.manual_chain_control = control
                    proc.manual_chain_speed = 35 if control else 0
                    if clean:
                        self.mode(proc, cleaning_mode=True)
                    else:
                        proc._set_base_adjustment(dict(base_adjustment=True, base_mode_request_id=1, plc_generation=0, requested_at=time.monotonic()))
                    for command in ("open", "forward", "reverse", "select_reverse", "set_speed", "close"):
                        proc._apply_manual_chain_command({"manual_chain_action": command, "manual_chain_speed": 88, "plc_generation": 0})
                    frame = proc._axis_to_moving_frame()
                    self.assertEqual((1, control or 5, 0), (proc.device_enable_mask, frame.ChainControl, frame.ChainSpeed))
                    self.assertEqual(AUTO | 1 | (CLEAN if clean else 0), frame.Operate)
                    if clean:
                        self.mode(proc, cleaning_mode=False)
                    else:
                        proc._set_base_adjustment(dict(base_adjustment=False, base_mode_request_id=2, plc_generation=0, requested_at=time.monotonic()))
                    proc._axis_to_moving_frame()
                    normal = proc._axis_to_moving_frame()
                    self.assertEqual((AUTO | 1, control, 35 if control else 0), (normal.Operate, normal.ChainControl, normal.ChainSpeed))

    @staticmethod
    def occupy(proc, occupied):
        manager = proc.frame_queue_manager
        direction = manager.active_directions[0]
        if proc.strategy_name == "frame_by_frame":
            if occupied:
                manager.push_frame(direction, AxisFrameData([FrameAxisData(0, 0, 1)]))
            else:
                manager.clear(direction)
        elif proc.strategy_name == "complete_workpiece":
            manager.queues[direction][0][-1] = {"data": object()} if occupied else None
        else:
            manager.frame_stack[direction][-1] = object() if occupied else None

    def test_worker_checks_data_and_chain_again_even_after_ui_permission(self):
        for strategy in STRATEGY_CODE_MAP.values():
            with self.subTest(strategy=strategy):
                proc = self.worker(strategy)
                proc.pc_auto_mode = True
                proc.device_enable_mask = 1
                self.occupy(proc, True)
                self.mode(proc, cleaning_mode=True)
                self.assertFalse(proc.cleaning_mode)
                self.occupy(proc, False)
                proc.manual_chain_control = 7
                self.mode(proc, cleaning_mode=True)
                self.assertFalse(proc.cleaning_mode)
                proc.manual_chain_control = 5
                proc.plc_data.ChainSpeed = 3
                self.mode(proc, cleaning_mode=True)
                self.assertFalse(proc.cleaning_mode)
                proc.plc_data.ChainSpeed = 0
                proc.plc_data.ChainPulse = 1
                proc._record_manual_chain_feedback()
                self.mode(proc, cleaning_mode=True)
                self.assertFalse(proc.cleaning_mode)
                for _ in range(4):
                    proc._record_manual_chain_feedback()
                self.mode(proc, cleaning_mode=True)
                self.assertTrue(proc.cleaning_mode)

    def test_base_first_blocks_cleaning_and_shutdown_clears_mode_bits(self):
        proc = self.worker()
        proc.pc_auto_mode = True
        proc.device_enable_mask = 1
        proc.control_queue.put({"base_adjustment": True, "base_mode_request_id": 1, "plc_generation": 0, "requested_at": time.monotonic()})
        self.mode(proc, cleaning_mode=True)
        self.assertTrue(proc.base_planner.state.adjusting)
        self.assertFalse(proc.cleaning_mode)
        frame = proc._axis_to_moving_frame()
        self.assertEqual((AUTO | 1, 5, 0), (frame.Operate, frame.ChainControl, frame.ChainSpeed))
        proc.manual_chain_shutdown.set()
        self.assertEqual(0, proc._axis_to_moving_frame().Operate)

    def test_disconnect_resets_modes_and_drops_old_commands(self):
        proc = self.worker()
        proc.pc_auto_mode = proc.cleaning_mode = proc.cleaning_returning = True
        proc.device_enable_mask = 511
        proc.device_returning_to_origin[7] = True
        proc.plc_data.AxisList[78].Pos = 500
        proc._mark_plc_disconnected()
        proc.plc_connected = True
        self.mode(proc, pc_auto_mode=True, plc_generation=0)
        self.mode(proc, pc_auto_mode=True, requested_at=time.monotonic() - 5)
        self.assertFalse(proc.cleaning_mode or proc.cleaning_returning or proc.pc_auto_mode or proc.device_enable_mask)
        self.assertEqual(0, proc._axis_to_moving_frame().Operate)
        self.mode(proc, pc_auto_mode=True)
        self.assertEqual(AUTO, proc._axis_to_moving_frame().Operate)
        self.assertFalse(any(proc.device_returning_to_origin.values()))
