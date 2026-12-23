import queue
import unittest
from types import SimpleNamespace

from model.motionplan.motionutil.DeviceEnableHelper import validate_enable_transition


class MasterEnableGateTests(unittest.TestCase):
    def test_master_transition_requires_auto_and_safe_closed_devices(self):
        for auto in (False, None):
            with self.assertRaises(ValueError):
                validate_enable_transition(0, 1, auto, True)
        validate_enable_transition(0, 1, True, False)
        with self.assertRaises(ValueError):
            validate_enable_transition(9, 0, True, True)
        with self.assertRaises(ValueError):
            validate_enable_transition(1, 0, True, False)
        validate_enable_transition(1, 0, False, True)
        validate_enable_transition(9, 1, False, False)

    def test_white_hint_tracks_mode_and_waits_for_safe_return(self):
        from dataclasses import replace
        from PySide6.QtWidgets import QApplication
        from model.telemetry.UiState import UiState, DeviceState
        from view.pages import DeviceControlPage
        app = QApplication.instance() or QApplication([])
        self.addCleanup(app.processEvents)
        sent = []
        page = DeviceControlPage(SimpleNamespace(set_device_enable_mask=sent.append))
        state = UiState(strategy_name="frame_by_frame", running=True, devices=(DeviceState("PLC", True),), pc_auto_mode=False)
        page.apply_state(state)
        self.assertFalse(page.enable_button.isEnabled())
        self.assertEqual("点动模式无法使能", page.enable_hint.text())
        page.enable_button.click()
        self.assertEqual([], sent)
        page.apply_state(replace(state, pc_auto_mode=True))
        self.assertTrue(page.enable_button.isEnabled())
        self.assertEqual("自动模式可开启使能", page.enable_hint.text())
        page.enable_button.click()
        self.assertEqual(1, sent[-1])
        self.assertFalse(page.enable_button.isEnabled())
        self.assertEqual("设备未全部关闭并安全回位，无法关闭使能", page.enable_hint.text())
        enabled = replace(state, pc_auto_mode=True, device_enable_mask=1)
        page.apply_state(replace(enabled, unsafe_device_axes=((2, ("r2",)), (6, ("x1", "r2")))))
        self.assertFalse(page.enable_button.isEnabled())
        self.assertEqual("左侧顶底云雀 R2 轴；右侧顶底云雀 X1、R2 轴未回安全位，无法关闭使能", page.enable_hint.text())
        page.apply_state(replace(enabled, unsafe_device_axes=((6, ("r2",)),)))
        self.assertEqual("右侧顶底云雀 R2 轴未回安全位，无法关闭使能", page.enable_hint.text())
        page.apply_state(replace(state, pc_auto_mode=True, device_enable_mask=1, all_devices_safe=True))
        self.assertTrue(page.enable_button.isEnabled())
        page.enable_button.click()
        self.assertEqual(0, sent[-1])
        self.assertIn("#ffffff", page.enable_hint.styleSheet())
        self.assertTrue(page.enable_hint.wordWrap())
        self.assertFalse(hasattr(page, "result"))

    def test_worker_requires_software_auto_mode_and_live_safe_positions(self):
        import time
        from control.PlcCommunicationProcess import PlcCommunicationProcess
        p = PlcCommunicationProcess(queue.Queue(), queue.Queue(), queue.Queue())
        p.plc_connected = True
        p.plc_data = SimpleNamespace(Status=3)
        p._all_devices_at_safe = lambda: True
        p.control_queue.put({"device_enable_mask": 1})
        p._update_enable_value()
        self.assertEqual(0, p.device_enable_mask)
        p.plc_data.Status = 1
        p.control_queue.put({"pc_auto_mode": True, "mode_request_id": 1, "plc_generation": 0, "requested_at": time.monotonic()})
        p.control_queue.put({"device_enable_mask": 1})
        p._update_enable_value()
        self.assertEqual(1, p.device_enable_mask)
        p._all_devices_at_safe = lambda: False
        p.control_queue.put({"device_enable_mask": 0})
        p._update_enable_value()
        self.assertEqual(1, p.device_enable_mask)

    def test_safe_feedback_checks_every_axis_and_rejects_unknown_mapping(self):
        from control.PlcCommunicationProcess import PlcCommunicationProcess
        from model.motionplan.frame_by_frame.MotionFrameByFramePlanning import MotionFrameByFramePlanning
        from model.MovingFrameData import ReceiveMovingFrameData
        p = PlcCommunicationProcess.__new__(PlcCommunicationProcess)
        p.strategy_name = "frame_by_frame"
        p.frame_by_frame_motion_planner = MotionFrameByFramePlanning()
        p.plc_data = ReceiveMovingFrameData()
        p.machine_config = {"2": dict(type="H2D_XYservo", install_orietation="left", axis_type=["y", "x"], safe_pos=[0, 0])}
        self.assertTrue(p._all_devices_at_safe())
        p.plc_data.AxisList[37].Pos = 100
        p.plc_data.AxisList[38].Pos = 200
        self.assertEqual(((2, ("y", "x")),), p._unsafe_device_axes())
        self.assertFalse(p._all_devices_at_safe())
        p.plc_data.AxisList[37].Pos = 0
        p.plc_data.AxisList[38].Pos = 0
        p.machine_config["2"]["type"] = "unknown"
        self.assertFalse(p._all_devices_at_safe())

    def test_rejected_latest_request_restores_button_request_but_stale_reply_does_not(self):
        import time
        from unittest.mock import patch
        from control.PipelineRuntime import PipelineRuntime
        from control.PlcCommunicationProcess import PlcCommunicationProcess
        runtime = PipelineRuntime()
        runtime.ui_status_queue = queue.Queue()
        runtime.plc_handler = PlcCommunicationProcess(queue.Queue(), queue.Queue(), queue.Queue())
        self.enterContext(patch.object(runtime.plc_handler, "is_alive", return_value=True))
        runtime.send_control({"device_enable_mask": 1})
        old_id = runtime._enable_request_id
        runtime.send_control({"device_enable_mask": 0})
        message = dict(source="plc", timestamp=time.monotonic(), connected=True, plc_status=3, device_enable_error="not safe", device_enable_mask=1)
        runtime.ui_status_queue.put({**message, "device_enable_request_id": old_id})
        self.assertEqual(0, runtime.poll()["device_enable_mask"])
        runtime.ui_status_queue.put({**message, "device_enable_request_id": runtime._enable_request_id})
        self.assertEqual(1, runtime.poll()["device_enable_mask"])
