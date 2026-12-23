import unittest
import queue
from types import SimpleNamespace


class DeviceEnableTests(unittest.TestCase):
    def test_updated_send_payload_serializes_independent_fields_and_lidar_slots(self):
        import struct
        from model.MovingFrameData import SendMovingFrameData
        frame = SendMovingFrameData(Operate=127, ChainControl=2, ChainSpeed=30, HeartBeat=123, Status=1)
        frame.LidarList[8].OcclPointCount = 101
        raw = frame.to_bytes()
        self.assertEqual(SendMovingFrameData.FRAME_SIZE, len(raw))
        self.assertEqual(127, struct.unpack_from('>i', raw, 0)[0])
        self.assertEqual((2, 30, 123, 1), struct.unpack_from('>4h', raw, 4))
        self.assertEqual(tuple([0] * 8 + [101]), struct.unpack_from('>9h', raw, 12))
        restored, _ = SendMovingFrameData.from_bytes(raw)
        self.assertEqual(101, restored.LidarList[8].OcclPointCount)
        self.assertFalse(hasattr(frame, 'Enable'))

    def test_worker_interlock_and_command_frame(self):
        from control.PlcCommunicationProcess import PlcCommunicationProcess
        from model.motionplan.motionutil.DeviceEnableHelper import AUTO_MODE_BIT, requested_operate
        p = PlcCommunicationProcess(queue.Queue(), queue.Queue(), queue.Queue())
        p.plc_data = SimpleNamespace(Operate=-1, Status=1)
        self.assertEqual(0, requested_operate(p))
        p.pc_auto_mode = True
        p._all_devices_at_safe = lambda: True
        p.control_queue.put({'device_enable_mask': 126})
        p._update_enable_value()
        self.assertEqual(0, p.device_enable_mask)
        p.control_queue.put({'device_enable_mask': 511})
        p._update_enable_value()
        self.assertEqual(511, p.device_enable_mask)
        self.assertEqual(AUTO_MODE_BIT | 511, requested_operate(p))
        p.control_queue.put({'device_enable_mask': 0})
        p._update_enable_value()
        self.assertEqual(AUTO_MODE_BIT | 511, requested_operate(p))
        p.control_queue.put({'device_enable_mask': 1})
        p._update_enable_value()
        p.control_queue.put({'device_enable_mask': 0})
        p._update_enable_value()
        self.assertEqual(AUTO_MODE_BIT, requested_operate(p))

    def test_controller_rejects_offline_commands(self):
        from control.ControlCenter import ControlCenter
        from control.PipelineRuntime import PipelineRuntime
        from model.telemetry.UiState import DeviceState
        sent = []
        runtime = PipelineRuntime()
        runtime.control_type = 2
        center = ControlCenter(runtime, 'complete_workpiece', send_control=sent.append)
        with self.assertRaises(RuntimeError):
            center.set_device_enable_mask(127)
        center._state = center._replace_state(running=True, pc_auto_mode=True, all_devices_safe=True, devices=(DeviceState('PLC', True),), plc_connection_generation=5)
        center.set_device_enable_mask(126)
        self.assertEqual([{'device_enable_mask': 0, 'plc_generation': 5}], sent)
        center.set_device_enable_mask(3)
        self.assertEqual({'device_enable_mask': 3, 'plc_generation': 5}, sent[-1])

    def test_speed_uses_live_chain_feedback_and_page_interlock(self):
        from PySide6.QtWidgets import QApplication
        from model.telemetry.UiState import UiState, DeviceState
        from view.pages import RealtimeControlPage, DeviceControlPage
        qt_app = QApplication.instance() or QApplication([])
        self.addCleanup(lambda: qt_app.processEvents())
        sent = []
        controller = SimpleNamespace(set_device_enable_mask=sent.append)
        realtime = RealtimeControlPage(controller)
        realtime.apply_state(UiState(strategy_name='complete_workpiece', chain_speed_mm_s=25))
        self.assertIn('1.50 m/min', realtime.scan_speed.text())
        page = DeviceControlPage(controller)
        state = UiState(strategy_name='complete_workpiece', running=True, pc_auto_mode=True, all_devices_safe=True, devices=(DeviceState('PLC', True),))
        page.apply_state(state)
        self.assertTrue(all(not b.isEnabled() for b in page.device_buttons))
        for index, button in enumerate(page.device_buttons):
            item = page.device_grid.itemAtPosition(index % 4 + 2, index // 4)
            if item is None:
                self.fail(f"Missing device button {index}")
            self.assertIs(item.widget(), button)
            button.click()
        self.assertEqual([], sent)
        page.enable_button.click()
        self.assertEqual(1, sent[-1])
        page.device_buttons[6].click()
        page.device_buttons[7].click()
        self.assertEqual(385, sent[-1])
        page.device_buttons[6].click()
        page.device_buttons[7].click()
        self.assertEqual(1, sent[-1])
        page.device_buttons[0].click()
        self.assertEqual(3, sent[-1])
        self.assertIn("#12613f", page.device_buttons[0].styleSheet())
        self.assertFalse(page.enable_button.isEnabled())
        page.enable_button.click()
        self.assertEqual(3, sent[-1])
        page.device_buttons[0].click()
        self.assertEqual(1, sent[-1])
        page.enable_button.click()
        self.assertEqual(0, sent[-1])
        self.assertTrue(all(not b.isChecked() and not b.isEnabled() for b in page.device_buttons))
        self.assertNotIn("#12613f", page.device_buttons[0].styleSheet())
        for button in page.device_buttons:
            button.click()
        self.assertEqual(0, sent[-1])
