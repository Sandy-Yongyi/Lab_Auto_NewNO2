import queue
import unittest
from unittest.mock import Mock

from acquisition_sdk import LidarAcquisitionProcess
from control.PlcCommunicationProcess import PlcCommunicationProcess
from model.motionplan.MotionBasePlanning import BASE_ENABLE_MASK


class BaseLidarWindowTests(unittest.TestCase):
    def test_enabling_bases_does_not_accelerate_stopped_lidar_polling(self):
        pulses = queue.Queue()
        raw = queue.Queue()
        plc = PlcCommunicationProcess(raw, pulses, queue.Queue())
        lidar = LidarAcquisitionProcess(pulses, raw, queue.Queue(), {"left": ["1"]}, "model/tomls", "frame_by_frame")
        lidar.lidar_status_queue = queue.Queue()
        lidar.lidar_status_poll_interval = 60
        lidar.lidar_manager = Mock()
        sensor = lidar.lidar_manager.get_lidar.return_value
        sensor.scan.return_value = (Mock(), 0, False)
        for mask in (511, BASE_ENABLE_MASK, BASE_ENABLE_MASK, 511):
            plc.device_enable_mask = mask
            plc._publish_chain_state(0, 0, "stopped")
            lidar._update_pulse_data()
            lidar._poll_lidar_status_if_due()
        sensor.scan.assert_called_once()
        self.assertTrue(raw.empty())
