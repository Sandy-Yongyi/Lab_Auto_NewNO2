import unittest
from queue import Queue
from unittest.mock import Mock, call, patch

from acquisition_sdk._internal.plc.PlcCommon import BasePlc
from control.PlcCommunicationProcess import PlcCommunicationProcess
from model.MovingFrameData import END, START, ReceiveMovingFrameData, SendMovingFrameData
from model.utils.UiTelemetry import UiStatusPublisher


class PlcReconnectTests(unittest.TestCase):
    def setUp(self):
        self.process = PlcCommunicationProcess(Queue(), Queue(), Queue())
        self.process.connection_type = "tcp"
        self.process.read_data_config["plc_connect_max_retries"] = 2
        self.process._heartbeat.sleep = Mock()
        self.process.plc = BasePlc("1", {"tcp_ip": "127.0.0.1", "tcp_port": 20001, "udp_ip": "127.0.0.1", "udp_port": 6002})
        self.initial_frame = START + bytes(SendMovingFrameData.FRAME_SIZE) + END

    def test_startup_reads_and_publishes_first_reply_in_one_poll_cycle(self):
        process = self.process
        process.plc_config["1"] = {"connection_type": "tcp"}
        process._update_chain_status = Mock()
        feedback = Queue()
        process.ui_status = UiStatusPublisher(feedback, "plc")
        socket = Mock()
        socket.recv.return_value = START + ReceiveMovingFrameData(ChainPulse=42, Status=3).to_bytes() + END
        with patch.object(process, "_initialize_runtime_state"), patch.object(process, "plc_manager") as manager, \
                patch("acquisition_sdk._internal.plc.PlcCommon.socket.socket", return_value=socket), \
                patch("control.PlcCommunicationProcess.time.sleep", side_effect=[None, SystemExit]) as sleep, \
                patch.object(process, "_process_lidar_status_update", side_effect=SystemExit), self.assertRaises(SystemExit):
            manager.get_plc.return_value = process.plc
            process.run()
        sleep.assert_called_once_with(0.05)
        socket.sendall.assert_called_once_with(self.initial_frame)
        socket.recv.assert_called_once()
        status = feedback.get_nowait()
        self.assertTrue(status["connected"])
        self.assertEqual((42, 3), (status["pulse"], status["plc_status"]))

    def test_reconnect_sends_initial_frame_before_reading_feedback(self):
        disconnected = Mock()
        disconnected.recv.side_effect = ConnectionResetError("connection lost")
        self.process.plc._tcp_socket = disconnected
        self.process.plc_connected = True
        self.process._update_chain_status = Mock()
        reconnected = Mock()
        sent = []
        reconnected.sendall.side_effect = sent.append

        def receive_feedback(_size):
            if sent != [self.initial_frame]:
                raise TimeoutError("PLC is waiting for the initial frame")
            return START + ReceiveMovingFrameData(ChainPulse=42).to_bytes() + END

        reconnected.recv.side_effect = receive_feedback
        with patch("acquisition_sdk._internal.plc.PlcCommon.socket.socket", return_value=reconnected):
            self.assertFalse(self.process._update_plc_data())
            self.assertTrue(self.process.plc_connected)
            self.assertTrue(self.process._update_plc_data())

        disconnected.close.assert_called_once_with()
        self.assertEqual(42, self.process.plc_data.ChainPulse)

    def test_reconnect_retries_when_sending_initial_frame_fails(self):
        failed = Mock()
        failed.sendall.side_effect = BrokenPipeError("could not send initial frame")
        reconnected = Mock()
        with patch("acquisition_sdk._internal.plc.PlcCommon.socket.socket", side_effect=[failed, reconnected]) as sockets:
            self.assertTrue(self.process._handle_connection_error(self.process.plc))

        self.assertEqual(2, sockets.call_count)
        self.assertIn(call.sendall(self.initial_frame), failed.mock_calls)
        failed.close.assert_called_once_with()
        reconnected.sendall.assert_called_once_with(self.initial_frame)
        self.assertTrue(self.process.plc_connected)

    def test_frame_driven_feedback_reads_without_sending_a_request(self):
        process = self.process
        process.simulation_mode = False
        process._update_chain_status = Mock()
        outgoing = SendMovingFrameData(HeartBeat=15)
        responses = Queue()
        socket = Mock()

        def send_feedback_for_frame(message):
            self.assertEqual(SendMovingFrameData.FRAME_SIZE + len(START) + len(END), len(message))
            frame, _ = SendMovingFrameData.from_bytes(message[len(START):-len(END)])
            responses.put(START + ReceiveMovingFrameData(ChainPulse=frame.HeartBeat).to_bytes() + END)

        socket.sendall.side_effect = send_feedback_for_frame
        socket.recv.side_effect = lambda size: responses.get_nowait()
        with patch("acquisition_sdk._internal.plc.PlcCommon.socket.socket", return_value=socket):
            self.assertTrue(process._connect_plc(process.plc))
            self.assertTrue(process._update_plc_data())
            self.assertEqual(0, process.plc_data.ChainPulse)
            process.plc.send_frame(outgoing)
            self.assertTrue(process._update_plc_data())
            self.assertEqual(15, process.plc_data.ChainPulse)
        self.assertEqual([call(self.initial_frame), call(START + outgoing.to_bytes() + END)], socket.sendall.call_args_list)
