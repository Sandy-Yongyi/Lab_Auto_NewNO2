import unittest
from types import SimpleNamespace

from model.motionplan.frame_by_frame.FrameSearchHelper import FrameSearchHelper, FrameWindow
from model.motionplan.motionutil.MachineAxisMap import MACHINE_AXIS_MAP


class FrameSearchHelperTests(unittest.TestCase):
    def setUp(self):
        self.helper = FrameSearchHelper(10)
        row = SimpleNamespace(H_Axis=200, V_Axis_Min=400, V_Axis_Max=500)
        point = SimpleNamespace(FrameData=[row])
        self.frames = [point, None, None, point]

    def test_outside_queue_never_reuses_an_edge_frame(self):
        for kind in MACHINE_AXIS_MAP:
            cfg = dict(type=kind, z_position=10, out_z_front_offset=10, out_z_after_offset=10)
            for z, expected in ((-21, FrameWindow(-2, -2, -1)), (31, FrameWindow(4, 4, 5))):
                with self.subTest(device=kind, z=z):
                    window = self.helper.build_window(cfg, {}, z, len(self.frames))
                    self.assertEqual(expected, window)
                    self.assertTrue(self.helper.window_is_empty(self.frames, window))
                    self.assertEqual((None, None), self.helper.collect_x_range(self.frames, window, 100, 300))

    def test_partial_window_keeps_center_and_only_reads_overlap(self):
        for expected in (FrameWindow(-2, -1, 0), FrameWindow(3, 4, 5)):
            window = self.helper.create_window(expected.start, expected.center, expected.end, len(self.frames))
            self.assertEqual(expected, window)
            self.assertIsNone(self.helper.get_frame_by_index(self.frames, window.center))
            self.assertEqual((400, 500), self.helper.collect_x_range(self.frames, window, 100, 300))
            self.assertTrue(self.helper.window_is_empty([], window))

    def test_window_between_two_frames_does_not_scan_in_reverse(self):
        cfg = dict(z_position=25, out_z_front_offset=4, out_z_after_offset=4)
        window = self.helper.build_window(cfg, {}, 0, len(self.frames))
        self.assertTrue(self.helper.window_is_empty(self.frames, window))
        self.assertEqual((None, None), self.helper.collect_x_range(self.frames, window, 100, 300))
