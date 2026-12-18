import unittest
from itertools import combinations
from unittest.mock import patch

from acquisition_sdk import AxisFrameData, BeamDetector, FrameAxisData
from model.motionplan.frame_by_frame.XNUpdownFrameSearchHelper import XNUpdownFrameSearchHelper


class XNUpdownFrameSearchTests(unittest.TestCase):
    def setUp(self):
        self.config = dict(type="xn_updown", install_orietation="left", origin_pos=[1500, 1800], min_limit_pos=[0, 0, 0, -180], max_limit_pos=[1500, 1200, 1500, 180],
                           x_position=1000, z_position=100, search_front_z_offset=35, search_after_z_offset=15, out_z_front_offset=15, out_z_after_offset=5,
                           in_z_front_offset=1000, in_z_after_offset=1000, out_front_x_offset=20, out_after_x_offset=30, in_front_x_offset=60, in_after_x_offset=70,
                           out_down_y_offset=100, in_down_y_offset=90, in_up_y_offset=70, out_up_y_offset=120)
        self.detector = BeamDetector({"z_threshold": 10})
        self.helper = XNUpdownFrameSearchHelper(self.detector, safety_beam=80)
        self.frames = [None] * 30
        for index in range(17, 23):
            lower = [FrameAxisData(y, 1900, 1300) for y in (1800, 1810)]
            upper = [FrameAxisData(y, 2000, 1500) for y in (2500, 2510)]
            self.frames[index] = AxisFrameData(lower + upper)
        self.stack = {"left": self.frames, "right": []}

    def search(self, functions=("in_down", "in_up"), center_z=205, **runtime):
        return self.helper.search({**self.config, **runtime}, self.stack, center_z, functions)

    def test_six_combinations_keep_their_half_and_xy_offsets(self):
        expected = {"out_down": (1700, 280, 870), "in_down": (1980, 240, 830), "in_up": (2350, 440, 930), "out_up": (2630, 480, 970)}
        for functions in combinations(expected, 2):
            with self.subTest(functions=functions), patch.object(self.detector, "find_for_side", wraps=self.detector.find_for_side) as find:
                targets = self.search(functions)
                for function, target in zip(functions, targets):
                    self.assertEqual(expected[function], (target.y_absolute, target.x_min, target.x_max))
                    self.assertTrue(target.can_reciprocate(target.y_absolute))
                self.assertEqual(len({name.split("_")[1] for name in functions}), find.call_count)

    def test_beam_and_motion_windows_follow_actual_z_and_use_out_z_for_inside(self):
        self.frames[18].FrameData.append(FrameAxisData(2700, 2900, 1100))
        self.frames[19].FrameData.append(FrameAxisData(2600, 2050, 1400))
        self.frames[21].FrameData.append(FrameAxisData(2450, 2100, 1450))
        self.frames[22].FrameData.append(FrameAxisData(2400, 2800, 1000))
        inside, outside = self.search(("in_up", "out_up"), in_front_x_offset=25, in_up_y_offset=110)
        self.assertEqual((2310, 375, 1030), (inside.y_absolute, inside.x_min, inside.x_max))
        self.assertEqual((2720, 380, 1070), (outside.y_absolute, outside.x_min, outside.x_max))
        self.assertEqual((None, None), self.search(center_z=100))
        self.assertEqual((None, None), self.search(search_front_z_offset=24))

    def test_same_frame_rechecks_inner_obstructions_at_adjusted_heights(self):
        self.frames[20].FrameData.extend([FrameAxisData(2140, 0, 0), FrameAxisData(2190, 0, 0)])
        lower, upper = self.search()
        self.assertTrue(lower.can_reciprocate(1980))
        self.assertTrue(upper.can_reciprocate(2350))
        self.assertFalse(lower.can_reciprocate(2050))
        self.assertFalse(upper.can_reciprocate(2260))
        self.assertTrue(lower.can_reciprocate(2049))
        self.assertTrue(upper.can_reciprocate(2261))

    def test_adjusted_height_must_remain_on_correct_side_of_beam_with_clearance(self):
        lower, upper = self.search()
        self.assertTrue(lower.can_reciprocate(1901))
        self.assertTrue(upper.can_reciprocate(2420))
        self.assertFalse(lower.can_reciprocate(1889))
        self.assertFalse(upper.can_reciprocate(2421))
        bottom, top = self.search(("out_down", "out_up"))
        self.assertTrue(bottom.can_reciprocate(1720))
        self.assertTrue(top.can_reciprocate(2590))
        self.assertFalse(bottom.can_reciprocate(1721))
        self.assertFalse(top.can_reciprocate(2589))

    def test_empty_beam_window_keeps_outer_profiles_and_never_reuses_inner_targets(self):
        self.assertTrue(all(self.search()))
        self.assertEqual((None, None), self.search(search_front_z_offset=0, search_after_z_offset=0))
        bottom, top = self.search(("out_down", "out_up"), search_front_z_offset=0, search_after_z_offset=0)
        self.assertEqual((1700, 2630), (bottom.y_absolute, top.y_absolute))
        self.config["install_orietation"] = "right"
        self.assertEqual((None, None), self.search(("out_down", "out_up")))
        self.stack["right"] = self.frames
        self.assertTrue(all(self.search()))

    def test_outer_beam_guards_use_each_assigned_axis_origin_and_positive_stroke(self):
        functions = ("out_down", "out_up")
        self.config["max_limit_pos"][1] = 790
        self.assertTrue(all(self.search(functions, origin_pos=[1620, 1920])))
        self.config["max_limit_pos"][1] = 788
        bottom, top = self.search(functions, origin_pos=[1621, 1921])
        self.assertIsNone(bottom)
        self.assertIsNone(top)

    def test_missing_upper_beam_only_disables_inner_top(self):
        for index in range(17, 23):
            self.frames[index] = AxisFrameData([FrameAxisData(1800, 1900, 1300), FrameAxisData(1810, 1900, 1300)])
        self.frames[20].FrameData.append(FrameAxisData(2500, 2000, 1500))
        lower, inside_top = self.search()
        self.assertEqual(1980, lower.y_absolute)
        self.assertIsNone(inside_top)
        lower, outside_top = self.search(("in_down", "out_up"))
        self.assertEqual((1980, 2620), (lower.y_absolute, outside_top.y_absolute))

    def test_unreachable_or_empty_half_only_disables_affected_group(self):
        lower, upper = self.search(origin_pos=[1981, 2000])
        self.assertIsNone(lower)
        self.assertEqual(2350, upper.y_absolute)
        self.frames[20].FrameData.append(FrameAxisData(2900, 2000, 1500))
        lower, upper = self.search(("in_down", "out_up"))
        self.assertEqual(1980, lower.y_absolute)
        self.assertIsNone(upper)
        for index in range(19, 22):
            self.frames[index] = AxisFrameData([FrameAxisData(1800, 0, 0), FrameAxisData(2500, 2000, 1500)])
        lower, upper = self.search(("out_down", "out_up"))
        self.assertIsNone(lower)
        self.assertEqual(2620, upper.y_absolute)


if __name__ == "__main__":
    unittest.main()
