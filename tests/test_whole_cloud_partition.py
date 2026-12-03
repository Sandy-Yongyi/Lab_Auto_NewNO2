import contextlib
import io
import queue
import unittest
from itertools import product
from unittest.mock import patch

import numpy as np

from acquisition_sdk import BlockData, DataFindBlocks, DataPartitionWholeCloud, JigData, OutsideData
from control.DataProcessingProcess import DataProcessingProcess
from view.qt.box_geometry import REGION_COLORS, box_geometry


def panel(axis, position, first, second):
    grid = np.meshgrid(np.arange(first[0], first[1] + 1, 8),
                       np.arange(second[0], second[1] + 1, 8))
    return np.insert(np.column_stack([values.ravel() for values in grid]), axis, position, axis=1)


def cabinet_cloud(with_back=True, with_shelf=False, with_rear_truss=False, split_jig=False, wide_jig=False):
    jig_width = 272 if wide_jig else 32
    jig_top = 800 if wide_jig else 880
    points = [
        panel(1, y, (0, 600), (0, 800)) for y in (0, 600)
    ] + [
        panel(2, z, (0, 600), (0, 600)) for z in (0, 400, 800)
    ] + [
        panel(0, x, (600, jig_top), (z, z_end))
        for x in (280, 312) for z, z_end in ((80, 80 + jig_width), (688, 720))
    ]
    if with_back:
        points.append(panel(0, 600, (0, 600), (0, 800)))
    if with_shelf:
        points.append(panel(1, 304, (0, 600), (0, 400)))
    if with_rear_truss:
        points.append(panel(0, 530, (240, 360), (0, 400)))
    if split_jig:
        points.extend(panel(0, x, (600, 880), (80, 112)) for x in (460, 492))
    angle = np.deg2rad(9)
    rotation = np.array([[np.cos(angle), -np.sin(angle), 0],
                         [np.sin(angle), np.cos(angle), 0], [0, 0, 1]])
    return np.vstack(points) @ rotation.T + [1500, 1700, 0]


class WholeCloudPartitionTests(unittest.TestCase):
    @staticmethod
    def draw_boxes(block):
        return [(list(color), np.unique(box, axis=0)) for layer, color in REGION_COLORS.items()
                for vertices, _ in [box_geometry(block, {layer})] if len(vertices)
                for box in np.split(vertices, len(vertices) // 24)]

    def test_canvas_draws_explicit_jig_x_bounds_with_legacy_fallback(self):
        outside = OutsideData(100, 600, 400, 900, 0, 800)
        jigs = [JigData(0, 900, 1100, 20, 70), JigData(1, 900, 1100, 700, 750, jig_x_min=230, jig_x_max=300)]
        red_boxes = [corners for color, corners in self.draw_boxes(BlockData(jig_data=jigs, outside_data=[outside]))
                     if color == list(REGION_COLORS["jig"])]
        self.assertEqual([(box[:, 0].min(), box[:, 0].max()) for box in red_boxes],
                         [(100, 600), (230, 300)])

    def test_data_processing_process_selects_the_algorithm(self):
        for mode in (1, 2, 3):
            with self.subTest(mode=mode):
                raw, output = queue.Queue(), queue.Queue()
                processor = DataProcessingProcess(raw, output)
                processor.process_config["find_boundary_type"] = mode
                raw.put({"all_data": np.array([[100, 1200, 0]])})
                block = BlockData()
                with (
                    patch.object(DataFindBlocks, "start_process", return_value=block) as legacy,
                    patch.object(DataPartitionWholeCloud, "process", return_value=block) as whole_cloud,
                    patch("control.DataProcessingProcess.check_and_rotate_log",
                          side_effect=lambda: setattr(processor, "shutdown_flag", True)),
                    contextlib.redirect_stdout(io.StringIO()),
                ):
                    processor.stdout = None
                    del processor.stdout
                    processor.run()
                self.assertIs(output.get_nowait()["left"]["data"], block)
                self.assertEqual(legacy.call_count, int(mode != 3))
                self.assertEqual(whole_cloud.call_count, int(mode == 3))

    def process(self, points):
        processor = DataPartitionWholeCloud(DataFindBlocks().process_config)
        return processor.process(points, lidar_status=1, data_dir=2)

    def test_non_cabinet_keeps_outer_box_and_jigs_without_inner_partitions(self):
        points = cabinet_cloud()
        for axis in ("x", "y", "z"):
            with self.subTest(axis=axis):
                config = DataFindBlocks().process_config
                config.update(x_range=300, y_range=300, z_range=300)
                config[f"{axis}_range"] = 900
                result = DataPartitionWholeCloud(config).process(points, lidar_status=1, data_dir=2)
                self.assertIsInstance(result, BlockData)
                self.assertFalse(result.inside_data)
                self.assertEqual(len(result.outside_data), 1)
                self.assertEqual(len(result.jig_data), 2)

    def test_rotated_cabinet_separates_two_openings_and_two_hangers(self):
        result = self.process(cabinet_cloud())
        self.assertIsInstance(result, BlockData)
        self.assertEqual((result.lidar_status, result.data_dir), (1, 2))
        self.assertEqual(len(result.outside_data), 1)
        self.assertEqual(len(result.jig_data), 2)
        self.assertEqual(len(result.inside_data), 2)
        left, right = [column.subinside_datalist[0] for column in result.inside_data]
        self.assertLess(left.subinside_z_max, right.subinside_z_min)
        for opening in (left, right):
            self.assertGreater(opening.subinside_x_max - opening.subinside_x_min, 470)

        drawn = self.draw_boxes(result)
        display = [corners for color, corners in drawn if color == list(REGION_COLORS["inside"])]
        for opening, corners in zip((left, right), display, strict=True):
            expected = np.array(list(product(
                (opening.subinside_x_min, opening.subinside_x_max),
                (opening.subinside_y_min, opening.subinside_y_max),
                (opening.subinside_z_min, opening.subinside_z_max),
            )))
            np.testing.assert_array_equal(corners, expected)
        for _, corners in drawn:
            for axis in range(3):
                self.assertLessEqual(len(np.unique(corners[:, axis])), 2)

    def test_safe_bounds_take_inward_face_extremes(self):
        angle = np.arctan2(3, 4)
        rotation = np.array([[np.cos(angle), -np.sin(angle), 0],
                             [np.sin(angle), np.cos(angle), 0], [0, 0, 1]])
        bounds = np.array([[0, 0, 0], [100, 100, 80]])
        result = DataPartitionWholeCloud._safe_bounds(bounds, np.array([100, 200, 300]), rotation)
        np.testing.assert_array_equal(result, [[100, 260, 300], [120, 280, 380]])

    def test_statistical_filter_removes_isolated_points_before_finding_boxes(self):
        points = np.vstack([cabinet_cloud(), [50000, 1800, 400], [1800, 1800, 50000]])
        result = self.process(points)
        outside = result.outside_data[0]
        self.assertLess(outside.outside_x_max, 2200)
        self.assertLess(outside.outside_z_max, 850)
        self.assertEqual(len(result.inside_data), 2)

    def test_no_box_when_inward_faces_cross(self):
        angle = np.deg2rad(20)
        rotation = np.array([[np.cos(angle), -np.sin(angle), 0],
                             [np.sin(angle), np.cos(angle), 0], [0, 0, 1]])
        narrow = np.array([[0, 0, 0], [35, 400, 300]])
        self.assertIsNone(DataPartitionWholeCloud._safe_bounds(narrow, np.zeros(3), rotation))

    def test_outer_and_jig_envelopes_cover_rotated_extremes(self):
        rotation = np.array([[0.8, 0, 0.6], [0, 1, 0], [-0.6, 0, 0.8]])
        result = DataPartitionWholeCloud(DataFindBlocks().process_config)._as_block(
            np.array([[0, 0, 250], [0, 0, 350]]), 0, 1, np.array([100, 200, 300]),
            rotation, np.array([[0, 0, 0], [100, 100, 100]]),
            [np.array([[20, 20, 20], [80, 80, 80]])],
            [np.array([[-60, 90, 10], [190, 150, 30]])],
            scanned_body=np.array([[100, 225, 250], [246.4, 225, 350]]),
        )
        outside = result.outside_data[0]
        self.assertEqual((outside.outside_x_min, outside.outside_y_min, outside.outside_z_min),
                         (100, 200, 240))
        self.assertEqual((outside.outside_x_max, outside.outside_y_max, outside.outside_z_max),
                         (247, 300, 380))
        display = {tuple(color): corners for color, corners in self.draw_boxes(result)}
        np.testing.assert_array_equal(display[REGION_COLORS["outside"]], list(product((100, 247), (200, 300), (240, 380))))
        np.testing.assert_array_equal(display[REGION_COLORS["jig"]], list(product((100, 247), (300, 350), (194, 360))))
        jig = result.jig_data[0]
        self.assertEqual((jig.jig_y_min, jig.jig_y_max), (300, 350))
        self.assertEqual((jig.jig_z_min, jig.jig_z_max), (194, 360))
        inside = result.inside_data[0].subinside_datalist[0]
        self.assertEqual((inside.subinside_x_min, inside.subinside_y_min, inside.subinside_z_min),
                         (100, 220, 304))
        self.assertEqual((inside.subinside_x_max, inside.subinside_y_max, inside.subinside_z_max),
                         (176, 280, 316))
        np.testing.assert_array_equal(display[REGION_COLORS["inside"]], list(product((100, 176), (220, 280), (304, 316))))

    def test_inner_box_avoids_a_rim_and_a_corner_protrusion_at_depth(self):
        # 柜口左侧内沿，以及只在较深位置出现的右上角凸起。
        rim = panel(0, 25, (30, 360), (30, 54))
        corner = panel(0, 180, (250, 360), (420, 570))
        points = np.vstack([rim, corner])
        model = DataPartitionWholeCloud({
            "whole_cloud_voxel_size": 10,
            "inside_partition_min_y_range": 100,
            "z_partition_threshold": 100,
        })
        result = model._as_block(
            points, 0, 1, np.zeros(3), np.eye(3),
            np.array([[0, 0, 0], [400, 400, 600]]),
            [np.array([[0, 20, 20], [375, 380, 580]])], [],
            scanned_body=points,
        )
        inner = result.inside_data[0].subinside_datalist[0]
        self.assertEqual((inner.subinside_x_min, inner.subinside_x_max), (0, 375))
        self.assertGreater(inner.subinside_z_min, 54)
        self.assertTrue(inner.subinside_y_max < 250 or inner.subinside_z_max < 420)
        lo = [inner.subinside_x_min, inner.subinside_y_min, inner.subinside_z_min]
        hi = [inner.subinside_x_max, inner.subinside_y_max, inner.subinside_z_max]
        self.assertFalse(np.any(np.all((points >= lo) & (points <= hi), axis=1)))

    def test_through_openings_extend_to_the_observed_cabinet_rear(self):
        result = self.process(cabinet_cloud(with_back=False))
        self.assertIsInstance(result, BlockData)
        self.assertEqual([len(col.subinside_datalist) for col in result.inside_data or []], [1, 1])
        self.assertTrue(all(col.subinside_datalist[0].subinside_x_max > 1940 for col in result.inside_data))
        self.assertEqual(len(result.jig_data), 2)

    def test_opening_without_rear_or_side_wall_evidence_is_not_drawn(self):
        model = DataPartitionWholeCloud(DataFindBlocks().process_config)
        rim = np.vstack([
            panel(1, y, (0, 0), (0, 600)) for y in (0, 400)
        ] + [
            panel(2, z, (0, 0), (0, 400)) for z in (0, 600)
        ])
        outer = np.array([[0, 0, 0], [500, 400, 600]])
        openings = model._openings(rim, outer)
        result = model._as_block(
            rim, 0, 1, np.zeros(3), np.eye(3), outer, openings, [], scanned_body=rim,
        )
        self.assertFalse(result.inside_data)
        self.assertEqual([color for color, _ in self.draw_boxes(result)], [list(REGION_COLORS["outside"])])

    def test_rear_truss_limits_depth_without_splitting_the_front_opening(self):
        points = cabinet_cloud(with_back=False, with_rear_truss=True)
        result = self.process(points)
        self.assertEqual([len(col.subinside_datalist) for col in result.inside_data or []], [1, 1])
        trussed, clear = [col.subinside_datalist[0] for col in result.inside_data]
        self.assertGreater(trussed.subinside_y_max - trussed.subinside_y_min, 420)
        self.assertLess(trussed.subinside_x_max, clear.subinside_x_max)
        lo = [trussed.subinside_x_min, trussed.subinside_y_min, trussed.subinside_z_min]
        hi = [trussed.subinside_x_max, trussed.subinside_y_max, trussed.subinside_z_max]
        self.assertFalse(np.any(np.all((points >= lo) & (points < hi), axis=1)))

    def test_separate_jig_clusters_at_the_same_z_are_merged(self):
        result = self.process(cabinet_cloud(split_jig=True))
        self.assertEqual(len(result.jig_data), 2)
        self.assertLess(result.jig_data[0].jig_z_max, result.jig_data[1].jig_z_min)
        jig = result.jig_data[0]
        self.assertGreater(jig.jig_x_max - jig.jig_x_min, 180)

    def test_wide_fixture_above_the_roof_is_retained(self):
        result = self.process(cabinet_cloud(wide_jig=True))
        self.assertEqual(len(result.jig_data), 2)
        wide, narrow = result.jig_data
        self.assertGreater(wide.jig_z_max - wide.jig_z_min, 250)
        self.assertLess(wide.jig_z_max, narrow.jig_z_min)

    def test_shelf_can_divide_one_column_without_dividing_its_neighbor(self):
        result = self.process(cabinet_cloud(with_shelf=True))
        left, right = result.inside_data
        upper, lower = left.subinside_datalist
        self.assertGreater(upper.subinside_y_min, lower.subinside_y_max)
        self.assertEqual(len(right.subinside_datalist), 1)

    def test_front_shelf_keeps_both_compartments_with_a_rear_truss(self):
        result = self.process(cabinet_cloud(with_back=False, with_shelf=True, with_rear_truss=True))
        self.assertEqual([len(col.subinside_datalist) for col in result.inside_data or []], [2, 1])

    def test_no_entry_box_when_back_panel_blocks_the_x_min_approach(self):
        points = cabinet_cloud() * [-1, 1, 1] + [3950, 0, 0]
        result = self.process(points)
        self.assertFalse(result.inside_data)
        self.assertEqual(len(result.jig_data), 2)
