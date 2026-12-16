import numpy as np
import open3d as o3d
from scipy import ndimage
from itertools import product
from acquisition_sdk._internal.dataprocess.DataFilter import DataFilter
from acquisition_sdk._internal.formats.complete_workpiece.BlockDataFormat import BlockData, InsideData, JigData, OutsideData, SubInsideData


class DataPartitionWholeCloud:
    """从整件点云提取柜体、开口和挂具，输出机械坐标下的方块数据。"""

    def __init__(self, config: dict):
        self.config = config
        self.data_filter = DataFilter()
        self.cell = float(config.get("whole_cloud_voxel_size", 10))
        if not np.isfinite(self.cell) or self.cell <= 0:
            raise ValueError("whole_cloud_voxel_size must be a positive number")

    @staticmethod
    def _cloud(points):
        return o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points))

    def process(self, point_cloud: np.ndarray, lidar_status: int, data_dir: int) -> BlockData | list:
        points = np.asarray(point_cloud, dtype=float)
        if points.ndim != 2 or points.shape[1] < 3:
            return []
        points = points[:, :3]
        points = points[np.isfinite(points).all(axis=1)]
        if len(points) < 20:
            return []

        points = self.data_filter.remove_statistical_outliers(
            points, nb_neighbors=min(40, len(points) - 1), std_ratio=2.0
        )
        if len(points) < 20:
            return []

        cloud = self._cloud(points).voxel_down_sample(self.cell)
        sample = np.asarray(cloud.points)
        if len(sample) < 20:
            return []
        origin = np.median(sample, axis=0)
        rotation = self._cabinet_axes(cloud)
        local = (sample - origin) @ rotation
        vertical_bounds = self._vertical_bounds(local)
        if vertical_bounds is None:
            return self._as_block(points, lidar_status, data_dir, origin, rotation,
                                  np.percentile(local, [0.5, 99.5], axis=0), [], [],
                                  scanned_body=points)

        bottom, top = vertical_bounds
        body = local[(local[:, 1] >= bottom - self.cell) & (local[:, 1] <= top + self.cell)]
        outer = np.percentile(body, [0.5, 99.5], axis=0)
        outer[:, 1] = bottom, top
        jigs = self._jigs(local, top)
        cabinet_limits = [self.config[key] for key in ("x_range", "y_range", "z_range")]
        openings = []
        if np.all(outer[1] - outer[0] > cabinet_limits):
            openings = self._openings(body, outer)
        scanned_body = points[(points - origin) @ rotation[:, 1] <= top + self.cell]
        return self._as_block(points, lidar_status, data_dir, origin, rotation, outer, openings, jigs,
                              scanned_body=scanned_body)

    def _cabinet_axes(self, cloud):
        """用有面积支撑的主板面估计姿态，优先以深度面和侧板定轴。"""
        normals = {}
        for _ in range(10):
            if len(cloud.points) < 60:
                break
            plane, indices = cloud.segment_plane(self.cell * 0.8, 3, 350)
            if len(indices) < 60:
                break
            normal = np.asarray(plane[:3])
            axis = int(np.argmax(np.abs(normal)))
            points = np.asarray(cloud.points)[indices]
            span = np.diff(np.percentile(points, [5, 95], axis=0), axis=0)[0]
            if abs(normal[axis]) > 0.9 and np.min(np.delete(span, axis)) > 12 * self.cell:
                normals.setdefault(axis, normal * np.sign(normal[axis]))
            if len(normals) == 3:
                break
            cloud = cloud.select_by_index(indices, invert=True)

        identity = np.eye(3)
        lateral = normals.get(2, identity[:, 2])
        if 0 in normals:
            depth = normals[0]
            lateral = lateral - np.dot(lateral, depth) * depth
            lateral /= np.linalg.norm(lateral)
            vertical = np.cross(lateral, depth)
        else:
            vertical = normals.get(1, identity[:, 1])
            lateral = lateral - np.dot(lateral, vertical) * vertical
            lateral /= np.linalg.norm(lateral)
            depth = np.cross(vertical, lateral)
        return np.column_stack((depth, vertical, lateral))

    def _vertical_bounds(self, points):
        """顶/底板附近的点在柜宽方向有广泛覆盖，挂具只占局部。"""
        x, y, z = np.floor(points / self.cell).astype(int).T
        voxels = np.unique(np.column_stack((y, z, x)), axis=0)
        yz, x_counts = np.unique(voxels[:, :2], axis=0, return_counts=True)
        anchor_y, z_counts = np.unique(yz[x_counts >= 2, 0], return_counts=True)
        width_bins = len(np.unique(z))
        broad = anchor_y[z_counts >= max(3, 0.45 * width_bins)]
        if not len(broad):
            return None
        bottom = np.median(points[y == broad[0], 1])
        top = np.median(points[y == broad[-1], 1])
        if top - bottom < 3 * self.cell:
            return None
        return bottom, top

    def _jigs(self, points, top):
        clearance = max(float(self.config["jig_threshold"]), 2 * self.cell)
        above = points[points[:, 1] > top + clearance]
        if len(above) < 5:
            return []
        labels = np.asarray(self._cloud(above).cluster_dbscan(3.5 * self.cell, 5))
        jigs = []
        for label in np.unique(labels[labels >= 0]):
            cluster = above[labels == label]
            core = np.percentile(cluster, [1, 99], axis=0)
            size = core[1] - core[0]
            # 横向底座可以比挂具高度更宽，按离顶距离、竖向跨度和 X 向厚度判定。
            if size[1] < max(2 * clearance, size[0]) or core[0, 1] > top + 2 * clearance:
                continue
            bounds = np.array([cluster.min(axis=0), cluster.max(axis=0)])
            bounds[0, 1] = top
            # 挂具只扫到一个面时仍可显示其位置。
            bounds[1, [0, 2]] = np.maximum(bounds[1, [0, 2]], bounds[0, [0, 2]] + self.cell)
            jigs.append(bounds)
        return sorted(jigs, key=lambda bounds: bounds[0, 2])

    def _openings(self, body, outer):
        origin = outer[0, 1:]
        shape = np.ceil((outer[1, 1:] - origin) / self.cell).astype(int)
        indices = np.floor((body[:, 1:] - origin) / self.cell).astype(int)
        # 机械坐标沿 X 从小到大进枪，只有这一侧的开口能作为入口。
        front = outer[0, 0]
        depth = body[:, 0] - front
        front_points = indices[(depth >= -self.cell) & (depth <= 4 * self.cell)]
        in_grid = np.all((front_points >= 0) & (front_points < shape), axis=1)
        mask = np.zeros(shape, dtype=bool)
        mask[tuple(front_points[in_grid].T)] = True
        if not np.any(mask):
            return []

        mask |= ndimage.binary_closing(mask, structure=np.ones((3, 3), dtype=bool))
        mask[[0, -1], :] = True
        mask[:, [0, -1]] = True
        labels = np.empty(mask.shape, dtype=np.int32)
        ndimage.label(~mask, output=labels)
        openings = []
        for label, region in enumerate(ndimage.find_objects(labels), start=1):
            if region is None:
                continue
            count = np.count_nonzero(labels[region] == label)
            low = np.array([item.start for item in region])
            high = np.array([item.stop for item in region])
            size = (high - low) * self.cell
            if (size[0] < self.config["inside_partition_min_y_range"]
                    or size[1] < self.config["z_partition_threshold"]
                    or count < 0.7 * np.prod(high - low)):
                continue
            lo, hi = origin + np.array([low, high]) * self.cell
            back = self._back_depth(body, depth, lo, hi)
            if back is None:
                back = self._open_end_depth(body[:, 1:], depth, lo, hi, outer[1, 0] - front)
            if back is not None:
                openings.append(np.array([[front, *lo], [front + back, *hi]]))
        return openings

    def _open_end_depth(self, yz, depth, lo, hi, cabinet_depth):
        """整面背板缺失时，用从柜口延伸到尾端的板边限定镂空深度。"""
        band = 3 * self.cell
        in_opening = np.all((yz >= lo - band) & (yz <= hi + band), axis=1)
        valid = in_opening & (depth >= 0) & (depth <= cabinet_depth)
        ends = []
        for axis in (0, 1):
            for side in (lo, hi):
                near_edge = np.abs(yz[:, axis] - side[axis]) <= band
                edge_depths = depth[valid & near_edge]
                bins = np.unique(np.floor(edge_depths / band))
                if (len(bins) >= 0.5 * np.ceil(cabinet_depth / band)
                        and edge_depths.min() <= 0.25 * cabinet_depth
                        and edge_depths.max() >= 0.75 * cabinet_depth):
                    ends.append(float(np.percentile(edge_depths, 98)))
        return min(ends) if ends else None

    def _back_depth(self, points, depth, lo, hi):
        """以网格覆盖率寻找面，防止点密度极高的一条扫描带主导结果。"""
        span = hi - lo
        margin = np.minimum(2 * self.cell, 0.15 * span)
        lo, hi = lo + margin, hi - margin
        mask = np.all((points[:, 1:] >= lo) & (points[:, 1:] < hi), axis=1)
        step = 3 * self.cell
        shape = np.ceil((hi - lo) / step).astype(int)
        candidates = mask & (depth >= 5 * self.cell)
        if not np.any(candidates):
            return None
        tiles = np.floor((points[candidates, 1:] - lo) / step).astype(int)
        distances = depth[candidates]
        bands = np.floor(distances / self.cell).astype(int)
        for band in np.unique(bands):
            match = (bands >= band) & (bands < band + 4)
            supported = np.unique(tiles[match], axis=0)
            if len(supported) < 0.55 * np.prod(shape):
                continue
            if any(len(np.unique(supported[:, axis])) < 0.65 * shape[axis] for axis in (0, 1)):
                continue
            return float(np.percentile(distances[match], 10))
        return None

    @staticmethod
    def _safe_bounds(bounds, origin, rotation):
        """取各面的内侧极限，并确保机械轴正框的角点全部位于拟合框内。"""
        corners = (np.array(list(product(*bounds.T))) @ rotation.T + origin).reshape(2, 2, 2, 3)
        lo = np.array([np.take(corners[..., axis], 0, axis=axis).max() for axis in range(3)])
        hi = np.array([np.take(corners[..., axis], 1, axis=axis).min() for axis in range(3)])
        if np.all(hi > lo):
            center = (lo + hi) / 2
            half_size = (hi - lo) / 2
            local_half_size = (bounds[1] - bounds[0]) / 2
            # 三轴同时倾斜时，以精确的角点投影约束做二次收缩。
            scale = min(1.0, np.min(local_half_size / (np.abs(rotation).T @ half_size)))
            lo, hi = center - scale * half_size, center + scale * half_size

        low = np.ceil(lo - 1e-9).astype(int)
        high = np.floor(hi + 1e-9).astype(int)
        if np.any(high <= low):
            return None
        return low, high

    def _shrink_inside_bounds(self, points, lo, hi):
        """在机械 X 深度内投影占用点，从候选内框截面中剔除内沿和凸起。"""
        span = hi[1:] - lo[1:]
        shape = np.ceil(span / self.cell).astype(int)
        grid_origin = lo[1:] - self.cell
        grid_end = grid_origin + (shape + 2) * self.cell
        in_depth = (points[:, 0] >= lo[0]) & (points[:, 0] < hi[0])
        in_grid = np.all((points[:, 1:] >= grid_origin) & (points[:, 1:] < grid_end), axis=1)
        footprint = points[in_depth & in_grid]
        if not len(footprint):
            return lo, hi

        first_hit = np.full(shape + 2, np.inf)
        indices = np.floor((footprint[:, 1:] - grid_origin) / self.cell).astype(int)
        np.minimum.at(first_hit, tuple(indices.T), footprint[:, 0])
        first_hit = ndimage.minimum_filter(first_hit, size=3)[1:-1, 1:-1]
        min_size = (self.config["inside_partition_min_y_range"], self.config["z_partition_threshold"])
        # 对后部障碍同时比较收缩截面和缩短深度，保持每个柜口只对应一个内框。
        stops = lo[0] + self.cell * (np.floor((first_hit[np.isfinite(first_hit)] - lo[0]) / self.cell) - 1)
        stops = np.unique(np.r_[hi[0], stops[stops >= lo[0] + 5 * self.cell]])
        best_volume = 0
        best = None
        for stop in stops[::-1]:
            x_max = int(np.floor(stop))
            depth = x_max - lo[0]
            if depth * np.prod(span) <= best_volume:
                break
            rectangle = self._largest_clear_rectangle(first_hit >= x_max, span, min_size)
            if rectangle is None:
                continue
            start, end = rectangle
            lo_yz = np.ceil(lo[1:] + start * self.cell).astype(int)
            hi_yz = np.minimum(hi[1:], np.floor(lo[1:] + end * self.cell).astype(int))
            volume = depth * np.prod(hi_yz - lo_yz)
            if volume > best_volume:
                best_volume = volume
                best = np.r_[lo[0], lo_yz], np.r_[x_max, hi_yz]
        return best

    def _largest_clear_rectangle(self, clear, span, min_size):
        """逐行累计空格高度，用单调栈枚举能完全避开占用格的矩形。"""
        heights = [0] * clear.shape[1]
        best_area = 0
        best = None
        for row_index, row in enumerate(clear):
            stack = []
            bottom = row_index + 1
            for col in range(len(row) + 1):
                if col == len(row):
                    height = 0
                else:
                    height = heights[col] + 1 if row[col] else 0
                    heights[col] = height
                start = col
                while stack and stack[-1][1] > height:
                    start, previous_height = stack.pop()
                    top = bottom - previous_height
                    height_mm = min(span[0], bottom * self.cell) - top * self.cell
                    width_mm = min(span[1], col * self.cell) - start * self.cell
                    area = height_mm * width_mm
                    if height_mm >= min_size[0] and width_mm >= min_size[1] and area > best_area:
                        best_area = area
                        best = np.array([top, start]), np.array([bottom, col])
                if height and (not stack or stack[-1][1] < height):
                    stack.append((start, height))
        return best

    def _as_block(self, points, lidar_status, data_dir, origin, rotation, outer, openings, jigs, *, scanned_body):
        def occupied_bounds(bounds):
            corners = np.array(list(product(*bounds.T))) @ rotation.T + origin
            return np.floor(corners.min(axis=0)).astype(int), np.ceil(corners.max(axis=0)).astype(int)

        # 回放和避让共用完整的柜体占用包络。
        lo, hi = occupied_bounds(outer)
        if len(scanned_body):
            lo = np.minimum(lo, np.floor(scanned_body.min(axis=0)).astype(int))
            hi = np.maximum(hi, np.ceil(scanned_body.max(axis=0)).astype(int))
        outside_x_min, outside_x_max, outside_y_max = int(lo[0]), int(hi[0]), int(hi[1])
        outside = OutsideData(outside_x_min, outside_x_max, int(lo[1]), outside_y_max, int(lo[2]), int(hi[2]))
        jig_intervals = sorted(map(occupied_bounds, jigs), key=lambda bounds: bounds[0][2])
        merged_jigs = []
        for lo, hi in jig_intervals:
            if merged_jigs and lo[2] <= merged_jigs[-1][1][2] + self.cell:
                last_lo, last_hi = merged_jigs[-1]
                merged_jigs[-1] = (np.minimum(last_lo, lo), np.maximum(last_hi, hi))
            else:
                merged_jigs.append((lo, hi))

        jig_data = []
        for lo, hi in merged_jigs:
            lo[0] = max(lo[0], outside_x_min)
            hi[0] = min(hi[0], outside_x_max)
            lo[1] = outside_y_max
            if np.any(hi <= lo):
                continue
            jig_data.append(JigData(
                jig_id=len(jig_data),
                jig_x_min=int(lo[0]), jig_x_max=int(hi[0]),
                jig_y_min=int(lo[1]), jig_y_max=int(hi[1]),
                jig_z_min=int(lo[2]), jig_z_max=int(hi[2]),
            ))
            if len(jig_data) >= max(1, int(self.config.get("max_jig_count", 5))):
                break

        columns = []
        for opening in sorted(openings, key=lambda bounds: (bounds[0, 2], -bounds[1, 1])):
            safe_bounds = self._safe_bounds(opening, origin, rotation)
            if safe_bounds is None:
                continue
            lo, hi = safe_bounds
            lo[0] = outside_x_min
            if hi[0] <= lo[0]:
                continue
            clear_bounds = self._shrink_inside_bounds(points, lo, hi)
            if clear_bounds is None:
                continue
            lo, hi = clear_bounds
            for column_bounds, subboxes in columns:
                overlap = min(opening[1, 2], column_bounds[1]) - max(opening[0, 2], column_bounds[0])
                if overlap > 0.5 * min(opening[1, 2] - opening[0, 2], column_bounds[1] - column_bounds[0]):
                    break
            else:
                subboxes = []
                columns.append((opening[:, 2], subboxes))
            subboxes.append(SubInsideData(None, int(lo[0]), int(hi[0]), int(lo[1]), int(hi[1]), int(lo[2]), int(hi[2])))
        inside_data = []
        for index, (_, subboxes) in enumerate(columns[:10]):
            subboxes.sort(key=lambda box: box.subinside_y_max, reverse=True)
            subboxes = subboxes[:20]
            for sub_id, subbox in enumerate(subboxes):
                subbox.subinside_id = sub_id
            inside_data.append(InsideData(index, subboxes))
        return BlockData(
            lidar_status=int(lidar_status),
            fifo_frame_pos=int(round(np.ptp(points[:, 2]))),
            data_dir=data_dir,
            jig_data=jig_data or None,
            outside_data=[outside],
            inside_data=inside_data or None,
        )
