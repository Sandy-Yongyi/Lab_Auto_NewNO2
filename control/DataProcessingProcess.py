import os
import sys
import queue
import numpy as np
import multiprocessing
from model.utils.LoggerUtil import logger
from model.utils.TomlLoader import TomlLoader
from model.utils.LoggerUtil import check_and_rotate_log
from model.utils.ProcessHeartbeat import ProcessHeartbeat
from model.utils.LidarDirectionUtil import SIDE_DIRECTIONS
from acquisition_sdk import BlockData, DataFindBlocks, DataPartitionWholeCloud
from model.preprogram.CabinetTypeRecognizer import CabinetTypeRecognizer
from model.utils.WorkpieceOriginUtil import get_origin_side, transform_points_for_origin


class DataProcessingProcess(multiprocessing.Process):
    def __init__(self, raw_data_queue, machine_data_queue, viz_queue=None, config_dir=None, heartbeat=None, heartbeat_interval_s: float = 1.0, *, cabinet_config=None):
        super().__init__()
        self.raw_data_queue = raw_data_queue
        self.machine_data_queue = machine_data_queue
        self.viz_queue = viz_queue
        self.config_dir = config_dir or (os.getcwd() + "\\model\\tomls")
        self._heartbeat = ProcessHeartbeat(heartbeat, heartbeat_interval_s)
        self.process_config = TomlLoader.load(os.path.join(self.config_dir, "ProcessConfig.toml"))
        self.read_data_config = TomlLoader.load(os.path.join(self.config_dir, "ReadDataConfig.toml"))
        self.cabinet_recognizer = None
        if cabinet_config is not None:
            origin = self.read_data_config.get("translate_data_origin")
            if type(origin) is not int or origin != 1:
                raise ValueError("预编程要求 ReadDataConfig.toml 中的 translate_data_origin = 1（统一原点）")
            partition = self.process_config.get("find_boundary_type")
            if type(partition) is not int or partition != 2:
                raise ValueError("预编程要求 ProcessConfig.toml 中的 find_boundary_type = 2（自动分区）")
            self.cabinet_recognizer = CabinetTypeRecognizer(cabinet_config)
        self.draw_type = int(self.read_data_config.get("draw_type", 1))
        self.shutdown_flag = False
        # 标准输出重定向
        self.stdout = sys.stdout
        self.stderr = sys.stderr

    def run(self):
        self._heartbeat.touch(force=True)
        if hasattr(self, 'stdout'):
            sys.stdout = self.stdout
        if hasattr(self, 'stderr'):
            sys.stderr = self.stderr
        if self.process_config["find_boundary_type"] == 3:
            self._partition_points = DataPartitionWholeCloud(self.process_config).process
        else:
            legacy_processor = DataFindBlocks(process_config=self.process_config)
            legacy_processor.process_config = self.process_config
            legacy_processor.find_y_plane = self.process_config["find_y_plane"]
            legacy_processor.max_jig_count = self.process_config.get("max_jig_count", 5)
            self._partition_points = legacy_processor.start_process

        while not self.shutdown_flag:
            try:
                self._heartbeat.touch()
                # 获取原始数据
                if not self.raw_data_queue.empty():
                    raw_data = self.raw_data_queue.get()
                    logger.info("DataProcessingProcess receive Raw data")
                    self._process_data(raw_data)
                    check_and_rotate_log()
                else:
                    self._heartbeat.sleep(0.05)

            except queue.Full as e:
                logger.error(str(e))
                self.machine_data_queue.cancel_join_thread()
                return
            except Exception as e:
                logger.error(f"Data processing error: {str(e)}")
                self._heartbeat.sleep(0.1)

    def _process_data(self, raw_data):
        """
        machine_data_queue数据格式：
        [方向1 stop_pulse, 方向1 xyz_data, 方向2 stop_pulse, 方向2 xyz_data, ...]
        """
        if self.cabinet_recognizer is not None:
            self.machine_data_queue.put(self._preprogram_packet(raw_data, self.cabinet_recognizer))
            return
        result = {}
        lidar_status = int(raw_data.get("lidar_status", 0))
        result["lidar_status"] = lidar_status
        if "lidar_occlusion_counts" in raw_data:
            result["lidar_occlusion_counts"] = raw_data["lidar_occlusion_counts"]
        translate_data_origin = int(raw_data.get("translate_data_origin", 1 if "all_data" in raw_data else 2) or 2)

        if translate_data_origin == 1:
            all_data = raw_data.get("all_data")
            if self._has_valid_points(all_data):
                origin_data_dir = 2 if get_origin_side(self.read_data_config) == "right" else 1
                block_data = self._build_block_data(all_data, lidar_status, data_dir=origin_data_dir, same_origin=True)
                if isinstance(block_data, BlockData):
                    self._push_visualization_data(all_data, block_data)
                    target_directions = [
                        direction for direction in SIDE_DIRECTIONS
                        if f"{direction}_stop_pulse" in raw_data
                    ]
                    if not target_directions:
                        target_directions = SIDE_DIRECTIONS

                    default_stop_pulse = raw_data.get("all_stop_pulse", 0)
                    for direction in target_directions:
                        result[direction] = {
                            "stop_pulse": raw_data.get(f"{direction}_stop_pulse", default_stop_pulse),
                            "data": block_data,
                        }

            self.machine_data_queue.put(result)
            logger.info(f"Processed same-origin data sent to PLC queue:{result}")
            return

        # 按方向处理
        for idx, direction in enumerate(SIDE_DIRECTIONS, start=1):
            stop_pulse = raw_data.get(f"{direction}_stop_pulse", 0)
            data = raw_data.get(f"{direction}_data")

            if self._has_valid_points(data):
                block_data = self._build_block_data(data, lidar_status, data_dir=idx, same_origin=False)
                if isinstance(block_data, BlockData):
                    self._push_visualization_data(data, block_data)
                    result[direction] = {"stop_pulse": stop_pulse, "data": block_data}
                    # time.sleep(30)  # TODO：调试模式下看数据

        # 发送处理结果
        self.machine_data_queue.put(result)
        logger.info(f"Processed data sent to PLC queue:{result}")

    def _preprogram_packet(self, raw_data: dict, recognizer: CabinetTypeRecognizer) -> dict:
        """识别整件后一次性分发到两侧，拒绝的工件仍要传递激光反馈和采集批次。"""
        if not isinstance(raw_data, dict):
            return {"preprogram_error": "预编程工件数据包格式无效"}
        feedback = ("lidar_status", "lidar_occlusion_counts", "plc_generation", "preprogram_epoch")
        result = {key: raw_data[key] for key in feedback if key in raw_data}
        try:
            if result and raw_data.keys() == result.keys():
                return result
            origin = raw_data.get("translate_data_origin", 1 if "all_data" in raw_data else None)
            if type(origin) is not int or origin != 1:
                raise ValueError("预编程仅接受统一原点的完整工件")
            points = np.asarray(raw_data.get("all_data"))
            if points.ndim != 2 or not points.shape[0] or points.shape[1] < 3 or not np.isfinite(points[:, :3]).all():
                raise ValueError("预编程缺少有效整件点云")
            pulses = {}
            for direction in SIDE_DIRECTIONS:
                pulse = raw_data.get(f"{direction}_stop_pulse")
                if pulse is None:
                    pulse = raw_data.get("all_stop_pulse")
                if isinstance(pulse, bool) or not isinstance(pulse, (int, np.integer)):
                    raise ValueError(f"预编程缺少有效的 {direction} 停止脉冲")
                pulses[direction] = int(pulse)
            origin_data_dir = 2 if get_origin_side(self.read_data_config) == "right" else 1
            block = self._build_block_data(points, int(result.get("lidar_status", 0)), data_dir=origin_data_dir, same_origin=True)
            if block is None:
                raise ValueError("预编程工件自动分区失败")
            if isinstance(block.fifo_frame_pos, bool) or not isinstance(block.fifo_frame_pos, (int, np.integer)) or block.fifo_frame_pos < 0:
                raise ValueError("预编程工件缺少有效的输送位置")
            self._push_visualization_data(points, block)
            number, status = recognizer.recognize(block)
            if status == "ambiguous":
                raise ValueError("预编程工件匹配到多个柜型")
            if status not in ("matched", "unmatched"):
                raise ValueError("预编程工件外框或内部分区无效")
            logger.info("Preprogram workpiece: program_number=%s, match_status=%s, stop_pulses=%s", number, status, pulses)
            for direction, pulse in pulses.items():
                result[direction] = {"stop_pulse": pulse, "data": block, "program_number": number, "match_status": status}
        except ValueError as exc:
            result["preprogram_error"] = str(exc)
            logger.warning("Preprogram workpiece rejected: %s", exc)
        except Exception:
            result["preprogram_error"] = "预编程工件分区或识别异常"
            logger.exception("Preprogram workpiece processing failed")
        return result

    @staticmethod
    def _has_valid_points(data):
        if data is None:
            return False
        if isinstance(data, np.ndarray):
            return data.size > 0
        return len(data) > 0

    def _build_block_data(self, data, lidar_status, data_dir, same_origin=False):
        data_array = np.array(data)
        process_points = data_array[:, :3]
        if same_origin:
            process_points = transform_points_for_origin(process_points, self.read_data_config)

        self._heartbeat.touch(force=True)
        try:
            processed = self._partition_points(process_points, lidar_status, data_dir=1)
        except Exception:
            logger.exception("Workpiece partition failed for data_dir=%s", data_dir)
            return None
        finally:
            self._heartbeat.touch(force=True)
        print(f"data_dir: {data_dir}, processed:{processed}")
        if isinstance(processed, BlockData):
            return processed
        return None

    def _push_visualization_data(self, points, block_data):
        if self.draw_type != 2 or self.viz_queue is None or not isinstance(block_data, BlockData):
            return

        points_array = np.asarray(points, dtype=float)
        if points_array.ndim == 1:
            points_array = points_array.reshape(1, -1)
        if points_array.shape[1] < 3:
            return

        display_points = points_array[:, :3]
        if int(self.read_data_config.get("translate_data_origin", 1) or 1) == 1:
            display_points = transform_points_for_origin(
                display_points,
                self.read_data_config,
            )

        viz_data = {
            "points": display_points,
            "boxes": block_data,
        }

        try:
            self.viz_queue.put(viz_data, block=False)
            logger.info("Processed block visualization data sent to queue")
        except Exception as e:
            logger.warning(f"Failed to send processed visualization data: {str(e)}")
