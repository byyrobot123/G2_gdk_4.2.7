#!/usr/bin/env python3
"""G2 传感器封装：IMU、激光雷达（Lidar）与超声波雷达（UltrasonicRadar）（Agibot GDK 4.2.7）。

说明：
- 原 2.x 目录中缺少 IMU、Lidar、UltrasonicRadar 的封装；本文件将三类传感器统一整理，
  均接入进程级 `GDKHandle`，可与 `G2Robot`/`G2Camera`/`G2TF`/`G2Slam` 同进程共存。
"""

from __future__ import annotations

from typing import Any, Dict, List, Optional, Tuple

import agibot_gdk
import numpy as np

try:
    from .gdk_session import GDKHandle
except ImportError:
    from gdk_session import GDKHandle


class G2Imu:
    """Agibot GDK 4.2.7 IMU 二次封装类。"""

    IMU_MAP: Dict[str, agibot_gdk.ImuType] = {
        "front": agibot_gdk.ImuType.kImuFront,
        "back": agibot_gdk.ImuType.kImuBack,
        "chassis": agibot_gdk.ImuType.kImuChassis,
        "head_rgbd": agibot_gdk.ImuType.kImuHeadRgbd,
    }

    def __init__(self, manage_gdk: bool = True) -> None:
        self._gdk_handle: Optional[GDKHandle] = None
        self._imu: Optional[agibot_gdk.Imu] = None
        self._is_closed = False
        try:
            self._gdk_handle = GDKHandle(manage_gdk=manage_gdk)
            self._imu = agibot_gdk.Imu()
        except Exception:
            self.close()
            raise

    def _check_alive(self) -> None:
        if self._is_closed or self._imu is None:
            raise RuntimeError("G2Imu 实例已关闭")

    def _resolve_type(self, imu_name: str) -> agibot_gdk.ImuType:
        if imu_name not in self.IMU_MAP:
            raise ValueError(f"不支持的 imu_name='{imu_name}'，可选: {list(self.IMU_MAP.keys())}")
        return self.IMU_MAP[imu_name]

    @staticmethod
    def _to_dict(data) -> Optional[Dict[str, Any]]:
        if data is None:
            return None
        return {
            "timestamp_ns": int(data.timestamp_ns),
            "angular_velocity": [
                float(data.angular_velocity.x),
                float(data.angular_velocity.y),
                float(data.angular_velocity.z),
            ],
            "linear_acceleration": [
                float(data.linear_acceleration.x),
                float(data.linear_acceleration.y),
                float(data.linear_acceleration.z),
            ],
        }

    def get_latest(self, imu_name: str = "chassis", timeout_ms: float = 1000.0) -> Optional[Dict[str, Any]]:
        """获取指定 IMU 最新数据（角速度 rad/s，线加速度原始值）。"""
        self._check_alive()
        try:
            data = self._imu.get_latest_imu(self._resolve_type(imu_name), float(timeout_ms))
        except RuntimeError:
            data = None
        return self._to_dict(data)

    def get_nearest(
        self, imu_name: str, timestamp_ns: int, timeout_ms: float = 1000.0
    ) -> Optional[Dict[str, Any]]:
        """获取最接近指定纳秒时间戳的 IMU 数据。"""
        self._check_alive()
        try:
            data = self._imu.get_nearest_imu(
                self._resolve_type(imu_name), int(timestamp_ns), float(timeout_ms)
            )
        except RuntimeError:
            data = None
        return self._to_dict(data)

    def get_fps(self, imu_name: str = "chassis") -> float:
        self._check_alive()
        return float(self._imu.get_imu_fps(self._resolve_type(imu_name)))

    def close(self) -> None:
        if self._is_closed:
            return
        self._is_closed = True
        try:
            if self._imu is not None:
                self._imu.close_imu()
        except Exception:
            pass
        self._imu = None
        if self._gdk_handle is not None:
            self._gdk_handle.release()
            self._gdk_handle = None

    def release(self) -> None:
        self.close()

    def __enter__(self) -> "G2Imu":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close()

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:
            pass


class G2Lidar:
    """Agibot GDK 4.2.7 激光雷达二次封装类（支持直接解析为 Nx3 / Nx4 NumPy 点云）。"""

    LIDAR_MAP: Dict[str, agibot_gdk.LidarType] = {
        "front": agibot_gdk.LidarType.kLidarFront,
        "back": agibot_gdk.LidarType.kLidarBack,
        "pacecat_back": agibot_gdk.LidarType.kLidarPacecatBack,
        "seyond_head": agibot_gdk.LidarType.kLidarSeyondHead,
    }

    def __init__(self, manage_gdk: bool = True) -> None:
        self._gdk_handle: Optional[GDKHandle] = None
        self._lidar: Optional[agibot_gdk.Lidar] = None
        self._is_closed = False
        try:
            self._gdk_handle = GDKHandle(manage_gdk=manage_gdk)
            self._lidar = agibot_gdk.Lidar()
        except Exception:
            self.close()
            raise

    def _check_alive(self) -> None:
        if self._is_closed or self._lidar is None:
            raise RuntimeError("G2Lidar 实例已关闭")

    def _resolve_type(self, lidar_name: str) -> agibot_gdk.LidarType:
        if lidar_name not in self.LIDAR_MAP:
            raise ValueError(f"不支持的 lidar_name='{lidar_name}'，可选: {list(self.LIDAR_MAP.keys())}")
        return self.LIDAR_MAP[lidar_name]

    @staticmethod
    def parse_pointcloud(pc, include_intensity: bool = True) -> Optional[np.ndarray]:
        """将 GDK `PointCloud` 解码为 `float32` NumPy 数组 `(N, 3)` 或 `(N, 4)`。"""
        if pc is None or pc.point_step <= 0:
            return None
        raw = pc.data.astype(np.uint8) if isinstance(pc.data, np.ndarray) else np.frombuffer(pc.data, dtype=np.uint8)
        num_pts = raw.size // pc.point_step
        if num_pts == 0:
            return np.empty((0, 4 if include_intensity else 3), dtype=np.float32)
        buf = raw[: num_pts * pc.point_step].reshape((num_pts, pc.point_step))

        field_map = {f.name: f.offset for f in pc.fields}
        if not all(k in field_map for k in ("x", "y", "z")):
            return None
        cols = [
            np.ascontiguousarray(buf[:, field_map[k] : field_map[k] + 4]).view(np.float32).ravel()
            for k in ("x", "y", "z")
        ]
        if include_intensity and "intensity" in field_map:
            off = field_map["intensity"]
            cols.append(np.ascontiguousarray(buf[:, off : off + 4]).view(np.float32).ravel())
        return np.column_stack(cols)

    def get_latest_points(
        self,
        lidar_name: str = "front",
        timeout_ms: float = 1000.0,
        include_intensity: bool = True,
        return_timestamp: bool = False,
    ):
        """获取最新点云并解析为 NumPy 数组 `(N, 3)` 或 `(N, 4)`。"""
        self._check_alive()
        try:
            pc = self._lidar.get_latest_pointcloud(self._resolve_type(lidar_name), float(timeout_ms))
        except RuntimeError:
            pc = None
        if pc is None:
            return (None, 0) if return_timestamp else None
        pts = self.parse_pointcloud(pc, include_intensity=include_intensity)
        return (pts, int(pc.timestamp_ns)) if return_timestamp else pts

    def get_fps(self, lidar_name: str = "front") -> float:
        self._check_alive()
        return float(self._lidar.get_lidar_fps(self._resolve_type(lidar_name)))

    def close(self) -> None:
        if self._is_closed:
            return
        self._is_closed = True
        try:
            if self._lidar is not None:
                self._lidar.close_lidar()
        except Exception:
            pass
        self._lidar = None
        if self._gdk_handle is not None:
            self._gdk_handle.release()
            self._gdk_handle = None

    def release(self) -> None:
        self.close()

    def __enter__(self) -> "G2Lidar":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close()

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:
            pass


class G2Ultrasonic:
    """Agibot GDK 4.2.7 超声波雷达二次封装类。"""

    def __init__(self, manage_gdk: bool = True) -> None:
        self._gdk_handle: Optional[GDKHandle] = None
        self._radar: Optional[agibot_gdk.UltrasonicRadar] = None
        self._is_closed = False
        try:
            self._gdk_handle = GDKHandle(manage_gdk=manage_gdk)
            self._radar = agibot_gdk.UltrasonicRadar()
        except Exception:
            self.close()
            raise

    def _check_alive(self) -> None:
        if self._is_closed or self._radar is None:
            raise RuntimeError("G2Ultrasonic 实例已关闭")

    def get_latest(self) -> Dict[str, Any]:
        """获取最新超声波雷达测距数据字典（含 `timestamp_ns` 与各探头 `distance_mm`/`fault_state`）。"""
        self._check_alive()
        return dict(self._radar.get_latest_ultrasonic_radar())

    def get_nearest(self, timestamp_ns: int) -> Dict[str, Any]:
        """获取最接近指定时间戳的超声波雷达数据。"""
        self._check_alive()
        return dict(self._radar.get_nearest_ultrasonic_radar(int(timestamp_ns)))

    def get_fps(self) -> float:
        self._check_alive()
        return float(self._radar.get_ultrasonic_radar_fps())

    def close(self) -> None:
        if self._is_closed:
            return
        self._is_closed = True
        try:
            if self._radar is not None:
                self._radar.close_ultrasonic_radar()
        except Exception:
            pass
        self._radar = None
        if self._gdk_handle is not None:
            self._gdk_handle.release()
            self._gdk_handle = None

    def release(self) -> None:
        self.close()

    def __enter__(self) -> "G2Ultrasonic":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close()

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:
            pass


if __name__ == "__main__":
    with G2Imu() as imu, G2Lidar() as lidar, G2Ultrasonic() as uss:
        print("底盘 IMU:", imu.get_latest("chassis", timeout_ms=500.0))
        pts, ts = lidar.get_latest_points("front", timeout_ms=500.0, return_timestamp=True)
        print("前激光雷达点云:", None if pts is None else f"shape={pts.shape}, ts={ts}")
        try:
            u = uss.get_latest()
            print("超声波探头数:", len(u.get("ultrasonic_radar_datas", [])))
        except Exception as e:
            print("超声波暂不可用:", e)
