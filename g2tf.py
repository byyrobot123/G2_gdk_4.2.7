#!/usr/bin/env python3
"""G2 TF 坐标变换接口二次封装（适配 Agibot GDK 4.2.7）。

升级亮点（对比 GDK 2.x）：
1. 接入进程级 `GDKHandle`，支持与 `G2Robot` / `G2Camera` 等同进程共存，支持 `with` 上下文管理。
2. 补全 GDK 4.2.7 新增外参枚举：`head_depth_to_head_color_high`、`scanner_to_base_link`（共 19 项）。
3. `_tf_combine` 改用纯 NumPy 四元数运算（不再强依赖 `scipy`），并新增 `tf_to_matrix()`、`transform_point()`、`invert_tf()` 常用几何工具。
"""

from __future__ import annotations

import time
from typing import Dict, List, Optional, Tuple, Union

import agibot_gdk
import numpy as np

try:
    from .gdk_session import GDKHandle
except ImportError:
    from gdk_session import GDKHandle


class G2TF:
    """Agibot GDK 4.2.7 坐标系变换二次封装类。"""

    # GDK 4.2.7 全部 19 项传感器静态外参名称映射
    SENSOR_EXTRINSIC_MAP: Dict[str, agibot_gdk.SensorExtrinsicType] = {
        "head_rgbd_to_head_link3": agibot_gdk.SensorExtrinsicType.kHeadRGBDToHeadLink3,
        "head_depth_to_head_color": agibot_gdk.SensorExtrinsicType.kHeadDepthToHeadColor,
        "head_depth_to_head_color_high": agibot_gdk.SensorExtrinsicType.kHeadDepthToHeadColorHigh,
        "head_left_stereo_to_head_link3": agibot_gdk.SensorExtrinsicType.kHeadLeftStereoToHeadLink3,
        "head_right_stereo_to_head_link3": agibot_gdk.SensorExtrinsicType.kHeadRightStereoToHeadLink3,
        "head_left_stereo_to_head_right_stereo": agibot_gdk.SensorExtrinsicType.kHeadLeftStereoToHeadRightStereo,
        "head_left_fisheye_to_head_link3": agibot_gdk.SensorExtrinsicType.kHeadLeftFisheyeToHeadLink3,
        "head_right_fisheye_to_head_link3": agibot_gdk.SensorExtrinsicType.kHeadRightFisheyeToHeadLink3,
        "head_back_fisheye_to_head_link3": agibot_gdk.SensorExtrinsicType.kHeadBackFisheyeToHeadLink3,
        "left_hand_rgbd_to_arm_l_end_link": agibot_gdk.SensorExtrinsicType.kLeftHandRGBDToArmLEndLink,
        "left_hand_depth_to_left_hand_color": agibot_gdk.SensorExtrinsicType.kLeftHandDepthToLeftHandColor,
        "right_hand_rgbd_to_arm_r_end_link": agibot_gdk.SensorExtrinsicType.kRightHandRGBDToArmREndLink,
        "right_hand_depth_to_right_hand_color": agibot_gdk.SensorExtrinsicType.kRightHandDepthToRightHandColor,
        "chassis_imu_to_base_link": agibot_gdk.SensorExtrinsicType.kChassisImuToBaseLink,
        "chassis_front_lidar_to_base_link": agibot_gdk.SensorExtrinsicType.kChassisFrontLidarToBaseLink,
        "chassis_back_lidar_to_base_link": agibot_gdk.SensorExtrinsicType.kChassisBackLidarToBaseLink,
        "chassis_back_lidar_to_chassis_front_lidar": agibot_gdk.SensorExtrinsicType.kChassisBackLidarToChassisFrontLidar,
        "chassis_mid360_imu_to_chassis_mid360_lidar": agibot_gdk.SensorExtrinsicType.kChassisMid360ImuToChassisMid360Lidar,
        "scanner_to_base_link": agibot_gdk.SensorExtrinsicType.kScannerToBaseLink,
    }

    def __init__(self, init_wait_sec: float = 2.0, manage_gdk: bool = True) -> None:
        """初始化 G2TF。

        参数:
            init_wait_sec: 等待 TF 树数据到达的秒数，默认 2.0s。
            manage_gdk: 是否交由进程级 `GDKHandle` 管理初始化。
        """
        self._gdk_handle: Optional[GDKHandle] = None
        self._tf: Optional[agibot_gdk.TF] = None
        self._is_closed = False

        try:
            self._gdk_handle = GDKHandle(manage_gdk=manage_gdk)
            self._tf = agibot_gdk.TF()
            if init_wait_sec > 0:
                time.sleep(init_wait_sec)
        except Exception:
            self.close()
            raise

    @classmethod
    def list_sensor_extrinsics(cls) -> List[str]:
        """返回支持的全部传感器外参名称列表。"""
        return list(cls.SENSOR_EXTRINSIC_MAP.keys())

    def _check_alive(self) -> None:
        if self._is_closed or self._tf is None:
            raise RuntimeError("G2TF 实例已关闭，请重新创建实例")

    @staticmethod
    def _transform_to_dict(tf_obj) -> Optional[dict]:
        """将 GDK `Transform` 转为统一字典 `{"translation": [x,y,z], "rotation": [qx,qy,qz,qw]}`。"""
        if tf_obj is None:
            return None
        return {
            "translation": [
                float(tf_obj.translation.x),
                float(tf_obj.translation.y),
                float(tf_obj.translation.z),
            ],
            "rotation": [
                float(tf_obj.rotation.x),
                float(tf_obj.rotation.y),
                float(tf_obj.rotation.z),
                float(tf_obj.rotation.w),
            ],
        }

    # ===================== 1. 静态外参 & 动态 TF 查询 =====================

    def get_sensor_extrinsic(self, extrinsic_name: str) -> Optional[dict]:
        """获取传感器标定静态外参（`translation` + `rotation` 字典）。"""
        self._check_alive()
        if extrinsic_name not in self.SENSOR_EXTRINSIC_MAP:
            raise ValueError(
                f"不支持的外参名称: '{extrinsic_name}'，可选: {list(self.SENSOR_EXTRINSIC_MAP.keys())}"
            )
        tf_data = self._tf.get_tf_from_sensor(self.SENSOR_EXTRINSIC_MAP[extrinsic_name])
        return self._transform_to_dict(tf_data)

    def get_all_frame_names(self) -> List[str]:
        """获取当前 TF 树中所有活跃坐标系名称。"""
        self._check_alive()
        return list(self._tf.get_all_frame_names())

    def can_transform(self, target_frame: str, source_frame: str) -> bool:
        """检查 `source_frame` 到 `target_frame` 是否存在有效变换路径。"""
        self._check_alive()
        return bool(self._tf.can_transform(target_frame, source_frame))

    def get_latest_timestamp(self, frame_id: str) -> int:
        """获取指定坐标系最新 TF 时间戳（纳秒）。"""
        self._check_alive()
        return int(self._tf.get_latest_timestamp(frame_id))

    def get_tf_from_base_link(self, child_frame_id: str) -> Optional[dict]:
        """获取指定子坐标系相对 `base_link` 的最新变换。"""
        self._check_alive()
        return self._transform_to_dict(self._tf.get_tf_from_base_link(child_frame_id))

    def get_all_tf_from_base_link(self) -> List[dict]:
        """批量获取所有活跃坐标系相对 `base_link` 的最新变换列表。"""
        self._check_alive()
        result: List[dict] = []
        for item in self._tf.get_all_tf_from_base_link():
            result.append(
                {
                    "timestamp_ns": int(item.timestamp_ns),
                    "parent_frame": item.parent_frame,
                    "child_frame": item.child_frame,
                    "translation": [
                        float(item.transform.translation.x),
                        float(item.transform.translation.y),
                        float(item.transform.translation.z),
                    ],
                    "rotation": [
                        float(item.transform.rotation.x),
                        float(item.transform.rotation.y),
                        float(item.transform.rotation.z),
                        float(item.transform.rotation.w),
                    ],
                }
            )
        return result

    def lookup_transform_latest(
        self,
        target_frame: str,
        source_frame: str,
        return_timestamp: bool = False,
    ) -> Union[Optional[dict], Tuple[Optional[dict], int]]:
        """查询任意两个坐标系之间的最新动态变换 `T_{target <- source}`。"""
        self._check_alive()
        try:
            tf_data, ts_ns = self._tf.lookup_transform_latest(
                target_frame, source_frame, return_timestamp=True
            )
        except Exception:
            return (None, 0) if return_timestamp else None
        tf_dict = self._transform_to_dict(tf_data)
        return (tf_dict, int(ts_ns)) if return_timestamp else tf_dict

    def lookup_transform(
        self,
        target_frame: str,
        source_frame: str,
        time_ns: int,
    ) -> Optional[dict]:
        """按指定纳秒时间戳插值查询两个坐标系之间的历史变换。"""
        self._check_alive()
        try:
            tf_data = self._tf.lookup_transform(target_frame, source_frame, int(time_ns))
        except Exception:
            return None
        return self._transform_to_dict(tf_data)

    def clear_cache(self) -> None:
        """清空底层 TF 缓存。"""
        self._check_alive()
        self._tf.clear()

    # ===================== 2. 常用复合变换与几何工具（纯 NumPy） =====================

    @staticmethod
    def _quat_to_rot(q: List[float]) -> np.ndarray:
        """四元数 `[qx, qy, qz, qw]` -> 3×3 旋转矩阵。"""
        x, y, z, w = [float(v) for v in q]
        n = np.sqrt(x * x + y * y + z * z + w * w)
        if n < 1e-12:
            return np.eye(3, dtype=np.float64)
        x, y, z, w = x / n, y / n, z / n, w / n
        return np.array(
            [
                [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
            ],
            dtype=np.float64,
        )

    @staticmethod
    def _quat_mul(q1: List[float], q2: List[float]) -> List[float]:
        """四元数乘法 `q1 * q2`（顺序 `[qx, qy, qz, qw]`）。"""
        x1, y1, z1, w1 = q1
        x2, y2, z2, w2 = q2
        out = np.array(
            [
                w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
                w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            ],
            dtype=np.float64,
        )
        norm = np.linalg.norm(out)
        if norm > 1e-12:
            out /= norm
        return out.tolist()

    @classmethod
    def tf_to_matrix(cls, tf_dict: dict) -> np.ndarray:
        """将变换字典转为 4×4 齐次变换矩阵。"""
        T = np.eye(4, dtype=np.float64)
        T[:3, :3] = cls._quat_to_rot(tf_dict["rotation"])
        T[:3, 3] = np.asarray(tf_dict["translation"], dtype=np.float64)
        return T

    @classmethod
    def invert_tf(cls, tf_dict: dict) -> dict:
        """求变换的逆 `T^{-1}`。"""
        qx, qy, qz, qw = tf_dict["rotation"]
        q_inv = [-qx, -qy, -qz, qw]
        R_inv = cls._quat_to_rot(q_inv)
        t_inv = -(R_inv @ np.asarray(tf_dict["translation"], dtype=np.float64))
        return {"translation": t_inv.tolist(), "rotation": q_inv}

    @classmethod
    def _tf_combine(cls, tf1: dict, tf2: dict) -> dict:
        """串联两个变换：`T_result = T1 @ T2`（例如 `T_{base<-link} @ T_{link<-cam} = T_{base<-cam}`）。"""
        R1 = cls._quat_to_rot(tf1["rotation"])
        t1 = np.asarray(tf1["translation"], dtype=np.float64)
        t2 = np.asarray(tf2["translation"], dtype=np.float64)
        t_res = t1 + R1 @ t2
        q_res = cls._quat_mul(tf1["rotation"], tf2["rotation"])
        return {"translation": t_res.tolist(), "rotation": q_res}

    @classmethod
    def transform_point(cls, tf_dict: dict, point_xyz) -> np.ndarray:
        """使用 `tf_dict` 变换单个 3D 点 `(3,)` 或点集 `(N, 3)`。"""
        R = cls._quat_to_rot(tf_dict["rotation"])
        t = np.asarray(tf_dict["translation"], dtype=np.float64)
        pts = np.asarray(point_xyz, dtype=np.float64)
        if pts.ndim == 1:
            return R @ pts + t
        return pts @ R.T + t

    def get_head_rgbd_to_base_link(self) -> Optional[dict]:
        """便捷方法：头部 RGBD 相机 -> `base_link` 实时复合外参。"""
        tf_head_to_base = self.lookup_transform_latest("base_link", "head_link3")
        tf_cam_to_head = self.get_sensor_extrinsic("head_rgbd_to_head_link3")
        if tf_head_to_base is None or tf_cam_to_head is None:
            return None
        return self._tf_combine(tf_head_to_base, tf_cam_to_head)

    def get_left_hand_rgbd_to_base_link(self) -> Optional[dict]:
        """便捷方法：左手 RGBD 相机 -> `base_link` 实时复合外参。"""
        tf_end_to_base = self.lookup_transform_latest("base_link", "arm_l_end_link")
        tf_cam_to_end = self.get_sensor_extrinsic("left_hand_rgbd_to_arm_l_end_link")
        if tf_end_to_base is None or tf_cam_to_end is None:
            return None
        return self._tf_combine(tf_end_to_base, tf_cam_to_end)

    def get_right_hand_rgbd_to_base_link(self) -> Optional[dict]:
        """便捷方法：右手 RGBD 相机 -> `base_link` 实时复合外参。"""
        tf_end_to_base = self.lookup_transform_latest("base_link", "arm_r_end_link")
        tf_cam_to_end = self.get_sensor_extrinsic("right_hand_rgbd_to_arm_r_end_link")
        if tf_end_to_base is None or tf_cam_to_end is None:
            return None
        return self._tf_combine(tf_end_to_base, tf_cam_to_end)

    # ===================== 3. 资源管理 =====================

    def close(self) -> None:
        if self._is_closed:
            return
        self._is_closed = True
        self._tf = None
        if self._gdk_handle is not None:
            self._gdk_handle.release()
            self._gdk_handle = None

    def release(self) -> None:
        self.close()

    def __enter__(self) -> "G2TF":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close()

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:
            pass


if __name__ == "__main__":
    with G2TF(init_wait_sec=2.0) as tf:
        frames = tf.get_all_frame_names()
        print(f"当前活跃坐标系共 {len(frames)} 个，示例: {frames[:8]}")
        head_to_base = tf.get_head_rgbd_to_base_link()
        print("head_rgbd -> base_link:", head_to_base)
