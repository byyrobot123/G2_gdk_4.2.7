#!/usr/bin/env python3
"""G2 相机接口二次封装（适配 Agibot GDK 4.2.7）。

升级亮点（对比 GDK 2.x）：
1. 接入进程级 `GDKHandle`，支持与 `G2Robot` / `G2TF` / `G2Slam` 等同进程共存，支持 `with` 上下文管理。
2. 补全 GDK 4.2.7 全部 29 路 `CameraType`（新增机身环视鱼眼、头部前鱼眼、底盘前双目、手部双目）。
3. 新增 `get_image_shape()`、`get_image_latency()`、`get_rgbd_pair()` 便捷方法。
4. 修复保存纯文件名时 `os.makedirs("")` 报错的问题，并修正深度图数据类型说明（G2 默认 `uint16`，单位通常为 mm）。
"""

from __future__ import annotations

import os
import time
from typing import Dict, List, Optional, Tuple

import agibot_gdk
import cv2
import numpy as np

try:
    from .gdk_session import GDKHandle
except ImportError:
    from gdk_session import GDKHandle


class G2Camera:
    """Agibot GDK 4.2.7 相机二次封装类。"""

    # GDK 4.2.7 全部相机名称 -> CameraType 枚举映射（保留 2.x 所有命名）
    CAMERA_MAP: Dict[str, agibot_gdk.CameraType] = {
        # 头部相机
        "head_color": agibot_gdk.CameraType.kHeadColor,
        "head_depth": agibot_gdk.CameraType.kHeadDepth,
        "head_stereo_left": agibot_gdk.CameraType.kHeadStereoLeft,
        "head_stereo_right": agibot_gdk.CameraType.kHeadStereoRight,
        "head_front_fisheye": agibot_gdk.CameraType.kHeadFrontFisheye,
        "head_back_fisheye": agibot_gdk.CameraType.kHeadBackFisheye,
        "head_left_fisheye": agibot_gdk.CameraType.kHeadLeftFisheye,
        "head_right_fisheye": agibot_gdk.CameraType.kHeadRightFisheye,
        # 机身环视鱼眼（GDK 4.x 新增）
        "body_back_fisheye": agibot_gdk.CameraType.kBodyBackFisheye,
        "body_left_fisheye": agibot_gdk.CameraType.kBodyLeftFisheye,
        "body_right_fisheye": agibot_gdk.CameraType.kBodyRightFisheye,
        # 底盘双目（GDK 4.x 新增）
        "chassis_front_stereo_left": agibot_gdk.CameraType.kChassisFrontStereoLeft,
        "chassis_front_stereo_right": agibot_gdk.CameraType.kChassisFrontStereoRight,
        # 左手相机（含双目）
        "hand_left_color": agibot_gdk.CameraType.kHandLeftColor,
        "hand_left_depth": agibot_gdk.CameraType.kHandLeftDepth,
        "hand_left_upper_color": agibot_gdk.CameraType.kHandLeftUpperColor,
        "hand_left_upper_depth": agibot_gdk.CameraType.kHandLeftUpperDepth,
        "hand_left_lower_color": agibot_gdk.CameraType.kHandLeftLowerColor,
        "hand_left_lower_depth": agibot_gdk.CameraType.kHandLeftLowerDepth,
        "hand_left_stereo_left": agibot_gdk.CameraType.kHandLeftStereoLeft,
        "hand_left_stereo_right": agibot_gdk.CameraType.kHandLeftStereoRight,
        # 右手相机（含双目）
        "hand_right_color": agibot_gdk.CameraType.kHandRightColor,
        "hand_right_depth": agibot_gdk.CameraType.kHandRightDepth,
        "hand_right_upper_color": agibot_gdk.CameraType.kHandRightUpperColor,
        "hand_right_upper_depth": agibot_gdk.CameraType.kHandRightUpperDepth,
        "hand_right_lower_color": agibot_gdk.CameraType.kHandRightLowerColor,
        "hand_right_lower_depth": agibot_gdk.CameraType.kHandRightLowerDepth,
        "hand_right_stereo_left": agibot_gdk.CameraType.kHandRightStereoLeft,
        "hand_right_stereo_right": agibot_gdk.CameraType.kHandRightStereoRight,
    }

    DEFAULT_CAM_CONFIG_PATH = "/home/agi/app/gdk/config/thor_camera_conf.json"

    def __init__(
        self,
        cam_conf_path: Optional[str] = None,
        init_wait_sec: float = 3.0,
        manage_gdk: bool = True,
    ) -> None:
        """初始化 G2Camera。

        参数:
            cam_conf_path: 可选自定义相机配置文件路径；为 None 时使用设备默认配置。
            init_wait_sec: 等待 DDS 图像流就绪的秒数，默认 3.0s（快速重连可设小或 0）。
            manage_gdk: 是否交由进程级 `GDKHandle` 管理初始化（建议保持 True）。
        """
        self._gdk_handle: Optional[GDKHandle] = None
        self._camera: Optional[agibot_gdk.Camera] = None
        self._is_closed = False

        try:
            self._gdk_handle = GDKHandle(manage_gdk=manage_gdk)
            self._camera = agibot_gdk.Camera()

            if cam_conf_path is not None:
                if not os.path.exists(cam_conf_path):
                    raise FileNotFoundError(f"相机配置文件不存在: {cam_conf_path}")
                self._camera.set_dev_camera_config(cam_conf_path)

            if init_wait_sec > 0:
                time.sleep(init_wait_sec)
        except Exception:
            self.close()
            raise

    @classmethod
    def list_supported_cameras(cls) -> List[str]:
        """返回支持的全部相机名称列表。"""
        return list(cls.CAMERA_MAP.keys())

    def _get_camera_enum(self, cam_name: str) -> agibot_gdk.CameraType:
        if cam_name not in self.CAMERA_MAP:
            raise ValueError(
                f"不支持的相机名称: '{cam_name}'，可选值: {list(self.CAMERA_MAP.keys())}"
            )
        return self.CAMERA_MAP[cam_name]

    def _check_alive(self) -> None:
        if self._is_closed or self._camera is None:
            raise RuntimeError("G2Camera 实例已关闭，请重新创建实例")

    @staticmethod
    def decode_image(img_data) -> Optional[np.ndarray]:
        """将 GDK 原始 `ImageData` 解码为 numpy 数组。

        - 彩色图：返回 OpenCV BGR `uint8` `(H, W, 3)`。
        - 灰度图：返回 `uint8` `(H, W)`。
        - 深度图：按 `encoding` 保留原始 dtype（G2 常见为 `uint16` / `16UC1`，单位通常为 mm；也支持 `32FC1`）。
        """
        if img_data is None:
            return None

        width = img_data.width
        height = img_data.height
        encoding = (img_data.encoding or "").lower()
        raw_bytes = img_data.data
        raw_arr = np.frombuffer(raw_bytes, dtype=np.uint8) if not isinstance(raw_bytes, np.ndarray) else raw_bytes

        if encoding in ("jpeg", "jpg", "png", "compressed", "mjpeg"):
            return cv2.imdecode(raw_arr, cv2.IMREAD_COLOR)
        if encoding in ("bgr8", "bgr"):
            return raw_arr.reshape((height, width, 3)).copy()
        if encoding in ("rgb8", "rgb"):
            return cv2.cvtColor(raw_arr.reshape((height, width, 3)), cv2.COLOR_RGB2BGR)
        if encoding in ("bgra8", "bgra"):
            return cv2.cvtColor(raw_arr.reshape((height, width, 4)), cv2.COLOR_BGRA2BGR)
        if encoding in ("rgba8", "rgba"):
            return cv2.cvtColor(raw_arr.reshape((height, width, 4)), cv2.COLOR_RGBA2BGR)
        if encoding in ("mono8", "gray", "y8"):
            return raw_arr.reshape((height, width)).copy()
        if encoding in ("16uc1", "mono16", "uint16", "z16"):
            return np.frombuffer(raw_bytes, dtype=np.uint16).reshape((height, width)).copy()
        if encoding in ("32fc1", "float32"):
            return np.frombuffer(raw_bytes, dtype=np.float32).reshape((height, width)).copy()
        if encoding in ("yuyv", "yuy2"):
            return cv2.cvtColor(raw_arr.reshape((height, width, 2)), cv2.COLOR_YUV2BGR_YUY2)
        if encoding == "uyvy":
            return cv2.cvtColor(raw_arr.reshape((height, width, 2)), cv2.COLOR_YUV2BGR_UYVY)
        if encoding == "nv12":
            return cv2.cvtColor(raw_arr.reshape((height * 3 // 2, width)), cv2.COLOR_YUV2BGR_NV12)

        # 兜底按字节数推断
        total_bytes = raw_arr.nbytes
        if total_bytes == height * width * 3:
            return raw_arr.reshape((height, width, 3)).copy()
        if total_bytes == height * width * 2:
            return np.frombuffer(raw_bytes, dtype=np.uint16).reshape((height, width)).copy()
        if total_bytes == height * width * 4:
            return np.frombuffer(raw_bytes, dtype=np.float32).reshape((height, width)).copy()
        if total_bytes == height * width:
            return raw_arr.reshape((height, width)).copy()

        decoded = cv2.imdecode(raw_arr, cv2.IMREAD_UNCHANGED)
        if decoded is not None:
            return decoded
        raise ValueError(
            f"无法解析图像编码 encoding='{img_data.encoding}', shape=({height},{width}), bytes={total_bytes}"
        )

    # ===================== 1. 彩色与深度图像获取 =====================

    def get_latest_color(
        self,
        cam_name: str = "head_color",
        timeout_ms: float = 1000.0,
        return_timestamp: bool = False,
    ):
        """获取指定相机最新一帧彩色图（BGR uint8）。"""
        self._check_alive()
        cam_enum = self._get_camera_enum(cam_name)
        try:
            img_data = self._camera.get_latest_image(cam_enum, timeout_ms)
        except RuntimeError:
            img_data = None
        if img_data is None:
            return (None, 0) if return_timestamp else None
        img = self.decode_image(img_data)
        return (img, int(img_data.timestamp_ns)) if return_timestamp else img

    def get_nearest_color(
        self,
        cam_name: str,
        timestamp_ns: int,
        timeout_ms: float = 1000.0,
        return_timestamp: bool = False,
    ):
        """获取最接近指定纳秒时间戳的彩色图（BGR uint8）。"""
        self._check_alive()
        cam_enum = self._get_camera_enum(cam_name)
        try:
            img_data = self._camera.get_nearest_image(cam_enum, int(timestamp_ns), timeout_ms)
        except RuntimeError:
            img_data = None
        if img_data is None:
            return (None, 0) if return_timestamp else None
        img = self.decode_image(img_data)
        return (img, int(img_data.timestamp_ns)) if return_timestamp else img

    def get_latest_depth(
        self,
        cam_name: str = "head_depth",
        timeout_ms: float = 1000.0,
        return_timestamp: bool = False,
    ):
        """获取指定深度相机最新一帧原始深度矩阵（G2 常见为 uint16，单位通常为 mm）。"""
        self._check_alive()
        cam_enum = self._get_camera_enum(cam_name)
        try:
            img_data = self._camera.get_latest_image(cam_enum, timeout_ms)
        except RuntimeError:
            img_data = None
        if img_data is None:
            return (None, 0) if return_timestamp else None
        depth = self.decode_image(img_data)
        return (depth, int(img_data.timestamp_ns)) if return_timestamp else depth

    def get_nearest_depth(
        self,
        cam_name: str,
        timestamp_ns: int,
        timeout_ms: float = 1000.0,
        return_timestamp: bool = False,
    ):
        """获取最接近指定纳秒时间戳的深度图。"""
        self._check_alive()
        cam_enum = self._get_camera_enum(cam_name)
        try:
            img_data = self._camera.get_nearest_image(cam_enum, int(timestamp_ns), timeout_ms)
        except RuntimeError:
            img_data = None
        if img_data is None:
            return (None, 0) if return_timestamp else None
        depth = self.decode_image(img_data)
        return (depth, int(img_data.timestamp_ns)) if return_timestamp else depth

    def get_rgbd_pair(
        self,
        color_cam: str = "head_color",
        depth_cam: str = "head_depth",
        timeout_ms: float = 1000.0,
    ) -> Tuple[Optional[np.ndarray], Optional[np.ndarray], int, int]:
        """时间同步获取一对 (color, depth, color_ts_ns, depth_ts_ns)。

        先取最新彩色帧，再按其时间戳通过 `get_nearest_depth` 对齐深度帧。
        """
        color, color_ts = self.get_latest_color(
            color_cam, timeout_ms=timeout_ms, return_timestamp=True
        )
        if color is None:
            return None, None, 0, 0
        depth, depth_ts = self.get_nearest_depth(
            depth_cam, color_ts, timeout_ms=timeout_ms, return_timestamp=True
        )
        return color, depth, color_ts, depth_ts

    # ===================== 2. 参数与诊断接口（含 GDK 4.2.7 新增） =====================

    def get_camera_intrinsic(self, cam_name: str, high_res: bool = False) -> Optional[dict]:
        """获取指定相机内参及畸变系数（适配 GDK 4.2.7 `CameraIntrinsic`）。

        参数:
            cam_name: 相机名称。
            high_res: 是否优先返回高分辨率内参（`high_intrinsic` / `high_distortion`）。
        """
        self._check_alive()
        cam_enum = self._get_camera_enum(cam_name)
        try:
            intri = self._camera.get_camera_intrinsic(cam_enum)
        except Exception:
            return None
        if intri is None:
            return None

        base_intri = [float(v) for v in intri.intrinsic]
        base_dist = [float(v) for v in intri.distortion]
        high_intri = [float(v) for v in getattr(intri, "high_intrinsic", [])]
        high_dist = [float(v) for v in getattr(intri, "high_distortion", [])]

        sel_intri = high_intri if (high_res and len(high_intri) >= 4) else base_intri
        sel_dist = high_dist if (high_res and len(high_dist) >= 5) else base_dist
        if len(sel_intri) < 4:
            return None

        fx, fy, cx, cy = sel_intri[:4]
        dist_padded = (sel_dist + [0.0] * 5)[:5]
        k1, k2, p1, p2, k3 = dist_padded
        return {
            "fx": fx,
            "fy": fy,
            "cx": cx,
            "cy": cy,
            "k1": k1,
            "k2": k2,
            "p1": p1,
            "p2": p2,
            "k3": k3,
            "intrinsic": base_intri,
            "distortion": base_dist,
            "high_intrinsic": high_intri,
            "high_distortion": high_dist,
            "K": np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64),
            "dist": np.array(sel_dist if sel_dist else dist_padded, dtype=np.float64),
        }

    def get_image_fps(self, cam_name: str) -> float:
        """获取指定相机实时采集帧率（FPS）。"""
        self._check_alive()
        return float(self._camera.get_image_fps(self._get_camera_enum(cam_name)))

    def get_image_shape(self, cam_name: str) -> Tuple[int, int]:
        """[GDK 4.2.7 新增] 获取指定相机图像分辨率 `(height, width)` 或 SDK 返回的 `(w, h)` 元组。"""
        self._check_alive()
        shape = self._camera.get_image_shape(self._get_camera_enum(cam_name))
        return (int(shape[0]), int(shape[1]))

    def get_image_latency(self, cam_name: str, window_seconds: float = 5.0) -> dict:
        """[GDK 4.2.7 新增] 获取指定相机传输延迟统计（ms）。"""
        self._check_alive()
        stats = self._camera.get_image_latency(
            self._get_camera_enum(cam_name), float(window_seconds)
        )
        return {
            "avg_ms": float(stats.avg_latency_ms),
            "max_ms": float(stats.max_latency_ms),
            "p99_ms": float(stats.p99_latency_ms),
            "p999_ms": float(stats.p999_latency_ms),
            "p9999_ms": float(stats.p9999_latency_ms),
        }

    # ===================== 3. 图像保存与深度可视化 =====================

    @staticmethod
    def _ensure_parent_dir(save_path: str) -> None:
        parent = os.path.dirname(os.path.abspath(save_path))
        if parent:
            os.makedirs(parent, exist_ok=True)

    @staticmethod
    def save_color_image(img: np.ndarray, save_path: str) -> bool:
        """保存彩色图像到本地（自动创建父目录，兼容纯文件名）。"""
        if img is None:
            return False
        G2Camera._ensure_parent_dir(save_path)
        return bool(cv2.imwrite(save_path, img))

    @staticmethod
    def save_depth_numpy(depth: np.ndarray, save_path: str) -> bool:
        """将原始深度矩阵无损保存为 `.npy` 文件。"""
        if depth is None:
            return False
        G2Camera._ensure_parent_dir(save_path)
        np.save(save_path, depth)
        return True

    @staticmethod
    def depth_to_colormap(
        depth: np.ndarray,
        min_depth: float = 0.2,
        max_depth: float = 3.0,
        depth_scale: Optional[float] = None,
    ) -> Optional[np.ndarray]:
        """将深度图转为伪彩色 BGR 图用于预览。

        参数:
            depth: 2D 深度数组（`uint16` 默认按毫米自动乘 `0.001` 转米；`float32` 默认已是米）。
            min_depth / max_depth: 显示范围（米）。
            depth_scale: 手动覆盖深度到米的缩放系数；为 None 时按 dtype 自动选择。
        """
        if depth is None:
            return None
        if depth_scale is None:
            depth_scale = 0.001 if depth.dtype == np.uint16 else 1.0
        depth_m = depth.astype(np.float32) * float(depth_scale)
        valid = np.isfinite(depth_m) & (depth_m > 0)
        clipped = np.clip(depth_m, min_depth, max_depth)
        norm = ((clipped - min_depth) / max(max_depth - min_depth, 1e-6) * 255.0).astype(np.uint8)
        color = cv2.applyColorMap(norm, cv2.COLORMAP_JET)
        color[~valid] = 0
        return color

    # ===================== 4. 资源管理 =====================

    def close(self) -> None:
        """关闭当前相机句柄（不销毁同进程其他模块共享的 GDK 会话）。"""
        if self._is_closed:
            return
        self._is_closed = True
        try:
            if self._camera is not None:
                self._camera.close_camera()
        except Exception:
            pass
        self._camera = None
        if self._gdk_handle is not None:
            self._gdk_handle.release()
            self._gdk_handle = None

    def release(self) -> None:
        """`close()` 的别名，与其他封装类保持统一命名。"""
        self.close()

    def __enter__(self) -> "G2Camera":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close()

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:
            pass


if __name__ == "__main__":
    with G2Camera(init_wait_sec=2.0) as cam:
        intri = cam.get_camera_intrinsic("head_color")
        print("head_color 内参:", {k: round(intri[k], 2) for k in ("fx", "fy", "cx", "cy")} if intri else None)
        color, depth, ts_c, ts_d = cam.get_rgbd_pair("head_color", "head_depth")
        if color is not None and depth is not None:
            dt_ms = abs(ts_c - ts_d) / 1e6
            print(f"head RGB: {color.shape}, Depth: {depth.shape} ({depth.dtype}), 同步差: {dt_ms:.2f} ms")
        else:
            print("未收到 head RGB-D 图像，请检查机器人相机流状态")
