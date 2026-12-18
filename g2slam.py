#!/usr/bin/env python3
"""G2 导航 / SLAM / 底盘运动控制二次封装（适配 Agibot GDK 4.2.7）。

升级亮点（对比 GDK 2.x）：
1. 接入进程级 `GDKHandle`，与 `G2Robot` / `G2Camera` / `G2TF` 同进程安全共存，支持 `with` 上下文管理。
2. 保留原有全部接口：`get_maps()`、`get_pose()`、`navigate()`、`cancel_navigation()`、`get_task_state()`。
3. 补全 GDK 4.2.7 `Slam` / `Pnc` / `Map` 新能力：
   - 地图管理：`switch_map()`、`get_map()`、`remove_map()`、`query_guide_point_hd()`
   - SLAM 建图与高精度定位：`get_slam_state()`、`get_odom_info()`、`get_pose_hd()`、`check_arrived_hd()`、`start_mapping()`、`stop_mapping()`、`cancel_mapping()`
   - 多模式导航：`normal_navi` / `high_precision_navi` / `omni_navi` / `relative_move`、`pause_navigation()`、`resume_navigation()`
   - 底盘速度控制：`request_chassis_control()`、`move_chassis(vx, vy, wz)`、`stop_chassis()`
"""

from __future__ import annotations

import math
import time
from typing import Dict, List, Optional, Tuple

import agibot_gdk

try:
    from .gdk_session import GDKHandle
except ImportError:
    from gdk_session import GDKHandle


class G2Slam:
    """Agibot GDK 4.2.7 SLAM、地图管理与底盘导航统一封装类。"""

    ODOM_SOURCE_MAP: Dict[str, agibot_gdk.OdomSource] = {
        "slam": agibot_gdk.OdomSource.kSlam,
        "hd_slam": agibot_gdk.OdomSource.kHdSlam,
        "dr": agibot_gdk.OdomSource.kDr,
    }

    def __init__(self, manage_gdk: bool = True) -> None:
        self._gdk_handle: Optional[GDKHandle] = None
        self._slam: Optional[agibot_gdk.Slam] = None
        self._pnc: Optional[agibot_gdk.Pnc] = None
        self._map: Optional[agibot_gdk.Map] = None
        self._is_closed = False

        try:
            self._gdk_handle = GDKHandle(manage_gdk=manage_gdk)
            self._slam = agibot_gdk.Slam()
            self._pnc = agibot_gdk.Pnc()
            self._map = agibot_gdk.Map()
        except Exception:
            self.close()
            raise

    def _check_alive(self) -> None:
        if self._is_closed or self._slam is None or self._pnc is None or self._map is None:
            raise RuntimeError("G2Slam 实例已关闭，请重新创建实例")

    @staticmethod
    def _yaw_to_quat(yaw_rad: float) -> Tuple[float, float, float, float]:
        half = yaw_rad * 0.5
        return (0.0, 0.0, math.sin(half), math.cos(half))

    @staticmethod
    def _quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
        siny_cosp = 2.0 * (qw * qz + qx * qy)
        cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
        return math.atan2(siny_cosp, cosy_cosp)

    @classmethod
    def _build_navi_req(
        cls, x: float, y: float, yaw_deg: float, z: float = 0.0
    ) -> agibot_gdk.NaviReq:
        req = agibot_gdk.NaviReq()
        req.target.position.x = float(x)
        req.target.position.y = float(y)
        req.target.position.z = float(z)
        qx, qy, qz, qw = cls._yaw_to_quat(math.radians(float(yaw_deg)))
        req.target.orientation.x = qx
        req.target.orientation.y = qy
        req.target.orientation.z = qz
        req.target.orientation.w = qw
        return req

    # ===================== 1. 地图管理（Map） =====================

    def get_maps(self) -> Dict[str, object]:
        """获取所有已保存地图列表和当前激活地图。"""
        self._check_alive()
        all_maps = [{"id": int(m.id), "name": str(m.name)} for m in self._map.get_all_map()]
        try:
            curr = self._map.get_curr_map()
            current_map = {"id": int(curr.id), "name": str(curr.name)}
        except Exception:
            current_map = None
        return {"all_maps": all_maps, "current_map": current_map}

    def get_map(self, map_id: int):
        """[GDK 4.2.7] 获取指定地图 ID 的详细信息（`MapInfo`）。"""
        self._check_alive()
        return self._map.get_map(int(map_id))

    def switch_map(self, map_id: int) -> None:
        """[GDK 4.2.7] 切换当前使用地图。"""
        self._check_alive()
        self._map.switch_map(int(map_id))

    def remove_map(self, map_id: int) -> None:
        """[GDK 4.2.7] 删除指定地图。"""
        self._check_alive()
        self._map.remove_map(int(map_id))

    def query_guide_point_hd(self, point_id: int, point_type: int = 0):
        """[GDK 4.2.7] 查询高精地图中的引导点位。"""
        self._check_alive()
        return self._map.query_guide_point_hd(int(point_id), int(point_type))

    # ===================== 2. SLAM 状态、定位与建图 =====================

    def get_slam_state(self) -> int:
        """获取当前 SLAM 运行状态码。"""
        self._check_alive()
        return int(self._slam.get_slam_state())

    def get_pose(self) -> Dict[str, object]:
        """获取机器人当前 2D/3D 位姿（兼容 2.x 返回格式）。"""
        self._check_alive()
        pose = self._slam.get_curr_pose()
        p, q = pose.position, pose.orientation
        yaw_rad = self._quat_to_yaw(q.x, q.y, q.z, q.w)
        return {
            "x": round(float(p.x), 4),
            "y": round(float(p.y), 4),
            "z": round(float(p.z), 4),
            "yaw_deg": round(math.degrees(yaw_rad), 2),
            "yaw_rad": round(yaw_rad, 4),
            "quat": [float(q.x), float(q.y), float(q.z), float(q.w)],
        }

    def get_pose_hd(self) -> Dict[str, object]:
        """[GDK 4.2.7] 获取高精定位位姿。"""
        self._check_alive()
        pose = self._slam.get_curr_pose_hd()
        p, q = pose.position, pose.orientation
        yaw_rad = self._quat_to_yaw(q.x, q.y, q.z, q.w)
        return {
            "x": round(float(p.x), 4),
            "y": round(float(p.y), 4),
            "z": round(float(p.z), 4),
            "yaw_deg": round(math.degrees(yaw_rad), 2),
            "yaw_rad": round(yaw_rad, 4),
            "quat": [float(q.x), float(q.y), float(q.z), float(q.w)],
        }

    def get_odom_info(self, source: str = "slam") -> Dict[str, object]:
        """[GDK 4.2.7] 获取里程计与定位质量信息（`source`: `'slam'` / `'hd_slam'` / `'dr'`）。"""
        self._check_alive()
        if source not in self.ODOM_SOURCE_MAP:
            raise ValueError(f"不支持的 source='{source}'，可选: {list(self.ODOM_SOURCE_MAP.keys())}")
        odom = self._slam.get_odom_info(self.ODOM_SOURCE_MAP[source])
        pos = odom.pose.pose.position
        ori = odom.pose.pose.orientation
        vel = odom.velocity_body
        return {
            "position": [float(pos.x), float(pos.y), float(pos.z)],
            "orientation": [float(ori.x), float(ori.y), float(ori.z), float(ori.w)],
            "euler_rad": [
                float(odom.orientation_euler.x),
                float(odom.orientation_euler.y),
                float(odom.orientation_euler.z),
            ],
            "velocity_body": [float(vel.x), float(vel.y), float(vel.z)],
            "loc_state": odom.loc_state,
            "loc_confidence": float(odom.loc_confidence),
            "is_stationary": bool(odom.is_stationary),
            "is_slipping": bool(odom.is_sliping),
        }

    def check_arrived_hd(
        self,
        x: float,
        y: float,
        yaw_deg: float = 0.0,
        max_distance: float = 0.1,
        max_angle_deg: float = 5.0,
    ) -> bool:
        """[GDK 4.2.7] 检查高精定位下是否到达目标点。"""
        self._check_alive()
        pose = agibot_gdk.Pose()
        pose.position.x = float(x)
        pose.position.y = float(y)
        pose.position.z = 0.0
        qx, qy, qz, qw = self._yaw_to_quat(math.radians(float(yaw_deg)))
        pose.orientation.x = qx
        pose.orientation.y = qy
        pose.orientation.z = qz
        pose.orientation.w = qw
        return bool(
            self._slam.check_arrived_hd(
                pose, float(max_distance), math.radians(float(max_angle_deg))
            )
        )

    def start_mapping(self) -> None:
        """开始 SLAM 建图。"""
        self._check_alive()
        self._slam.start_mapping()

    def stop_mapping(self) -> None:
        """结束并保存 SLAM 建图。"""
        self._check_alive()
        self._slam.stop_mapping()

    def cancel_mapping(self) -> None:
        """取消当前建图（不保存）。"""
        self._check_alive()
        self._slam.cancel_mapping()

    # ===================== 3. 导航任务（PNC） =====================

    def get_task_state(self) -> Dict[str, object]:
        """获取当前导航任务状态字典。"""
        self._check_alive()
        st = self._pnc.get_task_state()
        return {"id": int(st.id), "state": int(st.state), "type": int(st.type)}

    def navigate(
        self,
        x: float,
        y: float,
        yaw_deg: float = 0.0,
        mode: str = "normal",
        wait: bool = False,
        timeout_sec: float = 60.0,
        poll_interval_sec: float = 0.5,
    ) -> bool:
        """发送导航指令。

        参数:
            x, y: 目标坐标（米）。
            yaw_deg: 目标朝向角（度）。
            mode:
                - `'normal'`（默认）: 地图绝对坐标普通导航（`normal_navi`）
                - `'relative'`: 相对机器人当前位姿移动（`relative_move`）
                - `'high_precision'`: 高精度导航（`high_precision_navi`）
                - `'omni'`: 全向移动导航（`omni_navi`）
            wait: 是否阻塞等待任务结束（默认 False，保持 2.x 非阻塞习惯）。
            timeout_sec: `wait=True` 时的最长等待时间。
        """
        self._check_alive()
        req = self._build_navi_req(x, y, yaw_deg)
        if mode == "normal":
            self._pnc.normal_navi(req)
        elif mode == "relative":
            self._pnc.relative_move(req)
        elif mode == "high_precision":
            self._pnc.high_precision_navi(req)
        elif mode == "omni":
            self._pnc.omni_navi(req)
        else:
            raise ValueError(
                f"不支持的导航模式 mode='{mode}'，可选: 'normal'/'relative'/'high_precision'/'omni'"
            )

        if not wait:
            return True

        deadline = time.monotonic() + float(timeout_sec)
        time.sleep(min(0.3, poll_interval_sec))
        while time.monotonic() < deadline:
            st = self._pnc.get_task_state()
            # 常见 PNC 状态：运行中通常为 1/2，到达/空闲退出等待（不同版本状态枚举以现场为准）
            if st.state in (0, 3, 4, 5):
                return st.state in (0, 3)
            time.sleep(poll_interval_sec)
        return False

    def pause_navigation(self, task_id: Optional[int] = None) -> bool:
        """[GDK 4.2.7] 暂停当前导航任务。"""
        self._check_alive()
        tid = int(self._pnc.get_task_state().id) if task_id is None else int(task_id)
        if tid <= 0:
            return False
        self._pnc.pause_task(tid)
        return True

    def resume_navigation(self, task_id: Optional[int] = None) -> bool:
        """[GDK 4.2.7] 恢复已暂停的导航任务。"""
        self._check_alive()
        tid = int(self._pnc.get_task_state().id) if task_id is None else int(task_id)
        if tid <= 0:
            return False
        self._pnc.resume_task(tid)
        return True

    def cancel_navigation(self, task_id: Optional[int] = None) -> bool:
        """立即取消当前导航任务并刹停。"""
        self._check_alive()
        tid = int(self._pnc.get_task_state().id) if task_id is None else int(task_id)
        if tid <= 0:
            return False
        self._pnc.cancel_task(tid)
        return True

    # ===================== 4. 底盘速度直控（GDK 4.2.7） =====================

    def request_chassis_control(self, control_mode: int = 0) -> None:
        """请求底盘控制权（`control_mode`: 0=阿克曼, 1=蟹行/全向）。"""
        self._check_alive()
        self._pnc.request_chassis_control(int(control_mode))

    def move_chassis(self, vx: float = 0.0, vy: float = 0.0, wz: float = 0.0) -> None:
        """发送一帧底盘速度指令（m/s, m/s, rad/s）。注意需持续高频发送或配合安全超时。"""
        self._check_alive()
        twist = agibot_gdk.Twist()
        twist.linear = agibot_gdk.Vector3()
        twist.angular = agibot_gdk.Vector3()
        twist.linear.x = float(vx)
        twist.linear.y = float(vy)
        twist.linear.z = 0.0
        twist.angular.x = 0.0
        twist.angular.y = 0.0
        twist.angular.z = float(wz)
        self._pnc.move_chassis(twist)

    def stop_chassis(self) -> None:
        """发送零速度使底盘停止。"""
        self.move_chassis(0.0, 0.0, 0.0)

    # ===================== 5. 资源管理 =====================

    def close(self) -> None:
        if self._is_closed:
            return
        self._is_closed = True
        self._slam = None
        self._pnc = None
        self._map = None
        if self._gdk_handle is not None:
            self._gdk_handle.release()
            self._gdk_handle = None

    def release(self) -> None:
        self.close()

    def __enter__(self) -> "G2Slam":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close()

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:
            pass


if __name__ == "__main__":
    with G2Slam() as slam:
        print("SLAM 状态:", slam.get_slam_state())
        print("地图列表:", slam.get_maps())
        print("当前位姿:", slam.get_pose())
        print("导航任务:", slam.get_task_state())
