#!/usr/bin/env python3
"""G2 规划场景碰撞物体管理接口封装（Agibot GDK 4.2.7 ObjectManager）。

用于在运动规划（`motion_plan_request`）前向运控规划场景动态添加、更新或删除障碍物（如桌面、托盘、围栏）。
"""

from __future__ import annotations

from typing import Any, Dict, List, Optional, Sequence

import agibot_gdk

try:
    from .gdk_session import GDKHandle
except ImportError:
    from gdk_session import GDKHandle


class G2ObjectManager:
    """Agibot GDK 4.2.7 规划场景物体管理器封装。"""

    def __init__(self, manage_gdk: bool = True) -> None:
        self._gdk_handle: Optional[GDKHandle] = None
        self._mgr: Optional[agibot_gdk.ObjectManager] = None
        self._is_closed = False
        try:
            self._gdk_handle = GDKHandle(manage_gdk=manage_gdk)
            self._mgr = agibot_gdk.ObjectManager()
        except Exception:
            self.close()
            raise

    def _check_alive(self) -> None:
        if self._is_closed or self._mgr is None:
            raise RuntimeError("G2ObjectManager 实例已关闭")

    def get_all_objects(self, timeout: float = 5.0) -> List[Dict[str, Any]]:
        """获取当前规划场景中的全部物体摘要。"""
        self._check_alive()
        objs = self._mgr.get_all_objects(float(timeout))
        result: List[Dict[str, Any]] = []
        for o in objs:
            result.append(
                {
                    "name": str(o.name),
                    "parent_frame": str(o.parent_frame),
                    "is_static": bool(o.is_static),
                    "collidable": bool(o.collidable),
                    "collision_type": o.collision_type,
                }
            )
        return result

    @staticmethod
    def make_box_object(
        name: str,
        size_xyz: Sequence[float],
        position_xyz: Sequence[float],
        quat_xyzw: Sequence[float] = (0.0, 0.0, 0.0, 1.0),
        parent_frame: str = "base_link",
        is_static: bool = True,
        collidable: bool = True,
    ) -> agibot_gdk.ObjectInfo:
        """构造一个长方体碰撞障碍物 `ObjectInfo`（例如实验台桌面、货架）。"""
        obj = agibot_gdk.ObjectInfo()
        obj.name = str(name)
        obj.parent_frame = str(parent_frame)
        obj.is_static = bool(is_static)
        obj.collidable = bool(collidable)
        obj.collision_type = agibot_gdk.ObjectInfo.COLLISION_ENV

        obj.parent_tf_obj.position.x = float(position_xyz[0])
        obj.parent_tf_obj.position.y = float(position_xyz[1])
        obj.parent_tf_obj.position.z = float(position_xyz[2])
        obj.parent_tf_obj.orientation.x = float(quat_xyzw[0])
        obj.parent_tf_obj.orientation.y = float(quat_xyzw[1])
        obj.parent_tf_obj.orientation.z = float(quat_xyzw[2])
        obj.parent_tf_obj.orientation.w = float(quat_xyzw[3])

        prim = agibot_gdk.SolidPrimitive()
        prim.type = agibot_gdk.SolidPrimitive.BOX
        prim.dimensions = [float(size_xyz[0]), float(size_xyz[1]), float(size_xyz[2])]

        geom = agibot_gdk.GeometryInfo()
        geom.is_mesh = False
        geom.is_convex = True
        geom.primitives = [prim]
        obj.geometries = [geom]
        return obj

    def add_objects(self, objects: Sequence[agibot_gdk.ObjectInfo], timeout: float = 5.0):
        """批量添加场景物体。"""
        self._check_alive()
        return self._mgr.add_objects(list(objects), float(timeout))

    def update_objects(self, objects: Sequence[agibot_gdk.ObjectInfo], timeout: float = 5.0):
        """批量更新已有场景物体。"""
        self._check_alive()
        return self._mgr.update_objects(list(objects), float(timeout))

    def remove_objects(self, object_names: Sequence[str], timeout: float = 5.0):
        """按名称批量移除场景物体。"""
        self._check_alive()
        return self._mgr.remove_objects([str(n) for n in object_names], float(timeout))

    def close(self) -> None:
        if self._is_closed:
            return
        self._is_closed = True
        self._mgr = None
        if self._gdk_handle is not None:
            self._gdk_handle.release()
            self._gdk_handle = None

    def release(self) -> None:
        self.close()

    def __enter__(self) -> "G2ObjectManager":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close()

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:
            pass


if __name__ == "__main__":
    with G2ObjectManager() as mgr:
        objs = mgr.get_all_objects()
        print(f"当前规划场景物体数: {len(objs)}")
        for item in objs[:10]:
            print(" ", item)
