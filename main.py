#!/usr/bin/env python3
"""读取 G2 机器人左右臂、末端、腰部、头部关节与地图导航点示例（纯只读）。

运行前请先在终端激活环境（无线模式）：
    conda activate py311
    use_gdk_wifi
    python main.py
"""

from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Dict, List

# 确保从任意工作目录运行 main.py 都能正确导入同目录下的封装模块
GDK_WRAPPER_DIR = Path(__file__).resolve().parent
if str(GDK_WRAPPER_DIR) not in sys.path:
    sys.path.insert(0, str(GDK_WRAPPER_DIR))

from g2robot import G2Robot  # noqa: E402
from g2slam import G2Slam  # noqa: E402


def quat_to_yaw_deg(qx: float, qy: float, qz: float, qw: float) -> float:
    """将四元数转换为平面航向角（度）。"""
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return round(math.degrees(math.atan2(siny_cosp, cosy_cosp)), 2)


def read_hand_positions(robot: G2Robot) -> Dict[str, List[float]]:
    """读取左右末端（灵巧手/夹爪）关节位置（兼容 GDK 4.2.5 的 `position` 与 4.2.7 的 `motor_position`）。"""
    detail = robot.get_hand_joint_state(side="detail")
    result: Dict[str, List[float]] = {}
    for side, key in (("left", "left_end_state"), ("right", "right_end_state")):
        states = detail.get(key, {}).get("end_states", [])
        result[side] = [
            round(float(s["motor_position"] if "motor_position" in s else s["position"]), 4)
            for s in states
        ]
    return result


def read_navigation_points(
    slam: G2Slam, map_id: int | None = None, retries: int = 2
) -> List[Dict[str, object]]:
    """读取指定地图的导航点（引导点 guide_pts）；若 map_id 为 None，则默认读取当前地图。"""
    maps_info = slam.get_maps()
    if map_id is None:
        curr = maps_info.get("current_map")
        if not curr:
            return []
        map_id = int(curr["id"])

    last_exc: Exception | None = None
    map_detail = None
    for _ in range(max(1, retries)):
        try:
            map_detail = slam.get_map(map_id)
            break
        except Exception as exc:
            last_exc = exc
    if map_detail is None:
        raise RuntimeError(f"读取地图 {map_id} 失败: {last_exc}")

    points: List[Dict[str, object]] = []
    for gp in map_detail.guide_pts:
        p = gp.pt.position
        q = gp.pt.orientation
        points.append(
            {
                "id": int(gp.id),
                "type": int(gp.type),
                "x": round(float(p.x), 4),
                "y": round(float(p.y), 4),
                "z": round(float(p.z), 4),
                "yaw_deg": quat_to_yaw_deg(q.x, q.y, q.z, q.w),
            }
        )
    return points


def main() -> None:
    # 使用 with 上下文：同进程共用一次 gdk_init()，退出时自动释放资源
    with G2Robot() as robot, G2Slam() as slam:
        # ---------- 1. 左右臂 / 腰部 / 头部 关节位置（单位：弧度 rad） ----------
        left_arm = [round(v, 4) for v in robot.get_joint_states("left_arm")]
        right_arm = [round(v, 4) for v in robot.get_joint_states("right_arm")]
        waist = [round(v, 4) for v in robot.get_joint_states("waist")]
        head = [round(v, 4) for v in robot.get_joint_states("head")]

        print(f"左臂关节 (7轴, rad): {left_arm}")
        print(f"右臂关节 (7轴, rad): {right_arm}")
        print(f"腰部关节 (5轴, rad): {waist}")
        print(f"头部关节 (3轴, rad): {head}")

        # ---------- 2. 末端型号、末端关节（灵巧手/夹爪）与末端 7D 位姿 ----------
        wb = robot.get_whole_body_status(["left_end_model", "right_end_model"])
        print(f"末端型号: left={wb['left_end_model']}, right={wb['right_end_model']}")

        hand_pos = read_hand_positions(robot)
        print(f"左手末端关节 ({len(hand_pos['left'])}轴): {hand_pos['left']}")
        print(f"右手末端关节 ({len(hand_pos['right'])}轴): {hand_pos['right']}")

        # 末端法兰在 base_link 下的 7D 位姿: [x, y, z, qx, qy, qz, qw]
        ee_poses = robot.get_ee_pose_state(side="both", target="arm")
        print("左臂末端法兰位姿 [x,y,z,qx,qy,qz,qw]:", [round(v, 4) for v in ee_poses["left"]])
        print("右臂末端法兰位姿 [x,y,z,qx,qy,qz,qw]:", [round(v, 4) for v in ee_poses["right"]])

        # 如需工具坐标系（如 left_tool0_body / right_tool0_body），可用 field="detail" 读取全部坐标系
        ee_detail = robot.get_ee_pose_state(field="detail")
        print("可用末端坐标系:", ee_detail["frame_names"])

        # ---------- 3. SLAM 定位、地图列表与导航点（guide_pts） ----------
        print("\nSLAM 状态码:", slam.get_slam_state())
        try:
            print("当前 SLAM 定位位姿:", slam.get_pose())
        except Exception as exc:
            print(f"当前未获取到 SLAM 定位位姿（可能尚未开启定位）: {exc}")
            print("底盘 DR 里程计:", slam.get_odom_info("dr"))

        print("当前导航任务状态:", slam.get_task_state())

        maps_info = slam.get_maps()
        print("全部地图:", maps_info["all_maps"], "当前激活地图:", maps_info["current_map"])

        # 遍历各张地图，打印包含导航点（guide_pts）的地图及前 5 个点位
        for m in maps_info["all_maps"]:
            mid = int(m["id"])
            try:
                pts = read_navigation_points(slam, map_id=mid)
            except Exception as exc:
                print(f"地图 {mid} 读取超时/失败（无线传输大地图点云时偶发）: {exc}")
                continue
            print(f"地图 {mid} 的导航点数量: {len(pts)}")
            for pt in pts[:5]:
                print("  ", pt)


if __name__ == "__main__":
    main()
