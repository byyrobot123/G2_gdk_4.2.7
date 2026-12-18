#!/usr/bin/env python3
"""G2 机器人运动控制与状态读取二次封装（适配 Agibot GDK 4.2.7）。

升级亮点（对比 GDK 2.x）：
1. 接入进程级 `GDKHandle`，与 `G2Camera` / `G2TF` / `G2Slam` 同进程安全共存，支持 `with` 上下文管理。
2. 原生支持 GDK 4.2.7 新增的 `op3_maier`（OmniPicker 3）夹爪，修复 2.x 中重复限位覆盖、单侧未接夹爪报错的问题。
3. `move_hand_joint()` 默认改用 GDK 4.2.7 的 `move_end_effector_joint()`，解决 2.x 中 `move_ee_pos` 在手臂运动后不动作的问题，且单侧控制不再强依赖对侧夹爪在线。
4. 修复 2.x 伺服插值中的已知缺陷：单步插值 `t=0` 不到位、`time.sleep` 控频漂移、纯旋转单帧跳变、底层非零错误码被吞。
5. 补全 GDK 4.2.7 新增接口：`get_joint_limits()`、`get_motion_control_status()`、`get_end_force_state()`、`clear_hal_error()`、`clear_motion_control_error()`、`set_control_mode()`、`get/set_tcp_transform()`、`get/set_payload()`、`get/set_collision_detection_config()`、`get/set_joint_impedance()`、`get/set_cartesian_impedance()`、`motion_plan_request()`，以及 `move_ee_pose` 全部 12 种含腰部联合控制组。
"""

from __future__ import annotations

import math
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union

import agibot_gdk

try:
    from .gdk_session import GDKHandle
except ImportError:
    from gdk_session import GDKHandle


class G2Robot:
    """Agibot GDK 4.2.7 机器人运动控制与状态查询二次封装类。"""

    # ===================== 1. 静态兜底关节限位（弧度，启动后可自动叠加实机 URDF 限位） =====================
    JOINT_LIMITS: Dict[str, Dict[str, float]] = {
        # 腰部 / 身体（5 轴）
        "idx01_body_joint1": {"min": -1.082104, "max": 0.000174},
        "idx02_body_joint2": {"min": -0.000174, "max": 2.652900},
        "idx03_body_joint3": {"min": -1.919862, "max": 1.570970},
        "idx04_body_joint4": {"min": -0.436332, "max": 0.436332},
        "idx05_body_joint5": {"min": -3.045599, "max": 3.045599},
        # 头部（3 轴）
        "idx11_head_joint1": {"min": -1.570970, "max": 1.570970},
        "idx12_head_joint2": {"min": -0.349240, "max": 0.349240},
        "idx13_head_joint3": {"min": -0.534773, "max": 0.534773},
        # 左臂（7 轴）
        "idx21_arm_l_joint1": {"min": -3.071796, "max": 3.071796},
        "idx22_arm_l_joint2": {"min": -2.059505, "max": 2.059505},
        "idx23_arm_l_joint3": {"min": -3.071796, "max": 3.071796},
        "idx24_arm_l_joint4": {"min": -2.495838, "max": 1.012308},
        "idx25_arm_l_joint5": {"min": -3.071796, "max": 3.071796},
        "idx26_arm_l_joint6": {"min": -1.012308, "max": 1.012308},
        "idx27_arm_l_joint7": {"min": -1.535907, "max": 1.535907},
        # 右臂（7 轴）
        "idx61_arm_r_joint1": {"min": -3.071796, "max": 3.071796},
        "idx62_arm_r_joint2": {"min": -2.059505, "max": 2.059505},
        "idx63_arm_r_joint3": {"min": -3.071796, "max": 3.071796},
        "idx64_arm_r_joint4": {"min": -2.495838, "max": 1.012308},
        "idx65_arm_r_joint5": {"min": -3.071796, "max": 3.071796},
        "idx66_arm_r_joint6": {"min": -1.012308, "max": 1.012308},
        "idx67_arm_r_joint7": {"min": -1.535907, "max": 1.535907},
    }

    HEAD_JOINT_ORDER = [
        "idx11_head_joint1",
        "idx12_head_joint2",
        "idx13_head_joint3",
    ]
    WAIST_JOINT_ORDER = [
        "idx01_body_joint1",
        "idx02_body_joint2",
        "idx03_body_joint3",
        "idx04_body_joint4",
        "idx05_body_joint5",
    ]
    LEFT_ARM_JOINT_ORDER = [f"idx2{i}_arm_l_joint{i}" for i in range(1, 8)]
    RIGHT_ARM_JOINT_ORDER = [f"idx6{i}_arm_r_joint{i}" for i in range(1, 8)]
    ARM_JOINT_ORDER = LEFT_ARM_JOINT_ORDER + RIGHT_ARM_JOINT_ORDER

    # 末端执行器配置（含 GDK 4.2.7 新增 op3_maier / omnipicker3）
    EE_TYPE_JOINT_NUM: Dict[str, int] = {
        "omnipicker": 1,
        "op3_maier": 1,
        "omnipicker3": 1,
        "dahuan": 1,
        "ctek90d": 1,
        "o10_t2": 10,
        "o12_t2": 12,
    }
    VALID_EE_TYPE = set(EE_TYPE_JOINT_NUM.keys())

    # 单自由度夹爪限位（按实机运控 WBC/HAL 物理范围）
    EE_GRIPPER_LIMIT: Dict[str, Dict[str, float]] = {
        "omnipicker": {"min": -0.785, "max": 0.0},
        "op3_maier": {"min": -0.91, "max": 0.0},
        "omnipicker3": {"min": -0.91, "max": 0.0},
        "dahuan": {"min": 0.0, "max": 0.025},
        "ctek90d": {"min": -0.91, "max": 0.0},
    }

    EE_O10T2_JOINT_LIMIT: Dict[str, List[Dict[str, float]]] = {
        "left": [
            {"min": -1.1213740444063567, "max": 0.029670597283903602},
            {"min": -0.04537856055185257, "max": 1.642354826126664},
            {"min": -0.8415977653116657, "max": 0.0},
            {"min": 0.0, "max": 0.16406094968746698},
            {"min": 0.0, "max": 1.4835298641951802},
            {"min": 0.0, "max": 1.4835298641951802},
            {"min": -0.16929693744344995, "max": 0.0},
            {"min": 0.0, "max": 1.4835298641951802},
            {"min": -0.1850049007113989, "max": 0.0},
            {"min": 0.0, "max": 1.4835298641951802},
        ],
        "right": [
            {"min": -0.029670597283903602, "max": 1.1213740444063567},
            {"min": -1.642354826126664, "max": 0.04537856055185257},
            {"min": 0.0, "max": 0.8415977653116657},
            {"min": -0.16406094968746698, "max": 0.0},
            {"min": 0.0, "max": 1.4835298641951802},
            {"min": 0.0, "max": 1.4835298641951802},
            {"min": 0.0, "max": 0.16929693744344995},
            {"min": 0.0, "max": 1.4835298641951802},
            {"min": 0.0, "max": 0.1850049007113989},
            {"min": 0.0, "max": 1.4835298641951802},
        ],
    }

    EE_O12T2_JOINT_LIMIT: Dict[str, List[Dict[str, float]]] = {
        "left": [
            {"min": -0.9425, "max": 0.0},
            {"min": 0.0, "max": 1.3875},
            {"min": -0.8273, "max": 0.0},
            {"min": -1.2915, "max": 0.0},
            {"min": -0.2618, "max": 0.2618},
            {"min": 0.0, "max": 1.3526},
            {"min": 0.0, "max": 1.5307},
            {"min": -0.2618, "max": 0.2618},
            {"min": 0.0, "max": 1.3579},
            {"min": 0.0, "max": 1.8151},
            {"min": 0.0, "max": 1.5359},
            {"min": 0.0, "max": 1.5359},
        ],
        "right": [
            {"min": 0.0, "max": 0.9425},
            {"min": -1.3875, "max": 0.0},
            {"min": -0.8273, "max": 0.0},
            {"min": -1.2915, "max": 0.0},
            {"min": -0.2618, "max": 0.2618},
            {"min": 0.0, "max": 1.3526},
            {"min": 0.0, "max": 1.5307},
            {"min": -0.2618, "max": 0.2618},
            {"min": 0.0, "max": 1.3579},
            {"min": 0.0, "max": 1.8151},
            {"min": 0.0, "max": 1.5359},
            {"min": 0.0, "max": 1.5359},
        ],
    }

    EE_DEFAULT_POSE: Dict[str, Any] = {
        "omnipicker": {"open": [-0.785], "close": [0.0]},
        "op3_maier": {"open": [-0.91], "close": [0.0]},
        "omnipicker3": {"open": [-0.91], "close": [0.0]},
        "dahuan": {"open": [0.025], "close": [0.0]},
        "ctek90d": {"open": [-0.91], "close": [0.0]},
        "o10_t2": {
            "left": {
                "open": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                "close": [-0.5, 0.8, -0.5, 0.0, 1.2, 1.2, 0.0, 1.2, 0.0, 1.2],
            },
            "right": {
                "open": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                "close": [0.5, -0.8, 0.5, 0.0, 1.2, 1.2, 0.0, 1.2, 0.0, 1.2],
            },
        },
        "o12_t2": {
            "left": {
                "open": [0.0] * 12,
                "close": [-0.5, 0.8, -0.5, -0.8, 0.0, 1.0, 1.2, 0.0, 1.0, 1.2, 1.2, 1.2],
            },
            "right": {
                "open": [0.0] * 12,
                "close": [0.5, -0.8, -0.5, -0.8, 0.0, 1.0, 1.2, 0.0, 1.0, 1.2, 1.2, 1.2],
            },
        },
    }

    # GDK 4.2.7 全部 12 种末端位姿控制组
    EE_CONTROL_GROUP_MAP: Dict[str, agibot_gdk.EndEffectorControlGroup] = {
        "left_arm": agibot_gdk.EndEffectorControlGroup.kLeftArm,
        "right_arm": agibot_gdk.EndEffectorControlGroup.kRightArm,
        "both_arms": agibot_gdk.EndEffectorControlGroup.kBothArms,
        "left_arm_waist": agibot_gdk.EndEffectorControlGroup.kLeftArmWaist,
        "right_arm_waist": agibot_gdk.EndEffectorControlGroup.kRightArmWaist,
        "both_arms_waist": agibot_gdk.EndEffectorControlGroup.kBothArmsWaist,
        "left_arm_waist_lift": agibot_gdk.EndEffectorControlGroup.kLeftArmWaistLift,
        "right_arm_waist_lift": agibot_gdk.EndEffectorControlGroup.kRightArmWaistLift,
        "both_arms_waist_lift": agibot_gdk.EndEffectorControlGroup.kBothArmsWaistLift,
        "left_arm_waist_pitch": agibot_gdk.EndEffectorControlGroup.kLeftArmWaistPitch,
        "right_arm_waist_pitch": agibot_gdk.EndEffectorControlGroup.kRightArmWaistPitch,
        "both_arms_waist_pitch": agibot_gdk.EndEffectorControlGroup.kBothArmsWaistPitch,
    }

    # ===================== 2. 初始化与内部工具 =====================

    def __init__(self, manage_gdk: bool = True, use_dynamic_limits: bool = True) -> None:
        """初始化 G2Robot。

        参数:
            manage_gdk: 是否交由进程级 `GDKHandle` 管理初始化（建议保持 True）。
            use_dynamic_limits: 是否启动时读取实机 `get_joint_limits()` 更新身体/头/双臂限位。
        """
        self._gdk_handle: Optional[GDKHandle] = None
        self._robot: Optional[agibot_gdk.Robot] = None
        self._is_closed = False
        self._joint_limits: Dict[str, Dict[str, float]] = {
            k: dict(v) for k, v in self.JOINT_LIMITS.items()
        }

        try:
            self._gdk_handle = GDKHandle(manage_gdk=manage_gdk)
            self._robot = agibot_gdk.Robot()
            if use_dynamic_limits:
                self._refresh_dynamic_joint_limits()
        except Exception:
            self.release()
            raise

    def _check_alive(self) -> None:
        if self._is_closed or self._robot is None:
            raise RuntimeError("G2Robot 实例已释放，请重新创建实例")

    def _refresh_dynamic_joint_limits(self) -> None:
        """用 GDK 4.2.7 `get_joint_limits()` 刷新已知身体/头/臂关节限位（跳过夹爪，避免 URDF 偏差）。"""
        try:
            raw = self._robot.get_joint_limits()
        except Exception:
            return
        if not isinstance(raw, dict):
            return
        for name, lim in raw.items():
            if name not in self._joint_limits or not isinstance(lim, dict):
                continue
            lo = lim.get("lower", lim.get("min"))
            hi = lim.get("upper", lim.get("max"))
            if lo is not None and hi is not None and float(lo) < float(hi):
                self._joint_limits[name] = {"min": float(lo), "max": float(hi)}

    def _check_joint_limit(
        self, joint_names: Sequence[str], positions: Sequence[float]
    ) -> None:
        if len(joint_names) != len(positions):
            raise ValueError(
                f"关节名称长度({len(joint_names)})与目标位置长度({len(positions)})不匹配"
            )
        for name, pos in zip(joint_names, positions):
            if name not in self._joint_limits:
                raise ValueError(f"不支持或未知的关节名称: {name}")
            lim = self._joint_limits[name]
            if not (lim["min"] <= pos <= lim["max"]):
                raise ValueError(
                    f"关节 [{name}] 目标值 {pos:.4f} 超出限位 [{lim['min']:.4f}, {lim['max']:.4f}]"
                )

    def _get_joint_name_position_map(self) -> Dict[str, float]:
        self._check_alive()
        raw_states = self._robot.get_joint_states()
        return {s["name"]: float(s["motor_position"]) for s in raw_states["states"]}

    @staticmethod
    def _joint_linear_interp(
        start_pos: Sequence[float], target_pos: Sequence[float], t: float
    ) -> List[float]:
        return [s + (e - s) * t for s, e in zip(start_pos, target_pos)]

    @staticmethod
    def _sleep_until(target_monotonic: float) -> None:
        remain = target_monotonic - time.monotonic()
        if remain > 0:
            time.sleep(remain)

    @staticmethod
    def _normalize_velocities(
        velocities: Union[float, Sequence[float]], count: int
    ) -> List[float]:
        if isinstance(velocities, (int, float)):
            if velocities <= 0:
                raise ValueError(f"速度必须为正数，收到: {velocities}")
            return [float(velocities)] * count
        vel_list = [float(v) for v in velocities]
        if len(vel_list) != count:
            raise ValueError(f"速度列表长度({len(vel_list)})与关节数({count})不匹配")
        if any(v <= 0 for v in vel_list):
            raise ValueError(f"速度列表必须全部为正数，收到: {vel_list}")
        return vel_list

    # ===================== 3. 状态读取接口 =====================

    def get_joint_limits(self) -> Dict[str, Any]:
        """[GDK 4.2.7 新增] 获取实机当前上报的全部关节限位。"""
        self._check_alive()
        return self._robot.get_joint_limits()

    def get_joint_states(
        self, group: str = "all", field: str = "motor_position"
    ) -> Union[List[float], Dict[str, Any]]:
        """获取关节状态（兼容 2.x 全部 `group` 与 `field` 选项）。

        group: `'all'` / `'head'` / `'waist'` / `'arm'` / `'left_arm'` / `'right_arm'` / `'detail'`
        field: `'motor_position'` / `'motor_velocity'` / `'motor_effort'` / `'motor_torque'`
        """
        self._check_alive()
        valid_groups = ("all", "head", "waist", "arm", "left_arm", "right_arm", "detail")
        valid_fields = ("motor_position", "motor_velocity", "motor_effort", "motor_torque")
        if group not in valid_groups:
            raise ValueError(f"不支持的 group='{group}'，可选: {valid_groups}")
        if field not in valid_fields:
            raise ValueError(f"不支持的 field='{field}'，可选: {valid_fields}")

        raw_dict = self._robot.get_joint_states()
        if group == "detail":
            return raw_dict

        name_to_val = {s["name"]: float(s[field]) for s in raw_dict["states"]}
        if group == "head":
            return [name_to_val[n] for n in self.HEAD_JOINT_ORDER if n in name_to_val]
        if group == "waist":
            return [name_to_val[n] for n in self.WAIST_JOINT_ORDER if n in name_to_val]
        if group == "left_arm":
            return [name_to_val[n] for n in self.LEFT_ARM_JOINT_ORDER if n in name_to_val]
        if group == "right_arm":
            return [name_to_val[n] for n in self.RIGHT_ARM_JOINT_ORDER if n in name_to_val]
        if group == "arm":
            return [name_to_val[n] for n in self.ARM_JOINT_ORDER if n in name_to_val]
        return [float(s[field]) for s in raw_dict["states"]]

    def get_hand_joint_state(
        self, side: str = "both", field: str = "motor_position"
    ) -> Union[List[float], Dict[str, Any]]:
        """获取夹爪 / 灵巧手关节状态。

        注意：G2 实机若仅接入单侧末端执行器，底层 `get_end_state()` 可能抛出
        `No end state message found`，此时仍可直接用 `move_end_effector_joint()` 或
        `move_hand_joint(left_position=...)` 控制已接入的那一侧。
        """
        self._check_alive()
        valid_sides = ("left", "right", "both", "detail")
        valid_fields = ("motor_position", "motor_velocity", "motor_effort", "motor_torque")
        if side not in valid_sides:
            raise ValueError(f"不支持的 side='{side}'，可选: {valid_sides}")
        if field not in valid_fields:
            raise ValueError(f"不支持的 field='{field}'，可选: {valid_fields}")

        try:
            raw_dict = self._robot.get_end_state()
        except RuntimeError as exc:
            status = self.get_whole_body_status(["left_end_model", "right_end_model"])
            raise RuntimeError(
                f"读取末端状态失败（left_end_model={status.get('left_end_model')!r}, "
                f"right_end_model={status.get('right_end_model')!r}；若仅接入单侧夹爪，"
                f"底层 end_state 主题可能未发布）: {exc}"
            ) from exc

        if side == "detail":
            return raw_dict

        left_vals = [float(s[field]) for s in raw_dict["left_end_state"]["end_states"]]
        right_vals = [float(s[field]) for s in raw_dict["right_end_state"]["end_states"]]
        if side == "left":
            return left_vals
        if side == "right":
            return right_vals
        return {"left": left_vals, "right": right_vals}

    def get_end_force_state(self) -> Dict[str, Any]:
        """[GDK 4.2.7 新增] 获取末端触觉 / 六维力传感器状态字典。"""
        self._check_alive()
        return self._robot.get_end_force_state()

    def get_ee_pose_state(
        self, side: str = "both", target: str = "arm", field: str = "pose"
    ) -> Union[List[float], Dict[str, Any]]:
        """获取末端法兰（`'arm'`）或工具根部（`'tool'`）在 `base_link` 下的 7D 位姿 `[x,y,z,qx,qy,qz,qw]`。"""
        self._check_alive()
        valid_sides = ("left", "right", "both")
        valid_targets = ("arm", "tool")
        valid_fields = ("pose", "position", "orientation", "detail")
        if side not in valid_sides:
            raise ValueError(f"side 仅支持 {valid_sides}")
        if target not in valid_targets:
            raise ValueError(f"target 仅支持 {valid_targets}")
        if field not in valid_fields:
            raise ValueError(f"field 仅支持 {valid_fields}")

        status = self._robot.get_motion_control_status()
        if field == "detail":
            return {
                "frame_names": list(status.frame_names),
                "frame_poses": [
                    [
                        float(p.position.x),
                        float(p.position.y),
                        float(p.position.z),
                        float(p.orientation.x),
                        float(p.orientation.y),
                        float(p.orientation.z),
                        float(p.orientation.w),
                    ]
                    for p in status.frame_poses
                ],
                "error_code": int(status.error_code),
                "error_msg": str(status.error_msg),
            }

        frame_map = {
            ("left", "arm"): "arm_l_end_link",
            ("right", "arm"): "arm_r_end_link",
            ("left", "tool"): "left_tool",
            ("right", "tool"): "right_tool",
        }
        pose_by_name = dict(zip(status.frame_names, status.frame_poses))

        def extract(s: str) -> List[float]:
            fname = frame_map[(s, target)]
            if fname not in pose_by_name:
                raise RuntimeError(
                    f"运动控制状态中未找到坐标系 '{fname}'，当前可用: {list(pose_by_name.keys())}"
                )
            p = pose_by_name[fname]
            pos = [float(p.position.x), float(p.position.y), float(p.position.z)]
            ori = [
                float(p.orientation.x),
                float(p.orientation.y),
                float(p.orientation.z),
                float(p.orientation.w),
            ]
            if field == "position":
                return pos
            if field == "orientation":
                return ori
            return pos + ori

        if side == "both":
            return {"left": extract("left"), "right": extract("right")}
        return extract(side)

    def get_motion_control_status(self) -> Dict[str, Any]:
        """[GDK 4.2.7 新增] 获取完整运动控制状态（含错误码、控制模式、碰撞对与末端外力扰动）。"""
        self._check_alive()
        st = self._robot.get_motion_control_status()
        return {
            "error_code": int(st.error_code),
            "error_msg": str(st.error_msg),
            "control_mode": int(st.control_mode),
            "frame_names": list(st.frame_names),
            "collision_pairs_1": list(st.collision_pairs_1),
            "collision_pairs_2": list(st.collision_pairs_2),
            "arm_disturbance_force": list(st.arm_disturbance_force),
        }

    def get_whole_body_status(
        self, attr_list: Optional[List[str]] = None
    ) -> Dict[str, Any]:
        """获取整机状态字典（末端型号、急停、软急停、导航模式等）。"""
        self._check_alive()
        raw = self._robot.get_whole_body_status()
        if attr_list is None:
            return dict(raw)
        missing = [k for k in attr_list if k not in raw]
        if missing:
            raise ValueError(f"整机状态中不存在属性: {missing}，可用键: {list(raw.keys())}")
        return {k: raw[k] for k in attr_list}

    def get_chassis_power_state(
        self, attr_list: Optional[List[str]] = None
    ) -> Dict[str, Any]:
        """获取底盘电源与电池状态（电量 SOC、健康度 SOH、电压、温度、急停踏板等）。"""
        self._check_alive()
        st = self._robot.get_chassis_power_state()
        batteries = []
        for b in st.battery_states:
            batteries.append(
                {
                    "soc": float(b.battery_soc),
                    "soh": float(b.battery_soh),
                    "voltage": float(b.battery_output_voltage),
                    "current": float(b.battery_output_current),
                    "temperature": float(b.battery_temperature),
                    "charging_status": b.battery_charging_status,
                }
            )
        info = {
            "timestamp": int(st.timestamp),
            "battery_states": batteries,
            "charge_plug_insert_state": st.charge_plug_insert_state,
            "charge_plug_input_voltage": float(st.charge_plug_input_voltage),
            "charge_plug_input_current": float(st.charge_plug_input_current),
            "chassis_power_board_temperature": float(st.chassis_power_board_temperature),
            "chassis_power_board_fault_state": st.chassis_power_board_fault_state,
            "emergency_stop_pedal_state": st.emergency_stop_pedal_state,
            "emergency_stop_pedal_fault_state": st.emergency_stop_pedal_fault_state,
        }
        if attr_list is None:
            return info
        return {k: getattr(st, k) if not k in info else info[k] for k in attr_list}

    def get_chest_power_state(
        self, attr_list: Optional[List[str]] = None
    ) -> Dict[str, Any]:
        """获取胸部电源与上肢电机供电状态。"""
        self._check_alive()
        st = self._robot.get_chest_power_state()
        default_keys = [
            "chest_power_board_power_state",
            "chest_power_board_temperature",
            "chest_power_board_fault_state",
            "emergency_stop_button_req",
            "left_arm_power_state",
            "right_arm_power_state",
            "left_arm_brake_enable_state",
            "right_arm_brake_enable_state",
            "waist_pitch_motor_power_state",
            "waist_yaw_motor_power_state",
            "head_yaw_motor_power_state",
            "head_pitch_motor_power_state",
            "head_roll_motor_power_state",
        ]
        keys = default_keys if attr_list is None else attr_list
        return {k: getattr(st, k) for k in keys}

    # ===================== 4. 故障清除与运控参数配置（GDK 4.2.7 新增） =====================

    def clear_hal_error(self) -> int:
        """[GDK 4.2.7 新增] 清除硬件抽象层（HAL）错误。"""
        self._check_alive()
        return int(self._robot.clear_hal_error())

    def clear_motion_control_error(self) -> int:
        """[GDK 4.2.7 新增] 清除运控错误。"""
        self._check_alive()
        return int(self._robot.clear_motion_control_error())

    def set_control_mode(self, control_mode: int) -> int:
        """[GDK 4.2.7 新增] 切换运控模式。"""
        self._check_alive()
        return int(self._robot.set_control_mode(int(control_mode)))

    def get_tcp_transform(self) -> Dict[str, Dict[str, List[float]]]:
        """[GDK 4.2.7 新增] 读取左右臂当前 TCP 工具偏移（位置 m + ZYX 欧拉角 rad）。"""
        self._check_alive()
        t = self._robot.get_tcp_transform()
        return {
            "left_arm": {
                "position": list(t.left_arm.position),
                "euler_zyx": list(t.left_arm.euler_zyx),
            },
            "right_arm": {
                "position": list(t.right_arm.position),
                "euler_zyx": list(t.right_arm.euler_zyx),
            },
        }

    def set_tcp_transform(
        self,
        left_pos: Optional[Sequence[float]] = None,
        left_euler_zyx: Optional[Sequence[float]] = None,
        right_pos: Optional[Sequence[float]] = None,
        right_euler_zyx: Optional[Sequence[float]] = None,
    ) -> int:
        """[GDK 4.2.7 新增] 设置左右臂 TCP 偏移（未传的一侧保留原值）。"""
        self._check_alive()
        tf = self._robot.get_tcp_transform()
        if left_pos is not None:
            tf.left_arm.position = [float(v) for v in left_pos]
        if left_euler_zyx is not None:
            tf.left_arm.euler_zyx = [float(v) for v in left_euler_zyx]
        if right_pos is not None:
            tf.right_arm.position = [float(v) for v in right_pos]
        if right_euler_zyx is not None:
            tf.right_arm.euler_zyx = [float(v) for v in right_euler_zyx]
        return int(self._robot.set_tcp_transform(tf))

    def get_payload(self) -> Dict[str, Dict[str, Any]]:
        """[GDK 4.2.7 新增] 获取左右臂当前负载参数（质量、质心、惯量）。"""
        self._check_alive()
        p = self._robot.get_payload()
        return {
            "left_arm": {
                "mass": float(p.left_arm.mass),
                "center_of_mass": list(p.left_arm.center_of_mass),
                "inertia": list(p.left_arm.inertia),
            },
            "right_arm": {
                "mass": float(p.right_arm.mass),
                "center_of_mass": list(p.right_arm.center_of_mass),
                "inertia": list(p.right_arm.inertia),
            },
        }

    def set_payload(
        self,
        left_mass: Optional[float] = None,
        left_com: Optional[Sequence[float]] = None,
        left_inertia: Optional[Sequence[float]] = None,
        right_mass: Optional[float] = None,
        right_com: Optional[Sequence[float]] = None,
        right_inertia: Optional[Sequence[float]] = None,
    ) -> int:
        """[GDK 4.2.7 新增] 设置左右臂负载参数（未传字段保留当前值）。"""
        self._check_alive()
        p = self._robot.get_payload()
        if left_mass is not None:
            p.left_arm.mass = float(left_mass)
        if left_com is not None:
            p.left_arm.center_of_mass = [float(v) for v in left_com]
        if left_inertia is not None:
            p.left_arm.inertia = [float(v) for v in left_inertia]
        if right_mass is not None:
            p.right_arm.mass = float(right_mass)
        if right_com is not None:
            p.right_arm.center_of_mass = [float(v) for v in right_com]
        if right_inertia is not None:
            p.right_arm.inertia = [float(v) for v in right_inertia]
        return int(self._robot.set_payload(p))

    def get_collision_detection_config(self) -> Dict[str, Any]:
        """[GDK 4.2.7 新增] 读取碰撞检测配置。"""
        self._check_alive()
        cfg = self._robot.get_collision_detection_config()
        return {
            "is_enabled": bool(cfg.is_enabled),
            "sensitivity": int(cfg.sensitivity),
            "checkout_timeout_ms": int(cfg.checkout_timeout_ms),
        }

    def set_collision_detection_config(
        self,
        is_enabled: bool,
        sensitivity: Optional[int] = None,
        checkout_timeout_ms: Optional[int] = None,
    ) -> int:
        """[GDK 4.2.7 新增] 修改碰撞检测开关与灵敏度。"""
        self._check_alive()
        cfg = self._robot.get_collision_detection_config()
        cfg.is_enabled = bool(is_enabled)
        if sensitivity is not None:
            cfg.sensitivity = int(sensitivity)
        if checkout_timeout_ms is not None:
            cfg.checkout_timeout_ms = int(checkout_timeout_ms)
        return int(self._robot.set_collision_detection_config(cfg))

    def get_joint_impedance(self) -> List[Dict[str, float]]:
        """[GDK 4.2.7 新增] 读取当前关节阻抗参数列表。"""
        self._check_alive()
        return [
            {"kp": float(i.kp), "kv": float(i.kv), "ki": float(i.ki)}
            for i in self._robot.get_joint_impedance()
        ]

    def get_cartesian_impedance(self) -> List[Dict[str, float]]:
        """[GDK 4.2.7 新增] 读取当前笛卡尔阻抗参数列表。"""
        self._check_alive()
        return [
            {"kp": float(i.kp), "kv": float(i.kv), "ki": float(i.ki)}
            for i in self._robot.get_cartesian_impedance()
        ]

    def motion_plan_request(
        self,
        robot_actions: list,
        robot_link: str = "base_link",
        move_type: str = "INTERP_JOINT_SPACE",
        **kwargs,
    ):
        """[GDK 4.2.7 新增] 透传底层 `motion_plan_request`（支持关节/笛卡尔空间避障规划）。"""
        self._check_alive()
        return self._robot.motion_plan_request(
            robot_actions, robot_link=robot_link, move_type=move_type, **kwargs
        )

    # ===================== 5. 关节阻塞点位控制 =====================

    def move_multi_joints(
        self,
        joint_names: Sequence[str],
        positions: Sequence[float],
        velocities: Union[float, Sequence[float]] = 0.3,
        life_time: float = 1.0,
        detail: bool = False,
    ) -> str:
        """多关节同步点位控制（含限位校验）。"""
        self._check_alive()
        names = list(joint_names)
        pos = [float(v) for v in positions]
        self._check_joint_limit(names, pos)
        vel = self._normalize_velocities(velocities, len(names))

        req = agibot_gdk.JointControlReq()
        req.life_time = float(life_time)
        req.joint_names = names
        req.joint_positions = pos
        req.joint_velocities = vel
        ret = self._robot.joint_control_request(req)
        if ret != 0:
            raise RuntimeError(f"多关节控制下发失败，返回码: {ret}")
        return f"多关节({len(names)}轴)下发完成" if not detail else f"多关节下发完成: {names}"

    def move_head_joint(
        self,
        positions: Sequence[float],
        velocities: Union[float, Sequence[float]] = 0.5,
    ) -> str:
        """头部 3 轴点位控制。"""
        self._check_alive()
        pos = [float(v) for v in positions]
        self._check_joint_limit(self.HEAD_JOINT_ORDER, pos)
        vel = self._normalize_velocities(velocities, len(self.HEAD_JOINT_ORDER))
        ret = self._robot.move_head_joint(pos, vel)
        if ret != 0:
            raise RuntimeError(f"头部点位控制失败，返回码: {ret}")
        return "头部点位控制下发完成"

    def move_waist_joint(
        self,
        positions: Sequence[float],
        velocities: Union[float, Sequence[float]] = 0.3,
    ) -> str:
        """腰部 5 轴点位控制。"""
        self._check_alive()
        pos = [float(v) for v in positions]
        self._check_joint_limit(self.WAIST_JOINT_ORDER, pos)
        vel = self._normalize_velocities(velocities, len(self.WAIST_JOINT_ORDER))
        ret = self._robot.move_waist_joint(pos, vel)
        if ret != 0:
            raise RuntimeError(f"腰部点位控制失败，返回码: {ret}")
        return "腰部点位控制下发完成"

    def move_arm_joint(
        self,
        positions: Sequence[float],
        control_group: int = 0,
        velocities: Union[float, Sequence[float]] = 0.5,
    ) -> str:
        """手臂点位控制：`control_group` 0=左臂(7轴), 1=右臂(7轴), 2=双臂(14轴)。"""
        self._check_alive()
        if control_group == 0:
            names = self.LEFT_ARM_JOINT_ORDER
        elif control_group == 1:
            names = self.RIGHT_ARM_JOINT_ORDER
        elif control_group == 2:
            names = self.ARM_JOINT_ORDER
        else:
            raise ValueError(f"control_group 仅支持 0(左臂)/1(右臂)/2(双臂)，收到: {control_group}")
        pos = [float(v) for v in positions]
        self._check_joint_limit(names, pos)
        vel = self._normalize_velocities(velocities, len(names))
        ret = self._robot.move_arm_joint(pos, vel, int(control_group))
        if ret != 0:
            raise RuntimeError(f"手臂点位控制失败(group={control_group})，返回码: {ret}")
        return f"手臂点位控制(group={control_group})下发完成"

    # ===================== 6. 夹爪 / 灵巧手控制（适配 OP3 与单侧安装） =====================

    def _parse_and_validate_hand_target(
        self, side: str, ee_type: str, pos_input: Union[str, Sequence[float]]
    ) -> List[float]:
        if not ee_type or ee_type not in self.VALID_EE_TYPE:
            raise RuntimeError(
                f"{side} 末端执行器型号无效或未连接: {ee_type!r}，支持型号: {sorted(self.VALID_EE_TYPE)}"
            )
        if isinstance(pos_input, str):
            if pos_input not in ("open", "close"):
                raise ValueError(f"{side} 字符串目标仅支持 'open' / 'close'，收到: {pos_input!r}")
            preset = self.EE_DEFAULT_POSE[ee_type]
            target = list(preset[pos_input] if ee_type in self.EE_GRIPPER_LIMIT else preset[side][pos_input])
        elif isinstance(pos_input, (list, tuple)):
            target = [float(v) for v in pos_input]
        else:
            raise TypeError(f"{side} 目标仅支持 None / 'open' / 'close' / list[float]")

        expected_cnt = self.EE_TYPE_JOINT_NUM[ee_type]
        if len(target) != expected_cnt:
            raise ValueError(f"{side} ({ee_type}) 需要 {expected_cnt} 个关节值，收到 {len(target)} 个")

        if ee_type in self.EE_GRIPPER_LIMIT:
            lim = self.EE_GRIPPER_LIMIT[ee_type]
            for idx, val in enumerate(target):
                if not (lim["min"] <= val <= lim["max"]):
                    raise ValueError(
                        f"{side} ({ee_type}) 第 {idx} 关节 {val:.4f} 超限 [{lim['min']}, {lim['max']}]"
                    )
        else:
            lim_table = (
                self.EE_O10T2_JOINT_LIMIT[side]
                if ee_type == "o10_t2"
                else self.EE_O12T2_JOINT_LIMIT[side]
            )
            for idx, val in enumerate(target):
                lim = lim_table[idx]
                if not (lim["min"] <= val <= lim["max"]):
                    raise ValueError(
                        f"{side} ({ee_type}) 第 {idx} 关节 {val:.4f} 超限 [{lim['min']:.4f}, {lim['max']:.4f}]"
                    )
        return target

    def move_end_effector_joint(
        self,
        side: str,
        position: Union[str, Sequence[float]],
        velocity: Union[float, Sequence[float]] = 1.0,
    ) -> str:
        """[GDK 4.2.7 推荐] 单侧末端执行器控制（支持 OP3 / OmniPicker / 大寰 / 灵巧手）。

        优势：直接调用 GDK 4.2.7 `move_end_effector_joint`，不要求对侧夹爪在线，
        也不依赖 `get_end_state()`。
        """
        self._check_alive()
        if side not in ("left", "right"):
            raise ValueError(f"side 仅支持 'left' 或 'right'，收到: {side!r}")
        status = self.get_whole_body_status([f"{side}_end_model"])
        ee_type = status[f"{side}_end_model"]
        target = self._parse_and_validate_hand_target(side, ee_type, position)
        vel = self._normalize_velocities(velocity, len(target))
        group = "left_tool" if side == "left" else "right_tool"
        ret = self._robot.move_end_effector_joint(target, vel, group)
        if ret != 0:
            raise RuntimeError(f"{group} ({ee_type}) 控制失败，返回码: {ret}")
        return f"{group} ({ee_type}) 下发完成 -> {target}"

    def move_hand_joint(
        self,
        left_position: Optional[Union[str, Sequence[float]]] = None,
        right_position: Optional[Union[str, Sequence[float]]] = None,
        velocity: Union[float, Sequence[float]] = 1.0,
        use_gdk4_api: bool = True,
    ) -> str:
        """末端夹爪 / 灵巧手控制（支持单左、单右、双手；兼容 2.x 调用方式）。

        改进：
        - 仅校验需要控制的那一侧型号（不再因为对侧未插夹爪而报错）。
        - 默认使用 GDK 4.2.7 `move_end_effector_joint()`，避免 2.x `move_ee_pos()` 的状态冲突。
        """
        self._check_alive()
        if left_position is None and right_position is None:
            raise ValueError("left_position 与 right_position 不可同时为 None")

        status = self.get_whole_body_status(["left_end_model", "right_end_model"])
        logs: List[str] = []

        if use_gdk4_api:
            if left_position is not None:
                logs.append(self.move_end_effector_joint("left", left_position, velocity))
            if right_position is not None:
                logs.append(self.move_end_effector_joint("right", right_position, velocity))
            return " ; ".join(logs)

        # 兼容旧版 move_ee_pos 路径
        def build_req(group_str: str, typ: str, pose: List[float]):
            req = agibot_gdk.JointStates()
            req.group = group_str
            req.target_type = typ
            req.nums = len(pose)
            states = []
            for v in pose:
                js = agibot_gdk.JointState()
                js.position = v
                states.append(js)
            req.states = states
            return req

        if left_position is not None:
            l_type = status["left_end_model"]
            l_tgt = self._parse_and_validate_hand_target("left", l_type, left_position)
            ret = self._robot.move_ee_pos(build_req("left_tool", l_type, l_tgt))
            if ret != 0:
                raise RuntimeError(f"left_tool move_ee_pos 失败，返回码: {ret}")
            logs.append(f"left_tool({l_type}) 完成")
        if right_position is not None:
            r_type = status["right_end_model"]
            r_tgt = self._parse_and_validate_hand_target("right", r_type, right_position)
            ret = self._robot.move_ee_pos(build_req("right_tool", r_type, r_tgt))
            if ret != 0:
                raise RuntimeError(f"right_tool move_ee_pos 失败，返回码: {ret}")
            logs.append(f"right_tool({r_type}) 完成")
        return " ; ".join(logs)

    # ===================== 7. 高频伺服线性插值控制 =====================

    def _compute_servo_steps(
        self,
        start_pos: Sequence[float],
        target_pos: Sequence[float],
        control_period: float,
        joint_max_vel: float,
    ) -> int:
        if control_period <= 0:
            raise ValueError(f"control_period 必须 > 0，收到: {control_period}")
        if joint_max_vel <= 0:
            raise ValueError(f"joint_max_vel 必须 > 0，收到: {joint_max_vel}")
        max_delta = max((abs(t - s) for s, t in zip(start_pos, target_pos)), default=0.0)
        if max_delta < 1e-6:
            return 1
        duration = max_delta / float(joint_max_vel)
        return max(1, int(math.ceil(duration / float(control_period))))

    def move_multi_joints_servo(
        self,
        joint_names: Sequence[str],
        positions: Sequence[float],
        control_period: float = 0.01,
        enable_low_latency: bool = False,
        life_time: float = 0.05,
        joint_max_vel: float = 0.3,
    ) -> str:
        """多关节高频伺服线性插值控制（修复单步不到位与控频漂移）。"""
        self._check_alive()
        names = list(joint_names)
        target_pos = [float(v) for v in positions]
        self._check_joint_limit(names, target_pos)

        curr_map = self._get_joint_name_position_map()
        start_pos = [curr_map[n] for n in names]
        total_steps = self._compute_servo_steps(start_pos, target_pos, control_period, joint_max_vel)

        next_tick = time.monotonic()
        for step in range(1, total_steps + 1):
            t = step / total_steps
            interp = self._joint_linear_interp(start_pos, target_pos, t)
            req = agibot_gdk.JointServoControlReq()
            req.life_time = float(life_time)
            req.control_period = float(control_period)
            req.joint_names = names
            req.joint_positions = interp
            ret = self._robot.joint_servo_control(req, bool(enable_low_latency))
            if ret != 0:
                raise RuntimeError(f"多关节伺服第 {step}/{total_steps} 步失败，返回码: {ret}")
            next_tick += control_period
            self._sleep_until(next_tick)
        return f"多关节伺服插值轨迹执行完成（{total_steps} 步）"

    def move_head_joint_servo(
        self,
        positions: Sequence[float],
        control_period: float = 0.01,
        enable_low_latency: bool = False,
        life_time: float = 0.05,
        joint_max_vel: float = 0.5,
    ) -> str:
        """头部 3 轴高频伺服线性插值控制。"""
        self._check_alive()
        target_pos = [float(v) for v in positions]
        self._check_joint_limit(self.HEAD_JOINT_ORDER, target_pos)
        start_pos = self.get_joint_states(group="head", field="motor_position")
        total_steps = self._compute_servo_steps(start_pos, target_pos, control_period, joint_max_vel)

        next_tick = time.monotonic()
        for step in range(1, total_steps + 1):
            interp = self._joint_linear_interp(start_pos, target_pos, step / total_steps)
            ret = self._robot.move_head_joint_servo(interp, float(control_period), bool(enable_low_latency))
            if ret != 0:
                raise RuntimeError(f"头部伺服第 {step}/{total_steps} 步失败，返回码: {ret}")
            next_tick += control_period
            self._sleep_until(next_tick)
        return "头部伺服插值轨迹执行完成"

    def move_waist_joint_servo(
        self,
        positions: Sequence[float],
        control_period: float = 0.01,
        enable_low_latency: bool = False,
        life_time: float = 0.05,
        joint_max_vel: float = 0.3,
    ) -> str:
        """腰部 5 轴高频伺服线性插值控制。"""
        self._check_alive()
        target_pos = [float(v) for v in positions]
        self._check_joint_limit(self.WAIST_JOINT_ORDER, target_pos)
        start_pos = self.get_joint_states(group="waist", field="motor_position")
        total_steps = self._compute_servo_steps(start_pos, target_pos, control_period, joint_max_vel)

        next_tick = time.monotonic()
        for step in range(1, total_steps + 1):
            interp = self._joint_linear_interp(start_pos, target_pos, step / total_steps)
            ret = self._robot.move_waist_joint_servo(interp, float(control_period), bool(enable_low_latency))
            if ret != 0:
                raise RuntimeError(f"腰部伺服第 {step}/{total_steps} 步失败，返回码: {ret}")
            next_tick += control_period
            self._sleep_until(next_tick)
        return "腰部伺服插值轨迹执行完成"

    def move_arm_joint_servo(
        self,
        positions: Sequence[float],
        control_group: int = 0,
        control_period: float = 0.01,
        enable_low_latency: bool = False,
        life_time: float = 0.05,
        joint_max_vel: float = 0.3,
    ) -> str:
        """手臂高频伺服线性插值控制：`control_group` 0=左臂, 1=右臂, 2=双臂。"""
        self._check_alive()
        if control_group == 0:
            names, group_key = self.LEFT_ARM_JOINT_ORDER, "left_arm"
        elif control_group == 1:
            names, group_key = self.RIGHT_ARM_JOINT_ORDER, "right_arm"
        elif control_group == 2:
            names, group_key = self.ARM_JOINT_ORDER, "arm"
        else:
            raise ValueError(f"control_group 仅支持 0/1/2，收到: {control_group}")

        target_pos = [float(v) for v in positions]
        self._check_joint_limit(names, target_pos)
        start_pos = self.get_joint_states(group=group_key, field="motor_position")
        total_steps = self._compute_servo_steps(start_pos, target_pos, control_period, joint_max_vel)

        next_tick = time.monotonic()
        for step in range(1, total_steps + 1):
            interp = self._joint_linear_interp(start_pos, target_pos, step / total_steps)
            ret = self._robot.move_arm_joint_servo(
                interp, float(control_period), int(control_group), bool(enable_low_latency)
            )
            if ret != 0:
                raise RuntimeError(f"手臂伺服第 {step}/{total_steps} 步失败，返回码: {ret}")
            next_tick += control_period
            self._sleep_until(next_tick)
        return f"手臂伺服插值轨迹执行完成(group={control_group})"

    def move_hand_joint_servo(
        self,
        left_position: Optional[Union[str, Sequence[float]]] = None,
        right_position: Optional[Union[str, Sequence[float]]] = None,
        control_period: float = 0.01,
        enable_low_latency: bool = False,
        velocity: float = 1.0,
    ) -> str:
        """手部 / 夹爪伺服控制（GDK 4.2.7 下直接路由到更稳定的 `move_hand_joint`）。"""
        return self.move_hand_joint(
            left_position=left_position,
            right_position=right_position,
            velocity=velocity,
            use_gdk4_api=True,
        )

    def move_arm_hand_joint_servo(
        self,
        left_arm: Optional[Sequence[float]] = None,
        right_arm: Optional[Sequence[float]] = None,
        left_hand: Optional[Union[str, Sequence[float]]] = None,
        right_hand: Optional[Union[str, Sequence[float]]] = None,
        control_period: float = 0.01,
        enable_low_latency: bool = False,
        life_time: float = 0.05,
        joint_max_vel: float = 0.3,
    ) -> str:
        """手臂与末端协同控制：先伺服插值手臂，再平滑下发末端目标（或同时仅控制其中一部分）。"""
        self._check_alive()
        if all(x is None for x in (left_arm, right_arm, left_hand, right_hand)):
            raise ValueError("left_arm/right_arm/left_hand/right_hand 不能全部为 None")

        logs: List[str] = []
        if left_arm is not None and right_arm is not None:
            logs.append(
                self.move_arm_joint_servo(
                    list(left_arm) + list(right_arm),
                    control_group=2,
                    control_period=control_period,
                    enable_low_latency=enable_low_latency,
                    life_time=life_time,
                    joint_max_vel=joint_max_vel,
                )
            )
        elif left_arm is not None:
            logs.append(
                self.move_arm_joint_servo(
                    left_arm,
                    control_group=0,
                    control_period=control_period,
                    enable_low_latency=enable_low_latency,
                    life_time=life_time,
                    joint_max_vel=joint_max_vel,
                )
            )
        elif right_arm is not None:
            logs.append(
                self.move_arm_joint_servo(
                    right_arm,
                    control_group=1,
                    control_period=control_period,
                    enable_low_latency=enable_low_latency,
                    life_time=life_time,
                    joint_max_vel=joint_max_vel,
                )
            )

        if left_hand is not None or right_hand is not None:
            logs.append(
                self.move_hand_joint(left_position=left_hand, right_position=right_hand)
            )
        return " ; ".join(logs)

    # ===================== 8. 末端 7D 位姿伺服与偏移计算 =====================

    @staticmethod
    def _quat_angle_deg(q0: Sequence[float], q1: Sequence[float]) -> float:
        dot = abs(sum(a * b for a, b in zip(q0, q1)))
        dot = max(-1.0, min(1.0, dot))
        return math.degrees(2.0 * math.acos(dot))

    @staticmethod
    def _slerp_quat(q0: Sequence[float], q1: Sequence[float], t: float) -> List[float]:
        dot = sum(a * b for a, b in zip(q0, q1))
        q1_c = list(q1)
        if dot < 0.0:
            dot = -dot
            q1_c = [-v for v in q1_c]
        dot = max(-1.0, min(1.0, dot))
        if dot > 0.9995:
            res = [q0[i] + t * (q1_c[i] - q0[i]) for i in range(4)]
            norm = math.sqrt(sum(v * v for v in res)) or 1.0
            return [v / norm for v in res]
        theta0 = math.acos(dot)
        sin_t0 = math.sin(theta0)
        theta = theta0 * t
        s0 = math.cos(theta) - dot * math.sin(theta) / sin_t0
        s1 = math.sin(theta) / sin_t0
        return [s0 * q0[i] + s1 * q1_c[i] for i in range(4)]

    @classmethod
    def _build_pose_traj(
        cls, start_pose: Sequence[float], goal_pose: Sequence[float], steps: int
    ) -> List[List[float]]:
        if steps <= 1:
            return [list(goal_pose)]
        traj: List[List[float]] = []
        for i in range(1, steps + 1):
            t = i / steps
            xyz = [start_pose[k] + t * (goal_pose[k] - start_pose[k]) for k in range(3)]
            quat = cls._slerp_quat(start_pose[3:7], goal_pose[3:7], t)
            traj.append(xyz + quat)
        return traj

    def move_ee_pose(
        self,
        left_target: Optional[Sequence[float]] = None,
        right_target: Optional[Sequence[float]] = None,
        max_step_cm: Optional[float] = 0.1,
        total_duration: Optional[float] = None,
        target_frame: str = "arm",
        safe_max_dist_cm: float = 50.0,
        max_rot_step_deg: float = 1.0,
        group_override: Optional[str] = None,
    ) -> str:
        """末端 7D 位姿 `[x,y,z,qx,qy,qz,qw]` 50Hz 伺服控制。

        改进（对比 2.x）：
        - 新增 `max_rot_step_deg`（默认 1.0°/帧），避免纯原地旋转时单帧跳变。
        - 新增 `group_override`（支持全部 12 种 `EE_CONTROL_GROUP_MAP`，含腰部联动全身规划）。
        - 使用 `time.monotonic()` 稳定控频。
        """
        self._check_alive()
        if left_target is None and right_target is None:
            raise ValueError("left_target 与 right_target 不能同时为 None")
        if target_frame not in ("arm", "tool"):
            raise ValueError("target_frame 仅支持 'arm' 或 'tool'")

        rate_hz = 50.0
        step_dt = 1.0 / rate_hz
        cmd_lifetime = 0.04

        use_left = left_target is not None
        use_right = right_target is not None
        if group_override is not None:
            if group_override not in self.EE_CONTROL_GROUP_MAP:
                raise ValueError(
                    f"无效 group_override='{group_override}'，可选: {list(self.EE_CONTROL_GROUP_MAP.keys())}"
                )
            send_group = self.EE_CONTROL_GROUP_MAP[group_override]
        elif use_left and use_right:
            send_group = agibot_gdk.EndEffectorControlGroup.kBothArms
        elif use_left:
            send_group = agibot_gdk.EndEffectorControlGroup.kLeftArm
        else:
            send_group = agibot_gdk.EndEffectorControlGroup.kRightArm

        def calc_dist_cm(p1: Sequence[float], p2: Sequence[float]) -> float:
            return math.sqrt(sum((p2[k] - p1[k]) ** 2 for k in range(3))) * 100.0

        start_left = self.get_ee_pose_state("left", target=target_frame, field="pose") if use_left else None
        start_right = self.get_ee_pose_state("right", target=target_frame, field="pose") if use_right else None

        if use_left and len(left_target) != 7:
            raise ValueError("left_target 必须为 7 维 [x,y,z,qx,qy,qz,qw]")
        if use_right and len(right_target) != 7:
            raise ValueError("right_target 必须为 7 维 [x,y,z,qx,qy,qz,qw]")

        if use_left:
            d_l = calc_dist_cm(start_left, left_target)
            if d_l > safe_max_dist_cm:
                raise ValueError(f"左手平移距离 {d_l:.2f}cm 超出安全阈值 {safe_max_dist_cm}cm")
        if use_right:
            d_r = calc_dist_cm(start_right, right_target)
            if d_r > safe_max_dist_cm:
                raise ValueError(f"右手平移距离 {d_r:.2f}cm 超出安全阈值 {safe_max_dist_cm}cm")

        if max_step_cm is not None:
            if max_step_cm <= 0 or max_rot_step_deg <= 0:
                raise ValueError("max_step_cm 和 max_rot_step_deg 必须 > 0")
            steps_candidates = [1]
            if use_left:
                steps_candidates.append(int(math.ceil(calc_dist_cm(start_left, left_target) / max_step_cm)))
                steps_candidates.append(
                    int(math.ceil(self._quat_angle_deg(start_left[3:7], left_target[3:7]) / max_rot_step_deg))
                )
            if use_right:
                steps_candidates.append(int(math.ceil(calc_dist_cm(start_right, right_target) / max_step_cm)))
                steps_candidates.append(
                    int(math.ceil(self._quat_angle_deg(start_right[3:7], right_target[3:7]) / max_rot_step_deg))
                )
            total_step = max(steps_candidates)
        else:
            if total_duration is None or total_duration <= 0:
                raise ValueError("max_step_cm=None 时必须传入正数 total_duration")
            total_step = max(1, int(math.ceil(total_duration / step_dt)))

        traj_left = self._build_pose_traj(start_left, left_target, total_step) if use_left else None
        traj_right = self._build_pose_traj(start_right, right_target, total_step) if use_right else None

        next_tick = time.monotonic()
        for step_idx in range(total_step):
            req = agibot_gdk.EndEffectorPose()
            req.life_time = cmd_lifetime
            req.group = send_group
            if traj_left is not None:
                lp = traj_left[step_idx]
                req.left_end_effector_pose.position.x = lp[0]
                req.left_end_effector_pose.position.y = lp[1]
                req.left_end_effector_pose.position.z = lp[2]
                req.left_end_effector_pose.orientation.x = lp[3]
                req.left_end_effector_pose.orientation.y = lp[4]
                req.left_end_effector_pose.orientation.z = lp[5]
                req.left_end_effector_pose.orientation.w = lp[6]
            if traj_right is not None:
                rp = traj_right[step_idx]
                req.right_end_effector_pose.position.x = rp[0]
                req.right_end_effector_pose.position.y = rp[1]
                req.right_end_effector_pose.position.z = rp[2]
                req.right_end_effector_pose.orientation.x = rp[3]
                req.right_end_effector_pose.orientation.y = rp[4]
                req.right_end_effector_pose.orientation.z = rp[5]
                req.right_end_effector_pose.orientation.w = rp[6]
            ret = self._robot.end_effector_pose_control(req)
            if ret != 0:
                raise RuntimeError(f"末端位姿伺服第 {step_idx + 1}/{total_step} 步失败，返回码: {ret}")
            next_tick += step_dt
            self._sleep_until(next_tick)
        return f"末端位姿伺服轨迹下发完成（{total_step} 步）"

    def get_ee_by_offset(
        self,
        side: str,
        xyz_offset: Optional[Sequence[float]] = None,
        quat_offset: Optional[Sequence[float]] = None,
        target_frame: str = "arm",
    ) -> List[float]:
        """在当前末端 7D 位姿上叠加平移（米）和增量旋转四元数 `[qx,qy,qz,qw]`。"""
        self._check_alive()
        if side not in ("left", "right"):
            raise ValueError("side 仅支持 'left' 或 'right'")
        if target_frame not in ("arm", "tool"):
            raise ValueError("target_frame 仅支持 'arm' 或 'tool'")

        curr = self.get_ee_pose_state(side=side, target=target_frame, field="pose")
        dx, dy, dz = (0.0, 0.0, 0.0) if xyz_offset is None else tuple(float(v) for v in xyz_offset)
        if quat_offset is None:
            q_out = curr[3:7]
        else:
            ax, ay, az, aw = [float(v) for v in quat_offset]
            bx, by, bz, bw = curr[3:7]
            qx = aw * bx + ax * bw + ay * bz - az * by
            qy = aw * by - ax * bz + ay * bw + az * bx
            qz = aw * bz + ax * by - ay * bx + az * bw
            qw = aw * bw - ax * bx - ay * by - az * bz
            norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw) or 1.0
            q_out = [qx / norm, qy / norm, qz / norm, qw / norm]
        return [curr[0] + dx, curr[1] + dy, curr[2] + dz] + q_out

    # ===================== 9. 资源管理 =====================

    def release(self) -> None:
        if self._is_closed:
            return
        self._is_closed = True
        self._robot = None
        if self._gdk_handle is not None:
            self._gdk_handle.release()
            self._gdk_handle = None

    def close(self) -> None:
        self.release()

    def __enter__(self) -> "G2Robot":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.release()

    def __del__(self) -> None:
        try:
            self.release()
        except Exception:
            pass


if __name__ == "__main__":
    # 默认仅执行只读状态自检，不触发任何机械运动
    with G2Robot() as robot:
        wb = robot.get_whole_body_status(["left_end_model", "right_end_model", "left_arm_estop", "right_arm_estop"])
        mc = robot.get_motion_control_status()
        print("整机末端型号与急停:", wb)
        print("运控状态:", {"error_code": mc["error_code"], "error_msg": mc["error_msg"], "control_mode": mc["control_mode"]})
        print("头部关节(rad):", [round(v, 4) for v in robot.get_joint_states("head")])
        print("腰部关节(rad):", [round(v, 4) for v in robot.get_joint_states("waist")])
        print("左臂末端位姿:", [round(v, 4) for v in robot.get_ee_pose_state("left")])
        print("右臂末端位姿:", [round(v, 4) for v in robot.get_ee_pose_state("right")])
