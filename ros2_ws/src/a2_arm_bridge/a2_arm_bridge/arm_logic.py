"""Pure safety-gated control logic for AgileX PiPER robotic arm on Unitree A2."""

from dataclasses import dataclass, field
import math
from typing import Any, Dict, List, Optional, Sequence, Tuple


DEFAULT_JOINT_MIN_RAD: Tuple[float, ...] = (-2.618, 0.0, -2.967, -1.553, -1.553, -2.967)
DEFAULT_JOINT_MAX_RAD: Tuple[float, ...] = (2.618, 3.141, 0.0, 1.553, 1.553, 2.967)
DEFAULT_WORKSPACE_MIN_M: Tuple[float, float, float] = (0.05, -0.50, -0.10)
DEFAULT_WORKSPACE_MAX_M: Tuple[float, float, float] = (0.62, 0.50, 0.70)

DEFAULT_PRESETS: Tuple[Dict[str, Any], ...] = (
    {
        "name": "stow",
        "label": "折叠收拢",
        "joints_rad": [0.0, 0.05, -0.05, 0.0, 0.30, 0.0],
        "gripper_m": 0.0,
    },
    {
        "name": "ready",
        "label": "作业预备位",
        "joints_rad": [0.0, 0.85, -1.05, 0.0, 0.45, 0.0],
        "gripper_m": 0.03,
    },
    {
        "name": "zero",
        "label": "回零位",
        "joints_rad": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        "gripper_m": 0.0,
    },
)


def quat_to_euler_xyz(x: float, y: float, z: float, w: float) -> Tuple[float, float, float]:
    """Convert quaternion (x, y, z, w) to extrinsic XYZ Euler angles (roll, pitch, yaw) matching SciPy 'xyz'."""
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1e-12:
        return (0.0, 0.0, 0.0)
    x, y, z, w = x / norm, y / norm, z / norm, w / norm

    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return (roll, pitch, yaw)


def _clamp(val: float, low: float, high: float) -> Tuple[float, bool]:
    if not math.isfinite(val):
        return (low, True)
    if val < low:
        return (low, True)
    if val > high:
        return (high, True)
    return (val, False)


@dataclass
class ArmConfig:
    """Configuration limits and presets for PiPER arm safety bridge."""

    can_port: str = "can_piper"
    simulation_mode: bool = False
    feedback_timeout_sec: float = 2.0
    max_joint_speed_rad_s: float = 0.45
    max_xyz_speed_m_s: float = 0.12
    max_gripper_speed_m_s: float = 0.08
    max_xyz_step_m: float = 0.05
    max_joint_step_rad: float = 0.25
    joint_limits_min_rad: Tuple[float, ...] = DEFAULT_JOINT_MIN_RAD
    joint_limits_max_rad: Tuple[float, ...] = DEFAULT_JOINT_MAX_RAD
    gripper_min_m: float = 0.0
    gripper_max_m: float = 0.070
    workspace_min_xyz_m: Tuple[float, float, float] = DEFAULT_WORKSPACE_MIN_M
    workspace_max_xyz_m: Tuple[float, float, float] = DEFAULT_WORKSPACE_MAX_M
    presets: List[Dict[str, Any]] = field(
        default_factory=lambda: [dict(p, joints_rad=list(p["joints_rad"])) for p in DEFAULT_PRESETS]
    )

    def preset_map(self) -> Dict[str, Dict[str, Any]]:
        return {str(p["name"]): p for p in self.presets if "name" in p}


class ArmControllerCore:
    """Pure state machine, limits clamping and linear trajectory interpolator for PiPER."""

    def __init__(self, config: Optional[ArmConfig] = None):
        self.config = config or ArmConfig()
        self.enabled: bool = False
        self.estop_locked: bool = False
        self._external_estop: bool = False

        # Live hardware or simulated feedback
        self._has_joint_feedback: bool = self.config.simulation_mode
        self._has_pose_feedback: bool = self.config.simulation_mode
        self._has_status_feedback: bool = self.config.simulation_mode
        self._last_feedback_ts: float = 0.0

        self.feedback_joints: List[float] = (
            list(DEFAULT_PRESETS[0]["joints_rad"]) if self.config.simulation_mode else [0.0] * 6
        )
        self.feedback_gripper: float = 0.0
        self.feedback_pose: List[float] = (
            [0.22, 0.0, 0.18, 0.0, 1.57, 0.0] if self.config.simulation_mode else [0.0] * 6
        )

        self.ctrl_mode: int = 0
        self.arm_status: int = 0
        self.err_code: int = 0
        self.joint_limits_hit: List[bool] = [False] * 6
        self.comm_errors: List[bool] = [False] * 6

        # Interpolation targets
        self._active_mode: Optional[str] = None  # None | 'joint' | 'pose'
        self._joint_cmd: List[float] = list(self.feedback_joints)
        self._joint_target: List[float] = list(self.feedback_joints)
        self._pose_cmd: List[float] = list(self.feedback_pose)
        self._pose_target: List[float] = list(self.feedback_pose)
        self._gripper_cmd: float = self.feedback_gripper
        self._gripper_target: float = self.feedback_gripper

        self.last_cmd_id: str = ""
        self.last_ok: bool = True
        self.last_message: str = "就绪（未使能）"

    def is_connected(self, now: float) -> bool:
        if self.config.simulation_mode:
            return True
        if self._last_feedback_ts <= 0.0:
            return False
        return (now - self._last_feedback_ts) <= self.config.feedback_timeout_sec

    def update_joint_feedback(self, positions: Sequence[float], now: float) -> None:
        if len(positions) < 6:
            return
        self.feedback_joints = [float(positions[i]) for i in range(6)]
        if len(positions) >= 7:
            g, _ = _clamp(float(positions[6]), self.config.gripper_min_m, self.config.gripper_max_m)
            self.feedback_gripper = g
        self._has_joint_feedback = True
        self._last_feedback_ts = now

    def update_pose_feedback(
        self, x: float, y: float, z: float, qx: float, qy: float, qz: float, qw: float, now: float
    ) -> None:
        roll, pitch, yaw = quat_to_euler_xyz(qx, qy, qz, qw)
        self.feedback_pose = [float(x), float(y), float(z), roll, pitch, yaw]
        self._has_pose_feedback = True
        self._last_feedback_ts = now

    def update_arm_status(
        self,
        ctrl_mode: int,
        arm_status: int,
        err_code: int,
        joint_limits: Sequence[bool],
        comm_errors: Sequence[bool],
        now: float,
    ) -> None:
        self.ctrl_mode = int(ctrl_mode)
        self.arm_status = int(arm_status)
        self.err_code = int(err_code)
        self.joint_limits_hit = [bool(x) for x in list(joint_limits)[:6]] + [False] * max(0, 6 - len(joint_limits))
        self.comm_errors = [bool(x) for x in list(comm_errors)[:6]] + [False] * max(0, 6 - len(comm_errors))
        self._has_status_feedback = True
        self._last_feedback_ts = now

    def seed_targets_from_feedback(self) -> None:
        """Snap command/target buffers to current feedback without issuing a step jump."""
        self._active_mode = None
        self._joint_cmd = list(self.feedback_joints)
        self._joint_target = list(self.feedback_joints)
        self._pose_cmd = list(self.feedback_pose)
        self._pose_target = list(self.feedback_pose)
        self._gripper_cmd = self.feedback_gripper
        self._gripper_target = self.feedback_gripper

    def set_enabled_state(self, enabled: bool, message: str = "") -> None:
        self.enabled = bool(enabled)
        self.seed_targets_from_feedback()
        if enabled:
            if not self._external_estop:
                self.estop_locked = False
            self.last_message = message or "机械臂已上使能（默认保持当前位姿）"
        else:
            self.last_message = message or "机械臂已去使能"
        self.last_ok = True

    def on_estop(self, active: bool) -> Tuple[Optional[str], List[float], float]:
        """Handle chassis/arm estop: freeze target at current pose without disabling motors."""
        self._external_estop = bool(active)
        if active:
            self.estop_locked = True
            self.seed_targets_from_feedback()
            self.last_ok = True
            self.last_message = "🚨 急停冻结：已取消机械臂运动并锁定当前位置（未断使能防坠落）"
            if self.enabled and self._has_joint_feedback:
                return ("joint", list(self.feedback_joints), self.feedback_gripper)
            return (None, [], 0.0)
        self.estop_locked = False
        self.last_message = "急停信号已解除"
        return (None, [], 0.0)

    def _check_ready_for_motion(self, now: float) -> Optional[str]:
        if not self.is_connected(now):
            return f"PiPER CAN ({self.config.can_port}) 未连接或机械臂未上电"
        if not self.enabled:
            return "机械臂尚未使能，请先点击「上使能」"
        if self.estop_locked or self._external_estop:
            return "机械臂处于急停锁定，请先解除底盘急停并重新确认安全"
        return None

    def clamp_joints(self, joints: Sequence[float]) -> Tuple[List[float], bool]:
        clamped = []
        hit = False
        for i in range(6):
            val, was_clamped = _clamp(
                float(joints[i]),
                self.config.joint_limits_min_rad[i],
                self.config.joint_limits_max_rad[i],
            )
            clamped.append(val)
            hit = hit or was_clamped
        return clamped, hit

    def clamp_pose_xyz(self, pose: Sequence[float]) -> Tuple[List[float], bool]:
        out = [float(v) for v in pose[:6]]
        hit = False
        for i in range(3):
            val, was_clamped = _clamp(
                out[i],
                self.config.workspace_min_xyz_m[i],
                self.config.workspace_max_xyz_m[i],
            )
            out[i] = val
            hit = hit or was_clamped
        return out, hit

    def handle_command(self, cmd: Dict[str, Any], now: float) -> Dict[str, Any]:
        """Validate and queue a web/API arm command."""
        action = str(cmd.get("action", "")).strip().lower()
        cmd_id = str(cmd.get("cmd_id", ""))

        def finish(ok: bool, msg: str) -> Dict[str, Any]:
            self.last_cmd_id = cmd_id
            self.last_ok = ok
            self.last_message = msg
            return {"ok": ok, "message": msg, "cmd_id": cmd_id}

        if action == "stop":
            self.seed_targets_from_feedback()
            return finish(True, "已定姿停止机械臂当前运动（保持使能）")

        if action == "clear_estop":
            if self._external_estop:
                return finish(False, "底盘处于全局急停中，无法单独解除机械臂锁定")
            self.estop_locked = False
            self.seed_targets_from_feedback()
            return finish(True, "已解除机械臂运动锁定")

        err = self._check_ready_for_motion(now)
        if err:
            return finish(False, err)

        if action == "save_preset":
            # Teach: overwrite a preset with the posture currently reported by the arm. The node
            # persists the returned "saved_preset"; the preset itself is live from here on.
            preset_name = str(cmd.get("preset", "")).strip().lower()
            presets = self.config.preset_map()
            if preset_name not in presets:
                return finish(False, f"未知预设姿态: {preset_name}")
            if not self._has_joint_feedback:
                return finish(False, "尚未收到机械臂关节角反馈")
            if self._active_mode is not None:
                return finish(False, "机械臂运动中，请等待停止后再记录当前姿态")
            p = presets[preset_name]
            joints, hit = self.clamp_joints(self.feedback_joints)
            gripper, _ = _clamp(self.feedback_gripper, self.config.gripper_min_m, self.config.gripper_max_m)
            p["joints_rad"] = joints
            p["gripper_m"] = gripper
            label = p.get("label", preset_name)
            deg = " ".join(f"J{i + 1}={math.degrees(v):.1f}°" for i, v in enumerate(joints))
            suffix = "（反馈超出限位，已按限位记录）" if hit else ""
            res = finish(True, f"已将当前姿态记录为「{label}」：{deg}{suffix}")
            res["saved_preset"] = {"name": preset_name, "joints_rad": list(joints), "gripper_m": gripper}
            return res

        if action == "preset":
            preset_name = str(cmd.get("preset", "")).strip().lower()
            presets = self.config.preset_map()
            if preset_name not in presets:
                return finish(False, f"未知预设姿态: {preset_name}")
            if not self._has_joint_feedback:
                return finish(False, "尚未收到机械臂关节角反馈")
            p = presets[preset_name]
            target_j, hit = self.clamp_joints(p["joints_rad"])
            target_g, _ = _clamp(
                float(p.get("gripper_m", self.feedback_gripper)),
                self.config.gripper_min_m,
                self.config.gripper_max_m,
            )
            if self._active_mode != "joint":
                self._joint_cmd = list(self.feedback_joints)
                self._gripper_cmd = self.feedback_gripper
            self._joint_target = target_j
            self._gripper_target = target_g
            self._active_mode = "joint"
            label = p.get("label", preset_name)
            suffix = "（目标已限幅）" if hit else ""
            return finish(True, f"机械臂正平滑移动至「{label}」{suffix}")

        if action == "jog_joint":
            if not self._has_joint_feedback:
                return finish(False, "尚未收到机械臂关节角反馈")
            try:
                idx = int(cmd.get("joint"))
                delta = float(cmd.get("delta_rad", 0.0))
            except (TypeError, ValueError):
                return finish(False, "无效关节微调参数")
            if idx < 0 or idx >= 6 or not math.isfinite(delta):
                return finish(False, f"关节索引或步长越界: joint={idx}")
            delta, step_clamped = _clamp(delta, -self.config.max_joint_step_rad, self.config.max_joint_step_rad)
            if self._active_mode != "joint":
                self._joint_cmd = list(self.feedback_joints)
                self._joint_target = list(self.feedback_joints)
                self._gripper_cmd = self.feedback_gripper
                self._gripper_target = self.feedback_gripper
            candidate = list(self._joint_target)
            candidate[idx] += delta
            target_j, lim_hit = self.clamp_joints(candidate)
            self._joint_target = target_j
            self._active_mode = "joint"
            deg = math.degrees(target_j[idx])
            extra = "（已触达安全限位）" if (lim_hit or step_clamped) else ""
            return finish(True, f"J{idx + 1} 微调目标 {deg:.1f}°{extra}")

        if action == "jog_xyz":
            if not self._has_pose_feedback:
                return finish(False, "尚未收到末端位姿反馈")
            try:
                dx = float(cmd.get("dx", 0.0))
                dy = float(cmd.get("dy", 0.0))
                dz = float(cmd.get("dz", 0.0))
            except (TypeError, ValueError):
                return finish(False, "无效 XYZ 点动参数")
            if not all(math.isfinite(v) for v in (dx, dy, dz)):
                return finish(False, "XYZ 点动偏移含非法数值")
            dx, c1 = _clamp(dx, -self.config.max_xyz_step_m, self.config.max_xyz_step_m)
            dy, c2 = _clamp(dy, -self.config.max_xyz_step_m, self.config.max_xyz_step_m)
            dz, c3 = _clamp(dz, -self.config.max_xyz_step_m, self.config.max_xyz_step_m)
            if self._active_mode != "pose":
                self._pose_cmd = list(self.feedback_pose)
                self._pose_target = list(self.feedback_pose)
                self._gripper_cmd = self.feedback_gripper
                self._gripper_target = self.feedback_gripper
            candidate = list(self._pose_target)
            candidate[0] += dx
            candidate[1] += dy
            candidate[2] += dz
            target_p, ws_hit = self.clamp_pose_xyz(candidate)
            self._pose_target = target_p
            self._active_mode = "pose"
            extra = "（已到达安全工作空间边界）" if (ws_hit or c1 or c2 or c3) else ""
            return finish(
                True,
                f"末端点动目标 X={target_p[0]:.3f} Y={target_p[1]:.3f} Z={target_p[2]:.3f} m{extra}",
            )

        if action == "gripper":
            mode = str(cmd.get("mode", "")).strip().lower()
            if mode == "open":
                raw_g = self.config.gripper_max_m
            elif mode == "close":
                raw_g = self.config.gripper_min_m
            else:
                try:
                    raw_g = float(cmd.get("position_m"))
                except (TypeError, ValueError):
                    return finish(False, "无效夹爪开度参数")
            target_g, hit = _clamp(raw_g, self.config.gripper_min_m, self.config.gripper_max_m)
            if self._active_mode is None:
                if not self._has_joint_feedback:
                    return finish(False, "尚未收到机械臂反馈")
                self._joint_cmd = list(self.feedback_joints)
                self._joint_target = list(self.feedback_joints)
                self._gripper_cmd = self.feedback_gripper
                self._active_mode = "joint"
            self._gripper_target = target_g
            mm = target_g * 1000.0
            suffix = "（已限幅）" if hit else ""
            return finish(True, f"夹爪目标 {mm:.0f} mm{suffix}")

        return finish(False, f"不支持的机械臂动作: {action}")

    def tick(self, dt: float) -> Optional[Tuple[str, List[float], float]]:
        """Advance active interpolation trajectory by dt seconds and return output command."""
        if not self.enabled or self.estop_locked or self._external_estop or self._active_mode is None:
            return None
        dt = max(0.001, min(0.2, float(dt)))

        max_g = self.config.max_gripper_speed_m_s * dt
        dg = self._gripper_target - self._gripper_cmd
        if abs(dg) <= max_g:
            self._gripper_cmd = self._gripper_target
        else:
            self._gripper_cmd += math.copysign(max_g, dg)

        if self._active_mode == "joint":
            max_j = self.config.max_joint_speed_rad_s * dt
            diffs = [self._joint_target[i] - self._joint_cmd[i] for i in range(6)]
            max_diff = max(abs(d) for d in diffs)
            if max_diff <= max_j:
                self._joint_cmd = list(self._joint_target)
            else:
                scale = max_j / max_diff
                self._joint_cmd = [self._joint_cmd[i] + diffs[i] * scale for i in range(6)]

            if self.config.simulation_mode:
                self.feedback_joints = list(self._joint_cmd)
                self.feedback_gripper = self._gripper_cmd
                # Rough forward-kinematic visual feedback proxy for sim mode
                self.feedback_pose[0] = round(0.22 + 0.18 * math.sin(self.feedback_joints[1]), 4)
                self.feedback_pose[1] = round(0.20 * math.sin(self.feedback_joints[0]), 4)
                self.feedback_pose[2] = round(0.18 - 0.14 * math.sin(self.feedback_joints[2]), 4)

            if max_diff <= 1e-4 and abs(self._gripper_target - self._gripper_cmd) <= 1e-4:
                self._active_mode = None
            return ("joint", list(self._joint_cmd), self._gripper_cmd)

        if self._active_mode == "pose":
            max_p = self.config.max_xyz_speed_m_s * dt
            diffs = [self._pose_target[i] - self._pose_cmd[i] for i in range(3)]
            dist = math.sqrt(sum(d * d for d in diffs))
            if dist <= max_p:
                self._pose_cmd[0:3] = list(self._pose_target[0:3])
            else:
                scale = max_p / dist
                for i in range(3):
                    self._pose_cmd[i] += diffs[i] * scale
            self._pose_cmd[3:6] = list(self._pose_target[3:6])

            if self.config.simulation_mode:
                self.feedback_pose = list(self._pose_cmd)
                self.feedback_gripper = self._gripper_cmd

            if dist <= 1e-4 and abs(self._gripper_target - self._gripper_cmd) <= 1e-4:
                self._active_mode = None
            return ("pose", list(self._pose_cmd), self._gripper_cmd)

        return None

    def to_dict(self, now: float) -> Dict[str, Any]:
        connected = self.is_connected(now)
        return {
            "online": True,
            "connected": connected,
            "enabled": self.enabled,
            "busy": self._active_mode is not None,
            "estop_locked": self.estop_locked or self._external_estop,
            "simulation_mode": self.config.simulation_mode,
            "can_port": self.config.can_port,
            "ctrl_mode": self.ctrl_mode,
            "arm_status": self.arm_status,
            "err_code": self.err_code,
            "joint_limits_hit": list(self.joint_limits_hit),
            "comm_errors": list(self.comm_errors),
            "joints_rad": [round(v, 4) for v in self.feedback_joints],
            "joints_deg": [round(math.degrees(v), 1) for v in self.feedback_joints],
            "gripper_m": round(self.feedback_gripper, 4),
            "gripper_mm": round(self.feedback_gripper * 1000.0, 1),
            "end_pose": {
                "x": round(self.feedback_pose[0], 4),
                "y": round(self.feedback_pose[1], 4),
                "z": round(self.feedback_pose[2], 4),
                "roll": round(self.feedback_pose[3], 4),
                "pitch": round(self.feedback_pose[4], 4),
                "yaw": round(self.feedback_pose[5], 4),
            },
            "presets": [
                {
                    "name": str(p["name"]),
                    "label": str(p.get("label", p["name"])),
                    "joints_deg": [round(math.degrees(v), 1) for v in p["joints_rad"]],
                    "gripper_mm": round(float(p.get("gripper_m", 0.0)) * 1000.0, 1),
                }
                for p in self.config.presets
            ],
            "last_cmd_id": self.last_cmd_id,
            "last_ok": self.last_ok,
            "last_message": self.last_message,
        }
