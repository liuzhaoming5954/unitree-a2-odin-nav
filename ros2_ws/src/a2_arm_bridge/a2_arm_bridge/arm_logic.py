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
    jog_hold_timeout_sec: float = 0.3  # press-and-hold jog stops when no keepalive arrives for this long
    jog_hold_max_tracking_error_rad: float = 0.10  # ... or once a held joint trails its command by this angle
    jog_hold_max_tracking_error_m: float = 0.05  # ... likewise for the end pose of a held XYZ jog, in meters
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

        # Press-and-hold jog while held: {"kind": "joint"|"xyz", "index", "dir", "speed", "press_id", "left"}
        self._hold: Optional[Dict[str, Any]] = None
        self._hold_ended: Dict[str, int] = {}  # per kind: newest press_id whose keepalives are to be ignored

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
        """Snap command/target buffers to current feedback without issuing a step jump.

        Also drops a press-and-hold jog: every caller (stop, estop, enable change) ends manual motion.
        """
        self._active_mode = None
        self._hold = None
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

    def _handle_jog_hold(self, cmd: Dict[str, Any], now: float, finish) -> Dict[str, Any]:
        """Press-and-hold jog: one joint (``jog_joint_hold``) or the end pose along one axis (``jog_xyz_hold``).

        Request: {"joint" | "axis", "dir", "hold"[, "speed_rad_s" | "speed_m_s"][, "press_id"]}.

        ``hold: true`` starts a hold or refreshes its dead-man timer (the web console repeats it while the
        button is pressed); ``hold: false`` ends it. The bridge advances the motion itself, so it never
        depends on how fast commands arrive, and it stops by itself once they stop. ``press_id`` orders the
        two: a keepalive of a press that is already over is ignored even if it arrives late. A press is over
        once it was released or once the bridge ended it for a physical reason (joint limit, blocked joint,
        workspace edge, end pose that stopped following).
        """
        kind = "xyz" if str(cmd.get("action", "")).strip().lower() == "jog_xyz_hold" else "joint"
        req, err = self._hold_request(cmd, kind)
        if err:
            return finish(False, err)
        index, direction, press_id = req["index"], req["dir"], req["press_id"]

        if not req["on"]:
            # Release must get through even while the arm is disabled or estop-locked
            active = self._hold
            self._mark_press_ended(kind, press_id)
            if (
                active is None
                or active["kind"] != kind
                or (press_id is not None and active["press_id"] is not None and press_id < active["press_id"])
            ):
                return finish(True, "当前没有需要停止的按住点动")
            self._hold = None
            return finish(True, f"{self._hold_label(active)} 按住点动已停止")

        ended = self._hold_ended.get(kind)
        if press_id is not None and ended is not None and press_id <= ended:
            # Not recorded: "why did this hold end" (joint limit, blocked joint) must stay on screen
            return finish(True, "该次按住已结束，忽略后续保活", record=False)

        err = self._check_ready_for_motion(now)
        if err:
            if self._hold is not None:
                self.seed_targets_from_feedback()  # cannot continue: park the command where the arm is
            return finish(False, err)
        if not (self._has_joint_feedback if kind == "joint" else self._has_pose_feedback):
            return finish(False, "尚未收到机械臂关节角反馈" if kind == "joint" else "尚未收到末端位姿反馈")
        active = self._hold
        if active is not None and (active["kind"] != kind or active["index"] != index or active["dir"] != direction):
            return finish(False, f"已有 {self._hold_label(active)} 在按住点动，请先松开")

        speed = req["speed"]  # absent: the configured maximum for a new hold, unchanged for a keepalive
        if active is None:
            # Takes over from any other motion and starts from where the arm actually is
            self.seed_targets_from_feedback()
            if speed is None:
                speed = self.config.max_joint_speed_rad_s if kind == "joint" else self.config.max_xyz_speed_m_s
            self._hold = {"kind": kind, "index": index, "dir": direction, "speed": speed, "press_id": press_id, "left": 0.0}
            self._active_mode = "joint" if kind == "joint" else "pose"
        else:
            if speed is not None:
                active["speed"] = speed
            active["press_id"] = press_id
        self._hold["left"] = self.config.jog_hold_timeout_sec
        return finish(True, f"{self._hold_label(self._hold)} 按住点动中（{'+' if direction > 0 else '-'}）")

    def _hold_request(self, cmd: Dict[str, Any], kind: str) -> Tuple[Optional[Dict[str, Any]], Optional[str]]:
        """Validate a hold request into {"index", "dir", "on", "speed", "press_id"}, or an error."""
        joint = kind == "joint"
        try:
            index = int(cmd.get("joint" if joint else "axis"))
            direction = int(cmd.get("dir"))
            press_id = cmd.get("press_id")
            press_id = None if press_id is None else int(press_id)
            speed = cmd.get("speed_rad_s" if joint else "speed_m_s")
            speed = None if speed is None else float(speed)
        except (TypeError, ValueError):
            return None, "无效按住点动参数"
        if index < 0 or index >= (6 if joint else 3) or direction not in (-1, 1):
            if joint:
                return None, f"关节索引或方向越界: joint={index}, dir={direction}"
            return None, f"坐标轴索引或方向越界: axis={index}, dir={direction}"
        if speed is not None and (not math.isfinite(speed) or speed <= 0.0):
            return None, "无效按住点动速度"
        if speed is not None:
            speed = min(speed, self.config.max_joint_speed_rad_s if joint else self.config.max_xyz_speed_m_s)
        return {"index": index, "dir": direction, "on": bool(cmd.get("hold")), "speed": speed, "press_id": press_id}, None

    @staticmethod
    def _hold_label(hold: Dict[str, Any]) -> str:
        return f"J{hold['index'] + 1}" if hold["kind"] == "joint" else f"末端{'XYZ'[hold['index']]}"

    def _mark_press_ended(self, kind: str, press_id: Optional[int]) -> None:
        """Keepalives of this press are ignored from now on (also when it ends without an active hold)."""
        if press_id is not None:
            self._hold_ended[kind] = max(self._hold_ended.get(kind, press_id), press_id)

    def _end_hold(self, message: str, ok: bool = True, press_id: Optional[int] = None) -> None:
        """Drop the press-and-hold jog; the arm keeps the last commanded position.

        Without ``press_id`` the hold may resume with its next keepalive (after a keepalive timeout);
        with it the press is over for good, so a button that is still held cannot restart it.
        """
        if self._hold is not None:
            self._mark_press_ended(self._hold["kind"], press_id)
        self._hold = None
        self.last_ok = ok
        self.last_message = message

    def _sync_sim_feedback(self) -> None:
        """Simulation only: pretend the arm instantly reached the commanded joints (rough FK pose proxy)."""
        self.feedback_joints = list(self._joint_cmd)
        self.feedback_gripper = self._gripper_cmd
        self.feedback_pose[0] = round(0.22 + 0.18 * math.sin(self.feedback_joints[1]), 4)
        self.feedback_pose[1] = round(0.20 * math.sin(self.feedback_joints[0]), 4)
        self.feedback_pose[2] = round(0.18 - 0.14 * math.sin(self.feedback_joints[2]), 4)

    def _tick_hold(self, dt: float) -> None:
        """Advance the held jog by one control step; ends the hold on timeout, limit or tracking error."""
        hold = self._hold
        hold["left"] -= dt
        if hold["left"] < -1e-9:
            self._end_hold("按住点动保活超时，已自动停止（请检查网络或刷新页面）", ok=False)
            return
        if hold["kind"] == "joint":
            self._tick_hold_joint(hold, dt)
        else:
            self._tick_hold_xyz(hold, dt)

    def _tick_hold_joint(self, hold: Dict[str, Any], dt: float) -> None:
        joint = hold["index"]
        candidate = list(self._joint_cmd)
        candidate[joint] += hold["dir"] * hold["speed"] * dt
        command, limit_hit = self.clamp_joints(candidate)
        if abs(self.feedback_joints[joint] - command[joint]) > self.config.jog_hold_max_tracking_error_rad:
            # The arm stopped following (blocked or stalled): return the command to the real position
            self._end_hold(f"J{joint + 1} 跟随偏差过大，已停止按住点动（请检查是否受阻）", ok=False, press_id=hold["press_id"])
            self.seed_targets_from_feedback()
            return
        self._joint_cmd = command
        self._joint_target = list(command)
        if self.config.simulation_mode:
            self._sync_sim_feedback()
        if limit_hit:
            self._end_hold(f"J{joint + 1} 已到达限位，按住点动结束", press_id=hold["press_id"])

    def _tick_hold_xyz(self, hold: Dict[str, Any], dt: float) -> None:
        axis = hold["index"]
        name = self._hold_label(hold)
        previous = self._pose_cmd[axis]
        # Only the edge ahead limits the motion: from outside the box the end effector may come back in,
        # and the axes that are not being jogged stay where they are instead of being pulled onto the box
        if hold["dir"] > 0:
            edge = self.config.workspace_max_xyz_m[axis]
            step = min(previous + hold["speed"] * dt, edge)
        else:
            edge = self.config.workspace_min_xyz_m[axis]
            step = max(previous - hold["speed"] * dt, edge)
        if not math.isfinite(step):
            self._end_hold(f"{name} 位置反馈无效，已停止按住点动", ok=False, press_id=hold["press_id"])
            self.seed_targets_from_feedback()
            return
        if hold["dir"] * (step - previous) <= 0.0:
            # Already at (or beyond) the edge: nothing left to gain, and no jump back onto it
            self._end_hold(f"{name} 已到达工作空间边界，按住点动结束", press_id=hold["press_id"])
            return
        if abs(self.feedback_pose[axis] - step) > self.config.jog_hold_max_tracking_error_m:
            # The end pose stopped following (blocked, stalled or unreachable): return to where it is
            self._end_hold(f"{name} 跟随偏差过大，已停止按住点动（请检查是否受阻）", ok=False, press_id=hold["press_id"])
            self.seed_targets_from_feedback()
            return
        self._pose_cmd[axis] = step
        self._pose_target = list(self._pose_cmd)
        if self.config.simulation_mode:
            self.feedback_pose = list(self._pose_cmd)
            self.feedback_gripper = self._gripper_cmd
        if step == edge:
            self._end_hold(f"{name} 已到达工作空间边界，按住点动结束", press_id=hold["press_id"])

    def handle_command(self, cmd: Dict[str, Any], now: float) -> Dict[str, Any]:
        """Validate and queue a web/API arm command."""
        action = str(cmd.get("action", "")).strip().lower()
        cmd_id = str(cmd.get("cmd_id", ""))

        def finish(ok: bool, msg: str, record: bool = True) -> Dict[str, Any]:
            if record:  # record=False keeps the message that explains the current state on screen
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

        if action in ("jog_joint_hold", "jog_xyz_hold"):
            return self._handle_jog_hold(cmd, now, finish)

        err = self._check_ready_for_motion(now)
        if err:
            return finish(False, err)

        if action in ("preset", "jog_joint", "jog_xyz") and self._hold is not None:
            return finish(False, "按住点动中，请先松开再执行其他运动")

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

        hold = self._hold
        if hold is not None:
            self._tick_hold(dt)
            if self._hold is not None:
                if hold["kind"] == "joint":
                    return ("joint", list(self._joint_cmd), self._gripper_cmd)
                return ("pose", list(self._pose_cmd), self._gripper_cmd)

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
                self._sync_sim_feedback()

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
        hold = self._hold
        return {
            "online": True,
            "connected": connected,
            "enabled": self.enabled,
            "busy": self._active_mode is not None,
            "jog_joint_hold": {"joint": hold["index"], "dir": hold["dir"]} if hold and hold["kind"] == "joint" else None,
            "jog_xyz_hold": {"axis": hold["index"], "dir": hold["dir"]} if hold and hold["kind"] == "xyz" else None,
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
