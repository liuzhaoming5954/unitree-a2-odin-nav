"""Web console backend state & command coordinator for AgileX PiPER arm via a2_arm_bridge."""

import json
import threading
import time
from typing import Callable, Dict, Optional, Tuple


DEFAULT_PRESETS = (
    {"name": "stow", "label": "折叠收拢"},
    {"name": "ready", "label": "作业预备位"},
    {"name": "zero", "label": "回零位"},
)


class ArmController:
    """Thread-safe interface between HTTP handlers and /a2/arm/* ROS 2 bridge endpoints."""

    def __init__(
        self,
        call_enable_fn: Optional[Callable[[bool], Tuple[bool, str]]] = None,
        call_stop_fn: Optional[Callable[[], Tuple[bool, str]]] = None,
        publish_cmd_fn: Optional[Callable[[str], None]] = None,
        state_timeout_sec: float = 2.5,
    ):
        self._call_enable_fn = call_enable_fn or (lambda enable: (False, "机械臂控制未绑定 ROS 2"))
        self._call_stop_fn = call_stop_fn or (lambda: (False, "机械臂控制未绑定 ROS 2"))
        self._publish_cmd_fn = publish_cmd_fn or (lambda payload: None)
        self.state_timeout_sec = float(state_timeout_sec)

        self._lock = threading.Lock()
        self._seq = 0
        self._state: Optional[dict] = None
        self._last_state_at: float = 0.0
        self._last_action_message: str = "等待机械臂状态…"

    def bind(
        self,
        call_enable_fn: Callable[[bool], Tuple[bool, str]],
        call_stop_fn: Callable[[], Tuple[bool, str]],
        publish_cmd_fn: Callable[[str], None],
    ) -> None:
        with self._lock:
            self._call_enable_fn = call_enable_fn
            self._call_stop_fn = call_stop_fn
            self._publish_cmd_fn = publish_cmd_fn

    def update_state_json(self, raw_json: str, now: Optional[float] = None) -> None:
        try:
            parsed = json.loads(raw_json)
            if not isinstance(parsed, dict):
                return
        except Exception:
            return
        ts = time.monotonic() if now is None else float(now)
        with self._lock:
            self._state = parsed
            self._last_state_at = ts

    def get_status(self, now: Optional[float] = None) -> dict:
        ts = time.monotonic() if now is None else float(now)
        with self._lock:
            st = dict(self._state) if self._state is not None else None
            last_at = self._last_state_at
            fallback_msg = self._last_action_message

        age = (ts - last_at) if last_at > 0.0 else None
        online = bool(st is not None and age is not None and age <= self.state_timeout_sec)
        if not online:
            return {
                "online": False,
                "connected": False,
                "enabled": False,
                "busy": False,
                "estop_locked": False,
                "simulation_mode": False,
                "can_port": "can_piper",
                "err_code": 0,
                "joints_deg": [0.0] * 6,
                "gripper_mm": 0.0,
                "end_pose": {"x": 0.0, "y": 0.0, "z": 0.0, "roll": 0.0, "pitch": 0.0, "yaw": 0.0},
                "presets": [dict(p) for p in DEFAULT_PRESETS],
                "age_sec": round(age, 2) if age is not None else None,
                "last_message": fallback_msg if age is None else "机械臂状态超时（请检查 a2_arm_bridge）",
            }

        st["online"] = True
        st["age_sec"] = round(age, 2)
        return st

    def set_enable(self, enable: bool) -> dict:
        want = bool(enable)
        with self._lock:
            fn = self._call_enable_fn
        ok, msg = fn(want)
        with self._lock:
            self._last_action_message = str(msg)
        return {"ok": bool(ok), "message": str(msg), "arm": self.get_status()}

    def stop(self) -> dict:
        with self._lock:
            fn = self._call_stop_fn
        ok, msg = fn()
        with self._lock:
            self._last_action_message = str(msg)
        return {"ok": bool(ok), "message": str(msg), "arm": self.get_status()}

    def execute_command(self, req: dict, now: Optional[float] = None) -> dict:
        if not isinstance(req, dict):
            return {"ok": False, "message": "无效请求体"}
        action = str(req.get("action", "")).strip().lower()
        if action not in (
            "preset", "save_preset", "jog_xyz", "jog_joint", "jog_joint_hold", "jog_xyz_hold", "gripper", "stop", "clear_estop"
        ):
            return {"ok": False, "message": f"不支持的机械臂命令: {action}"}

        if action == "stop":
            return self.stop()

        status = self.get_status(now=now)
        if not status["online"]:
            return {"ok": False, "message": "机械臂控制桥接未在线（启动时请附加 --with-arm）", "arm": status}
        # Releasing a press-and-hold jog must reach the bridge even while the arm is disabled or estop-locked
        releasing = action in ("jog_joint_hold", "jog_xyz_hold") and not bool(req.get("hold", False))
        if not releasing:
            if not status.get("connected"):
                return {"ok": False, "message": "PiPER CAN 未连接或机械臂未上电", "arm": status}
            if action != "clear_estop" and not status.get("enabled"):
                return {"ok": False, "message": "机械臂未使能，请先点击「上使能」", "arm": status}
            if action != "clear_estop" and status.get("estop_locked"):
                return {"ok": False, "message": "机械臂处于急停锁定，请先解除急停", "arm": status}
        if action == "save_preset":
            name = str(req.get("preset", "")).strip().lower()
            known = {str(p.get("name", "")).lower() for p in status.get("presets") or []}
            if name not in known:
                return {"ok": False, "message": f"未知预设姿态: {name}", "arm": status}

        payload = dict(req)
        payload["action"] = action
        with self._lock:
            self._seq += 1
            cmd_id = f"arm-{self._seq}"
            payload["cmd_id"] = cmd_id
            pub = self._publish_cmd_fn
        pub(json.dumps(payload, ensure_ascii=False))
        msg = "已下发机械臂指令"
        with self._lock:
            self._last_action_message = msg
        return {"ok": True, "cmd_id": cmd_id, "message": msg, "arm": self.get_status(now=now)}
