"""ROS 2 node wrapping AgileX PiPER driver with interpolation, workspace clamping and estop interlock."""

import json
import os
import threading
import time
from typing import Any, Dict, List, Optional

from geometry_msgs.msg import Pose
from piper_msgs.msg import PiperStatusMsg, PosCmd
from piper_msgs.srv import Enable
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

from a2_arm_bridge.arm_logic import (
    ArmConfig,
    ArmControllerCore,
    DEFAULT_JOINT_MAX_RAD,
    DEFAULT_JOINT_MIN_RAD,
    DEFAULT_PRESETS,
    DEFAULT_WORKSPACE_MAX_M,
    DEFAULT_WORKSPACE_MIN_M,
)
from a2_arm_bridge import preset_store


class A2ArmBridgeNode(Node):
    """Bridges /a2/arm/* control interfaces to /piper/* driver topics safely."""

    def __init__(self, presets_file: Optional[str] = None) -> None:
        super().__init__("a2_arm_bridge")
        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.RLock()

        self.declare_parameter("can_port", "can_piper")
        self.declare_parameter("piper_ns", "/piper")
        self.declare_parameter("simulation_mode", False)
        self.declare_parameter("control_rate_hz", 50.0)
        self.declare_parameter("state_publish_hz", 10.0)
        self.declare_parameter("feedback_timeout_sec", 2.0)
        self.declare_parameter("max_joint_speed_rad_s", 0.45)
        self.declare_parameter("max_xyz_speed_m_s", 0.12)
        self.declare_parameter("max_gripper_speed_m_s", 0.08)
        self.declare_parameter("max_xyz_step_m", 0.05)
        self.declare_parameter("max_joint_step_rad", 0.25)
        self.declare_parameter("jog_hold_timeout_sec", 0.3)
        self.declare_parameter("jog_hold_max_tracking_error_rad", 0.10)
        self.declare_parameter("jog_hold_max_tracking_error_m", 0.05)
        self.declare_parameter("joint_limits_min_rad", list(DEFAULT_JOINT_MIN_RAD))
        self.declare_parameter("joint_limits_max_rad", list(DEFAULT_JOINT_MAX_RAD))
        self.declare_parameter("gripper_min_m", 0.0)
        self.declare_parameter("gripper_max_m", 0.070)
        self.declare_parameter("workspace_min_xyz_m", list(DEFAULT_WORKSPACE_MIN_M))
        self.declare_parameter("workspace_max_xyz_m", list(DEFAULT_WORKSPACE_MAX_M))
        self.declare_parameter("presets_json", json.dumps(DEFAULT_PRESETS, ensure_ascii=False))
        self.declare_parameter("presets_file", "")

        presets_raw = self.get_parameter("presets_json").value
        try:
            presets = json.loads(str(presets_raw)) if presets_raw else list(DEFAULT_PRESETS)
        except Exception as exc:
            self.get_logger().warn(f"Invalid presets_json ({exc}); falling back to defaults")
            presets = [dict(p, joints_rad=list(p["joints_rad"])) for p in DEFAULT_PRESETS]

        # Robot-local store for postures taught from the web console ("设为当前姿态")
        self._presets_file = (
            presets_file if presets_file is not None else str(self.get_parameter("presets_file").value)
        ).strip()
        if self._presets_file:
            try:
                presets = preset_store.merge_presets(presets, preset_store.load_overrides(self._presets_file))
            except ValueError as exc:
                self.get_logger().warn(f"Ignoring taught presets ({exc}); using configured defaults")

        cfg = ArmConfig(
            can_port=str(self.get_parameter("can_port").value),
            simulation_mode=bool(self.get_parameter("simulation_mode").value),
            feedback_timeout_sec=float(self.get_parameter("feedback_timeout_sec").value),
            max_joint_speed_rad_s=float(self.get_parameter("max_joint_speed_rad_s").value),
            max_xyz_speed_m_s=float(self.get_parameter("max_xyz_speed_m_s").value),
            max_gripper_speed_m_s=float(self.get_parameter("max_gripper_speed_m_s").value),
            max_xyz_step_m=float(self.get_parameter("max_xyz_step_m").value),
            max_joint_step_rad=float(self.get_parameter("max_joint_step_rad").value),
            jog_hold_timeout_sec=float(self.get_parameter("jog_hold_timeout_sec").value),
            jog_hold_max_tracking_error_rad=float(self.get_parameter("jog_hold_max_tracking_error_rad").value),
            jog_hold_max_tracking_error_m=float(self.get_parameter("jog_hold_max_tracking_error_m").value),
            joint_limits_min_rad=tuple(float(x) for x in self.get_parameter("joint_limits_min_rad").value),
            joint_limits_max_rad=tuple(float(x) for x in self.get_parameter("joint_limits_max_rad").value),
            gripper_min_m=float(self.get_parameter("gripper_min_m").value),
            gripper_max_m=float(self.get_parameter("gripper_max_m").value),
            workspace_min_xyz_m=tuple(float(x) for x in self.get_parameter("workspace_min_xyz_m").value),
            workspace_max_xyz_m=tuple(float(x) for x in self.get_parameter("workspace_max_xyz_m").value),
            presets=presets,
        )
        self.core = ArmControllerCore(cfg)
        self._piper_ns = "/" + str(self.get_parameter("piper_ns").value).strip("/")
        self._control_hz = max(10.0, float(self.get_parameter("control_rate_hz").value))
        self._state_hz = max(1.0, float(self.get_parameter("state_publish_hz").value))

        # Publishers to PiPER driver
        self._joint_pub = self.create_publisher(JointState, f"{self._piper_ns}/joint_ctrl_single", 10)
        self._pos_pub = self.create_publisher(PosCmd, f"{self._piper_ns}/pos_cmd", 10)
        self._enable_client = self.create_client(
            Enable, f"{self._piper_ns}/enable_srv", callback_group=self._cb_group
        )

        # Subscriptions from PiPER driver & chassis estop
        self.create_subscription(JointState, f"{self._piper_ns}/joint_states_single", self._on_joint_states, 10)
        self.create_subscription(Pose, f"{self._piper_ns}/end_pose", self._on_end_pose, 10)
        self.create_subscription(PiperStatusMsg, f"{self._piper_ns}/arm_status", self._on_arm_status, 10)
        self.create_subscription(Bool, "/emergency_stop", self._on_estop, 10)
        self.create_subscription(String, "/a2/arm/command", self._on_command, 10)

        # High-level interfaces for web_console
        self._state_pub = self.create_publisher(String, "/a2/arm/state", 10)
        self.create_service(SetBool, "/a2/arm/enable", self._srv_enable, callback_group=self._cb_group)
        self.create_service(Trigger, "/a2/arm/stop", self._srv_stop, callback_group=self._cb_group)

        self._last_tick = time.monotonic()
        self.create_timer(1.0 / self._control_hz, self._on_control_timer)
        self.create_timer(1.0 / self._state_hz, self._publish_state)

        self.get_logger().info(
            f"a2_arm_bridge started: can={cfg.can_port} piper_ns={self._piper_ns} "
            f"sim={cfg.simulation_mode} rate={self._control_hz:.1f}Hz "
            f"presets_file={self._presets_file or '(disabled)'}"
        )

    def _on_joint_states(self, msg: JointState) -> None:
        with self._lock:
            self.core.update_joint_feedback(msg.position, time.monotonic())

    def _on_end_pose(self, msg: Pose) -> None:
        with self._lock:
            self.core.update_pose_feedback(
                msg.position.x,
                msg.position.y,
                msg.position.z,
                msg.orientation.x,
                msg.orientation.y,
                msg.orientation.z,
                msg.orientation.w,
                time.monotonic(),
            )

    def _on_arm_status(self, msg: PiperStatusMsg) -> None:
        limits = [
            msg.joint_1_angle_limit,
            msg.joint_2_angle_limit,
            msg.joint_3_angle_limit,
            msg.joint_4_angle_limit,
            msg.joint_5_angle_limit,
            msg.joint_6_angle_limit,
        ]
        comms = [
            msg.communication_status_joint_1,
            msg.communication_status_joint_2,
            msg.communication_status_joint_3,
            msg.communication_status_joint_4,
            msg.communication_status_joint_5,
            msg.communication_status_joint_6,
        ]
        with self._lock:
            self.core.update_arm_status(msg.ctrl_mode, msg.arm_status, msg.err_code, limits, comms, time.monotonic())

    def _on_estop(self, msg: Bool) -> None:
        with self._lock:
            mode, values, gripper = self.core.on_estop(bool(msg.data))
        if mode == "joint":
            self._emit_joint_cmd(values, gripper)
        self._publish_state()

    def _on_command(self, msg: String) -> None:
        try:
            cmd = json.loads(msg.data)
            if not isinstance(cmd, dict):
                return
        except Exception as exc:
            self.get_logger().warn(f"Invalid /a2/arm/command JSON: {exc}")
            return
        with self._lock:
            res = self.core.handle_command(cmd, time.monotonic())
        if res.get("ok") and res.get("saved_preset"):
            self._persist_taught_preset(res["saved_preset"])  # file I/O stays outside the lock
        self._publish_state()

    def _persist_taught_preset(self, preset: Dict[str, Any]) -> None:
        """Save a taught posture; a failing store only downgrades the ack, the preset stays active."""
        note = "（未配置 presets_file，重启后失效）"
        failed = False
        if self._presets_file:
            try:
                preset_store.save_override(self._presets_file, preset)
                note = f"，已保存到 {os.path.basename(self._presets_file)}"
            except Exception as exc:
                self.get_logger().error(
                    f"Cannot save taught preset '{preset['name']}' to {self._presets_file}: {exc}"
                )
                note = "（保存失败，重启后失效，请检查日志）"
                failed = True
        with self._lock:
            self.core.last_message += note
            if failed:
                self.core.last_ok = False

    def _srv_enable(self, req: SetBool.Request, resp: SetBool.Response) -> SetBool.Response:
        want = bool(req.data)
        early_done = False
        with self._lock:
            now = time.monotonic()
            if not self.core.is_connected(now):
                resp.success = False
                resp.message = f"PiPER CAN ({self.core.config.can_port}) 未连接或机械臂未上电"
                self.core.last_ok = False
                self.core.last_message = resp.message
                early_done = True
            elif want and self.core._external_estop:
                resp.success = False
                resp.message = "底盘急停锁止中，请先解除急停再使能机械臂"
                self.core.last_ok = False
                self.core.last_message = resp.message
                early_done = True
            elif self.core.config.simulation_mode:
                self.core.set_enabled_state(want)
                resp.success = True
                resp.message = self.core.last_message
                early_done = True

        if early_done:
            self._publish_state()
            return resp

        if not self._enable_client.wait_for_service(timeout_sec=2.0):
            with self._lock:
                resp.success = False
                resp.message = f"服务 {self._piper_ns}/enable_srv 不可用"
                self.core.last_ok = False
                self.core.last_message = resp.message
            self._publish_state()
            return resp

        piper_req = Enable.Request()
        piper_req.enable_request = want
        future = self._enable_client.call_async(piper_req)
        deadline = time.monotonic() + 7.0
        while time.monotonic() < deadline and not future.done():
            time.sleep(0.02)

        if not future.done():
            with self._lock:
                resp.success = False
                resp.message = "调用 PiPER 使能服务超时"
                self.core.last_ok = False
                self.core.last_message = resp.message
            self._publish_state()
            return resp

        try:
            piper_res = future.result()
        except Exception as exc:
            with self._lock:
                resp.success = False
                resp.message = f"PiPER 使能服务异常: {exc}"
                self.core.last_ok = False
                self.core.last_message = resp.message
            self._publish_state()
            return resp

        ok = bool(piper_res and piper_res.enable_response)
        with self._lock:
            if ok:
                self.core.set_enabled_state(want)
                resp.success = True
                resp.message = self.core.last_message
            else:
                resp.success = False
                resp.message = "机械臂使能失败，请检查上电、急停按钮及 CAN 供电"
                self.core.last_ok = False
                self.core.last_message = resp.message
        self._publish_state()
        return resp

    def _srv_stop(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        with self._lock:
            res = self.core.handle_command({"action": "stop"}, time.monotonic())
            freeze = self.core.enabled and self.core._has_joint_feedback
            joints = list(self.core.feedback_joints)
            gripper = self.core.feedback_gripper
        if freeze:
            self._emit_joint_cmd(joints, gripper)
        resp.success = bool(res["ok"])
        resp.message = str(res["message"])
        self._publish_state()
        return resp

    def _emit_joint_cmd(self, joints: List[float], gripper: float) -> None:
        if self.core.config.simulation_mode:
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper"]
        msg.position = [float(v) for v in joints[:6]] + [float(gripper)]
        msg.velocity = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 30.0]
        msg.effort = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
        self._joint_pub.publish(msg)

    def _emit_pose_cmd(self, pose: List[float], gripper: float) -> None:
        if self.core.config.simulation_mode:
            return
        msg = PosCmd()
        msg.x, msg.y, msg.z = float(pose[0]), float(pose[1]), float(pose[2])
        msg.roll, msg.pitch, msg.yaw = float(pose[3]), float(pose[4]), float(pose[5])
        msg.gripper = float(gripper)
        msg.mode1 = 0
        msg.mode2 = 0
        self._pos_pub.publish(msg)

    def _on_control_timer(self) -> None:
        now = time.monotonic()
        with self._lock:
            dt = now - self._last_tick
            self._last_tick = now
            step = self.core.tick(dt)
        if step is None:
            return
        mode, values, gripper = step
        if mode == "joint":
            self._emit_joint_cmd(values, gripper)
        elif mode == "pose":
            self._emit_pose_cmd(values, gripper)

    def _publish_state(self) -> None:
        with self._lock:
            payload = self.core.to_dict(time.monotonic())
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self._state_pub.publish(msg)

    def freeze_on_shutdown(self) -> None:
        with self._lock:
            if self.core.enabled and self.core._has_joint_feedback:
                joints = list(self.core.feedback_joints)
                gripper = self.core.feedback_gripper
                self.core.seed_targets_from_feedback()
            else:
                joints = None
                gripper = 0.0
        if joints is not None:
            self._emit_joint_cmd(joints, gripper)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = A2ArmBridgeNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.freeze_on_shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
