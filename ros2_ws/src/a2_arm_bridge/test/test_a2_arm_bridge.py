import math
import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.launch_description_sources import PythonLaunchDescriptionSource

from a2_arm_bridge import preset_store
from a2_arm_bridge.arm_logic import (
    ArmConfig,
    ArmControllerCore,
    DEFAULT_JOINT_MAX_RAD,
    DEFAULT_JOINT_MIN_RAD,
    DEFAULT_PRESETS,
    quat_to_euler_xyz,
)


def _euler_xyz_to_quat(roll: float, pitch: float, yaw: float):
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def test_quat_to_euler_xyz_roundtrip():
    for rpy in ([0.0, 0.0, 0.0], [0.3, -0.5, 1.1], [-1.2, 0.7, -2.1], [0.0, 1.50, 0.4]):
        qx, qy, qz, qw = _euler_xyz_to_quat(*rpy)
        r, p, y = quat_to_euler_xyz(qx, qy, qz, qw)
        assert math.isclose(r, rpy[0], abs_tol=1e-6)
        assert math.isclose(p, rpy[1], abs_tol=1e-6)
        assert math.isclose(y, rpy[2], abs_tol=1e-6)


def test_starts_disabled_and_rejects_motion_until_enabled():
    cfg = ArmConfig(simulation_mode=False)
    core = ArmControllerCore(cfg)
    assert core.enabled is False

    res = core.handle_command({'action': 'preset', 'preset': 'stow'}, now=10.0)
    assert res['ok'] is False and '未连接' in res['message']

    core.update_joint_feedback([0.0] * 7, now=10.0)
    core.update_pose_feedback(0.25, 0.0, 0.25, 0.0, 0.0, 0.0, 1.0, now=10.0)
    res2 = core.handle_command({'action': 'preset', 'preset': 'stow'}, now=10.5)
    assert res2['ok'] is False and '未使能' in res2['message']


def test_preset_interpolates_smoothly_and_converges_in_sim():
    core = ArmControllerCore(ArmConfig(simulation_mode=True, max_joint_speed_rad_s=0.5))
    core.set_enabled_state(True)

    res = core.handle_command({'action': 'preset', 'preset': 'ready', 'cmd_id': 'c1'}, now=1.0)
    assert res['ok'] is True and res['cmd_id'] == 'c1'

    # First step must stay bounded by max_joint_speed * dt
    start_j2 = core.feedback_joints[1]
    step = core.tick(0.02)
    assert step is not None and step[0] == 'joint'
    assert abs(step[1][1] - start_j2) <= 0.5 * 0.02 + 1e-9

    for _ in range(200):
        core.tick(0.02)
    snap = core.to_dict(2.0)
    assert snap['busy'] is False
    assert math.isclose(snap['joints_rad'][1], 0.85, abs_tol=1e-3)
    assert math.isclose(snap['joints_rad'][2], -1.05, abs_tol=1e-3)


def test_joint_jog_and_workspace_xyz_clamping():
    core = ArmControllerCore(ArmConfig(simulation_mode=True, max_xyz_step_m=0.05, max_joint_step_rad=0.25))
    core.set_enabled_state(True)

    # Joint J3 upper limit is 0.0 and lower limit is DEFAULT_JOINT_MIN_RAD[2]
    core.feedback_joints[2] = DEFAULT_JOINT_MIN_RAD[2] + 0.02
    res = core.handle_command({'action': 'jog_joint', 'joint': 2, 'delta_rad': -0.20}, now=1.0)
    assert res['ok'] is True
    for _ in range(100):
        core.tick(0.02)
    assert core.feedback_joints[2] >= DEFAULT_JOINT_MIN_RAD[2] - 1e-6

    # Joint J1 step clamping & upper bound
    core.feedback_joints[0] = DEFAULT_JOINT_MAX_RAD[0]
    core.handle_command({'action': 'jog_joint', 'joint': 0, 'delta_rad': 0.5}, now=1.1)
    for _ in range(50):
        core.tick(0.02)
    assert core.feedback_joints[0] <= DEFAULT_JOINT_MAX_RAD[0] + 1e-6

    # Cartesian workspace boundary protection
    core.feedback_pose = [0.60, 0.0, 0.20, 0.0, 1.57, 0.0]
    res_xyz = core.handle_command({'action': 'jog_xyz', 'dx': 0.05, 'dy': 0.0, 'dz': 0.0}, now=1.2)
    assert res_xyz['ok'] is True and '边界' in res_xyz['message']
    for _ in range(100):
        core.tick(0.02)
    assert core.feedback_pose[0] <= 0.62 + 1e-6


def test_gripper_open_close_and_estop_holds_enabled():
    core = ArmControllerCore(ArmConfig(simulation_mode=True))
    core.set_enabled_state(True)

    assert core.handle_command({'action': 'gripper', 'mode': 'open'}, now=1.0)['ok'] is True
    for _ in range(80):
        core.tick(0.02)
    assert math.isclose(core.feedback_gripper, 0.070, abs_tol=1e-3)

    # Start preset move, then trigger emergency stop: must cancel motion but stay enabled
    core.handle_command({'action': 'preset', 'preset': 'ready'}, now=2.0)
    core.tick(0.02)
    mode, _, _ = core.on_estop(True)
    assert mode == 'joint'
    assert core.enabled is True
    assert core.estop_locked is True
    assert core.tick(0.02) is None

    blocked = core.handle_command({'action': 'jog_xyz', 'dx': 0.01}, now=2.5)
    assert blocked['ok'] is False

    core.on_estop(False)
    assert core.estop_locked is False


def test_a2_arm_launch_resolution():
    src = os.path.join(get_package_share_directory('a2_arm_bridge'), 'launch', 'a2_arm.launch.py')
    ld = PythonLaunchDescriptionSource(src).get_launch_description(LaunchContext())
    arg_names = [e.name for e in ld.entities if hasattr(e, 'name')]
    for req in ('simulation_mode', 'can_port', 'piper_ns', 'gripper_exist', 'params_file', 'presets_file'):
        assert req in arg_names


def test_ros_node_enable_and_stop_services_without_deadlock():
    import rclpy
    from rclpy.parameter import Parameter
    from std_srvs.srv import SetBool, Trigger
    from a2_arm_bridge.a2_arm_bridge_node import A2ArmBridgeNode

    rclpy.init()
    node = None
    try:
        node = A2ArmBridgeNode()
        node.set_parameters([Parameter('simulation_mode', Parameter.Type.BOOL, True)])
        node.core.config.simulation_mode = True
        node.core.set_enabled_state(False)

        req_en = SetBool.Request(data=True)
        res_en = node._srv_enable(req_en, SetBool.Response())
        assert res_en.success is True
        assert node.core.enabled is True

        res_stop = node._srv_stop(Trigger.Request(), Trigger.Response())
        assert res_stop.success is True

        req_dis = SetBool.Request(data=False)
        res_dis = node._srv_enable(req_dis, SetBool.Response())
        assert res_dis.success is True
        assert node.core.enabled is False

        # Disconnected CAN branch must also return promptly without deadlock
        node.core.config.simulation_mode = False
        node.core._last_feedback_ts = 0.0
        res_off = node._srv_enable(SetBool.Request(data=True), SetBool.Response())
        assert res_off.success is False
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def _teach(node, preset: str) -> None:
    """Feed one save_preset command through the node's ROS callback."""
    import json
    from std_msgs.msg import String

    msg = String()
    msg.data = json.dumps({"action": "save_preset", "preset": preset, "cmd_id": f"teach-{preset}"})
    node._on_command(msg)


def _sim_node_in_standstill(store: str):
    from a2_arm_bridge.a2_arm_bridge_node import A2ArmBridgeNode

    node = A2ArmBridgeNode(presets_file=store)
    node.core.config.simulation_mode = True
    node.core.update_joint_feedback([0.2, 0.4, -0.6, 0.1, 0.3, -0.2, 0.0], time.monotonic())
    node.core.set_enabled_state(True)
    return node


def test_ros_node_hold_jog_runs_through_the_command_topic():
    import json
    import rclpy
    from std_msgs.msg import String
    from a2_arm_bridge.a2_arm_bridge_node import A2ArmBridgeNode

    rclpy.init(args=["--ros-args", "-p", "jog_hold_timeout_sec:=0.1"])
    node = None
    try:
        node = _sim_node_in_standstill("")
        assert node.core.config.jog_hold_timeout_sec == 0.1
        start = list(node.core.feedback_joints)

        def send(hold):
            msg = String()
            msg.data = json.dumps({"action": "jog_joint_hold", "joint": 1, "dir": 1, "hold": hold, "press_id": 1})
            node._on_command(msg)

        send(True)
        assert node.core.last_ok is True and node.core.to_dict(0.0)["jog_joint_hold"] == {"joint": 1, "dir": 1}
        for _ in range(3):
            assert node.core.tick(0.02) is not None
        speed = node.core.config.max_joint_speed_rad_s
        assert math.isclose(node.core.feedback_joints[1], start[1] + speed * 3 * 0.02, abs_tol=1e-6)

        # Without keepalives the dead-man timeout ends the hold by itself
        for _ in range(10):
            node.core.tick(0.02)
        assert node.core.to_dict(0.0)["jog_joint_hold"] is None
        assert node.core.last_ok is False and "超时" in node.core.last_message

        send(False)
        assert node.core.last_ok is True
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_ros_node_xyz_hold_runs_through_the_command_topic():
    import json
    import rclpy
    from geometry_msgs.msg import Pose
    from std_msgs.msg import String

    rclpy.init(args=["--ros-args", "-p", "jog_hold_timeout_sec:=0.1"])
    node = None
    try:
        node = _sim_node_in_standstill("")
        assert node.core.config.jog_hold_max_tracking_error_m == 0.05
        node._on_end_pose(Pose())  # the end-pose subscription is where an XYZ hold starts from
        start = list(node.core.feedback_pose)

        def send(hold):
            msg = String()
            msg.data = json.dumps({"action": "jog_xyz_hold", "axis": 0, "dir": 1, "hold": hold, "press_id": 1})
            node._on_command(msg)

        send(True)
        assert node.core.last_ok is True and node.core.to_dict(0.0)["jog_xyz_hold"] == {"axis": 0, "dir": 1}
        for _ in range(3):
            assert node.core.tick(0.02)[0] == "pose"
        speed = node.core.config.max_xyz_speed_m_s
        assert math.isclose(node.core.feedback_pose[0], start[0] + speed * 3 * 0.02, abs_tol=1e-6)
        assert node.core.feedback_pose[1:] == start[1:]  # only X moves

        emitted = []
        node._emit_pose_cmd = lambda pose, gripper: emitted.append(list(pose))
        node._on_control_timer()  # the control timer forwards the hold to /piper/pos_cmd
        assert emitted == [node.core._pose_cmd]

        # Without keepalives the dead-man timeout ends the hold by itself
        for _ in range(10):
            node.core.tick(0.02)
        assert node.core.to_dict(0.0)["jog_xyz_hold"] is None
        assert node.core.last_ok is False and "超时" in node.core.last_message

        send(False)
        assert node.core.last_ok is True
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_ros_node_teaches_preset_and_reloads_it(tmp_path):
    import rclpy

    store = str(tmp_path / "arm_presets.yaml")
    taught = [0.2, 0.4, -0.6, 0.1, 0.3, -0.2]
    rclpy.init()
    try:
        node = _sim_node_in_standstill(store)
        try:
            _teach(node, "ready")
            assert node.core.last_ok is True and "已保存到" in node.core.last_message
            assert node.core.config.preset_map()["ready"]["joints_rad"] == taught
        finally:
            node.destroy_node()
        assert preset_store.load_overrides(store)["ready"]["joints_rad"] == taught

        # A freshly started node must come up with the taught posture, other presets stay default
        reloaded = _sim_node_in_standstill(store)
        try:
            assert reloaded.core.config.preset_map()["ready"]["joints_rad"] == taught
            assert reloaded.core.config.preset_map()["stow"]["joints_rad"] == DEFAULT_PRESETS[0]["joints_rad"]
        finally:
            reloaded.destroy_node()
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def test_ros_node_keeps_preset_when_store_is_not_writable(tmp_path):
    import rclpy

    rclpy.init()
    node = None
    try:
        node = _sim_node_in_standstill(str(tmp_path))  # a directory can never be written as a file
        _teach(node, "stow")
        assert node.core.last_ok is False and "保存失败" in node.core.last_message
        assert node.core.config.preset_map()["stow"]["joints_rad"] == [0.2, 0.4, -0.6, 0.1, 0.3, -0.2]
        assert sorted(p.name for p in tmp_path.iterdir()) == []
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
