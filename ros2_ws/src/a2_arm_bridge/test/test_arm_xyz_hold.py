"""Tests for press-and-hold end-pose XYZ jog (jog_xyz_hold): keepalive dead-man, workspace edge, tracking error and interlocks (pure logic)."""

import math

from a2_arm_bridge.arm_logic import ArmConfig, ArmControllerCore

DT = 0.02


def _sim_core(**overrides):
    core = ArmControllerCore(ArmConfig(simulation_mode=True, **overrides))
    core.set_enabled_state(True)
    return core


def _hold(core, axis=0, direction=1, press_id=1, now=100.0, **extra):
    cmd = {'action': 'jog_xyz_hold', 'axis': axis, 'dir': direction, 'hold': True, 'press_id': press_id}
    cmd.update(extra)
    return core.handle_command(cmd, now=now)


def _release(core, axis=0, direction=1, press_id=1, now=100.0):
    cmd = {'action': 'jog_xyz_hold', 'axis': axis, 'dir': direction, 'hold': False, 'press_id': press_id}
    return core.handle_command(cmd, now=now)


def _tick(core, count):
    return [core.tick(DT) for _ in range(count)]


def _moved(core, axis, start, direction, ticks, speed):
    return math.isclose(core.feedback_pose[axis], start[axis] + direction * speed * ticks * DT, abs_tol=1e-9)


def _real_core(**overrides):
    core = ArmControllerCore(ArmConfig(simulation_mode=False, **overrides))
    core.update_pose_feedback(0.2, 0.0, 0.2, 0.0, 0.0, 0.0, 1.0, now=10.0)
    core.set_enabled_state(True)
    return core


def test_hold_requires_connection_enable_pose_feedback_and_a_valid_request():
    core = ArmControllerCore(ArmConfig(simulation_mode=False))
    denied = _hold(core)
    assert denied['ok'] is False and '未连接' in denied['message']

    core.update_joint_feedback([0.0] * 7, now=10.0)
    core.set_enabled_state(True)
    denied = _hold(core, now=10.5)  # joint angles alone do not tell where the end effector is
    assert denied['ok'] is False and '末端位姿反馈' in denied['message']

    core.update_pose_feedback(0.2, 0.0, 0.2, 0.0, 0.0, 0.0, 1.0, now=10.0)
    core.set_enabled_state(False)
    denied = _hold(core, now=10.5)
    assert denied['ok'] is False and '未使能' in denied['message']
    core.set_enabled_state(True)
    core.on_estop(True)
    denied = _hold(core, now=10.5)
    assert denied['ok'] is False and '急停锁定' in denied['message']
    core.on_estop(False)

    for bad in ({'axis': 3}, {'axis': -1}, {'axis': None}, {'dir': 0}, {'dir': 2}, {'speed_m_s': 0.0},
                {'speed_m_s': -0.2}, {'speed_m_s': float('nan')}, {'press_id': 'abc'}):
        res = _hold(core, now=10.5, **bad)
        assert res['ok'] is False, bad
    assert core.tick(DT) is None


def test_hold_moves_the_end_pose_along_one_axis_and_stops_itself_without_keepalive():
    core = _sim_core(max_xyz_speed_m_s=0.1, jog_hold_timeout_sec=0.3)
    start = list(core.feedback_pose)
    start_joints = list(core.feedback_joints)

    res = _hold(core, axis=0, direction=1, speed_m_s=0.05)
    assert res['ok'] is True and '末端X' in res['message']
    state = core.to_dict(100.0)
    assert state['busy'] is True and state['jog_xyz_hold'] == {'axis': 0, 'dir': 1}
    assert state['jog_joint_hold'] is None

    steps = _tick(core, 10)
    assert all(step is not None and step[0] == 'pose' for step in steps)
    assert steps[-1][1] == core.feedback_pose
    assert _moved(core, 0, start, 1, 10, 0.05)
    assert core.feedback_pose[1:] == start[1:]  # the other axes and the orientation are held
    assert core.feedback_joints == start_joints

    # No keepalive: the dead-man timeout ends the hold after jog_hold_timeout_sec of travel
    _tick(core, 30)
    assert _moved(core, 0, start, 1, 15, 0.05)
    assert core.tick(DT) is None
    state = core.to_dict(100.0)
    assert state['busy'] is False and state['jog_xyz_hold'] is None
    assert core.last_ok is False and '超时' in core.last_message


def test_hold_defaults_to_the_configured_xyz_speed_and_never_exceeds_it():
    core = _sim_core(max_xyz_speed_m_s=0.1)
    start = list(core.feedback_pose)
    assert _hold(core, axis=1, direction=-1)['ok'] is True
    _tick(core, 10)
    assert _moved(core, 1, start, -1, 10, 0.1)

    core = _sim_core(max_xyz_speed_m_s=0.1)
    start = list(core.feedback_pose)
    assert _hold(core, axis=2, direction=1, speed_m_s=5.0)['ok'] is True
    _tick(core, 10)
    assert _moved(core, 2, start, 1, 10, 0.1)


def test_keepalive_extends_the_hold_and_release_stops_it():
    core = _sim_core(max_xyz_speed_m_s=0.1, jog_hold_timeout_sec=0.3)
    start = list(core.feedback_pose)
    assert _hold(core, axis=2, direction=-1, press_id=7, speed_m_s=0.05)['ok'] is True
    for _ in range(4):
        assert _hold(core, axis=2, direction=-1, press_id=7, speed_m_s=0.05)['ok'] is True
        _tick(core, 10)
    assert _moved(core, 2, start, -1, 40, 0.05)

    assert _release(core, axis=2, direction=-1, press_id=7)['ok'] is True
    stopped = list(core.feedback_pose)
    assert _tick(core, 20)[-1] is None
    assert core.feedback_pose == stopped
    assert core.to_dict(100.0)['jog_xyz_hold'] is None

    # A keepalive that arrives after its release must not restart the motion
    late = _hold(core, axis=2, direction=-1, press_id=7)
    assert late['ok'] is True
    assert _tick(core, 20)[-1] is None
    assert core.feedback_pose == stopped

    # The next press carries a new press_id and moves again
    assert _hold(core, axis=2, direction=-1, press_id=8)['ok'] is True
    _tick(core, 5)
    assert _moved(core, 2, stopped, -1, 5, 0.1)  # no speed given: the configured maximum applies


def test_hold_ends_at_the_workspace_edge_without_jumping():
    core = _sim_core(max_xyz_speed_m_s=0.1, jog_hold_timeout_sec=0.3)
    core.feedback_pose[0] = 0.605
    assert _hold(core, axis=0, direction=1, press_id=1, speed_m_s=0.1)['ok'] is True
    _tick(core, 30)
    assert core.feedback_pose[0] == 0.62  # workspace_max_xyz_m
    state = core.to_dict(100.0)
    assert state['jog_xyz_hold'] is None and state['busy'] is False
    assert core.last_ok is True and '末端X' in core.last_message and '工作空间边界' in core.last_message

    # Pressing on against the edge neither moves nor jumps the command, and the press counts as over:
    # its keepalives cannot restart it and do not replace the message that tells the operator why
    at_edge = list(core.feedback_pose)
    assert _hold(core, axis=0, direction=1, press_id=2)['ok'] is True
    assert _tick(core, 10)[-1] is None
    assert core.feedback_pose == at_edge
    assert core.last_message == '末端X 已到达工作空间边界，按住点动结束'
    ignored = _hold(core, axis=0, direction=1, press_id=2)
    assert ignored['ok'] is True and '忽略' in ignored['message']
    assert core.last_message == '末端X 已到达工作空间边界，按住点动结束'

    # Away from the edge it moves again
    assert _hold(core, axis=0, direction=-1, press_id=3, speed_m_s=0.05)['ok'] is True
    _tick(core, 10)
    assert _moved(core, 0, at_edge, -1, 10, 0.05)

    # From outside the box the end effector can only come back in: no jump onto the edge, and the axes
    # that are not being jogged stay where they are instead of being pulled onto the box
    core.feedback_pose = [0.03, 0.0, -0.30, 0.0, 1.57, 0.0]
    outside = list(core.feedback_pose)
    assert _hold(core, axis=0, direction=-1, press_id=4)['ok'] is True  # further out: nothing to gain
    assert _tick(core, 10)[-1] is None
    assert core.feedback_pose == outside

    assert _hold(core, axis=0, direction=1, press_id=5, speed_m_s=0.05)['ok'] is True  # back in: moves
    _tick(core, 10)
    assert _moved(core, 0, outside, 1, 10, 0.05)
    assert core.feedback_pose[1:] == outside[1:]


def test_hold_takes_over_other_motion_and_blocks_conflicting_commands():
    core = _sim_core(max_xyz_speed_m_s=0.1, jog_hold_timeout_sec=0.3)
    assert core.handle_command({'action': 'preset', 'preset': 'ready'}, now=1.0)['ok'] is True
    _tick(core, 5)
    start = list(core.feedback_pose)
    joints = list(core.feedback_joints)

    assert _hold(core, axis=1, direction=1, press_id=3, speed_m_s=0.05)['ok'] is True
    steps = _tick(core, 10)
    assert steps[-1][0] == 'pose'
    assert _moved(core, 1, start, 1, 10, 0.05)
    assert core.feedback_joints == joints  # the interrupted preset move does not resume
    assert _release(core, axis=1, direction=1, press_id=3)['ok'] is True
    assert _tick(core, 50)[-1] is None
    assert core.feedback_joints == joints

    assert _hold(core, axis=0, direction=-1, press_id=4)['ok'] is True
    for cmd in (
        {'action': 'preset', 'preset': 'stow'},
        {'action': 'jog_joint', 'joint': 1, 'delta_rad': 0.1},
        {'action': 'jog_xyz', 'dx': 0.01},
        {'action': 'save_preset', 'preset': 'stow'},
        {'action': 'jog_xyz_hold', 'axis': 1, 'dir': 1, 'hold': True},
        {'action': 'jog_xyz_hold', 'axis': 0, 'dir': 1, 'hold': True},
        {'action': 'jog_joint_hold', 'joint': 1, 'dir': 1, 'hold': True},
    ):
        res = core.handle_command(cmd, now=100.0)
        assert res['ok'] is False, cmd
    assert core.to_dict(100.0)['jog_xyz_hold'] == {'axis': 0, 'dir': -1}

    # The gripper may still be operated while the end pose is held
    assert core.handle_command({'action': 'gripper', 'mode': 'open'}, now=100.0)['ok'] is True
    steps = _tick(core, 5)
    assert steps[-1][0] == 'pose' and steps[-1][2] > 0.0
    assert core.to_dict(100.0)['jog_xyz_hold'] == {'axis': 0, 'dir': -1}


def test_stop_estop_disable_and_a_lost_connection_cancel_the_hold():
    core = _sim_core(max_xyz_speed_m_s=0.1, jog_hold_timeout_sec=0.3)
    assert _hold(core, axis=0, direction=1, press_id=1, speed_m_s=0.05)['ok'] is True
    _tick(core, 5)
    assert core.handle_command({'action': 'stop'}, now=100.0)['ok'] is True
    stopped = list(core.feedback_pose)
    assert core.to_dict(100.0)['jog_xyz_hold'] is None
    assert _tick(core, 20)[-1] is None
    assert core.feedback_pose == stopped

    assert _hold(core, axis=0, direction=1, press_id=2, speed_m_s=0.05)['ok'] is True
    _tick(core, 5)
    core.on_estop(True)
    assert core.to_dict(100.0)['jog_xyz_hold'] is None
    assert _tick(core, 20)[-1] is None
    refused = _hold(core, axis=0, direction=1, press_id=2)
    assert refused['ok'] is False and '急停锁定' in refused['message']
    core.on_estop(False)
    assert _tick(core, 20)[-1] is None

    assert _hold(core, axis=0, direction=1, press_id=3, speed_m_s=0.05)['ok'] is True
    _tick(core, 5)
    core.set_enabled_state(False)
    assert core.to_dict(100.0)['jog_xyz_hold'] is None
    assert core.tick(DT) is None

    core = _real_core(max_xyz_speed_m_s=0.1, jog_hold_timeout_sec=0.3)
    assert _hold(core, axis=1, direction=1, press_id=1, now=10.5)['ok'] is True
    assert _tick(core, 3)[-1] is not None
    lost = _hold(core, axis=1, direction=1, press_id=1, now=13.0)  # feedback is older than feedback_timeout_sec
    assert lost['ok'] is False and '未连接' in lost['message']
    assert core.to_dict(13.0)['jog_xyz_hold'] is None
    assert core.tick(DT) is None


def test_hold_stops_when_the_end_pose_stops_following_the_command():
    core = _real_core(max_xyz_speed_m_s=0.1, jog_hold_timeout_sec=0.3, jog_hold_max_tracking_error_m=0.02)
    assert _hold(core, axis=0, direction=1, press_id=1, now=10.5, speed_m_s=0.05)['ok'] is True

    def follow(x, now):
        # The operator keeps the button pressed (keepalive) while fresh feedback is reported
        core.update_pose_feedback(x, 0.0, 0.2, 0.0, 0.0, 0.0, 1.0, now=now)
        assert _hold(core, axis=0, direction=1, press_id=1, now=now)['ok'] is True
        return core.tick(DT)

    t = 10.5
    for _ in range(10):
        t += DT
        assert follow(core._pose_cmd[0] - 0.005, t) is not None  # trailing the command by 5 mm is fine
    assert math.isclose(core._pose_cmd[0], 0.2 + 0.05 * 10 * DT, abs_tol=1e-9)
    assert core.to_dict(100.0)['jog_xyz_hold'] == {'axis': 0, 'dir': 1}

    # Blocked: the command keeps advancing while the reported end pose does not
    stuck = core.feedback_pose[0]
    for _ in range(20):
        t += DT
        follow(stuck, t)
        if core.to_dict(100.0)['jog_xyz_hold'] is None:
            break
    assert core.to_dict(100.0)['jog_xyz_hold'] is None
    assert core.last_ok is False and '末端X' in core.last_message and '跟随偏差' in core.last_message
    # The command is pulled back to where the end effector really is, so nothing jumps once it is freed
    assert math.isclose(core._pose_cmd[0], stuck, abs_tol=1e-9)
    assert math.isclose(core._pose_target[0], stuck, abs_tol=1e-9)

    # The button is still pressed: its keepalives must not retry against the obstacle
    for _ in range(10):
        assert follow(stuck, t) is None
        t += DT
    assert core.to_dict(100.0)['jog_xyz_hold'] is None and core.feedback_pose[0] == stuck


def test_joint_and_xyz_holds_exclude_each_other_and_count_presses_separately():
    core = _sim_core(max_joint_speed_rad_s=1.0, max_xyz_speed_m_s=0.1, jog_hold_timeout_sec=0.3)
    assert core.handle_command(
        {'action': 'jog_joint_hold', 'joint': 0, 'dir': 1, 'hold': True, 'press_id': 5}, now=100.0
    )['ok'] is True

    denied = _hold(core, axis=2, direction=1, press_id=1)
    assert denied['ok'] is False and 'J1' in denied['message']
    # The page that got the refusal releases its button: that must not stop the joint hold
    assert _release(core, axis=2, direction=1, press_id=1)['ok'] is True
    state = core.to_dict(100.0)
    assert state['jog_joint_hold'] == {'joint': 0, 'dir': 1} and state['jog_xyz_hold'] is None
    assert _tick(core, 5)[-1][0] == 'joint'

    # A press only blocks keepalives of its own kind: the web console numbers both kinds from one counter,
    # but other clients may count separately, so a smaller id of the other kind is not a stale press
    core.feedback_joints[0] = 2.60
    core.seed_targets_from_feedback()
    ended = core.handle_command(
        {'action': 'jog_joint_hold', 'joint': 0, 'dir': 1, 'hold': True, 'press_id': 6, 'speed_rad_s': 0.5}, now=100.0
    )
    assert ended['ok'] is True
    _tick(core, 5)
    assert core.to_dict(100.0)['jog_joint_hold'] is None and '限位' in core.last_message

    started = _hold(core, axis=0, direction=-1, press_id=3)
    assert started['ok'] is True and '按住点动中' in started['message']
    assert core.to_dict(100.0)['jog_xyz_hold'] == {'axis': 0, 'dir': -1}
    assert _tick(core, 5)[-1][0] == 'pose'

    # ... and the other way round: a joint press with a smaller id than the ended XYZ press 9, but newer
    # than the ended joint press 6
    core.feedback_pose[0] = 0.619
    core.seed_targets_from_feedback()
    assert _hold(core, axis=0, direction=1, press_id=9, speed_m_s=0.1)['ok'] is True
    _tick(core, 5)
    assert core.to_dict(100.0)['jog_xyz_hold'] is None and '工作空间边界' in core.last_message
    started = core.handle_command(
        {'action': 'jog_joint_hold', 'joint': 1, 'dir': 1, 'hold': True, 'press_id': 7}, now=100.0
    )
    assert started['ok'] is True and '按住点动中' in started['message']
    assert _tick(core, 5)[-1][0] == 'joint'
