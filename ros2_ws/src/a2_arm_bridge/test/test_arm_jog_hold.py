"""Tests for press-and-hold joint jog (jog_joint_hold): keepalive dead-man, limits and interlocks (pure logic)."""

import math

from a2_arm_bridge.arm_logic import ArmConfig, ArmControllerCore

DT = 0.02


def _sim_core(**overrides):
    core = ArmControllerCore(ArmConfig(simulation_mode=True, **overrides))
    core.set_enabled_state(True)
    return core


def _hold(core, joint=0, direction=1, press_id=1, now=100.0, **extra):
    cmd = {'action': 'jog_joint_hold', 'joint': joint, 'dir': direction, 'hold': True, 'press_id': press_id}
    cmd.update(extra)
    return core.handle_command(cmd, now=now)


def _release(core, joint=0, direction=1, press_id=1, now=100.0):
    cmd = {'action': 'jog_joint_hold', 'joint': joint, 'dir': direction, 'hold': False, 'press_id': press_id}
    return core.handle_command(cmd, now=now)


def _tick(core, count):
    return [core.tick(DT) for _ in range(count)]


def _moved(core, joint, start, direction, ticks, speed):
    return math.isclose(core.feedback_joints[joint], start[joint] + direction * speed * ticks * DT, abs_tol=1e-9)


def test_hold_requires_connection_enable_and_a_valid_request():
    core = ArmControllerCore(ArmConfig(simulation_mode=False))
    denied = _hold(core)
    assert denied['ok'] is False and '未连接' in denied['message']

    core.update_joint_feedback([0.0] * 7, now=10.0)
    denied = _hold(core, now=10.5)
    assert denied['ok'] is False and '未使能' in denied['message']

    core.set_enabled_state(True)
    core.on_estop(True)
    denied = _hold(core, now=10.5)
    assert denied['ok'] is False and '急停锁定' in denied['message']
    core.on_estop(False)

    for bad in ({'joint': 6}, {'joint': -1}, {'dir': 0}, {'dir': 2}, {'speed_rad_s': 0.0},
                {'speed_rad_s': -0.2}, {'speed_rad_s': float('nan')}, {'press_id': 'abc'}):
        res = _hold(core, now=10.5, **bad)
        assert res['ok'] is False, bad
    assert core.tick(DT) is None


def test_hold_moves_the_joint_and_stops_itself_without_keepalive():
    core = _sim_core(max_joint_speed_rad_s=1.0, jog_hold_timeout_sec=0.3)
    start = list(core.feedback_joints)

    res = _hold(core, joint=0, direction=1, speed_rad_s=0.5)
    assert res['ok'] is True
    state = core.to_dict(100.0)
    assert state['busy'] is True and state['jog_joint_hold'] == {'joint': 0, 'dir': 1}

    steps = _tick(core, 10)
    assert all(step is not None and step[0] == 'joint' for step in steps)
    assert _moved(core, 0, start, 1, 10, 0.5)
    assert core.feedback_joints[1:] == start[1:]  # only the held joint moves

    # No keepalive: the dead-man timeout ends the hold after jog_hold_timeout_sec of travel
    _tick(core, 30)
    assert _moved(core, 0, start, 1, 15, 0.5)
    assert core.tick(DT) is None
    state = core.to_dict(100.0)
    assert state['busy'] is False and state['jog_joint_hold'] is None
    assert core.last_ok is False and '超时' in core.last_message


def test_hold_defaults_to_the_configured_joint_speed():
    core = _sim_core(max_joint_speed_rad_s=0.3)
    start = list(core.feedback_joints)
    assert _hold(core, joint=0, direction=1)['ok'] is True
    _tick(core, 10)
    assert _moved(core, 0, start, 1, 10, 0.3)


def test_hold_speed_never_exceeds_the_configured_joint_speed_limit():
    core = _sim_core(max_joint_speed_rad_s=0.4, jog_hold_timeout_sec=0.3)
    start = list(core.feedback_joints)
    assert _hold(core, joint=4, direction=1, speed_rad_s=5.0)['ok'] is True
    _tick(core, 10)
    assert _moved(core, 4, start, 1, 10, 0.4)


def test_keepalive_extends_the_hold_and_release_stops_it():
    core = _sim_core(max_joint_speed_rad_s=1.0, jog_hold_timeout_sec=0.3)
    start = list(core.feedback_joints)
    assert _hold(core, joint=1, direction=1, press_id=7, speed_rad_s=0.5)['ok'] is True
    for _ in range(4):
        assert _hold(core, joint=1, direction=1, press_id=7, speed_rad_s=0.5)['ok'] is True
        _tick(core, 10)
    assert _moved(core, 1, start, 1, 40, 0.5)

    assert _release(core, joint=1, direction=1, press_id=7)['ok'] is True
    stopped = list(core.feedback_joints)
    assert _tick(core, 20)[-1] is None
    assert core.feedback_joints == stopped
    assert core.to_dict(100.0)['jog_joint_hold'] is None

    # A keepalive that arrives after its release must not restart the motion
    late = _hold(core, joint=1, direction=1, press_id=7)
    assert late['ok'] is True
    assert _tick(core, 20)[-1] is None
    assert core.feedback_joints == stopped

    # The next press carries a new press_id and moves again
    assert _hold(core, joint=1, direction=1, press_id=8)['ok'] is True
    _tick(core, 5)
    assert _moved(core, 1, stopped, 1, 5, 1.0)  # no speed given: the configured maximum applies


def test_late_release_of_an_older_press_does_not_stop_a_newer_hold():
    core = _sim_core(max_joint_speed_rad_s=1.0, jog_hold_timeout_sec=0.3)
    start = list(core.feedback_joints)
    assert _hold(core, joint=2, direction=-1, press_id=11, speed_rad_s=0.5)['ok'] is True
    assert _release(core, joint=0, direction=1, press_id=10)['ok'] is True
    _tick(core, 10)
    assert _moved(core, 2, start, -1, 10, 0.5)
    assert core.to_dict(100.0)['jog_joint_hold'] == {'joint': 2, 'dir': -1}


def test_hold_takes_over_other_motion_and_blocks_conflicting_commands():
    core = _sim_core(max_joint_speed_rad_s=1.0, jog_hold_timeout_sec=0.3)
    assert core.handle_command({'action': 'preset', 'preset': 'ready'}, now=1.0)['ok'] is True
    _tick(core, 5)
    start = list(core.feedback_joints)

    assert _hold(core, joint=5, direction=-1, press_id=3, speed_rad_s=0.5)['ok'] is True
    _tick(core, 10)
    assert _moved(core, 5, start, -1, 10, 0.5)
    assert core.feedback_joints[:5] == start[:5]  # the interrupted preset move does not resume
    assert _release(core, joint=5, direction=-1, press_id=3)['ok'] is True
    assert _tick(core, 50)[-1] is None
    assert core.feedback_joints[:5] == start[:5]

    assert _hold(core, joint=0, direction=1, press_id=4)['ok'] is True
    for cmd in (
        {'action': 'preset', 'preset': 'stow'},
        {'action': 'jog_joint', 'joint': 1, 'delta_rad': 0.1},
        {'action': 'jog_xyz', 'dx': 0.01},
        {'action': 'save_preset', 'preset': 'stow'},
        {'action': 'jog_joint_hold', 'joint': 1, 'dir': 1, 'hold': True},
    ):
        res = core.handle_command(cmd, now=100.0)
        assert res['ok'] is False, cmd
    assert core.to_dict(100.0)['jog_joint_hold'] == {'joint': 0, 'dir': 1}

    # The gripper may still be operated while a joint is held
    assert core.handle_command({'action': 'gripper', 'mode': 'open'}, now=100.0)['ok'] is True
    steps = _tick(core, 5)
    assert steps[-1][2] > 0.0
    assert core.to_dict(100.0)['jog_joint_hold'] == {'joint': 0, 'dir': 1}


def test_hold_ends_at_the_joint_limit():
    core = _sim_core(max_joint_speed_rad_s=1.0, jog_hold_timeout_sec=0.3)
    core.feedback_joints[2] = -2.90
    core.set_enabled_state(True)
    assert _hold(core, joint=2, direction=-1, speed_rad_s=0.5)['ok'] is True
    _tick(core, 10)
    assert core.feedback_joints[2] == -2.967
    assert core.to_dict(100.0)['jog_joint_hold'] is None
    assert core.last_ok is True and '限位' in core.last_message

    # The press is over once it ended at the limit: its keepalives cannot restart it and do not
    # replace the message that tells the operator why it ended
    ignored = _hold(core, joint=2, direction=-1, speed_rad_s=0.5)
    assert ignored['ok'] is True and '忽略' in ignored['message']
    assert core.last_message == 'J3 已到达限位，按住点动结束'
    assert _tick(core, 10)[-1] is None
    assert core.to_dict(100.0)['jog_joint_hold'] is None and core.feedback_joints[2] == -2.967

    # Releasing and pressing again moves away from the limit
    assert _release(core, joint=2, direction=-1)['ok'] is True
    start = list(core.feedback_joints)
    assert _hold(core, joint=2, direction=1, press_id=2)['ok'] is True
    _tick(core, 5)
    assert _moved(core, 2, start, 1, 5, 1.0)


def test_stop_estop_and_disable_cancel_the_hold():
    core = _sim_core(max_joint_speed_rad_s=1.0, jog_hold_timeout_sec=0.3)
    assert _hold(core, joint=3, direction=1, press_id=1, speed_rad_s=0.5)['ok'] is True
    _tick(core, 5)
    assert core.handle_command({'action': 'stop'}, now=100.0)['ok'] is True
    stopped = list(core.feedback_joints)
    assert core.to_dict(100.0)['jog_joint_hold'] is None
    assert _tick(core, 20)[-1] is None
    assert core.feedback_joints == stopped

    assert _hold(core, joint=3, direction=1, press_id=2, speed_rad_s=0.5)['ok'] is True
    _tick(core, 5)
    core.on_estop(True)
    assert core.to_dict(100.0)['jog_joint_hold'] is None
    assert _tick(core, 20)[-1] is None
    refused = _hold(core, joint=3, direction=1, press_id=2)
    assert refused['ok'] is False and '急停锁定' in refused['message']
    core.on_estop(False)
    assert _tick(core, 20)[-1] is None

    assert _hold(core, joint=3, direction=1, press_id=3, speed_rad_s=0.5)['ok'] is True
    _tick(core, 5)
    core.set_enabled_state(False)
    assert core.to_dict(100.0)['jog_joint_hold'] is None
    assert core.tick(DT) is None


def test_keepalive_refused_by_a_lost_connection_ends_the_hold():
    core = ArmControllerCore(ArmConfig(simulation_mode=False, max_joint_speed_rad_s=1.0, jog_hold_timeout_sec=0.3))
    core.update_joint_feedback([0.0] * 7, now=10.0)
    core.set_enabled_state(True)
    assert _hold(core, now=10.5)['ok'] is True
    assert _tick(core, 3)[-1] is not None

    lost = _hold(core, now=13.0)  # feedback is older than feedback_timeout_sec
    assert lost['ok'] is False and '未连接' in lost['message']
    assert core.to_dict(13.0)['jog_joint_hold'] is None
    assert core.tick(DT) is None


def test_hold_stops_when_the_joint_stops_following_the_command():
    core = ArmControllerCore(ArmConfig(simulation_mode=False, max_joint_speed_rad_s=1.0, jog_hold_timeout_sec=0.3))
    core.update_joint_feedback([0.0] * 7, now=10.0)
    core.set_enabled_state(True)
    assert _hold(core, joint=1, direction=1, press_id=1, now=10.5, speed_rad_s=0.5)['ok'] is True

    def follow(now):
        # The operator keeps the button pressed (keepalive) while fresh feedback trails the command
        core.update_joint_feedback(core.feedback_joints, now=now)
        assert _hold(core, joint=1, direction=1, press_id=1, now=now)['ok'] is True
        return core.tick(DT)

    t = 10.5
    for _ in range(10):
        t += DT
        core.feedback_joints[1] = core._joint_cmd[1] - 0.02
        assert follow(t) is not None
    assert math.isclose(core._joint_cmd[1], 0.5 * 10 * DT, abs_tol=1e-9)
    assert core.to_dict(100.0)['jog_joint_hold'] == {'joint': 1, 'dir': 1}

    # Blocked joint: the command keeps advancing while the reported position does not
    stuck = core.feedback_joints[1]
    for _ in range(20):
        t += DT
        follow(t)
        if core.to_dict(100.0)['jog_joint_hold'] is None:
            break
    assert core.to_dict(100.0)['jog_joint_hold'] is None
    assert core.last_ok is False and '跟随偏差' in core.last_message
    # The command is pulled back to where the arm really is, so nothing jumps once the joint is freed
    assert math.isclose(core._joint_cmd[1], stuck, abs_tol=1e-9)
    assert math.isclose(core._joint_target[1], stuck, abs_tol=1e-9)

    # The button is still pressed: its keepalives must not retry against the obstacle
    for _ in range(10):
        assert follow(t) is None
        t += DT
    assert core.to_dict(100.0)['jog_joint_hold'] is None and core.feedback_joints[1] == stuck
