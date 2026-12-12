"""Tests for teaching PiPER preset postures from the web console (pure logic + robot-local store)."""

import os

import pytest

from a2_arm_bridge import preset_store
from a2_arm_bridge.arm_logic import ArmConfig, ArmControllerCore, DEFAULT_PRESETS


def test_save_preset_requires_connection_enable_and_standstill():
    core = ArmControllerCore(ArmConfig(simulation_mode=False))
    res = core.handle_command({'action': 'save_preset', 'preset': 'stow'}, now=10.0)
    assert res['ok'] is False and '未连接' in res['message']

    core.update_joint_feedback([0.0] * 7, now=10.0)
    res = core.handle_command({'action': 'save_preset', 'preset': 'stow'}, now=10.5)
    assert res['ok'] is False and '未使能' in res['message']

    # While the arm is still moving towards a target the posture is not stable enough to record
    sim = ArmControllerCore(ArmConfig(simulation_mode=True))
    sim.set_enabled_state(True)
    assert sim.handle_command({'action': 'preset', 'preset': 'ready'}, now=1.0)['ok'] is True
    moving = sim.handle_command({'action': 'save_preset', 'preset': 'stow'}, now=1.1)
    assert moving['ok'] is False and '运动中' in moving['message']


def test_save_preset_records_feedback_and_state_exposes_it():
    core = ArmControllerCore(ArmConfig(simulation_mode=False))
    core.update_joint_feedback([0.1, 0.85, -1.05, 0.2, 0.45, -0.3, 0.03], now=10.0)
    core.update_pose_feedback(0.25, 0.0, 0.25, 0.0, 0.0, 0.0, 1.0, now=10.0)
    core.set_enabled_state(True)

    unknown = core.handle_command({'action': 'save_preset', 'preset': 'nope', 'cmd_id': 'c0'}, now=10.5)
    assert unknown['ok'] is False and '未知预设姿态' in unknown['message']

    res = core.handle_command({'action': 'save_preset', 'preset': 'ready', 'cmd_id': 'c1'}, now=10.5)
    assert res['ok'] is True and res['cmd_id'] == 'c1' and '作业预备位' in res['message']
    taught = [0.1, 0.85, -1.05, 0.2, 0.45, -0.3]
    assert res['saved_preset'] == {'name': 'ready', 'joints_rad': taught, 'gripper_m': 0.03}

    # Live from here on, without touching the other presets or the configured label
    assert core.config.preset_map()['ready']['joints_rad'] == taught
    assert core.config.preset_map()['ready']['label'] == '作业预备位'
    assert core.config.preset_map()['stow']['joints_rad'] == [0.0, 0.05, -0.05, 0.0, 0.30, 0.0]

    state = core.to_dict(10.6)
    assert [p['name'] for p in state['presets']] == ['stow', 'ready', 'zero']
    by_name = {p['name']: p for p in state['presets']}
    assert by_name['ready']['joints_deg'] == [5.7, 48.7, -60.2, 11.5, 25.8, -17.2]
    assert by_name['ready']['gripper_mm'] == 30.0
    assert by_name['zero']['joints_deg'] == [0.0] * 6


def test_save_preset_clamps_out_of_range_feedback():
    core = ArmControllerCore(ArmConfig(simulation_mode=False))
    # J2 below its lower limit (0.0) must not be stored as measured
    core.update_joint_feedback([0.0, -0.02, -0.05, 0.0, 0.30, 0.0, 0.9], now=10.0)
    core.set_enabled_state(True)
    res = core.handle_command({'action': 'save_preset', 'preset': 'stow'}, now=10.5)
    assert res['ok'] is True and '限位' in res['message']
    assert res['saved_preset']['joints_rad'] == [0.0, 0.0, -0.05, 0.0, 0.30, 0.0]
    assert res['saved_preset']['gripper_m'] == 0.07


def test_preset_store_roundtrip_and_merge(tmp_path):
    path = str(tmp_path / "robots" / "arm_presets.yaml")
    assert preset_store.load_overrides(path) == {}
    assert preset_store.load_overrides("") == {}

    taught = [0.0, 0.1, -0.2, 0.3, 0.4, -0.5]
    preset_store.save_override(path, {'name': 'stow', 'joints_rad': taught, 'gripper_m': 0.02})
    preset_store.save_override(path, {'name': 'ready', 'joints_rad': [0.1] * 6, 'gripper_m': 0.03})

    overrides = preset_store.load_overrides(path)
    assert overrides['stow']['joints_rad'] == taught
    assert overrides['ready']['gripper_m'] == 0.03

    merged = preset_store.merge_presets(
        [dict(p) for p in DEFAULT_PRESETS], dict(overrides, ghost=overrides['stow'])
    )
    assert [p['name'] for p in merged] == ['stow', 'ready', 'zero']
    assert merged[0]['label'] == '折叠收拢' and merged[0]['joints_rad'] == taught
    assert merged[1]['joints_rad'] == [0.1] * 6
    assert merged[2]['joints_rad'] == [0.0] * 6
    # Merging works on copies: a taught posture never leaks into the module defaults
    merged[0]['joints_rad'][0] = 9.0
    assert DEFAULT_PRESETS[0]['joints_rad'][0] == 0.0

    # The atomic write leaves no temporary files behind
    assert sorted(os.listdir(tmp_path / "robots")) == ["arm_presets.yaml"]


def test_preset_store_rejects_malformed_input(tmp_path):
    path = str(tmp_path / "arm_presets.yaml")
    with pytest.raises(ValueError):
        preset_store.save_override(path, {'name': 'stow', 'joints_rad': [0.0, 0.1], 'gripper_m': 0.0})
    with pytest.raises(ValueError):
        preset_store.save_override(path, {'name': '', 'joints_rad': [0.0] * 6})
    assert not os.path.exists(path)

    for broken in (
        "presets: not-a-list\n",
        "version: 1\n",
        "presets:\n  - name: stow\n    joints_rad: [0, 0, 0]\n",
        "presets: [\n",
    ):
        with open(path, "w", encoding="utf-8") as fh:
            fh.write(broken)
        with pytest.raises(ValueError):
            preset_store.load_overrides(path)
