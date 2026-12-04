"""Typed launch arguments and robot_profile alignment tests for a2_control.launch.py."""

import importlib.util
import sys
from pathlib import Path

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument

PKG_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = PKG_DIR.parents[2]
LAUNCH_FILE = PKG_DIR / "launch" / "a2_control.launch.py"


def _load_launch():
    spec = importlib.util.spec_from_file_location("a2_control_launch", LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _declared(module):
    return [
        entity
        for entity in module.generate_launch_description().entities
        if isinstance(entity, DeclareLaunchArgument)
    ]


def _context(module, **overrides):
    context = LaunchContext()
    for name, value in overrides.items():
        context.launch_configurations[name] = value
    for argument in _declared(module):
        argument.visit(context)
    return context


def test_defaults_are_safe_and_typed():
    module = _load_launch()
    params = module.typed_parameters(_context(module))
    assert params["stand_on_start"] is False
    assert params["simulation_mode"] is False
    assert params["publish_state"] is True
    assert params["control_rate"] == 50.0 and isinstance(params["control_rate"], float)
    assert params["climb_gait_id"] == 5 and isinstance(params["climb_gait_id"], int)
    assert params["default_gait_id"] == 3 and isinstance(params["default_gait_id"], int)


def test_every_bridge_parameter_is_a_launch_argument():
    module = _load_launch()
    assert {arg.name for arg in _declared(module)} == set(module.BRIDGE_PARAMETERS)


def test_a2_robot_profile_matches_launch_parameters():
    sys.path.insert(0, str(REPO_ROOT / "scripts" / "lib"))
    import robot_profile

    profile = robot_profile.load_profile(REPO_ROOT / "robots" / "a2" / "robot.yaml")
    args = robot_profile.bridge_launch_arguments(profile, "ros2")
    module = _load_launch()
    assert set(args) == set(module.BRIDGE_PARAMETERS)


def test_string_arguments_convert_to_declared_types():
    module = _load_launch()
    params = module.typed_parameters(
        _context(
            module,
            control_rate="50",
            stand_on_start="false",
            simulation_mode="true",
            climb_gait_id="5.0",
            max_linear_vel="0.6",
        )
    )
    assert params["control_rate"] == 50.0 and isinstance(params["control_rate"], float)
    assert params["stand_on_start"] is False
    assert params["simulation_mode"] is True
    assert params["climb_gait_id"] == 5 and isinstance(params["climb_gait_id"], int)
    assert params["max_linear_vel"] == 0.6


@pytest.mark.parametrize("name,value", [("stand_on_start", "maybe"), ("climb_gait_id", "5.5")])
def test_invalid_values_are_rejected(name, value):
    module = _load_launch()
    with pytest.raises(ValueError):
        module.typed_parameters(_context(module, **{name: value}))
