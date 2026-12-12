"""Unit and HTTP server tests for web_console PiPER arm integration."""

import json
import threading
import urllib.request

from web_console.arm import ArmController, DEFAULT_PRESETS
from web_console.hub import MonitorStateHub
from web_console.server import make_server


def _online_state(**overrides):
    state = {
        "online": True,
        "connected": True,
        "enabled": True,
        "busy": False,
        "estop_locked": False,
        "simulation_mode": True,
        "can_port": "can_piper",
        "err_code": 0,
        "joints_deg": [0.0, 48.7, -60.2, 0.0, 25.8, 0.0],
        "gripper_mm": 30.0,
        "end_pose": {"x": 0.28, "y": 0.0, "z": 0.25, "roll": 0.0, "pitch": 1.57, "yaw": 0.0},
        "presets": [dict(p) for p in DEFAULT_PRESETS],
        "last_ok": True,
        "last_message": "ok",
    }
    state.update(overrides)
    return json.dumps(state, ensure_ascii=False)


def _http_json(url, method="GET", payload=None):
    data = json.dumps(payload).encode("utf-8") if payload is not None else None
    headers = {"Content-Type": "application/json"} if payload is not None else {}
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    with urllib.request.urlopen(req, timeout=3.0) as resp:
        return resp.status, json.loads(resp.read().decode("utf-8"))


def test_arm_controller_timeout_and_json_validation():
    ctrl = ArmController(state_timeout_sec=1.5)
    assert ctrl.get_status(now=10.0)["online"] is False

    # Ignore invalid payloads
    ctrl.update_state_json("{not valid", now=10.0)
    ctrl.update_state_json('["list-not-dict"]', now=10.0)
    assert ctrl.get_status(now=10.0)["online"] is False

    ctrl.update_state_json(_online_state(), now=10.0)
    st = ctrl.get_status(now=11.0)
    assert st["online"] is True
    assert st["connected"] is True
    assert st["enabled"] is True

    # Exceeds state_timeout_sec -> falls back to offline
    expired = ctrl.get_status(now=12.0)
    assert expired["online"] is False
    assert "超时" in expired["last_message"]


def test_arm_controller_safety_gates_and_publish():
    sent = []
    ctrl = ArmController(
        call_enable_fn=lambda enable: (True, f"enabled={enable}"),
        call_stop_fn=lambda: (True, "frozen"),
        publish_cmd_fn=sent.append,
        state_timeout_sec=2.0,
    )

    # Rejects motion commands when offline
    r0 = ctrl.execute_command({"action": "preset", "preset": "stow"}, now=10.0)
    assert r0["ok"] is False
    assert "未在线" in r0["message"]

    # Rejects when CAN disconnected
    ctrl.update_state_json(_online_state(connected=False, enabled=False), now=10.0)
    r1 = ctrl.execute_command({"action": "preset", "preset": "stow"}, now=10.5)
    assert r1["ok"] is False
    assert "未连接" in r1["message"]

    # Rejects when not enabled
    ctrl.update_state_json(_online_state(connected=True, enabled=False), now=10.0)
    r2 = ctrl.execute_command({"action": "jog_xyz", "dx": 0.01}, now=10.5)
    assert r2["ok"] is False
    assert "未使能" in r2["message"]

    # Rejects when estop locked
    ctrl.update_state_json(_online_state(connected=True, enabled=True, estop_locked=True), now=10.0)
    r3 = ctrl.execute_command({"action": "jog_joint", "joint": 0, "delta_rad": 0.05}, now=10.5)
    assert r3["ok"] is False
    assert "急停锁定" in r3["message"]

    # Succeeds once online + connected + enabled + unlocked
    ctrl.update_state_json(_online_state(connected=True, enabled=True, estop_locked=False), now=10.0)

    # Teaching a preset the bridge does not advertise is dropped before publishing
    unknown = ctrl.execute_command({"action": "save_preset", "preset": "ghost"}, now=10.5)
    assert unknown["ok"] is False
    assert "未知预设姿态" in unknown["message"]
    assert sent == []

    for req in (
        {"action": "preset", "preset": "stow"},
        {"action": "save_preset", "preset": "stow"},
        {"action": "jog_xyz", "dx": 0.01, "dy": 0.0, "dz": 0.0},
        {"action": "jog_joint", "joint": 2, "delta_rad": 0.05},
        {"action": "gripper", "mode": "open"},
    ):
        res = ctrl.execute_command(req, now=10.5)
        assert res["ok"] is True
        assert res["cmd_id"].startswith("arm-")

    assert len(sent) == 5
    decoded = [json.loads(s) for s in sent]
    assert [d["action"] for d in decoded] == ["preset", "save_preset", "jog_xyz", "jog_joint", "gripper"]
    assert decoded[1]["preset"] == "stow" and decoded[1]["cmd_id"] == "arm-2"
    stop_res = ctrl.execute_command({"action": "stop"}, now=10.5)
    assert stop_res["ok"] is True
    assert stop_res["message"] == "frozen"
    assert isinstance(stop_res["arm"], dict)


def test_arm_controller_hold_jog_needs_motion_gates_but_release_does_not():
    sent = []
    ctrl = ArmController(publish_cmd_fn=sent.append, state_timeout_sec=2.0)
    hold = {"action": "jog_joint_hold", "joint": 1, "dir": 1, "hold": True}

    # Starting / refreshing a hold is a motion command
    ctrl.update_state_json(_online_state(enabled=False), now=10.0)
    denied = ctrl.execute_command(dict(hold), now=10.5)
    assert denied["ok"] is False and "未使能" in denied["message"]
    ctrl.update_state_json(_online_state(estop_locked=True), now=10.0)
    denied = ctrl.execute_command(dict(hold), now=10.5)
    assert denied["ok"] is False and "急停锁定" in denied["message"]
    assert sent == []

    # Releasing must still reach the bridge while estop-locked, otherwise the joint keeps moving
    release = {"action": "jog_joint_hold", "joint": 1, "dir": 1, "hold": False, "press_id": 3}
    res = ctrl.execute_command(dict(release), now=10.5)
    assert res["ok"] is True and res["cmd_id"].startswith("arm-")
    assert json.loads(sent[0]) == dict(release, cmd_id="arm-1")

    ctrl.update_state_json(_online_state(), now=10.0)
    started = dict(hold, joint=5, dir=-1, press_id=4)
    res = ctrl.execute_command(started, now=10.5)
    assert res["ok"] is True
    assert json.loads(sent[1]) == dict(started, cmd_id="arm-2")

    # Offline there is no bridge to talk to, held or released
    assert ctrl.execute_command(dict(release), now=20.0)["ok"] is False
    assert len(sent) == 2


def test_arm_controller_xyz_hold_follows_the_same_gates_as_the_joint_hold():
    sent = []
    ctrl = ArmController(publish_cmd_fn=sent.append, state_timeout_sec=2.0)
    hold = {"action": "jog_xyz_hold", "axis": 0, "dir": -1, "hold": True, "press_id": 11}

    # Starting / refreshing a hold is a motion command
    ctrl.update_state_json(_online_state(enabled=False), now=10.0)
    denied = ctrl.execute_command(dict(hold), now=10.5)
    assert denied["ok"] is False and "未使能" in denied["message"]
    ctrl.update_state_json(_online_state(estop_locked=True), now=10.0)
    denied = ctrl.execute_command(dict(hold), now=10.5)
    assert denied["ok"] is False and "急停锁定" in denied["message"]
    assert sent == []

    # Releasing must still reach the bridge while estop-locked, otherwise the end effector keeps moving
    release = dict(hold, hold=False)
    res = ctrl.execute_command(dict(release), now=10.5)
    assert res["ok"] is True and res["cmd_id"].startswith("arm-")
    assert json.loads(sent[0]) == dict(release, cmd_id="arm-1")

    ctrl.update_state_json(_online_state(), now=10.0)
    res = ctrl.execute_command(dict(hold), now=10.5)
    assert res["ok"] is True
    assert json.loads(sent[1]) == dict(hold, cmd_id="arm-2")


def test_http_endpoints_and_html_contain_arm_controls():
    hub = MonitorStateHub()
    enable_calls = []
    stop_calls = []
    cmd_msgs = []

    hub.bind(
        call_trigger=lambda _name: (True, "ok"),
        publish_cmd_vel=lambda _v: None,
        publish_neupan_stop=lambda: None,
        publish_estop=lambda _v: None,
        subscribe_image=lambda _t: None,
        unsubscribe_image=lambda: None,
        start_mission=lambda _wps, _map: (True, "ok"),
        call_arm_enable=lambda en: (enable_calls.append(en) or (True, "ok-en" if en else "ok-dis")),
        call_arm_stop=lambda: (stop_calls.append(True) or (True, "ok-stop")),
        publish_arm_command=cmd_msgs.append,
    )
    hub.arm.update_state_json(_online_state())

    srv = make_server("127.0.0.1", 0, hub, enable_tls=False)
    thread = threading.Thread(target=srv.serve_forever, daemon=True)
    thread.start()
    base = f"http://127.0.0.1:{srv.server_port}"
    try:
        with urllib.request.urlopen(f"{base}/", timeout=3.0) as resp:
            html = resp.read().decode("utf-8")
        for marker in ('id="armCard"', "上使能", "折叠收拢", "设为当前姿态", "末端 XYZ 点动", "关节微调", "夹爪张开", "夹爪闭合",
                       "jog_joint_hold", "jog_xyz_hold", "按住持续运动", "armHoldButton(btn, 'xyz')"):
            assert marker in html

        code, state = _http_json(f"{base}/api/state")
        assert code == 200
        assert state["api_version"] == 2
        assert state["arm"]["online"] is True
        assert state["arm"]["can_port"] == "can_piper"

        code, res_en = _http_json(f"{base}/api/arm/enable", method="POST", payload={"enable": True})
        assert code == 200 and res_en["ok"] is True
        code, res_dis = _http_json(f"{base}/api/arm/enable", method="POST", payload={"enable": False})
        assert code == 200 and res_dis["ok"] is True
        assert enable_calls == [True, False]

        code, res_stop = _http_json(f"{base}/api/arm/stop", method="POST", payload={})
        assert code == 200 and res_stop["ok"] is True
        assert len(stop_calls) == 1

        code, res_cmd = _http_json(
            f"{base}/api/arm/command",
            method="POST",
            payload={"action": "jog_xyz", "dx": 0.01, "dy": 0.0, "dz": 0.0},
        )
        assert code == 200 and res_cmd["ok"] is True
        assert len(cmd_msgs) == 1 and json.loads(cmd_msgs[0])["dx"] == 0.01

        code, res_teach = _http_json(
            f"{base}/api/arm/command", method="POST", payload={"action": "save_preset", "preset": "stow"}
        )
        assert code == 200 and res_teach["ok"] is True
        assert len(cmd_msgs) == 2
        assert json.loads(cmd_msgs[1])["action"] == "save_preset"
        assert json.loads(cmd_msgs[1])["preset"] == "stow"

        code, bad_cmd = _http_json(
            f"{base}/api/arm/command", method="POST", payload={"action": "unknown_op"}
        )
        assert code == 200 and bad_cmd["ok"] is False
    finally:
        srv.shutdown()
        srv.server_close()
