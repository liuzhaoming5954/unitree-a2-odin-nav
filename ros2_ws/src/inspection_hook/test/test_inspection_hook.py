"""Unit tests for inspection_hook state tracking and ROS 2 pause/resume integration."""

from pathlib import Path
import sys
import threading
import time

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from inspection_hook.inspection_logic import InspectionTracker, InspectionTrigger  # noqa: E402


def test_triggers_once_per_dwelling_visit():
    tracker = InspectionTracker()
    tracker.record_feedback("DWELLING", 0, "valve_a")

    assert tracker.process_status("NAVIGATING", "m1", 0, 0.0) is None
    assert tracker.process_status("ALIGNING", "m1", 0, 0.0) is None

    trig = tracker.process_status("DWELLING", "m1", 0, 2.0)
    assert trig is not None
    assert trig.mission_id == "m1"
    assert trig.waypoint_idx == 0
    assert trig.waypoint_name == "valve_a"

    # Repeated DWELLING status ticks for same waypoint must not retrigger
    assert tracker.process_status("DWELLING", "m1", 0, 1.5) is None
    assert tracker.process_status("DWELLING", "m1", 0, 0.5) is None


def test_pause_resume_during_dwelling_does_not_retrigger():
    tracker = InspectionTracker()
    trig = tracker.process_status("DWELLING", "m1", 1, 2.0)
    assert trig is not None
    assert trig.waypoint_name == "waypoint_1"

    assert tracker.process_status("PAUSED", "m1", 1, 2.0) is None
    assert tracker.process_status("DWELLING", "m1", 1, 2.0) is None


def test_loop_mission_retriggers_same_waypoint_on_next_visit():
    tracker = InspectionTracker()
    assert tracker.process_status("DWELLING", "m_loop", 0, 2.0) is not None

    # Moving away in loop resets active visit
    assert tracker.process_status("NAVIGATING", "m_loop", 0, 0.0) is None
    trig2 = tracker.process_status("DWELLING", "m_loop", 0, 2.0)
    assert trig2 is not None
    assert trig2.waypoint_idx == 0


def test_mock_inspection_node_pause_resume_flow():
    nav_interfaces = __import__("pytest").importorskip("nav_interfaces.msg")
    rclpy = __import__("rclpy")
    from rclpy.executors import SingleThreadedExecutor
    from std_srvs.srv import Trigger

    from inspection_hook.mock_inspection_node import MockInspectionNode

    rclpy.init()
    try:
        calls = []
        done = threading.Event()

        def hook(trigger):
            calls.append(("hook", trigger.waypoint_idx, trigger.waypoint_name))
            return True

        node = MockInspectionNode(payload_hook=hook)
        node.use_pause_resume = True
        node.mock_dwell_sec = 0.0

        srv_node = rclpy.create_node("test_waypoint_manager_stub")

        def on_pause(_req, res):
            calls.append(("pause",))
            res.success = True
            res.message = "paused"
            return res

        def on_resume(_req, res):
            calls.append(("resume",))
            res.success = True
            res.message = "resumed"
            return res

        srv_node.create_service(Trigger, "/waypoint_manager/pause", on_pause)
        srv_node.create_service(Trigger, "/waypoint_manager/resume", on_resume)

        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(srv_node)
        spin_thread = threading.Thread(target=executor.spin, daemon=True)
        spin_thread.start()

        ev = nav_interfaces.MissionEvent()
        ev.event = "DWELLING"
        ev.waypoint_idx = 2
        ev.waypoint_name = "pump_station"
        node._on_feedback(ev)

        st = nav_interfaces.MissionStatus()
        st.state = "DWELLING"
        st.mission_id = "m_ros"
        st.current_waypoint_idx = 2
        st.dwell_remaining_sec = 2.0
        node._on_status(st)

        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            with node._lock:
                busy = node._busy
            if not busy and ("resume",) in calls:
                done.set()
                break
            time.sleep(0.01)

        assert done.is_set()
        assert calls == [("pause",), ("hook", 2, "pump_station"), ("resume",)]

        # Also exercise the default Phase 1 mock payload with the real rclpy logger.
        default_node = MockInspectionNode()
        default_node.mock_dwell_sec = 0.0
        default_trig = InspectionTrigger(
            mission_id="m_default",
            waypoint_idx=0,
            waypoint_name="lobby",
            dwell_remaining_sec=1.5,
        )
        assert default_node._payload_hook(default_trig) is True
        default_node.destroy_node()

        executor.shutdown()
        spin_thread.join(timeout=1.0)
        srv_node.destroy_node()
        node.destroy_node()
    finally:
        rclpy.shutdown()
