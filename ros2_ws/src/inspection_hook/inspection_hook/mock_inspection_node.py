#!/usr/bin/env python3
"""ROS 2 waypoint inspection hook node for Unitree A2 patrol missions.

Phase 1 (default): observes /waypoint_manager/status entering DWELLING and logs
simulated payload inspection without stalling mission_manager.
Phase 2 (use_pause_resume=True): pauses waypoint_manager via /waypoint_manager/pause,
runs the pluggable payload hook, and resumes via /waypoint_manager/resume.
"""

from concurrent.futures import Future
import threading
import time
from typing import Callable, Optional

from nav_interfaces.msg import MissionEvent, MissionStatus
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger

from inspection_hook.inspection_logic import InspectionTracker, InspectionTrigger

PayloadHook = Callable[[InspectionTrigger], bool]


def _default_mock_payload(trigger: InspectionTrigger, wait_sec: float, logger) -> bool:
    """Phase 1 mock payload: wait up to configured duration and report success."""
    logger.info(
        f"[inspection_hook] Start mock inspection: mission={trigger.mission_id or '-'} "
        f"wp#{trigger.waypoint_idx} ({trigger.waypoint_name}) "
        f"dwell_rem={trigger.dwell_remaining_sec:.2f}s"
    )
    if wait_sec > 0.0:
        time.sleep(wait_sec)
    logger.info(
        f"[inspection_hook] Completed mock inspection: mission={trigger.mission_id or '-'} "
        f"wp#{trigger.waypoint_idx} ({trigger.waypoint_name})"
    )
    return True


class MockInspectionNode(Node):
    """Subscribes to /waypoint_manager/* topics and runs waypoint inspection hooks."""

    def __init__(self, payload_hook: Optional[PayloadHook] = None) -> None:
        super().__init__("mock_inspection_node")
        self._cb_group = ReentrantCallbackGroup()

        self.status_topic = str(
            self.declare_parameter("status_topic", "/waypoint_manager/status").value
        )
        self.feedback_topic = str(
            self.declare_parameter(
                "feedback_topic", "/waypoint_manager/mission_feedback"
            ).value
        )
        self.pause_service = str(
            self.declare_parameter("pause_service", "/waypoint_manager/pause").value
        )
        self.resume_service = str(
            self.declare_parameter("resume_service", "/waypoint_manager/resume").value
        )
        self.mock_dwell_sec = float(self.declare_parameter("mock_dwell_sec", 2.0).value)
        self.use_pause_resume = bool(
            self.declare_parameter("use_pause_resume", False).value
        )
        self.service_timeout_sec = float(
            self.declare_parameter("service_timeout_sec", 3.0).value
        )

        self._tracker = InspectionTracker()
        self._lock = threading.Lock()
        self._busy = False
        self._payload_hook = payload_hook or (
            lambda trig: _default_mock_payload(trig, self.mock_dwell_sec, self.get_logger())
        )

        self._pause_client = self.create_client(
            Trigger, self.pause_service, callback_group=self._cb_group
        )
        self._resume_client = self.create_client(
            Trigger, self.resume_service, callback_group=self._cb_group
        )
        self.create_subscription(
            MissionEvent,
            self.feedback_topic,
            self._on_feedback,
            10,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            MissionStatus,
            self.status_topic,
            self._on_status,
            10,
            callback_group=self._cb_group,
        )
        self.get_logger().info(
            "mock_inspection_node ready (status=%s use_pause_resume=%s mock_dwell_sec=%.2f)"
            % (self.status_topic, self.use_pause_resume, self.mock_dwell_sec)
        )

    def _on_feedback(self, msg: MissionEvent) -> None:
        with self._lock:
            self._tracker.record_feedback(
                msg.event, int(msg.waypoint_idx), msg.waypoint_name
            )

    def _on_status(self, msg: MissionStatus) -> None:
        with self._lock:
            trigger = self._tracker.process_status(
                msg.state,
                msg.mission_id,
                int(msg.current_waypoint_idx),
                float(msg.dwell_remaining_sec),
            )
            if trigger is None:
                return
            if self._busy:
                self.get_logger().warn(
                    f"Skipping wp#{trigger.waypoint_idx}: previous inspection still running"
                )
                return
            self._busy = True

        worker = threading.Thread(
            target=self._run_inspection_worker, args=(trigger,), daemon=True
        )
        worker.start()

    def _call_trigger(self, client, label: str) -> bool:
        if not client.wait_for_service(timeout_sec=self.service_timeout_sec):
            self.get_logger().error(f"Service {label} unavailable")
            return False
        future: Future = client.call_async(Trigger.Request())
        deadline = time.monotonic() + self.service_timeout_sec
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not future.done():
            self.get_logger().error(f"Service {label} timed out")
            return False
        res = future.result()
        if res is None or not res.success:
            msg = res.message if res is not None else "empty response"
            self.get_logger().warn(f"Service {label} rejected: {msg}")
            return False
        return True

    def _run_inspection_worker(self, trigger: InspectionTrigger) -> None:
        paused = False
        try:
            if self.use_pause_resume:
                paused = self._call_trigger(self._pause_client, self.pause_service)
            self._payload_hook(trigger)
        except Exception as exc:  # pragma: no cover - defensive guard
            self.get_logger().error(f"Inspection hook failed: {exc}")
        finally:
            if paused:
                self._call_trigger(self._resume_client, self.resume_service)
            with self._lock:
                self._busy = False


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MockInspectionNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
