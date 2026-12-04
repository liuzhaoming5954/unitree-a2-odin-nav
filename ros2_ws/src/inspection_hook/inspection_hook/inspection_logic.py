"""Pure state-tracking logic for waypoint arrival inspection triggers."""

from dataclasses import dataclass
from typing import Dict, Optional, Tuple

_HOLD_VISIT_STATES = {"DWELLING", "PAUSED"}
_RESET_VISIT_STATES = {
    "IDLE",
    "NAVIGATING",
    "ARRIVED",
    "ALIGNING",
    "RETURNING_HOME",
    "CANCELLED",
    "COMPLETED",
    "FAILED",
}


@dataclass(frozen=True)
class InspectionTrigger:
    """Represents a single deduplicated waypoint visit ready for inspection."""

    mission_id: str
    waypoint_idx: int
    waypoint_name: str
    dwell_remaining_sec: float


class InspectionTracker:
    """Tracks mission_manager status and emits one trigger per DWELLING visit.

    Preserves the active visit across PAUSED -> DWELLING transitions so Phase 2
    pause/resume payload execution does not double-trigger the same waypoint,
    while resetting when navigation advances or loops to a subsequent visit.
    """

    def __init__(self) -> None:
        self._active_visit: Optional[Tuple[str, int]] = None
        self._waypoint_names: Dict[int, str] = {}

    def record_feedback(self, event: str, waypoint_idx: int, waypoint_name: str) -> None:
        """Cache waypoint names reported on /waypoint_manager/mission_feedback."""
        if waypoint_name:
            self._waypoint_names[int(waypoint_idx)] = waypoint_name
        if event in {"IDLE", "COMPLETED", "CANCELLED", "FAILED"}:
            self._active_visit = None

    def process_status(
        self,
        state: str,
        mission_id: str,
        waypoint_idx: int,
        dwell_remaining_sec: float,
    ) -> Optional[InspectionTrigger]:
        """Evaluate a MissionStatus sample and return a trigger on DWELLING entry."""
        visit_key = (mission_id, int(waypoint_idx))

        if state in _RESET_VISIT_STATES:
            self._active_visit = None
            return None

        if state == "PAUSED":
            return None

        if state in _HOLD_VISIT_STATES:
            if self._active_visit == visit_key:
                return None
            self._active_visit = visit_key
            name = self._waypoint_names.get(int(waypoint_idx), f"waypoint_{waypoint_idx}")
            return InspectionTrigger(
                mission_id=mission_id,
                waypoint_idx=int(waypoint_idx),
                waypoint_name=name,
                dwell_remaining_sec=float(dwell_remaining_sec),
            )

        return None
