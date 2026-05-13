from __future__ import annotations
from enum import Enum
from typing import Optional, TYPE_CHECKING

if TYPE_CHECKING:
    from connection import Connection


class ZoneType(Enum):
    """Enumeration of zone categories that control movement
    cost and accessibility."""
    NORMAL = "normal"
    BLOCKED = "blocked"
    RESTRICTED = "restricted"
    PRIORITY = "priority"

    @property
    def movement_cost(self) -> int:
        """Return the turn cost to enter a zone of this type."""
        costs: dict["ZoneType", int] = {
            ZoneType.NORMAL: 1,
            ZoneType.BLOCKED: -1,
            ZoneType.RESTRICTED: 2,
            ZoneType.PRIORITY: 1,
        }
        return costs[self]

    @property
    def is_accessible(self) -> bool:
        """Return False for BLOCKED zones; True for all others."""
        return self != ZoneType.BLOCKED


class Zone:
    """A node in the drone routing graph with position, type, and capacity."""

    def __init__(
        self,
        name: str,
        x: int,
        y: int,
        zone_type: ZoneType = ZoneType.NORMAL,
        color: Optional[str] = None,
        max_drones: int = 1,
        is_start: bool = False,
        is_end: bool = False,
    ) -> None:
        """Initialise zone with spatial and routing metadata."""
        self.name: str = name
        self.x: int = x
        self.y: int = y
        self.zone_type: ZoneType = zone_type
        self.color: Optional[str] = color
        self.max_drones: int = max_drones
        self.is_start: bool = is_start
        self.is_end: bool = is_end
        self.neighbors: list[tuple[Zone, Connection]] = []
        self.current_drones: int = 0

    @property
    def movement_cost(self) -> int:
        """Return the number of turns required to enter this zone."""
        return self.zone_type.movement_cost

    @property
    def is_accessible(self) -> bool:
        """Return False if the zone is BLOCKED and cannot be entered."""
        return self.zone_type.is_accessible

    @property
    def has_capacity(self) -> bool:
        """Return True if the zone can accept at least one more drone."""
        if self.is_end:
            return True
        return self.current_drones < self.max_drones

    @property
    def available_capacity(self) -> int:
        """Return the number of additional drones this zone can hold."""
        if self.is_end:
            return 999_999
        return max(0, self.max_drones - self.current_drones)

    def add_neighbor(self, zone: Zone, connection: Connection) -> None:
        """Register *zone* as a neighbour reachable via *connection*."""
        self.neighbors.append((zone, connection))

    def enter(self) -> bool:
        """Increment drone count; return False if at capacity
        (end zone always returns True)."""
        if not self.has_capacity:
            return False
        if not self.is_end:
            self.current_drones += 1
        return True

    def leave(self) -> None:
        """Decrement drone count when a drone departs (no-op for end zone)."""
        if not self.is_end and self.current_drones > 0:
            self.current_drones -= 1

    def __repr__(self) -> str:
        """Return a compact debug string."""
        tag = "[START]" if self.is_start else ("[END]" if self.is_end else "")
        return (
            f"Zone({self.name}{tag} at ({self.x},{self.y}) "
            f"type={self.zone_type.value} "
            f"drones={self.current_drones}/{self.max_drones})"
        )
