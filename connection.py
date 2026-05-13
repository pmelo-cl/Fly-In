from __future__ import annotations
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from zone import Zone


class Connection:
    """Bidirectional link between two zones with
    configurable drone capacity."""

    def __init__(
        self,
        zone_a: Zone,
        zone_b: Zone,
        max_link_capacity: int = 1,
    ) -> None:
        """Initialise a connection; raise ValueError if capacity < 1."""
        if max_link_capacity < 1:
            raise ValueError(
                f"max_link_capacity must be >= 1, got {max_link_capacity}"
            )
        self.zone_a: Zone = zone_a
        self.zone_b: Zone = zone_b
        self.max_link_capacity: int = max_link_capacity
        self.current_usage: int = 0

    @property
    def name(self) -> str:
        """Canonical sorted name: 'zoneA-zoneB'."""
        a, b = sorted([self.zone_a.name, self.zone_b.name])
        return f"{a}-{b}"

    @property
    def has_capacity(self) -> bool:
        """Return True if at least one drone slot is available."""
        return self.current_usage < self.max_link_capacity

    @property
    def available_capacity(self) -> int:
        """Return the number of additional drones that can
        traverse this connection."""
        return max(0, self.max_link_capacity - self.current_usage)

    def other_end(self, zone: Zone) -> Zone:
        """Return the zone at the opposite end of the
        connection from *zone*."""
        if zone is self.zone_a:
            return self.zone_b
        if zone is self.zone_b:
            return self.zone_a
        raise ValueError(
            f"Zone '{zone.name}' is not an endpoint of "
            f"connection '{self.name}'"
        )

    def acquire(self) -> bool:
        """Increment usage by one; return False if already at capacity."""
        if not self.has_capacity:
            return False
        self.current_usage += 1
        return True

    def release(self) -> None:
        """Decrement usage by one (floor 0)."""
        if self.current_usage > 0:
            self.current_usage -= 1

    def connects(self, zone_a: Zone, zone_b: Zone) -> bool:
        """Return True if this connection links
        exactly *zone_a* and *zone_b*."""
        return (
            (self.zone_a is zone_a and self.zone_b is zone_b)
            or (self.zone_a is zone_b and self.zone_b is zone_a)
        )

    def __repr__(self) -> str:
        """Return a debug-friendly string representation."""
        return (
            f"Connection({self.zone_a.name} <-> {self.zone_b.name} "
            f"capacity={self.current_usage}/{self.max_link_capacity})"
        )
