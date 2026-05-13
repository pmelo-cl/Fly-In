from __future__ import annotations
from typing import Optional, TYPE_CHECKING

if TYPE_CHECKING:
    from zone import Zone
    from connection import Connection


class PathStep:
    """A single step in a Path: destination zone, connection used,
    and turn cost."""

    def __init__(
        self,
        zone: Zone,
        connection: Connection,
        cost: int,
    ) -> None:
        """Store zone, connection and movement cost for this step."""
        self.zone: Zone = zone
        self.connection: Connection = connection
        self.cost: int = cost

    def __repr__(self) -> str:
        """Return a compact debug string."""
        return (
            f"Step(-> {self.zone.name} via "
            f"{self.connection.name} cost={self.cost})"
        )


class Path:
    """An ordered sequence of steps from a start zone to a destination."""

    def __init__(self, start_zone: Zone) -> None:
        """Initialise an empty path starting at *start_zone*."""
        self.start_zone: Zone = start_zone
        self.steps: list[PathStep] = []

    @property
    def total_cost(self) -> int:
        """Return the sum of movement costs across all steps."""
        return sum(step.cost for step in self.steps)

    @property
    def length(self) -> int:
        """Return the number of steps in this path."""
        return len(self.steps)

    @property
    def zones(self) -> list[Zone]:
        """Return all zones visited, including the start zone."""
        return [self.start_zone] + [step.zone for step in self.steps]

    @property
    def end_zone(self) -> Optional[Zone]:
        """Return the final zone of the path, or None if the path is empty."""
        if not self.steps:
            return None
        return self.steps[-1].zone

    def add_step(self, zone: Zone, connection: Connection) -> None:
        """Append a step to *zone* via *connection* with the
        zone's movement cost."""
        cost = zone.movement_cost
        self.steps.append(PathStep(zone, connection, cost))

    def next_zone(self, path_index: int) -> Optional[Zone]:
        """Return the zone at *path_index*, or None if the
        index is out of range."""
        if path_index >= len(self.steps):
            return None
        return self.steps[path_index].zone

    def next_connection(self, path_index: int) -> Optional[Connection]:
        """Return the connection at *path_index*, or None if out of range."""
        if path_index >= len(self.steps):
            return None
        return self.steps[path_index].connection

    def is_priority_preferred(self) -> bool:
        """Return True if any step passes through a PRIORITY zone."""
        from zone import ZoneType
        return any(
            step.zone.zone_type == ZoneType.PRIORITY for step in self.steps
        )

    def __repr__(self) -> str:
        """Return a one-line debug representation of the path."""
        zone_names = " -> ".join(z.name for z in self.zones)
        return f"Path({zone_names}, total_cost={self.total_cost})"

    def display(self) -> str:
        """Return a multi-line human-readable description of all steps."""
        lines: list[str] = [
            f"Path from '{self.start_zone.name}' "
            f"({self.length} steps, cost={self.total_cost}):"
        ]
        for index, step in enumerate(self.steps, start=1):
            lines.append(
                f"  Step {index}: -> {step.zone.name} "
                f"[{step.zone.zone_type.value}] "
                f"via {step.connection.name} "
                f"(cost={step.cost})"
            )
        return "\n".join(lines)
