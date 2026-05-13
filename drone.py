from __future__ import annotations
from enum import Enum
from typing import Optional, TYPE_CHECKING

if TYPE_CHECKING:
    from zone import Zone
    from connection import Connection
    from path import Path


class DroneStatus(Enum):
    """Lifecycle states a drone can be in during the simulation."""
    WAITING = "waiting"
    MOVING = "moving"
    IN_TRANSIT = "in_transit"
    DELIVERED = "delivered"


class Drone:
    """Represents a single drone: tracks position, path, and movement state."""

    def __init__(self, drone_id: int, start_zone: Zone) -> None:
        """Initialise the drone at *start_zone* with no path assigned."""
        self.drone_id: int = drone_id
        self.current_zone: Zone = start_zone
        self.path: Optional[Path] = None
        self.status: DroneStatus = DroneStatus.WAITING
        self.connection_in_transit: Optional[Connection] = None
        self.turns_remaining_on_connection: int = 0
        self.path_index: int = 0
        self.total_turns: int = 0
        self.departure_turn: int = 1

    @property
    def label(self) -> str:
        """Return the display label used in simulation output, e.g. 'D1'."""
        return f"D{self.drone_id}"

    @property
    def is_delivered(self) -> bool:
        """Return True when the drone has reached the end zone."""
        return self.status == DroneStatus.DELIVERED

    @property
    def is_in_transit(self) -> bool:
        """Return True while the drone is crossing a
        restricted (2-turn) connection."""
        return self.status == DroneStatus.IN_TRANSIT

    @property
    def next_zone(self) -> Optional[Zone]:
        """Return the next zone on the assigned path, or None if at end."""
        if self.path is None:
            return None
        return self.path.next_zone(self.path_index)

    @property
    def next_connection(self) -> Optional[Connection]:
        """Return the next connection on the assigned path, or None."""
        if self.path is None:
            return None
        return self.path.next_connection(self.path_index)

    def assign_path(self, path: Path) -> None:
        """Assign *path* to this drone and reset the step index."""
        self.path = path
        self.path_index = 0

    def begin_move(self, connection: Connection, turns_needed: int) -> None:
        """Start moving along *connection*; acquire it and
        set the transit state."""
        self.connection_in_transit = connection
        self.turns_remaining_on_connection = turns_needed
        self.status = (
            DroneStatus.IN_TRANSIT if turns_needed == 2 else DroneStatus.MOVING
        )
        connection.acquire()

    def tick(self) -> bool:
        """Advance one simulation turn.
        Returns True when movement is complete."""
        if self.turns_remaining_on_connection > 0:
            self.turns_remaining_on_connection -= 1
            self.total_turns += 1
        return self.turns_remaining_on_connection == 0

    def arrive(self, zone: Zone) -> None:
        """Complete movement: release the connection,
        update zone counters, advance path index."""
        if self.connection_in_transit is not None:
            self.connection_in_transit.release()
            self.connection_in_transit = None

        self.current_zone.leave()
        self.current_zone = zone
        zone.enter()
        self.path_index += 1

        if zone.is_end:
            self.status = DroneStatus.DELIVERED
        else:
            self.status = DroneStatus.WAITING

    def wait(self) -> None:
        """Spend one turn waiting in place."""
        self.total_turns += 1
        self.status = DroneStatus.WAITING

    def __repr__(self) -> str:
        """Return a compact debug string."""
        zone_name = self.current_zone.name if self.current_zone else "none"
        return (
            f"Drone(id={self.drone_id} zone={zone_name} "
            f"status={self.status.value} turns={self.total_turns})"
        )
