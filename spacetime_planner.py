from __future__ import annotations

from typing import Optional

from zone import Zone
from path import Path
from connection import Connection
from drone import Drone
from parser import MapData

_INFINITY = 10**9

ScheduleSlot = tuple[Zone, Connection, int]


class ReservationTable:
    """Tracks which zones and connections are reserved at each turn."""
    def __init__(self) -> None:
        self._zone_usage: dict[tuple[str, int], int] = {}
        self._conn_usage: dict[tuple[str, int], int] = {}
        self._zone_cap: dict[str, int] = {}
        self._conn_cap: dict[str, int] = {}

    def register_zone(self, zone: Zone) -> None:
        self._zone_cap[zone.name] = _INFINITY if zone.is_end else \
            zone.max_drones

    def register_connection(self, conn: Connection) -> None:
        self._conn_cap[conn.name] = conn.max_link_capacity

    def zone_free_at(self, zone: str, turn: int) -> bool:
        cap = self._zone_cap.get(zone, 1)
        used = self._zone_usage.get((zone, turn), 0)
        return used < cap

    def conn_free_at(self, conn: str, turn: int) -> bool:
        cap = self._conn_cap.get(conn, 1)
        used = self._conn_usage.get((conn, turn), 0)
        return used < cap

    def earliest_free_turn_for_zone(self, zone: str, from_turn: int) -> int:
        turn = from_turn
        while True:
            if self.zone_free_at(zone, turn):
                return turn
            turn += 1

    def earliest_free_turn_for_conn(self, conn: str, from_turn: int) -> int:
        turn = from_turn
        while True:
            if self.conn_free_at(conn, turn):
                return turn
            turn += 1

    def reserve_zone(self, zone: str, turn: int) -> None:
        key = (zone, turn)
        self._zone_usage[key] = self._zone_usage.get(key, 0) + 1

    def reserve_conn(self, conn: str, turn: int) -> None:
        key = (conn, turn)
        self._conn_usage[key] = self._conn_usage.get(key, 0) + 1


def _find_connection(from_zone: Zone, to_zone: Zone) -> Optional[Connection]:
    for neigh, conn in from_zone.neighbors:
        if neigh.name == to_zone.name:
            return conn
    return None


def _attempt_corridor_scheduling(
    corridor: list[Zone],
    start: Zone,
    departure_turn: int,
    table: ReservationTable,
) -> Optional[list[ScheduleSlot]]:
    """Schedule each corridor step using the earliest free slot."""
    schedule = []
    cur_zone = start
    cur_turn = departure_turn

    for target in corridor:
        conn = _find_connection(cur_zone, target)
        if conn is None:
            return None

        step_cost = target.movement_cost
        depart = cur_turn
        while True:
            arrive = depart + step_cost
            if not table.conn_free_at(conn.name, depart):
                depart += 1
                continue
            if not target.is_end:
                if not table.zone_free_at(target.name, arrive):
                    depart += 1
                    continue
                if step_cost == 2 and not table.zone_free_at(target.name,
                                                             depart + 1):
                    depart += 1
                    continue
            # All resources free, schedule this step
            schedule.append((target, conn, arrive))
            cur_zone = target
            cur_turn = arrive
            break

    return schedule


def _first_connection_name(start: Zone, path: Path) -> str:
    if not path.steps:
        return ""
    first_zone = path.steps[0].zone.name
    for neigh, conn in start.neighbors:
        if neigh.name == first_zone:
            return conn.name
    return ""


def _find_common_merge_zone(base_paths: list[Path]) -> Optional[str]:
    if not base_paths:
        return None

    common = {step.zone.name for step in base_paths[0].steps}
    for path in base_paths[1:]:
        common &= {step.zone.name for step in path.steps}

    best_name: Optional[str] = None
    best_cap = 0
    best_pos = _INFINITY

    for pos, step in enumerate(base_paths[0].steps):
        zone = step.zone
        if zone.name not in common or zone.is_end:
            continue
        if zone.max_drones > best_cap or (zone.max_drones == best_cap
                                          and pos < best_pos):
            best_cap = zone.max_drones
            best_name = zone.name
            best_pos = pos
    return best_name


def plan_greedy_corridors(
    data: MapData,
    drones: list[Drone],
    base_paths: list[Path],
) -> ReservationTable:
    """
    Greedy corridor planning: assign each drone to a path and schedule it
    using earliest free slots. Prioritizes common merge zone.
    """
    assert data.start_zone is not None
    assert data.end_zone is not None

    table = ReservationTable()
    for zone in data.zones.values():
        table.register_zone(zone)
    for conn in data.connections:
        table.register_connection(conn)

    # Order drones by the maximum total cost among all candidate paths
    drones_sorted = sorted(
        drones,
        key=lambda d: max((p.total_cost for p in base_paths), default=0),
        reverse=True,
    )

    next_departure = 1

    for drone in drones_sorted:
        merge_zone = _find_common_merge_zone(base_paths)

        best_merge_arrival = _INFINITY
        best_goal_arrival = _INFINITY
        best_departure = _INFINITY
        best_path: Optional[Path] = None
        best_schedule: Optional[list[ScheduleSlot]] = None

        for path in base_paths:
            corridor = [step.zone for step in path.steps]
            first_conn = _first_connection_name(data.start_zone, path)

            # Compute earliest departure turn for this path
            dep = table.earliest_free_turn_for_conn(
                first_conn,
                from_turn=next_departure,
            )

            schedule = _attempt_corridor_scheduling(
                corridor=corridor,
                start=data.start_zone,
                departure_turn=dep,
                table=table,
            )
            if schedule is None:
                continue

            goal_arrival = schedule[-1][2]
            merge_arrival = goal_arrival
            if merge_zone is not None:
                for zone, _, arrive in schedule:
                    if zone.name == merge_zone:
                        merge_arrival = arrive
                        break

            # Compare: primary = merge_arrival, secondary = goal_arrival,
            # tertiary = dep
            if (merge_arrival < best_merge_arrival or
                (merge_arrival == best_merge_arrival and goal_arrival
                 < best_goal_arrival) or
                (merge_arrival == best_merge_arrival and goal_arrival
                 == best_goal_arrival and dep < best_departure)):
                best_merge_arrival = merge_arrival
                best_goal_arrival = goal_arrival
                best_departure = dep
                best_path = path
                best_schedule = schedule

        # Commit the best found (or fallback)
        if best_schedule is not None and best_path is not None:
            drone.assign_path(best_path)
            drone.departure_turn = best_departure

            # Reserve all resources
            for zone, conn, arrive_turn in best_schedule:
                table.reserve_zone(zone.name, arrive_turn)
                depart_turn = arrive_turn - zone.movement_cost
                table.reserve_conn(conn.name, depart_turn)
                if zone.movement_cost == 2:
                    table.reserve_zone(zone.name, depart_turn + 1)
        else:
            # Fallback: assign first path and earliest departure
            fallback = base_paths[0] if base_paths else None
            if fallback is not None:
                dep = table.earliest_free_turn_for_conn(
                    _first_connection_name(data.start_zone, fallback),
                    from_turn=next_departure,
                )
                drone.assign_path(fallback)
                drone.departure_turn = dep
            else:
                drone.departure_turn = next_departure

        # Update next departure to the turn used by this drone (no spacing)
        next_departure = drone.departure_turn

    return table
