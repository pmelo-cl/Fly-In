"""
Turn-based simulation engine.

The SpaceTimePlanner produces conflict-free schedules upfront so no reactive
rerouting is needed during execution.

Each call to advance_turn() runs one simulation tick and returns the list of
move tokens produced that turn, following the format required by the subject:
D<ID>-<zone> or D<ID>-<connection>.
"""

from parser import MapData
from drone import Drone, DroneStatus
from astar import find_k_shortest_paths
from spacetime_planner import ReservationTable, plan_greedy_corridors


_K_PATHS: int = 7


class SimState:
    """Full simulation state: drones, paths, reservation table, turn counter"""

    def __init__(self, data: MapData) -> None:
        """Initialise the simulation: plan paths for all drones upfront.

        Args:
            data: Parsed map data including zones, connections and drone count.
        """
        self.data: MapData = data
        self.turn: int = 0
        self.finished: bool = False
        self.turn_log: list[str] = []

        assert data.start_zone is not None
        data.start_zone.max_drones = data.nb_drones
        data.start_zone.current_drones = data.nb_drones

        self.drones: list[Drone] = [
            Drone(i, data.start_zone) for i in range(1, data.nb_drones + 1)
        ]

        assert data.end_zone is not None

        base_paths = find_k_shortest_paths(
            data.start_zone, data.end_zone, k=_K_PATHS
        )

        self.reservation_table: ReservationTable = plan_greedy_corridors(
            data=data,
            drones=self.drones,
            base_paths=base_paths,
        )

    def advance_turn(self) -> list[str]:
        """Advance the simulation by one turn and return the move tokens.

        Returns:
            List of strings in format 'D<id>-<zone>' or 'D<id>-<conn>'.
            Empty list when nothing moved or the simulation is
            already finished.
        """
        if self.finished:
            return []

        self.turn += 1
        move_tokens: list[str] = []
        arrivals_by_zone: dict[str, int] = {}

        for drone in self.drones:
            if drone.is_delivered:
                continue
            if drone.status in (DroneStatus.MOVING, DroneStatus.IN_TRANSIT):
                arrived = drone.tick()
                if arrived:
                    dest = (
                        drone.path.next_zone(drone.path_index)
                        if drone.path else None
                    )
                    if dest is not None:
                        drone.arrive(dest)
                        move_tokens.append(f"{drone.label}-{dest.name}")
                        arrivals_by_zone[dest.name] = (
                            arrivals_by_zone.get(dest.name, 0) + 1
                        )

        waiting_drones = [
            d for d in self.drones
            if not d.is_delivered and d.status == DroneStatus.WAITING
        ]

        zone_entries_this_turn: dict[str, int] = {}
        zone_exits_this_turn: dict[str, int] = {}
        conn_usage_this_turn: dict[str, int] = {}

        for drone in waiting_drones:
            if drone.path is None:
                drone.wait()
                continue
            if self.turn < drone.departure_turn:
                drone.wait()
                continue

            next_zone = drone.next_zone
            next_conn = drone.next_connection

            if next_zone is None or next_conn is None:
                drone.wait()
                continue

            committed_on_conn = conn_usage_this_turn.get(next_conn.name, 0)
            if (next_conn.current_usage + committed_on_conn
                    >= next_conn.max_link_capacity):

                drone.wait()
                continue

            if not next_zone.is_end:
                projected_entries = zone_entries_this_turn.get(
                    next_zone.name, 0
                )
                projected_exits = zone_exits_this_turn.get(next_zone.name, 0)
                projected_occupancy = (
                    next_zone.current_drones
                    - projected_exits
                    + projected_entries
                )
                if projected_occupancy >= next_zone.max_drones:
                    drone.wait()
                    continue

            origin_name = drone.current_zone.name
            step_cost = next_zone.movement_cost

            drone.begin_move(next_conn, step_cost)
            zone_exits_this_turn[origin_name] = (
                zone_exits_this_turn.get(origin_name, 0) + 1
            )
            conn_usage_this_turn[next_conn.name] = committed_on_conn + 1

            if step_cost == 1:
                arrived = drone.tick()
                if arrived:
                    drone.arrive(next_zone)
                    move_tokens.append(f"{drone.label}-{next_zone.name}")
                    zone_entries_this_turn[next_zone.name] = (
                        zone_entries_this_turn.get(next_zone.name, 0) + 1
                    )
            else:
                move_tokens.append(f"{drone.label}-{next_conn.name}")

        if move_tokens:
            self.turn_log.append(" ".join(move_tokens))

        if all(d.is_delivered for d in self.drones):
            self.finished = True

        return move_tokens
