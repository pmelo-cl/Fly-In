"""
astar.py
========
A* pathfinding with precomputed heuristic tables and k-shortest paths.

- Heuristic tables are computed once per goal zone and cached.
- find_k_shortest_paths uses Yen's-inspired repeated A* with escalating
  penalties on previously used intermediate zones to ensure path diversity.
- Blocked zones are excluded via Zone.is_accessible (returns False for
  ZoneType.BLOCKED), so no external pruning step is required.
"""

import heapq
from typing import Optional, Callable

from zone import Zone, ZoneType
from path import Path

_INFINITY: int = 10**9

_K_PATHS_DEFAULT: int = 7
_K_PATHS_BASE_PENALTY: int = 500
_K_PATHS_PENALTY_STEP: int = 100

# Shared cache: {goal_zone_name: {zone_name: min_cost}}
# Populated lazily on first call per goal and reused by all callers.
_HEURISTIC_CACHE: dict[str, dict[str, int]] = {}


class _AStarNode:
    """Internal heap node for the A* priority queue.

    Stores the accumulated cost *g*, the heuristic estimate *f = g + h*,
    and a *priority_bonus* tie-breaker that favours paths through PRIORITY
    zones (lower bonus = higher priority in the heap).
    """

    __slots__ = ("f", "g", "priority_bonus", "zone", "previous", "connection")

    def __init__(
        self,
        g: int,
        h: int,
        priority_bonus: int,
        zone: Zone,
        previous: Optional["_AStarNode"] = None,
        connection: Optional[object] = None,
    ) -> None:
        """Initialise a node with cost, heuristic, and graph pointers."""
        self.f: int = g + h
        self.g: int = g
        self.priority_bonus: int = priority_bonus
        self.zone: Zone = zone
        self.previous: Optional["_AStarNode"] = previous
        self.connection: Optional[object] = connection

    def __lt__(self, other: "_AStarNode") -> bool:
        """Compare nodes: lower f wins; break ties with priority_bonus."""
        if self.f != other.f:
            return self.f < other.f
        return self.priority_bonus < other.priority_bonus


def _astar_search(
    start: Zone,
    end: Zone,
    extra_cost_func: Optional[Callable[[Zone], int]] = None,
) -> Optional[Path]:
    """
    Internal A* search with optional extra cost per zone (e.g., penalties).
    """
    h_table = compute_distances_to_goal(end)

    heap: list[_AStarNode] = [
        _AStarNode(
            g=0,
            h=h_table.get(start.name, _INFINITY),
            priority_bonus=0,
            zone=start,
        )
    ]
    best_cost_to: dict[str, int] = {start.name: 0}
    closed: set[str] = set()

    while heap:
        node = heapq.heappop(heap)
        if node.zone.name in closed:
            continue
        closed.add(node.zone.name)

        if node.zone is end or node.zone.name == end.name:
            return _reconstruct_path(node, start)

        for neighbor, connection in node.zone.neighbors:
            if neighbor.name in closed:
                continue
            if not neighbor.is_accessible:
                continue

            step_cost = neighbor.movement_cost
            if extra_cost_func:
                step_cost += extra_cost_func(neighbor)

            new_g = node.g + step_cost
            if new_g < best_cost_to.get(neighbor.name, _INFINITY):
                best_cost_to[neighbor.name] = new_g
                h = h_table.get(neighbor.name, _INFINITY)
                bonus = node.priority_bonus - (1 if neighbor.zone_type
                                               == ZoneType.PRIORITY else 0)
                heapq.heappush(
                    heap,
                    _AStarNode(
                        g=new_g,
                        h=h,
                        priority_bonus=bonus,
                        zone=neighbor,
                        previous=node,
                        connection=connection,
                    ),
                )
    return None


def _reconstruct_path(goal_node: _AStarNode, start: Zone) -> Path:
    """Walk the parent chain from *goal_node* back to *start*
    and build a Path."""
    from connection import Connection

    steps: list[tuple[Zone, Connection]] = []
    current: Optional[_AStarNode] = goal_node
    while current is not None and current.previous is not None:
        assert isinstance(current.connection, Connection)
        steps.append((current.zone, current.connection))
        current = current.previous

    steps.reverse()
    path = Path(start_zone=start)
    for zone, conn in steps:
        path.add_step(zone, conn)
    return path


def find_k_shortest_paths(
    start: Zone, end: Zone, k: int = _K_PATHS_DEFAULT
) -> list[Path]:
    """
    Return up to *k* diverse shortest paths from *start* to *end*.

    Each iteration adds escalating penalties on intermediate zones used by
    previously found paths, forcing the search to explore different routes.
    """
    found_paths: list[Path] = []
    used_intermediate_zone_sets: list[set[str]] = []

    for _ in range(k):
        path = _astar_with_penalties(start, end, used_intermediate_zone_sets)
        if path is None:
            break
        found_paths.append(path)
        intermediate_zones = {
            step.zone.name
            for step in path.steps
            if not step.zone.is_end and not step.zone.is_start
        }
        if intermediate_zones:
            used_intermediate_zone_sets.append(intermediate_zones)

    return found_paths


def _astar_with_penalties(
    start: Zone,
    end: Zone,
    previously_used_zone_sets: list[set[str]],
) -> Optional[Path]:
    """
    A* search that applies graduated cost penalties on zones used by
    previous paths. Earlier paths receive higher penalties so that each
    new search is pushed toward genuinely different routes.
    """
    zone_penalties: dict[str, int] = {}
    for path_index, zone_set in enumerate(previously_used_zone_sets):
        penalty = (
            _K_PATHS_BASE_PENALTY
            + (len(previously_used_zone_sets) - path_index)
            * _K_PATHS_PENALTY_STEP
        )
        for zone_name in zone_set:
            if zone_penalties.get(zone_name, 0) < penalty:
                zone_penalties[zone_name] = penalty

    def extra_cost(zone: Zone) -> int:
        """Return the accumulated penalty for *zone*, zero for the end zone."""
        if zone.is_end:
            return 0
        return zone_penalties.get(zone.name, 0)

    return _astar_search(start, end, extra_cost_func=extra_cost)


def compute_distances_to_goal(goal: Zone) -> dict[str, int]:
    """Return a mapping {zone_name: min_cost} for every zone
    reachable to *goal*.

    Uses a backward Dijkstra (from the goal outward) so the result is an
    admissible, consistent heuristic for any A* search targeting *goal*.
    Results are cached by goal zone name and reused across all callers.

    Args:
        goal: The destination zone.

    Returns:
        Dictionary mapping each zone name to its minimum travel cost to *goal*.
    """
    if goal.name in _HEURISTIC_CACHE:
        return _HEURISTIC_CACHE[goal.name]

    dist: dict[str, int] = {goal.name: 0}
    heap: list[tuple[int, str, Zone]] = [(0, goal.name, goal)]
    visited: set[str] = set()

    while heap:
        cost, _, node = heapq.heappop(heap)
        if node.name in visited:
            continue
        visited.add(node.name)
        for neighbor, _ in node.neighbors:
            if neighbor.name in visited:
                continue
            new_cost = cost + node.movement_cost
            if new_cost < dist.get(neighbor.name, _INFINITY):
                dist[neighbor.name] = new_cost
                heapq.heappush(heap, (new_cost, neighbor.name, neighbor))

    _HEURISTIC_CACHE[goal.name] = dist
    return dist
