*This project has been created as part of the 42 curriculum by pmelo-cl.*

# Fly-in — Drone Routing System

## Description

**Fly-in** is a multi-drone routing simulation system built in Python. The goal is to navigate a fleet of drones from a central start hub to a target end hub across a graph of connected zones, minimizing the total number of simulation turns.

Each zone has a type that affects movement cost and accessibility:

- **normal** — standard zone, costs 1 turn to enter
- **priority** — preferred zone, costs 1 turn but is favoured by the pathfinder
- **restricted** — sensitive zone, costs 2 turns to enter; the drone occupies the connection for the first turn and must arrive on the second
- **blocked** — inaccessible zone; no drone may enter or pass through

Connections between zones can also have a `max_link_capacity` that limits how many drones can traverse them simultaneously, and zones have a `max_drones` cap on simultaneous occupancy.

---

## Instructions

### Requirements

- Python 3.10 or later
- `flake8` and `mypy` (for linting and type checking)

### Installation

```bash
make install
```

### Run

```bash
make run MAP=path/to/map.txt
# or directly:
python main.py path/to/map.txt
```

### Lint

```bash
make lint
```

### Clean

```bash
make clean
```

---

## Map File Format

Maps are plain-text files. Example:

```
nb_drones: 5

start_hub: hub 0 0 [color=green]
end_hub: goal 10 10 [color=yellow]
hub: roof1 3 4 [zone=restricted color=red]
hub: roof2 6 2 [zone=normal color=blue]
hub: corridorA 4 3 [zone=priority color=green max_drones=2]
hub: tunnelB 7 4 [zone=normal color=red]
hub: obstacleX 5 5 [zone=blocked color=gray]

connection: hub-roof1
connection: hub-corridorA
connection: roof1-roof2
connection: roof2-goal
connection: corridorA-tunnelB [max_link_capacity=2]
connection: tunnelB-goal
```

- `nb_drones` must appear first and be a positive integer.
- Exactly one `start_hub` and one `end_hub` are required.
- Zone names must not contain dashes or spaces.
- Metadata is optional and enclosed in `[...]`.
- Comments start with `#` and are ignored.

---

## Simulation Output Format

Each simulation turn is printed as one line listing all drone movements, space-separated:

```
D1-roof1 D2-corridorA
D1-roof2 D2-tunnelB
D1-goal D2-goal
```

- `D<ID>-<zone>` — drone arrived at that zone.
- `D<ID>-<connection>` — drone is in transit across a restricted connection (turn 1 of 2).
- Drones that do not move in a turn are omitted.
- Drones that reach the end zone are no longer tracked.

---

## Algorithm Choices and Implementation Strategy

### Pathfinding — A\* with precomputed heuristics

The core pathfinder is A\* (`astar.py`) with a backward Dijkstra heuristic table precomputed once per goal zone and cached globally (`heuristic.py`). This makes every subsequent A\* call on the same map O(1) for the heuristic lookup.

- `PRIORITY` zones receive a tie-breaking bonus so the search naturally favours them when costs are equal.
- `BLOCKED` zones are excluded via `Zone.is_accessible`, requiring no external filtering.

### k-Shortest Paths (Yen's-inspired)

`find_k_shortest_paths` returns up to k=7 diverse paths. Instead of strict Yen's algorithm, it re-runs A\* with escalating cost penalties on intermediate zones used by previously found paths. Earlier paths get higher penalties, pushing each new search toward genuinely different routes. This is faster and simpler than Yen's for typical map sizes.

### Simulation Engine

`simulation.py` executes the pre-planned schedule turn by turn. Because CBS produces conflict-free schedules upfront, no reactive rerouting is needed at runtime. At each turn:

- Drones in transit (`IN_TRANSIT`) are ticked and arrive on completion.
- Waiting drones are dispatched in priority order (fewest remaining steps first) to prevent slower drones from blocking faster ones.
- Zone and connection capacity are checked against both current state and committed moves for the current turn.

### Caching

The heuristic distance table is cached in `HEURISTIC_CACHE`. It is keyed by goal zone name and shared across all calls within a run.

---

## Visual Representation

The terminal output uses ANSI 24-bit colour codes throughout:

- **Zones** are coloured by their metadata `color` field (e.g. `color=red`) or fall back to a type-based colour: green for start, yellow for end, blue for normal, orange for restricted, dark grey for blocked, bright green for priority.
- **Drones** each receive a unique colour from `DRONE_COLORS`, cycling through 12 distinct hues for fleets larger than 12.
- **Connections** in transit are rendered as `zoneA─zoneB` with both endpoint colours interleaved.
- **Section headers** (MAP SUMMARY, PATHFINDING, SIMULATION, SIMULATION COMPLETE) use bold blue accent lines.
- **Turn lines** show the turn number in bold followed by all coloured drone-movement tokens, separated by a dim centre dot `·`.

This design lets a user immediately spot which drone is where, identify zone types at a glance, and track restricted-zone transits that span two turns.

---

## Resources

### References

- Hart, P. E., Nilsson, N. J., Raphael, B. (1968). *A Formal Basis for the Heuristic Determination of Minimum Cost Paths.* IEEE Transactions on Systems Science and Cybernetics.
- Sharon, G., Stern, R., Felner, A., Sturtevant, N. (2015). *Conflict-Based Search for Optimal Multi-Agent Pathfinding.* Artificial Intelligence.
- Yen, J. Y. (1971). *Finding the K Shortest Loopless Paths in a Network.* Management Science.
- Python `heapq` documentation: https://docs.python.org/3/library/heapq.html
- `flake8` documentation: https://flake8.pycqa.org/
- `mypy` documentation: https://mypy.readthedocs.io/

### AI Usage

AI was used to assist with:

- Drafting and reviewing docstrings following PEP 257.
- Reviewing type annotations for `mypy` compatibility.
- Proofreading this README.

All generated code and documentation was reviewed, tested, and understood before inclusion. No code was used without the author being able to explain and justify every line.