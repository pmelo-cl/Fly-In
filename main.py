"""
Entry point for the Fly-in drone routing system.

Usage:
    python main.py <map_file.txt>

Outputs:
    1. MAP SUMMARY   – zones, connections, legend.
    2. PATHFINDING   – up to k=7 candidate A* paths.
    3. SIMULATION    – turn-by-turn drone movements.
    4. RESULTS       – total turns, delivered count, secondary metrics.
"""

import sys
from typing import Optional

from parser import parse_map_file, ParseError, MapData
from zone import Zone
from astar import find_k_shortest_paths
from simulation import SimState


_LINE_WIDTH: int = 64

_ANSI_RESET: str = "\033[0m"
_ANSI_BOLD: str = "\033[1m"
_ANSI_DIM: str = "\033[2m"

_COLOR_BY_NAME: dict[str, str] = {
    "red":      "\033[38;2;220;80;80m",
    "green":    "\033[38;2;80;200;100m",
    "blue":     "\033[38;2;100;160;255m",
    "yellow":   "\033[38;2;230;210;60m",
    "orange":   "\033[38;2;230;140;40m",
    "purple":   "\033[38;2;170;80;220m",
    "cyan":     "\033[38;2;60;220;220m",
    "magenta":  "\033[38;2;220;80;200m",
    "white":    "\033[38;2;230;230;230m",
    "gray":     "\033[38;2;150;150;150m",
    "black":    "\033[38;2;80;80;80m",
    "brown":    "\033[38;2;160;100;50m",
    "gold":     "\033[38;2;230;190;40m",
    "violet":   "\033[38;2;140;80;220m",
    "maroon":   "\033[38;2;150;40;40m",
    "darkred":  "\033[38;2;180;30;30m",
    "crimson":  "\033[38;2;190;20;50m",
    "lime":     "\033[38;2;120;230;60m",
    "rainbow":  "\033[38;2;200;120;230m",
    "pink":     "\033[38;2;240;130;170m",
    "silver":   "\033[38;2;190;190;210m",
}

_COLOR_BY_ZONE_TYPE: dict[str, str] = {
    "normal":     "\033[38;2;130;170;230m",
    "restricted": "\033[38;2;220;120;60m",
    "priority":   "\033[38;2;80;220;140m",
    "blocked":    "\033[38;2;90;90;90m",
    "start":      "\033[38;2;60;220;120m",
    "end":        "\033[38;2;240;200;50m",
}

_DRONE_COLORS: list[str] = [
    "\033[38;2;255;100;100m",
    "\033[38;2;100;200;255m",
    "\033[38;2;100;255;180m",
    "\033[38;2;255;220;60m",
    "\033[38;2;210;100;255m",
    "\033[38;2;255;160;60m",
    "\033[38;2;60;230;230m",
    "\033[38;2;255;100;200m",
    "\033[38;2;170;255;90m",
    "\033[38;2;255;255;120m",
    "\033[38;2;180;130;255m",
    "\033[38;2;120;255;210m",
]


def _separator(char: str = "─") -> str:
    """Return a full-width separator line made of *char*."""
    return char * _LINE_WIDTH


def _zone_color_code(zone: Zone) -> str:
    """Return the ANSI colour code for *zone* based on its metadata or type."""
    if zone.color:
        key = zone.color.lower()
        if key in _COLOR_BY_NAME:
            return _COLOR_BY_NAME[key]
    if zone.is_start:
        return _COLOR_BY_ZONE_TYPE["start"]
    if zone.is_end:
        return _COLOR_BY_ZONE_TYPE["end"]
    return _COLOR_BY_ZONE_TYPE.get(zone.zone_type.value,
                                   _COLOR_BY_ZONE_TYPE["normal"])


def _drone_color_code(drone_id: int) -> str:
    """Return a unique ANSI colour code for drone *drone_id*."""
    return _DRONE_COLORS[(drone_id - 1) % len(_DRONE_COLORS)]


def _colored_zone_label(name: str, zone: Optional[Zone]) -> str:
    """Return *name* wrapped in the appropriate ANSI colour for *zone*."""
    if zone is None:
        return name
    return f"{_zone_color_code(zone)}{_ANSI_BOLD}{name}{_ANSI_RESET}"


def _colored_drone_label(label: str, drone_id: int) -> str:
    """Return *label* wrapped in the ANSI colour assigned to *drone_id*."""
    return f"{_drone_color_code(drone_id)}{_ANSI_BOLD}{label}{_ANSI_RESET}"


def print_map_summary(data: MapData) -> None:
    """Print a formatted summary of the loaded map.

    Args:
        data: Parsed map data.
    """
    accent = "\033[38;2;100;180;255m"

    print(f"\n{_ANSI_BOLD}{accent}{_separator('═')}{_ANSI_RESET}")
    print(f"{_ANSI_BOLD}{accent}  MAP SUMMARY{_ANSI_RESET}")
    print(f"{_ANSI_BOLD}{accent}{_separator('═')}{_ANSI_RESET}")
    print(f"  Drones      : {_ANSI_BOLD}{data.nb_drones}{_ANSI_RESET}")
    print(f"  Zones       : {len(data.zones)}")
    print(f"  Connections : {len(data.connections)}")

    if data.start_zone:
        z = data.start_zone
        print(f"  Start       : {_colored_zone_label(z.name, z)} "
              f"{_ANSI_DIM}({z.x}, {z.y}){_ANSI_RESET}")
    if data.end_zone:
        z = data.end_zone
        print(f"  End         : {_colored_zone_label(z.name, z)} "
              f"{_ANSI_DIM}({z.x}, {z.y}){_ANSI_RESET}")

    print(f"\n  {_ANSI_DIM}Zone type legend:{_ANSI_RESET}")
    legend_entries = [
        ("start",      "start hub"),
        ("end",        "end hub"),
        ("normal",     "1 turn"),
        ("priority",   "1 turn, preferred"),
        ("restricted", "2 turns"),
        ("blocked",    "inaccessible"),
    ]
    for type_key, description in legend_entries:
        color = _COLOR_BY_ZONE_TYPE.get(type_key, "")
        print(
            f"    {color}{_ANSI_BOLD}{type_key:<12}{_ANSI_RESET}"
            f"  {_ANSI_DIM}{description}{_ANSI_RESET}"
        )
    print()


def print_paths(data: MapData) -> None:
    """Print the k shortest paths found by A* between start and end.

    Args:
        data: Parsed map data.
    """
    if data.start_zone is None or data.end_zone is None:
        return

    accent = "\033[38;2;100;180;255m"

    print(f"{_ANSI_BOLD}{accent}{_separator('═')}{_ANSI_RESET}")
    print(f"{_ANSI_BOLD}{accent}  PATHFINDING  (A* · k=7){_ANSI_RESET}")
    print(f"{_ANSI_BOLD}{accent}{_separator('═')}{_ANSI_RESET}")

    paths = find_k_shortest_paths(data.start_zone, data.end_zone, k=7)
    if not paths:
        print("  No valid path found from start to end.\n")
        return

    for index, path in enumerate(paths, start=1):
        print(
            f"\n  {_ANSI_BOLD}Path {index}{_ANSI_RESET}  "
            f"{_ANSI_DIM}({path.length} steps, cost={path.total_cost} turns)"
            f"{_ANSI_RESET}"
        )
        parts: list[str] = [
            "  " + _colored_zone_label(
                path.start_zone.name, path.start_zone
            )
        ]
        for step in path.steps:
            cap_note = (
                f"{_ANSI_DIM}[cap={step.connection.max_link_capacity}]"
                f"{_ANSI_RESET}"
                if step.connection.max_link_capacity > 1
                else ""
            )
            cost_note = (
                f" {_ANSI_DIM}(x{step.cost}){_ANSI_RESET}" if step.cost > 1
                else ""
            )
            arrow = (
                f"{_ANSI_DIM}-{_ANSI_RESET}{cap_note}{_ANSI_DIM}>"
                f"{_ANSI_RESET}"
            )
            zone_obj = data.zones.get(step.zone.name)
            parts.append(
                f"{arrow}{_colored_zone_label(step.zone.name, zone_obj)}"
                f"{cost_note}"
            )
        print("".join(parts))

    print()


def run_simulation(data: MapData) -> None:
    """Run the full simulation and print turn-by-turn output and final stats.

    Output format per turn:
        D<ID>-<zone>        drone arrived at zone
        D<ID>-<connection>  drone in transit toward a restricted zone

    Args:
        data: Parsed map data.
    """
    accent = "\033[38;2;100;180;255m"
    success = "\033[38;2;80;220;120m"
    sep_token = f"  {_ANSI_DIM}·{_ANSI_RESET}  "

    print(f"{_ANSI_BOLD}{accent}{_separator('═')}{_ANSI_RESET}")
    print(f"{_ANSI_BOLD}{accent}  SIMULATION{_ANSI_RESET}")
    print(f"{_ANSI_BOLD}{accent}{_separator('═')}{_ANSI_RESET}\n")

    sim = SimState(data)

    while not sim.finished:
        move_tokens = sim.advance_turn()

        if not move_tokens:
            continue

        turn_label = f"{_ANSI_BOLD}Turn {sim.turn:>3}{_ANSI_RESET}"
        bar = f"{_ANSI_DIM}│{_ANSI_RESET}"

        colored_tokens: list[str] = []
        for token in move_tokens:
            dash_pos = token.index("-")
            drone_label = token[:dash_pos]
            destination = token[dash_pos + 1:]

            drone_id = int(drone_label[1:])
            colored_drone = _colored_drone_label(drone_label, drone_id)

            zone_obj: Optional[Zone] = data.zones.get(destination)
            if zone_obj is not None:
                colored_dest = _colored_zone_label(destination, zone_obj)
            elif "-" in destination:
                zone_a_name, zone_b_name = destination.split("-", 1)
                zone_a = _colored_zone_label(
                    zone_a_name,
                    data.zones.get(zone_a_name),
                )

                zone_b = _colored_zone_label(
                    zone_b_name,
                    data.zones.get(zone_b_name),
                )

                colored_dest = (
                    f"{zone_a}"
                    f"{_ANSI_DIM}─{_ANSI_RESET}"
                    f"{zone_b}"
                )
            else:
                colored_dest = destination

            colored_tokens.append(
                f"{colored_drone}{_ANSI_DIM}─{_ANSI_RESET}{colored_dest}"
            )

        print(f"  {turn_label} {bar}  " + sep_token.join(colored_tokens))

    print()
    print(f"{_ANSI_BOLD}{accent}{_separator('═')}{_ANSI_RESET}")
    print(f"{_ANSI_BOLD}{success}  SIMULATION COMPLETE{_ANSI_RESET}")
    print(f"{_ANSI_BOLD}{accent}{_separator('═')}{_ANSI_RESET}")

    delivered = sum(1 for d in sim.drones if d.is_delivered)

    print(f"\n  Total turns        : {_ANSI_BOLD}{sim.turn}{_ANSI_RESET}")
    print(f"  Delivered          : "
          f"{_ANSI_BOLD}{success}{delivered}/{data.nb_drones}{_ANSI_RESET}")
    print()


def main() -> int:
    """Parse arguments, load map, and run the full pipeline.

    Returns:
        0 on success, 1 on any error.
    """
    if len(sys.argv) < 2:
        print("Usage: python main.py <map_file.txt>")
        return 1

    filepath = sys.argv[1]

    try:
        data = parse_map_file(filepath)
    except FileNotFoundError:
        print(f"ERROR: File not found: '{filepath}'")
        return 1
    except OSError as exc:
        print(f"ERROR: Could not read file: {exc}")
        return 1
    except ParseError as exc:
        print(f"ERROR: {exc}")
        return 1

    print_map_summary(data)
    print_paths(data)
    run_simulation(data)
    return 0


if __name__ == "__main__":
    sys.exit(main())
