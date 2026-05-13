"""
Map file parser for the Fly-in drone routing system.

Reads the plain-text map format and returns a fully populated MapData object
ready for pathfinding and simulation.  Any structural or semantic error raises
ParseError with the offending line number and a descriptive message.

Metadata blocks use the format [key=value key=value ...] and are parsed with
plain string splitting — no regular expressions are used anywhere in this
module.
"""

from typing import Optional
from zone import Zone, ZoneType
from connection import Connection


_VALID_ZONE_TYPES: tuple[str, ...] = tuple(zt.value for zt in ZoneType)


class ParseError(Exception):
    """Raised when the map file contains a structural or semantic error."""

    def __init__(self, line_number: int, message: str) -> None:
        """Initialise with a 1-based line number and descriptive message."""
        self.line_number: int = line_number
        self.message: str = message
        super().__init__(f"Parse error at line {line_number}: {message}")


class MapData:
    """Container for all parsed map data: drone count, zones,
    and connections."""

    def __init__(self) -> None:
        """Initialise an empty MapData."""
        self.nb_drones: int = 0
        self.zones: dict[str, Zone] = {}
        self.connections: list[Connection] = []
        self.start_zone: Optional[Zone] = None
        self.end_zone: Optional[Zone] = None

    def get_zone(self, name: str) -> Zone:
        """Return the zone named *name*, raising KeyError if not found."""
        if name not in self.zones:
            raise KeyError(f"Zone '{name}' not found")
        return self.zones[name]

    def __repr__(self) -> str:
        """Return a compact debug string."""
        return (
            f"MapData(drones={self.nb_drones}, "
            f"zones={len(self.zones)}, "
            f"connections={len(self.connections)}, "
            f"start='{self.start_zone.name if self.start_zone else None}', "
            f"end='{self.end_zone.name if self.end_zone else None}')"
        )


def _parse_key_value_pairs(raw: str, line_no: int) -> dict[str, str]:
    """Parse all key=value tokens from *raw*; raise ParseError on duplicates.

    Tokens are separated by whitespace.  Each token must contain exactly one
    '=' character with a non-empty key and value on either side.
    """
    result: dict[str, str] = {}
    for token in raw.split():
        if "=" not in token:
            raise ParseError(
                line_no,
                f"Expected key=value pair, got '{token}'",
            )
        eq_pos = token.index("=")
        key = token[:eq_pos]
        value = token[eq_pos + 1:]
        if not key:
            raise ParseError(line_no, f"Empty key in metadata token '{token}'")
        if not value:
            raise ParseError(
                line_no, f"Empty value for key '{key}' in metadata"
            )
        if key in result:
            raise ParseError(line_no, f"Duplicate metadata key '{key}'")
        result[key] = value
    return result


def _split_inline_metadata(line: str) -> tuple[str, dict[str, str]]:
    """Split a line into its content part and a parsed metadata dict.

    Metadata is enclosed in the last '[...]' block on the line.  If no
    block is present the metadata dict is empty and the full line is
    returned as content.
    """
    bracket_open = line.rfind("[")
    bracket_close = line.rfind("]")

    if bracket_open == -1 or bracket_close <= bracket_open:
        return line, {}

    raw_meta = line[bracket_open + 1:bracket_close]
    content = line[:bracket_open].rstrip()
    return content, _parse_key_value_pairs(raw_meta, 0)


def _validate_zone_name(name: str, line_no: int) -> None:
    """Raise ParseError if *name* is empty, contains dashes, or spaces."""
    if not name:
        raise ParseError(line_no, "Zone name must not be empty")
    for ch in name:
        if ch in (" ", "\t", "-"):
            raise ParseError(
                line_no,
                f"Invalid zone name '{name}': "
                "names cannot contain dashes or spaces",
            )


def _validate_color(value: str, line_no: int) -> None:
    """Raise ParseError if *value* is not a recognised color keyword.

    A valid color is a non-empty string containing only ASCII letters and
    digits, starting with a letter.
    """
    if not value:
        raise ParseError(line_no, "Color value must not be empty")
    if not value[0].isalpha():
        raise ParseError(
            line_no,
            f"Invalid color value '{value}': must start with a letter",
        )
    for ch in value:
        if not ch.isalnum():
            raise ParseError(
                line_no,
                f"Invalid color value '{value}': "
                "must contain only letters and digits (e.g. red, darkred)",
            )


def _parse_zone_line(
    rest: str, line_no: int, is_start: bool, is_end: bool
) -> Zone:
    """Parse a zone definition line and return a Zone object."""
    rest, meta = _split_inline_metadata(rest)
    parts = rest.split()

    if len(parts) < 3:
        raise ParseError(
            line_no,
            f"Zone definition needs name, x, y — got: '{rest}'",
        )

    name = parts[0]
    _validate_zone_name(name, line_no)

    try:
        x = int(parts[1])
        y = int(parts[2])
    except ValueError:
        raise ParseError(
            line_no,
            "Zone coordinates must be integers,"
            f" got '{parts[1]}' '{parts[2]}'",
        )

    zone_type_str = meta.get("zone", "normal")
    if zone_type_str not in _VALID_ZONE_TYPES:
        raise ParseError(
            line_no,
            f"Invalid zone type '{zone_type_str}'. "
            f"Must be one of: {', '.join(sorted(_VALID_ZONE_TYPES))}",
        )
    zone_type = ZoneType(zone_type_str)

    max_drones_str = meta.get("max_drones", "1")
    try:
        max_drones = int(max_drones_str)
        if max_drones < 1:
            raise ValueError
    except ValueError:
        raise ParseError(
            line_no,
            f"max_drones must be a positive integer, got '{max_drones_str}'",
        )

    color: Optional[str] = None
    if "color" in meta:
        raw_color = meta["color"]
        _validate_color(raw_color, line_no)
        color = raw_color

    return Zone(
        name=name,
        x=x,
        y=y,
        zone_type=zone_type,
        color=color,
        max_drones=max_drones,
        is_start=is_start,
        is_end=is_end,
    )


def _parse_connection_line(
    rest: str, zones: dict[str, Zone], line_no: int
) -> Connection:
    """Parse a connection definition line and return a Connection object."""
    rest, meta = _split_inline_metadata(rest)
    rest = rest.strip()

    if "-" not in rest:
        raise ParseError(
            line_no,
            f"Connection line must contain 'zone1-zone2', got: '{rest}'",
        )

    dash_pos = rest.index("-")
    name_a = rest[:dash_pos].strip()
    name_b = rest[dash_pos + 1:].strip()

    if not name_a or not name_b:
        raise ParseError(line_no, f"Empty zone name in connection: '{rest}'")

    for name in (name_a, name_b):
        if name not in zones:
            raise ParseError(
                line_no, f"Connection references undefined zone '{name}'"
            )

    max_capacity_str = meta.get("max_link_capacity", "1")
    try:
        max_capacity = int(max_capacity_str)
        if max_capacity < 1:
            raise ValueError
    except ValueError:
        raise ParseError(
            line_no,
            "max_link_capacity must be a positive integer,"
            f" got '{max_capacity_str}'",
        )

    return Connection(zones[name_a], zones[name_b], max_capacity)


def parse_map_file(filepath: str) -> MapData:
    """Parse *filepath* and return a fully populated MapData.

    Raises ParseError on any structural or semantic error in the file.
    """
    data = MapData()
    seen_connection_pairs: set[frozenset[str]] = set()
    nb_drones_declared = False

    with open(filepath, encoding="utf-8") as fh:
        lines = fh.readlines()

    for line_no, raw_line in enumerate(lines, start=1):
        line = raw_line.strip()

        if not line or line.startswith("#"):
            continue

        if line.startswith("nb_drones:"):
            if nb_drones_declared:
                raise ParseError(line_no, "Duplicate 'nb_drones' declaration")
            value_str = line[len("nb_drones:"):].strip()
            try:
                nb_drones = int(value_str)
                if nb_drones < 1:
                    raise ValueError
            except ValueError:
                raise ParseError(
                    line_no,
                    f"nb_drones must be a positive integer, got '{value_str}'",
                )
            data.nb_drones = nb_drones
            nb_drones_declared = True
            continue

        if line.startswith("start_hub:"):
            if data.start_zone is not None:
                raise ParseError(line_no,
                                 "Multiple 'start_hub' definitions found")
            rest = line[len("start_hub:"):].strip()
            zone = _parse_zone_line(rest, line_no, is_start=True, is_end=False)
            if zone.name in data.zones:
                raise ParseError(line_no, f"Duplicate zone name '{zone.name}'")
            data.zones[zone.name] = zone
            data.start_zone = zone
            continue

        if line.startswith("end_hub:"):
            if data.end_zone is not None:
                raise ParseError(line_no,
                                 "Multiple 'end_hub' definitions found")
            rest = line[len("end_hub:"):].strip()
            zone = _parse_zone_line(rest, line_no, is_start=False, is_end=True)
            if zone.name in data.zones:
                raise ParseError(line_no, f"Duplicate zone name '{zone.name}'")
            data.zones[zone.name] = zone
            data.end_zone = zone
            continue

        if line.startswith("hub:"):
            rest = line[len("hub:"):].strip()
            zone = _parse_zone_line(rest, line_no, is_start=False,
                                    is_end=False)
            if zone.name in data.zones:
                raise ParseError(line_no, f"Duplicate zone name '{zone.name}'")
            data.zones[zone.name] = zone
            continue

        if line.startswith("connection:"):
            rest = line[len("connection:"):].strip()
            conn = _parse_connection_line(rest, data.zones, line_no)

            pair_key: frozenset[str] = frozenset([conn.zone_a.name,
                                                  conn.zone_b.name])
            if pair_key in seen_connection_pairs:
                raise ParseError(
                    line_no,
                    f"Duplicate connection between "
                    f"'{conn.zone_a.name}' and '{conn.zone_b.name}'",
                )
            seen_connection_pairs.add(pair_key)
            conn.zone_a.add_neighbor(conn.zone_b, conn)
            conn.zone_b.add_neighbor(conn.zone_a, conn)
            data.connections.append(conn)
            continue

        raise ParseError(line_no, f"Unrecognized line format: '{line}'")

    if not nb_drones_declared:
        raise ParseError(0, "Missing required 'nb_drones' declaration")
    if data.start_zone is None:
        raise ParseError(0, "Missing required 'start_hub' zone")
    if data.end_zone is None:
        raise ParseError(0, "Missing required 'end_hub' zone")

    return data
