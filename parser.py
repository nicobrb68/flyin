from flyin import Zone, Graph, ZoneTypes, Simulation
import sys
import os
from dataclasses import dataclass
from typing import Tuple, Dict


@dataclass
class MapConfig:
    """
    Struct for map configuration.
    Holds the parsed data needed to initialize the simulation.
    """
    start: Zone
    end: Zone
    zones: list[Zone]
    nb_drones: int
    link_caps: Dict[Tuple[str, str], int]


def parse_config(file_name: str) -> MapConfig:
    """
    Read config file and return a MapConfig object.
    Handles file opening and parses hubs, drones, and connections.
    Exits the program if the file is not found or invalid.
    """
    if not os.path.isfile(file_name):
        print(
            f"Error: Configuration file '{file_name}' not found.",
            file=sys.stderr
        )
        sys.exit(1)

    all_zones = []
    start_zone = None
    end_zone = None
    total_drones = None
    link_caps = {}

    try:
        with open(file_name, 'r') as config:
            for line_str in config:
                line_str = line_str.strip()
                if not line_str or line_str.startswith('#'):
                    continue

                if (line_str.startswith("hub:") or
                        line_str.startswith("start_hub:") or
                        line_str.startswith("end_hub:")):
                    zone = parse_zone_line(line_str)

                    if line_str.startswith("start_hub:"):
                        if start_zone:
                            raise ValueError("Multiple start hubs!")
                        start_zone = zone
                        zone.is_start = True
                    elif line_str.startswith("end_hub:"):
                        if end_zone:
                            raise ValueError("Multiple end hubs!")
                        end_zone = zone
                        zone.is_end = True

                    all_zones.append(zone)

                elif line_str.startswith("nb_drones:"):
                    line_parts = line_str.split()
                    total_drones = int(line_parts[1])
                    if total_drones < 1:
                        print("Error: nb_drone cannot be 0 or negative!")
                        sys.exit(1)
                    continue

                elif line_str.startswith("connection:"):
                    line_parts = line_str.split()
                    name = line_parts[1].split("-")
                    if len(name) != 2:
                        raise ValueError(f"Error: Invalid connection format"
                                         f" '{line_parts[1]}'")
                    name1 = name[0]
                    name2 = name[1]
                    zone1 = None
                    zone2 = None

                    for zone in all_zones:
                        if zone.name == name1:
                            zone1 = zone
                        elif zone.name == name2:
                            zone2 = zone

                    if not zone1:
                        raise ValueError(
                            f"Error: connection '{name1}' doesn't exist!"
                        )
                    if not zone2:
                        raise ValueError(
                            f"Error: connection '{name2}' doesn't exist!"
                        )

                    if any(k in link_caps for k
                           in [(name1, name2), (name2, name1)]):
                        raise ValueError(f"Error: duplicate connection "
                                         f"'{name1}-{name2}'.")

                    if zone1 and zone2:
                        zone1.add_neighbor(zone2)

                    capacity = 1
                    for p in line_parts[2:]:
                        clean_p = p.strip("[]")
                        if "max_link_capacity=" in clean_p:
                            try:
                                capacity = int(clean_p.split("=")[1])
                            except Exception:
                                raise ValueError(f"Error: Malformed "
                                                 "max_link_capacity "
                                                 f"'{p}' in connection "
                                                 f"'{name1}-{name2}'.")

                    link_caps[(name1, name2)] = capacity
                    link_caps[(name2, name1)] = capacity

        if not start_zone:
            raise ValueError("Error: There is no 'start_hub' defined!")
        if not end_zone:
            raise ValueError("Error: There is no 'end_hub' defined!")
        if not total_drones:
            raise ValueError("Error: There is no nb_drones defined!")

    except Exception as e:
        print(e)
        sys.exit(1)

    final_config = MapConfig(
        start=start_zone,
        end=end_zone,
        zones=all_zones,
        nb_drones=total_drones,
        link_caps=link_caps
    )
    return final_config


def parse_zone_line(line: str) -> Zone:
    """
    Parse a single line representing a hub/zone.
    Extracts the name, coordinates, zone type, max capacity, and color.
    """
    parts = line.split()
    command = parts[0]

    max_drones = 1
    zone_type = ZoneTypes.NORMAL
    color = None

    if command in ("start_hub:", "end_hub:", "hub:"):
        name = parts[1]
        coord = int(parts[2]), int(parts[3])
    if "-" in name:
        raise ValueError("Dashes forbidden in zone names")

    for part in parts[4:]:
        clean_part = part.replace("[", "").replace("]", "")
        if "=" in clean_part:
            try:
                key, value = clean_part.split("=")
            except ValueError:
                raise ValueError(f"Error: Malformed metadata '{part}'"
                                 f" in hub '{name}'.")
            if key == "max_drones":
                max_drones = int(value)
            elif key == "zone":
                try:
                    zone_type = ZoneTypes[value.upper()]
                except KeyError:
                    raise ValueError(f"Error: Invalid zone type '{value}'"
                                     f" for hub '{name}'.")
            elif key == "color":
                color = value

    return Zone(name, coord, zone_type, max_drones, color)


def main() -> None:
    """
    Main entry point of the program.
    Parses the configuration and launches the simulation.
    """
    if len(sys.argv) < 2:
        print("Usage: python parser.py <map_file>", file=sys.stderr)
        sys.exit(1)

    map_config = parse_config(sys.argv[1])
    graph = Graph(
        map_config.start,
        map_config.end,
        map_config.zones,
        map_config.link_caps
    )

    simulation = Simulation(map_config, graph)
    simulation.run()


if __name__ == "__main__":
    main()
