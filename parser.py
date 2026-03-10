from flyin import Zone, Drone, Graph, ZoneTypes, Simulation
import sys
import os
from dataclasses import dataclass
from typing import Tuple, Optional, List, Dict, Any


@dataclass
class MapConfig:
    """Struct for map configuration"""
    start: Zone
    end: Zone 
    zones: list[Zone]
    nb_drones: int
    link_caps: Dict[Tuple[str, str], int]


def parse_config(file_name: str) -> MapConfig:
    """
    Read config file and return a dict with config.
    Handle file error
    """
    if not os.path.isfile(file_name):
        print(f"Error: Configuration file '{file_name}' not found.",
              file=sys.stderr)
        sys.exit(1)

    all_zones = []
    start_zone = None
    end_zone = None
    total_drones = None
    link_caps = {}

    try:
        with open(file_name, 'r') as config:
            for line in config:
                line = line.strip()
                if not line or line.startswith('#'):
                    continue
                if (line.startswith("hub:") or line.startswith("start_hub:")
                   or line.startswith("end_hub:")):
                    zone = parse_zone_line(line)

                    if line.startswith("start_hub:"):
                        start_zone = zone
                        zone.is_start = True
                    elif line.startswith("end_hub:"):
                        end_zone = zone
                        zone.is_end = True

                    all_zones.append(zone)


                elif line.startswith("nb_drones:"):
                    line = line.split()
                    total_drones = int(line[1])
                    if total_drones < 1:
                        print("Error: nb_drone cannot be 0 or negative!")
                        sys.exit(1)
                    continue

                elif line.startswith("connection:"):
                    line = line.split()
                    name = line[1].split("-")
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
                        raise ValueError(f"Error: invalid connection '{name1}' doesn't exist!")
                    if not zone2:
                        raise ValueError(f"Error: invalid connection '{name2}' doesn't exist!")

                    if zone1 and zone2:
                        zone1.add_neighbor(zone2)

                    capacity = 999
                    for p in line[2:]:
                        clean_p = p.strip("[]")
                        if "max_link_capacity=" in clean_p:
                            capacity = int(clean_p.split("=")[1])
                    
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

    final_config = MapConfig(start=start_zone, end=end_zone,
                             zones=all_zones, nb_drones=total_drones,
                             link_caps=link_caps)
    return final_config

def parse_zone_line(line: str) -> Zone:

    line = line.split() 
    command = line[0]

    max_drones = 1
    zone_type = ZoneTypes.NORMAL
    color = None

    if command in ("start_hub:", "end_hub:", "hub:"):
        name = line[1]
        coord = int(line[2]), int(line[3])
    
    for part in line[4:]:
        clean_part = part.replace("[", "").replace("]", "")
        if "=" in clean_part:
            key, value = clean_part.split("=")
            if key == "max_drones":
                max_drones = int(value)
            elif key == "zone":
                zone_type = ZoneTypes[value.upper()]
            elif key == "color":
                color = value

    return Zone(name, coord, zone_type, max_drones, color)

def main():

    # try:
    map_config = parse_config(sys.argv[1])
    graph = Graph(map_config.start, map_config.end,  map_config.zones, map_config.link_caps)
        # test = graph.find_path()
    #     if not test:
    #         raise ValueError("Error: no path possible from start to end")
    #     else:
    #         print("Valid map loaded, starting simulation...")
            
    # except Exception as e:
    #     print(e)
    #     sys.exit(1)
    simulation = Simulation(map_config, graph)
    simulation.run()


if __name__ == "__main__":
    main()
