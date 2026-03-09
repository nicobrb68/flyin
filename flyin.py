
from typing import List, Optional, Dict, Tuple
from enum import Enum
import sys

ANSI_COLORS = {
    "red": "\033[91m",
    "green": "\033[92m",
    "yellow": "\033[93m",
    "blue": "\033[94m",
    "gray": "\033[90m",
    "none": ""
}
ANSI_RESET = "\033[0m"
ANSI_BOLD = "\033[1m"
ANSI_DARK_GRAY = "\033[90m"
ANSI_BRIGHT_GREEN = "\033[92m"

class Drone():
    def __init__(self, id: int, start_zone: "Zone", path: list["Zone"]):
        self.id = id
        self.pos = start_zone
        self.path = path
        self.turn_wait = 0
        self.arrived = False

    def check_next(self) -> bool:
        if not self.path:
            return False
        if  not self.path[0].has_space():
            return False
        elif self.arrived == True:
            return False
        else:
            return True


    def play_turn(self) -> None:
        """
        Execute a single simulation turn for the drone.
        Handles waiting times, movements, and terminal output.
        """
        if self.arrived:
            return

        if self.turn_wait > 0:
            self.turn_wait -= 1

            if self.turn_wait == 0:
                if self in self.pos.drones:
                    self.pos.drones.remove(self)
                self.pos = self.path.pop(0)
                self.pos.drones.append(self)

                if self.pos.is_end:
                    self.arrived = True

                color_code: str = ANSI_COLORS.get(self.pos.color, "")
                print(
                    f"{ANSI_BOLD}D{self.id}{ANSI_RESET}{ANSI_DARK_GRAY}-"
                    f"{ANSI_RESET}{color_code}{self.pos.name}{ANSI_RESET}",
                    end=" "
                )
            return

        if self.check_next():
            next_pos: "Zone" = self.path[0]

            if next_pos == self.pos:
                self.path.pop(0)
                return

            if next_pos.ZoneTypes == ZoneTypes.RESTRICTED:
                self.turn_wait = 1
                print(f"{ANSI_BOLD}D{self.id}{ANSI_RESET}{ANSI_DARK_GRAY}-"
                      f"{self.pos.name}-{next_pos.name}{ANSI_RESET}", end=" ")
                return

            if self in self.pos.drones:
                self.pos.drones.remove(self)
                    
            self.pos = self.path.pop(0)
            self.pos.drones.append(self)

            if self.pos.is_end:
                self.arrived = True

            color = ANSI_COLORS.get(self.pos.color, "")
            print(f"{ANSI_BOLD}D{self.id}{ANSI_RESET}{ANSI_DARK_GRAY}-"
                  f"{ANSI_RESET}{color}{self.pos.name}{ANSI_RESET}", end=" ")


class ZoneTypes(Enum):
    NORMAL = "normal"
    RESTRICTED = "restricted"
    PRIORITY = "priority"
    BLOCKED = "blocked"

class Zone():
    def __init__(self, name: str, coord: tuple[int,int],
                 zone_type: ZoneTypes, max_drones: int = 1,
                 color: Optional[str] = None):
        self.name = name
        self.coord = coord
        self.ZoneTypes = zone_type
        self.neighbors: List["Zone"] = []
        self.drones: List["Drone"] = []
        self.max_drones = max_drones
        self.color = color
        self.is_full: bool = False
        self.is_start: bool = False
        self.is_end: bool = False

    def get_cost(self) -> int:
        cost = {ZoneTypes.NORMAL : 1,
                ZoneTypes.RESTRICTED : 2,
                ZoneTypes.PRIORITY : 1,
                ZoneTypes.BLOCKED : 9999}
        if self.ZoneTypes in cost:
            return (cost[self.ZoneTypes])
        return (1)

    def has_space(self) -> bool:
        if self.is_start or self.is_end:
            return True
        if len(self.drones) < self.max_drones:
            return True
        else:
            self.is_full = True
            return False

    def add_neighbor(self, neighbor: "Zone") -> None:
        if neighbor not in self.neighbors:
            self.neighbors.append(neighbor)
            neighbor.neighbors.append(self)


class Graph:
    """Manages the network of zones and pathfinding logic."""

    def __init__(self, start: "Zone", end: "Zone", zones: List["Zone"]):
        self.zones: Dict[str, "Zone"] = {z.name: z for z in zones}
        self.start_area = start
        self.end_area = end
        
        # reservations[zone_name][turn] = number_of_drones
        self.reservations: Dict[str, Dict[int, int]] = {}

    def find_path(self, start_time: int = 1) -> List["Zone"]:
        """
        Space-Time Dijkstra algorithm. 
        Finds the shortest path while avoiding reserved zones.
        """
        # distances and parents use a tuple (zone_name, time) as key
        distances: Dict[Tuple[str, int], int] = {}
        distances[(self.start_area.name, start_time)] = 0
        parents: Dict[Tuple[str, int], Tuple["Zone", int]] = {}

        # to_visit stores the current state: (Zone, time)
        to_visit: List[Tuple["Zone", int]] = [(self.start_area, start_time)]
        end_state: Optional[Tuple["Zone", int]] = None

        while len(to_visit) > 0:
            current_state = to_visit[0]
            for state in to_visit:
                s_key = (state[0].name, state[1])
                c_key = (current_state[0].name, current_state[1])
                
                dist_state = distances.get(s_key, 999999)
                dist_curr = distances.get(c_key, 999999)
                
                if dist_state < dist_curr:
                    current_state = state

            to_visit.remove(current_state)
            curr_zone, curr_time = current_state
            curr_key = (curr_zone.name, curr_time)

            if curr_zone == self.end_area:
                end_state = current_state
                break

            # WAIT IN PLACE
            # Check if we can stay here at the next turn
            res_next = self.reservations.get(
                curr_zone.name, {}
            ).get(curr_time + 1, 0)

            if curr_zone.is_start or res_next < curr_zone.max_drones:
                wait_time = curr_time + 1
                wait_state = (curr_zone, wait_time)
                wait_key = (curr_zone.name, wait_time)
                new_cost = distances[curr_key] + 1
                
                if new_cost < distances.get(wait_key, 999999):
                    distances[wait_key] = new_cost
                    parents[wait_key] = current_state
                    if wait_state not in to_visit:
                        to_visit.append(wait_state)

            # MOVE TO NEIGHBOR
            for neighbor in curr_zone.neighbors:
                if neighbor.ZoneTypes == ZoneTypes.BLOCKED:
                    continue

                move_cost = neighbor.get_cost()
                arrival_time = curr_time + move_cost
                
                # Check if there is space in the neighbor zone at arrival time
                res_arrival = self.reservations.get(
                    neighbor.name, {}
                ).get(arrival_time, 0)
                
                if neighbor.is_end or res_arrival < neighbor.max_drones:
                    neigh_state = (neighbor, arrival_time)
                    neigh_key = (neighbor.name, arrival_time)
                    new_cost = distances[curr_key] + move_cost

                    if new_cost < distances.get(neigh_key, 999999):
                        distances[neigh_key] = new_cost
                        parents[neigh_key] = current_state
                        
                        if neigh_state not in to_visit:
                            to_visit.append(neigh_state)

        return self.reconstruct_path(parents, end_state)

    def reconstruct_path(
        self, 
        parents: Dict[Tuple[str, int], Tuple["Zone", int]], 
        end_state: Optional[Tuple["Zone", int]]
    ) -> List["Zone"]:
        """
        Backtrack from the end state to build the path.
        Registers the winning path in the reservations dict.
        """
        if not end_state:
            print("Error: No valid path found!")
            sys.exit(1)

        end_key = (end_state[0].name, end_state[1])
        if end_key not in parents:
            print("Error: No valid path found!")
            sys.exit(1)
        
        path_states: List[Tuple["Zone", int]] = []
        current = end_state

        # back to the start
        while current[0].name != self.start_area.name:
            path_states.append(current)
            curr_key = (current[0].name, current[1])
            current = parents[curr_key]
        
        path_states.append(current)
        path_states.reverse()

        # --- APPLY RESERVATIONS FOR THIS PATH ---
        for zone, time in path_states:
            if not zone.is_start and not zone.is_end:
                if zone.name not in self.reservations:
                    self.reservations[zone.name] = {}
                if time not in self.reservations[zone.name]:
                    self.reservations[zone.name][time] = 0
                self.reservations[zone.name][time] += 1

        path = [zone for zone, time in path_states]

        # Remove the starting zone (drone is already there)
        if len(path) > 1:
            path.pop(0)
            
        return path
        
class Simulation():
    """
    Main simulation engine that handles drone initialization and turn logic.
    """

    def __init__(self, config: "MapConfig", graph : Graph):
        self.drones_list = []
        self.graph = graph
        self.config = config
        i = 1
        for i in range(1, self.config.nb_drones + 1):
            start = self.config.start
            path = self.graph.find_path()
            new_drone = Drone(id=i, start_zone=start, path=path)
            self.drones_list.append(new_drone)

    def run(self):
        """
        Main simulation loop. 
        Runs until all drones have reached the end_hub.
        """
        turn = 1
        while not all(drone.arrived for drone in self.drones_list):
            for drone in self.drones_list:
                drone.play_turn()
            print()
            turn += 1
        print(f"{ANSI_BRIGHT_GREEN}{ANSI_BOLD}Total turn to end the simulation:"
              f"{turn} turns{ANSI_RESET}")