
from typing import List, Optional, Dict, Tuple
from enum import Enum
import sys
import itertools
import heapq


ANSI_COLORS = {
    "red": "\033[91m",
    "green": "\033[92m",
    "yellow": "\033[93m",
    "blue": "\033[94m",
    "gray": "\033[90m",
    "orange": "\033[38;5;208m",
    "purple": "\033[95m",
    "brown": "\033[38;5;94m",
    "maroon": "\033[38;5;88m",
    "gold": "\033[38;5;220m",
    "cyan": "\033[96m",
    "lime": "\033[38;5;118m",
    "magenta": "\033[35m",
    "crimson": "\033[38;5;160m",
    "violet": "\033[38;5;129m",
    "rainbow": "\033[38;5;199m",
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

    def __init__(self, start: "Zone", end: "Zone", zones: List["Zone"],
                 link_caps):
            self.zones: Dict[str, "Zone"] = {z.name: z for z in zones}
            self.start_area = start
            self.end_area = end
            self.link_capacities = link_caps
            
            # reservations[zone_name][turn] = number_of_drones
            self.reservations: Dict[str, Dict[int, int]] = {}
            
            # reservations_links[(zone_A_name, zone_B_name, time)] = number_of_drones
            self.reservations_links: Dict[Tuple[str, str, int], int] = {}

    def get_link_capacity(self, zone_a: "Zone", zone_b: "Zone") -> int:
        """
        Returns the maximum capacity of the link between two zones.
        Defaults to 999 (effectively infinite) if no limit is set.
        """
        # We check both directions just in case (A->B or B->A)
        cap_ab = self.link_capacities.get((zone_a.name, zone_b.name), 999)
        cap_ba = self.link_capacities.get((zone_b.name, zone_a.name), 999)
        return min(cap_ab, cap_ba)


    def find_path(self, start_zone: "Zone", start_time: int = 0) -> list["Zone"]:
        """
        Dijkstra Spatio-Temporel : Trouve le chemin le plus court en esquivant 
        le trafic (capacités des zones ET des liens).
        """
        # Le counter sert à départager deux chemins qui ont le même coût (temps)
        # pour éviter que heapq ne compare directement les objets Zone
        counter = itertools.count()
        
        # File de priorité : (temps_actuel, id_unique, zone_actuelle, chemin_parcouru)
        pq = []
        heapq.heappush(pq, (start_time, next(counter), start_zone, [start_zone]))
        
        # Pour ne pas recalculer des états déjà visités (zone au même instant)
        visited = set()

        while pq:
            curr_time, _, curr_zone, path = heapq.heappop(pq)

            # --- CONDITION DE VICTOIRE ---
            if curr_zone.is_end:
                return path

            # --- ANTI-BOUCLE / OPTIMISATION ---
            state_key = (curr_zone.name, curr_time)
            if state_key in visited:
                continue
            visited.add(state_key)

            # Si le Dijkstra cherche depuis trop longtemps (impasse complète)
            if curr_time > 1000:
                continue

            # --- ACTION 1 : ATTENDRE SUR PLACE (GOD MODE) ---
            next_time = curr_time + 1
            # On vérifie s'il y a de la place au tour d'après (sauf si c'est le start_hub)
            usage_next = self.reservations.get(curr_zone.name, {}).get(next_time, 0)
            if curr_zone.name == start_zone.name or usage_next < curr_zone.max_drones:
                heapq.heappush(pq, (next_time, next(counter), curr_zone, path + [curr_zone]))

            # --- ACTION 2 : BOUGER VERS UN VOISIN ---
            for neighbor in curr_zone.neighbors:
                # 1. Zone bloquée par définition
                if getattr(neighbor, "ZoneTypes", None) == ZoneTypes.BLOCKED:
                    continue

                move_cost = neighbor.get_cost()
                
                # 2. Vérification de la capacité du LIEN sur toute la durée du transit
                can_pass_link = True
                link_capacity = self.get_link_capacity(curr_zone, neighbor)
                
                for t_offset in range(move_cost):
                    t_check = curr_time + t_offset
                    # On check l'utilisation du lien (ZoneA -> ZoneB à l'instant t_check)
                    link_usage = self.reservations_links.get((curr_zone.name, neighbor.name, t_check), 0)
                    
                    if link_usage >= link_capacity:
                        can_pass_link = False
                        break
                
                if not can_pass_link:
                    continue # Le lien est saturé, on ignore ce voisin pour ce tour

                # 3. Vérification de la capacité de la ZONE d'arrivée
                arrival_time = curr_time + move_cost
                arrival_usage = self.reservations.get(neighbor.name, {}).get(arrival_time, 0)

                if neighbor.is_end or arrival_usage < neighbor.max_drones:
                    heapq.heappush(pq, (arrival_time, next(counter), neighbor, path + [neighbor]))

        # Si on sort du while, aucun chemin n'a été trouvé
        return []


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
                
                # 1. Calculate the path for this drone starting from turn 0
                path = self.graph.find_path(start_zone=start, start_time=0)
                
                if not path:
                    print(f"Error: No path found for Drone {i}")
                    sys.exit(1)
                    
                # 2. Create the drone and physically place it in the start zone
                new_drone = Drone(id=i, start_zone=start, path=path.copy())
                self.config.start.drones.append(new_drone)
                self.drones_list.append(new_drone)
                
                # 3. REGISTER THE PATH IN THE RESERVATIONS FOR THE NEXT DRONES
                t = 0
                for step_index in range(len(path) - 1):
                    current_z = path[step_index]
                    next_z = path[step_index + 1]
                    
                    # CASE A: The drone waits in place (God Mode)
                    if current_z.name == next_z.name:
                        t += 1
                        if current_z.name not in self.graph.reservations:
                            self.graph.reservations[current_z.name] = {}
                        self.graph.reservations[current_z.name][t] = self.graph.reservations[current_z.name].get(t, 0) + 1
                        continue
                        
                    # CASE B: The drone moves to a neighbor
                    cost = next_z.get_cost()
                    
                    # B.1: Reserve the LINK for the entire duration of the transit
                    for offset in range(cost):
                        link_key = (current_z.name, next_z.name, t + offset)
                        self.graph.reservations_links[link_key] = self.graph.reservations_links.get(link_key, 0) + 1
                        
                    t += cost
                    
                    # B.2: Reserve the arrival ZONE at time t
                    if next_z.name not in self.graph.reservations:
                        self.graph.reservations[next_z.name] = {}
                    self.graph.reservations[next_z.name][t] = self.graph.reservations[next_z.name].get(t, 0) + 1
                    
                # 4. Remove the first zone from the path (since the drone is already there)
                new_drone.path.pop(0)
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