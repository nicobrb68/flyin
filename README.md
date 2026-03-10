*This project has been created as part of the 42 curriculum by nbarbosa.*

## Description
**Fly-in** is an autonomous drone routing system designed to guide a fleet of drones from a starting base to a target destination. The system navigates a complex graph of connected zones while respecting physical constraints such as zone capacities, link throughput, and varying movement costs. The primary goal is to minimize the total number of simulation turns while avoiding all conflicts and deadlocks.

## Instructions

### Installation
Install the required dependencies (flake8, mypy) using the Makefile:
```bash
make install
```
### Execution

To run the simulation with the default map:
```Bash

make run
```
To run a specific map:
```bash

make run MAP=path/to/your/map.txt
```
### Linting & Types

The project adheres to strict type-checking and coding standards:
```Bash

make lint
```
### Algorithm & Strategy

Our implementation uses a Spatio-Temporal Dijkstra algorithm to handle the "God Mode" scheduling of the entire fleet.
Pathfinding Logic

    Time-Space Graph: Instead of just nodes, the algorithm explores states defined as (zone, time). This allows drones to "reserve" a spot in a zone or on a link for a specific future turn.

    Wait Actions: Drones can strategically wait in their current zone if all outgoing paths are congested, maximizing overall throughput.

    Tie-breaking: If two paths reach the destination at the same time, the algorithm prioritizes the one with the fewest physical movements to reduce unnecessary congestion.

#### Handling Constraints

    Zone Capacities: Each zone respects its max_drones limit at every discrete turn.

    Link Capacities: Connections are treated as physical resources. The max_link_capacity limits how many drones can traverse a specific edge simultaneously.

    Movement Costs: The algorithm accounts for restricted zones (2 turns) and priority zones (1 turn) when calculating the shortest path.

#### Visual Representation

The simulation provides a colored terminal output to track drone movements in real-time:

    Bold D<ID> labels for clear drone identification.

    Dynamic Colors: Zones are displayed using the colors defined in the map configuration files (e.g., green for start, gold for goal).

    Transit Feedback: Clear indication of drones currently traversing connections toward restricted zones.

## Resources

    AI Usage: AI was used for code refactoring, understanding parsing edge cases, and optimizing the Dijkstra tie-breaking logic.

    Documentation: Python 3.10 heapq and dataclasses documentation.