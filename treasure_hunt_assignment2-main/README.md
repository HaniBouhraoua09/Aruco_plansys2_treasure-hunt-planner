# Treasure hunt – Experimental Robotics Laboratory, Assignment 2

Support packages for the second assignment: a **planned treasure hunt** with PlanSys2.
The robot moves among four locations; at each one it detects an ArUco marker and asks an
**oracle** for the corresponding clue. With the clues it learns where the key and the treasure are,
and it has to plan how to get the treasure.

![Map](treasure_hunt/treasure_world_map.png)

## Contents

| Package / file | Description |
|---|---|
| `treasure_hunt_interfaces` | `srv/GetClue.srv`, the service offered by the oracle |
| `treasure_hunt/treasure_hunt/oracle.py` | the oracle node (service `/get_clue`) |
| `treasure_hunt/config/clues.yaml` | definition of the hunt (clue of each marker) |
| `treasure_hunt/config/locations.yaml` | coordinates of the locations |
| `treasure_hunt/pddl/treasure_domain.pddl` | reference PDDL domain for PlanSys2 |

The simulation is in the [erl1](https://github.com/CarmineD8/erl1) package:
world `worlds/treasure_world.sdf`, launch file `launch/spawn_assignment2.launch.py`.

## Build and run

Clone this repository and erl1 in the `src` folder of your workspace, then:

```bash
colcon build --packages-select treasure_hunt_interfaces treasure_hunt erl1
source install/setup.bash

# simulation (the robot is spawned in (0, -2): there is a wall in the origin)
ros2 launch erl1 spawn_assignment2.launch.py

# oracle
ros2 launch treasure_hunt oracle.launch.py
```

The models `aruco_box_1` … `aruco_box_4` must be in a folder listed in `GZ_SIM_RESOURCE_PATH`.
`aruco_box_N` shows the ArUco marker with ID N (dictionary `DICT_ARUCO_ORIGINAL`).

## Locations

| Location | Waypoint (x, y) | Box (marker ID) |
|---|---|---|
| start | (0, −2) | – |
| A | (−6, −6) | aruco_box_1 (1) |
| B | (6, 6) | aruco_box_2 (2) |
| C | (6, −6) | aruco_box_3 (3) |
| D | (−6, 6) | aruco_box_4 (4) |

From each waypoint the robot has to rotate in place to find the marker.

## The oracle

Service `/get_clue` (`treasure_hunt_interfaces/srv/GetClue`): given the ID of a marker, it returns
the clue associated with it.

```
int32 marker_id
---
bool valid                  # false if the ID is not part of the hunt
string location             # location of the marker (A, B, C, D)
string description          # text of the clue
string[] clue_locations     # locations where further clues can be found
string key_location         # location of the key ("" if not revealed)
string treasure_location    # location of the treasure ("" if not revealed)
bool key_here               # the key is at this marker
bool treasure_here          # the treasure is at this marker
```

Example:

```bash
ros2 service call /get_clue treasure_hunt_interfaces/srv/GetClue "{marker_id: 1}"
```

The clues are defined in `config/clues.yaml`. **Do not hard-code them**: your robot must discover
them by asking the oracle, and the code must also work with a different `clues.yaml`.

## The PDDL domain

`pddl/treasure_domain.pddl` (durative actions, to be used with the POPF planner of PlanSys2).
The locations are PDDL objects: `start a b c d` (lower case).

| Action | Meaning |
|---|---|
| `move_to ?r ?from ?to` | navigate to a location |
| `search_marker ?r ?l` | rotate until the marker expected in `l` is detected |
| `read_clue ?r ?l` | ask the oracle and update the knowledge base |
| `pick_key ?r ?l` | take the key (needs `key_at l`) |
| `claim_treasure ?r ?l` | open the treasure (needs `treasure_at l` and `has_key r`) |

At the beginning the knowledge base contains only:

```
(robot_at rosbot start) (robot_free rosbot) (target a)
```

The action executor of `read_clue` translates the answer of the oracle into new facts:

| Oracle answer | Facts to add |
|---|---|
| `clue_locations` contains `C` | `(target c)` |
| `key_location = B` | `(key_at b) (target b)` |
| `treasure_location = D` | `(treasure_at d) (target d)` |

## The mission loop

1. Try to plan the goal `(treasure_found)`; if a plan exists, execute it and stop.
2. Otherwise build an exploration goal from the knowledge base:
   `(clue_read l)` for every location `l` with `(target l)` and not `(clue_read l)`.
   If there is no such location, the hunt cannot be completed.
3. Plan and execute the exploration goal (`read_clue` updates the knowledge base), then go back to 1.

## Assignment

See the slides of the course for the full description, requirements and deliverables.