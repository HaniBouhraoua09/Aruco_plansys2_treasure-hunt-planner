# Planned Treasure Hunt with PlanSys2

**Experimental Robotics Laboratory – Assignment 2** (University of Genoa, Prof. Carmine Tommaso Recchiuto)
ROS 2 Jazzy · PlanSys2 (POPF) · Nav2 · OpenCV ArUco · Gazebo

**Group members:** _TODO: names and student IDs_

A robot looks for a treasure hidden in one of four locations (A, B, C, D). Each location has a box with an
ArUco marker, and an *oracle* gives the clue that belongs to each marker. At the beginning the robot only
knows that there is a clue in A. It reads clues, adds what it learns to its knowledge base, and replans until
it can take the key and open the treasure.

## Contents

1. [Video](#video)
2. [How it works](#how-it-works)
3. [Architecture](#architecture)
4. [PDDL domain and our change](#pddl-domain-and-our-change)
5. [How the knowledge base is updated](#how-the-knowledge-base-is-updated)
6. [Examples of generated plans](#examples-of-generated-plans)
7. [Installation](#installation)
8. [How to run the simulation](#how-to-run-the-simulation)
9. [How to run on the real ROSbot](#how-to-run-on-the-real-rosbot)
10. [Tests and current status](#tests-and-current-status)
11. [Known limits](#known-limits)

## Video

_TODO: add the link to the simulation video (and to the real-robot video, if recorded)._

## How it works

The real goal is always `(treasure_found)`. The mission controller repeats this loop:

```text
loop:
    if a plan for (treasure_found) exists:
        execute it -> mission completed
    else:
        unread = locations with (target l) and without (clue_read l)
        if unread is empty: stop, the hunt cannot be completed
        plan and execute the goal: (clue_read l) for every l in unread
        # read_clue adds the new facts to the knowledge base
```

The sequence of locations is **not written anywhere in the code**. The planner finds it from the facts known at
that moment, so the same code works with a different `clues.yaml`.

If a plan fails, the controller repairs the knowledge base and replans. It puts back `robot_free`, and sets
`robot_at` to the location closest to the robot's AMCL pose. It gives up after more than 5 failures
(`max_failures`).

## Architecture

```mermaid
flowchart TD
    MC[mission_controller<br/>replanning loop] -->|goal, initial facts| PS[PlanSys2<br/>domain + problem expert, POPF, executor]
    PS -->|plan| MC
    PS -->|runs the actions| AE[action_executors<br/>5 actions in one process]
    AE -->|read_clue adds new facts| PS
    AE -->|/get_clue| OR[oracle]
    AE -->|navigate_to_pose| NAV[Nav2 + AMCL]
    AE -->|rotation: cmd_vel| ROB[Robot: Gazebo or ROSbot]
    NAV -->|cmd_vel| ROB
    ROB -->|camera, odometry| AE
    ROB -->|lidar, odometry| NAV
```

### Packages (in `ws/src`)

| Package | Author | Content |
|---|---|---|
| `erl1` | professor | robot model, Gazebo worlds and ArUco boxes |
| `treasure_hunt_assignment2` | professor | oracle node, `GetClue` service, clues, locations, reference domain |
| **`treasure_hunt_planner`** | **our group** | everything described below |

### Our package, `treasure_hunt_planner`

| File | Role |
|---|---|
| `treasure_hunt_planner/mission_controller.py` | the loop above: initial facts, goals, planning, execution, recovery |
| `treasure_hunt_planner/action_executors.py` | the five PlanSys2 action executors |
| `treasure_hunt_planner/knowledge_base.py` | small client of the PlanSys2 problem expert services |
| `treasure_hunt_planner/aruco.py` | ArUco detection (`DICT_ARUCO_ORIGINAL`), from our Assignment 1 |
| `pddl/treasure_domain.pddl` | PDDL domain, a modified copy of the reference one |
| `launch/treasure_hunt.launch.py` | **starts everything in simulation** |
| `launch/sim.launch.py` | only Gazebo, robot, bridges and EKF |
| `launch/navigation.launch.py` | Nav2, used by both the simulation and the real robot |
| `launch/mapping.launch.py` | SLAM, to map a room with the real robot |
| `launch/real_robot.launch.py` | everything for the real ROSbot, without Gazebo |
| `config/` | Nav2, PlanSys2 and SLAM parameters, second set of clues, classroom locations |
| `maps/` | `treasure_world` (simulation) and `classroom` (real robot) |
| `scripts/sdf_to_map.py` | draws the simulation map from the walls in the Gazebo world file |

### Action executors

The five executors are `ActionExecutorClient` lifecycle nodes running in one process. They share a small
*blackboard*, where `search_marker` stores the ID of the marker found in each location.

| Action | What the executor does |
|---|---|
| `move_to` | sends the coordinates of the location (from the locations file) to Nav2; one retry if it fails |
| `search_marker` | rotates in place until it sees the marker, checks with the oracle that it belongs to this location, then centres it in the image; fails after 2 full turns |
| `read_clue` | asks the oracle about the stored marker ID and adds the new facts to the knowledge base |
| `pick_key` | checks with the oracle that the key is here |
| `claim_treasure` | checks with the oracle that the treasure is here |

`search_marker` also publishes the camera image with the marker circled on `/marker_image`.

### Navigation

Nav2 plans the path on a known map (NavFn planner, Regulated Pure Pursuit controller). AMCL localizes the robot
with the lidar. We chose Nav2 instead of a simple go-to-point controller because inner walls block some direct
paths, for example from B to D.

- **Simulation map:** no map is provided, so `sdf_to_map.py` draws it from the walls in `treasure_world.sdf`.
  The map frame is the Gazebo world frame, the same frame as `locations.yaml`.
- **Real-robot map:** recorded by driving the robot with `slam_toolbox`.

## PDDL domain and our change

The domain has five durative actions:

| Action | Main conditions | Main effects |
|---|---|---|
| `move_to ?r ?from ?to` | `robot_at ?r ?from` | `robot_at ?r ?to` |
| `search_marker ?r ?l` | `robot_at ?r ?l`, `target ?l` | `marker_in_view ?r ?l` |
| `read_clue ?r ?l` | `marker_in_view ?r ?l` | `clue_read ?l` |
| `pick_key ?r ?l` | `key_at ?l`, `marker_in_view ?r ?l` | `has_key ?r` |
| `claim_treasure ?r ?l` | `treasure_at ?l`, `has_key ?r`, `marker_in_view ?r ?l` | `treasure_found` |

Every action also needs `robot_free`, so the robot does one action at a time.

**What we changed.** We removed one effect of `move_to`:

```lisp
(at start (not (marker_in_view ?r ?from)))
```

**Why.** With this effect, the POPF planner shipped with PlanSys2 for ROS 2 Jazzy crashed (core dump) on our
machines, even with the simplest goal.

**How we keep the same behaviour.** When the robot leaves a location, the `move_to` executor removes
`marker_in_view` from the knowledge base. The robot therefore has to search for the marker again if it comes
back in a later plan. Inside a single plan, the planner does not know that the marker goes out of view.

## How the knowledge base is updated

**At the start**, the mission controller adds the robot, one object per location, and these facts:

```lisp
(robot_at rosbot start) (robot_free rosbot) (target a)
```

**When a clue is read**, the `read_clue` executor translates the oracle's answer into facts:

| Oracle answer | Facts added |
|---|---|
| `clue_locations` contains `C` | `(target c)` |
| `key_location = B` | `(key_at b) (target b)` |
| `treasure_location = D` | `(treasure_at d) (target d)` |
| `key_here = true` | `(key_at <this location>)` |
| `treasure_here = true` | `(treasure_at <this location>)` |

The last two rows are our addition. They are needed when no clue says where the key is and the robot simply
finds it. Facts about the key are not added if the robot already has it. All the other facts (`robot_at`,
`clue_read`, `has_key`, ...) are PDDL effects, applied by PlanSys2 when an action ends.

## Examples of generated plans

These plans are copied from the logs in [`test_logs/`](test_logs). The numbers are the planned start time and
duration, in seconds.

### Hunt 1: the default `clues.yaml`

| Step | New facts before the step | `(treasure_found)` possible? |
|---|---|---|
| 1 | `(target a)` | no, explore A |
| 2 | `(target c)` | no, explore C |
| 3 | `(key_at b) (target b) (treasure_at d) (target d)` | **yes** |

```text
Step 1, goal (clue_read a)
     0.000: (move_to rosbot start a)               [10.0]
    10.001: (search_marker rosbot a)               [5.0]
    15.002: (read_clue rosbot a)                   [1.0]

Step 2, goal (clue_read c)
     0.000: (move_to rosbot a c)                   [10.0]
    10.001: (search_marker rosbot c)               [5.0]
    15.002: (read_clue rosbot c)                   [1.0]

Step 3, goal (treasure_found)
     0.000: (move_to rosbot c b)                   [10.0]
    10.001: (search_marker rosbot b)               [5.0]
    15.002: (pick_key rosbot b)                    [1.0]
    16.003: (move_to rosbot b d)                   [10.0]
    26.004: (search_marker rosbot d)               [5.0]
    31.005: (claim_treasure rosbot d)              [1.0]
```

In step 3 the planner finds by itself that the robot must take the key in B before going to D.

### Hunt 2: different clues (`config/clues_variant.yaml`)

Here A gives two clues (B and D), B says that the treasure is in C, and the key is found in D. The code is the
same, only the clues file changes.

```text
Step 1, goal (clue_read a): same plan as in hunt 1

Step 2, goal (clue_read b) and (clue_read d)
     0.000: (move_to rosbot a b)                   [10.0]
    10.001: (search_marker rosbot b)               [5.0]
    15.002: (read_clue rosbot b)                   [1.0]
    16.003: (move_to rosbot b d)                   [10.0]
    26.004: (search_marker rosbot d)               [5.0]
    31.005: (read_clue rosbot d)                   [1.0]

Step 3, goal (treasure_found)
     0.000: (pick_key rosbot d)                    [1.0]
     1.001: (move_to rosbot d c)                   [10.0]
    11.002: (search_marker rosbot c)               [5.0]
    16.003: (claim_treasure rosbot c)              [1.0]
```

## Installation

Requirements: Ubuntu 24.04 with ROS 2 Jazzy.

```bash
sudo apt update
sudo apt install ros-jazzy-plansys2 ros-jazzy-plansys2-bringup ros-jazzy-plansys2-support-py \
  ros-jazzy-plansys2-popf-plan-solver ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox ros-jazzy-robot-localization ros-jazzy-ros-gz ros-jazzy-xacro \
  ros-jazzy-cv-bridge ros-jazzy-teleop-twist-keyboard ros-jazzy-ament-index-cpp python3-opencv
```

> If PlanSys2 stops with an *undefined symbol* error while loading POPF, `ros-jazzy-ament-index-cpp` is too old.
> Version 1.8.2 gave us this error and 1.8.4 fixed it.

Clone this repository, then build:

```bash
cd <this repository>/ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

**In every new terminal**, source both files again before using the commands below.

## How to run the simulation

One command starts everything (Gazebo, RViz, oracle, Nav2, PlanSys2, action executors and mission controller):

```bash
ros2 launch treasure_hunt_planner treasure_hunt.launch.py
```

The mission starts by itself after some seconds and ends with
`MISSION COMPLETED: the treasure has been found!`.

> The red message `Failed to generate plan: POPF found no plan` is **normal** in the first steps. It means that
> the treasure cannot be planned yet, so the robot goes exploring.

**With different clues:**

```bash
ros2 launch treasure_hunt_planner treasure_hunt.launch.py \
  clues_file:="$(ros2 pkg prefix --share treasure_hunt_planner)/config/clues_variant.yaml"
```

**Only the environment**, without the mission:

```bash
ros2 launch treasure_hunt_planner sim.launch.py
```

Arguments of `treasure_hunt.launch.py`:

| Argument | Default | Meaning |
|---|---|---|
| `clues_file` | professor's `clues.yaml` | the hunt |
| `locations_file` | professor's `locations.yaml` | coordinates of the locations |
| `rviz` | `true` | open RViz |
| `controller` | `true` | `false`: do not start the mission |
| `x`, `y`, `yaw` | `0`, `-2`, `0` | start pose of the robot |

To watch the mission in RViz, set *Fixed Frame* to `map` and add the displays `Map` (`/map`, durability
*Transient Local*), `LaserScan` (`/scan`), `Path` (`/plan`) and `Image` (`/marker_image`).

## How to run on the real ROSbot

Our robot was `rosbot_1` on `ROS_DOMAIN_ID=11`. In **every terminal**:

```bash
export ROS_DOMAIN_ID=11
```

For another robot, change the domain ID, the `rosbot_1` names in `config/slam_rosbot.yaml` and
`config/nav2_params_rosbot.yaml`, and add `robot:=<name>` to the launch command.

### 1. Map the room

```bash
# terminal 1: SLAM
ros2 launch treasure_hunt_planner mapping.launch.py
# terminal 2: drive the robot slowly around the room
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/rosbot_1/cmd_vel
# terminal 3: save the map when it is complete (run it in the ws folder)
ros2 run nav2_map_server map_saver_cli -f src/treasure_hunt_planner/maps/classroom
```

### 2. Record the positions of the markers

We need the coordinates of the start and of the four ArUco boxes in the **map frame**. We get them by driving the
robot to each place and reading its position.

**Terminals.** Keep SLAM running the whole time: without it there is no `map` frame.

| Terminal | What it runs | Keep it open? |
|---|---|---|
| 1 | SLAM (`mapping.launch.py`), from step 1 | yes, the whole time |
| 2 | teleop, from step 1 | yes, the whole time |
| 3 | the recording commands below | used at each position |

There are two methods. **Choose one**; both give the same result.

#### Method A: position in the map (recommended)

At the start, and then at each box:

1. Drive the robot there with terminal 2 and stop it about 50 cm in front of the box, facing it.
2. In terminal 3, read the position, then press `Ctrl+C`:

   ```bash
   ros2 run tf2_ros tf2_echo map rosbot_1/base_link
   ```

3. Write down `x` and `y`, the first two values of the `Translation` line. For the start, also write down the yaw,
   the last value of the `RPY (radian)` line.

These are already map coordinates, so they go directly into the locations file.

#### Method B: position from the odometry

This is the method we used for our classroom. The odometry gives the position in the `odom` frame, so we also need
the offset between `map` and `odom`. At the start, and then at each box:

1. Drive the robot there with terminal 2 and stop it about 50 cm in front of the box, facing it.
2. In terminal 3, read the position in the `odom` frame. The command prints one message and stops:

   ```bash
   ros2 topic echo /rosbot_1/odometry/filtered --once
   ```

   Write down `position.x` and `position.y`. For the start, also write down `orientation.z` and `orientation.w`.
   (Adding `--field pose.pose` is optional: it hides the covariance and the speeds.)

3. **Before moving the robot**, read the offset in the same terminal, then press `Ctrl+C`:

   ```bash
   ros2 run tf2_ros tf2_echo map rosbot_1/odom
   ```

   Write down the translation `(tx, ty)` and the yaw `t` (last value of the `RPY (radian)` line). SLAM updates this
   offset to correct the drift of the odometry, so it is safer to read it at every position.

When all the positions are recorded, convert each one to the map frame:

```text
x_map   = tx + x * cos(t) - y * sin(t)
y_map   = ty + x * sin(t) + y * cos(t)
yaw_map = 2 * atan2(orientation.z, orientation.w) + t      (only for the start)
```

**Example: our marker 1 (location A).** Our offset was small (2 cm and 1.8 degrees), so we read it only once, at
the end, and used it for all the positions.

| | x (m) | y (m) |
|---|---|---|
| Read from the odometry (`odom` frame) | -1.735 | 0.444 |
| Converted to the `map` frame | -1.73 | 0.39 |
| Moved 20 cm back from the box (value in the yaml file) | **-1.66** | **0.58** |

The last row is there because we had stopped only 30-40 cm from the boxes. We moved the four marker positions
10-20 cm back to leave more space for the robot. This is not needed when stopping at about 50 cm.

#### At the end

If the map has changed since it was saved, save it again (step 1, terminal 3). Then close SLAM and the teleop.

### 3. Set the locations

Write the coordinates of the start and of the four markers, in the map frame, in
`config/locations_classroom.yaml`. Marker 1 must be in A, 2 in B, 3 in C and 4 in D, unless the clues file says
otherwise. Then run `colcon build` again. The file in this repository is for our classroom:

| Location | Marker ID | x (m) | y (m) |
|---|---|---|---|
| start | – | -0.89 | 0.04 |
| A | 1 | -1.66 | 0.58 |
| B | 2 | 0.04 | 0.21 |
| C | 3 | -0.50 | 1.20 |
| D | 4 | -1.37 | 1.22 |

### 4. Run the mission

1. Stop SLAM and the teleop: SLAM conflicts with AMCL, and the teleop can move the robot.
2. Put the robot on **start**, with the same heading as in the map (0.12 rad in our case).
   For a different start pose, add `x:=... y:=... yaw:=...` to the launch command.
3. Terminal 1 loads everything. The robot does not move yet:

   ```bash
   ros2 launch treasure_hunt_planner real_robot.launch.py
   ```

4. Terminal 2 starts the mission. **The robot moves**, so keep the area clear and stay close to it:

   ```bash
   ros2 run treasure_hunt_planner mission_controller --ros-args \
     -p locations_file:="$(ros2 pkg prefix --share treasure_hunt_planner)/config/locations_classroom.yaml"
   ```

**To stop the robot**, press `Ctrl+C` in terminal 1. Stopping only terminal 2 may leave the current action running.

### What is different from the simulation

- Nav2 uses the robot's own frames and topics, a lower speed (0.2 m/s) and smaller tolerances.
- The camera is read as compressed images. Over Wi-Fi we got about 6 images per second, against about 1 with raw
  images.
- `search_marker` never turns slower than 0.5 rad/s, because the wheels stall at low speed.
- SLAM and Nav2 accept older transforms, because the odometry arrives at only about 5 Hz.

## Tests and current status

| Test | Date | Result |
|---|---|---|
| Simulation, default clues | 2026-12-10 | **completed**, A → C → B → D, about 5 min 40 s, no failed actions |
| Simulation, different clues | 2026-12-10 | **completed**, A → B → D → C, about 6 min 45 s, no failed actions |
| Classroom map with the real ROSbot | 2026-12-17 | done |
| `real_robot.launch.py` with a simple simulated ROSbot in the classroom map | 2026-12-17 | **completed**, A → C → B → D |
| Full mission on the real ROSbot | – | _not done yet_ |

## Known limits

- The map and the coordinates of the locations must be known before the mission.
- The robot must start close to the given start pose, because AMCL is initialized there.
- The robot knows at the beginning that the first clue is in A (parameter `initial_targets`), as the assignment
  says.
- POPF does not always give the shortest route, because every `move_to` has the same planned duration (10 s)
  whatever the distance.
