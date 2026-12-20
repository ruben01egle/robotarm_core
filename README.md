# robotarm_core

**The high-level side of a 6-axis robot arm on ROS 2 Jazzy: operator GUI, safety state machine, MoveIt 2 planning and taught programs.**

![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?style=flat-square&logo=ros)
![MoveIt 2](https://img.shields.io/badge/MoveIt-2-22314E?style=flat-square)
![Python](https://img.shields.io/badge/Python-PyQt6-22314E?style=flat-square&logo=python&logoColor=white)
This workspace runs on the high-level PC. It talks over DDS to the real-time side
(`robotarm_firmware_lnx`: ros2_control, moteus drives, the firmware `mode_manager`), which can be
the real robot, the MuJoCo sim or the firmware mock. From here you jog the arm, hand-guide it,
teach poses, build programs from them and run them as jerk-limited MoveIt trajectories, with
STOP and EMERGENCY always one click away.

<table>
<tr>
<td width="50%"><img src="docs/images/gui_monitor.png" alt="GUI: Cartesian jog on the left, MONITOR with per-joint position plots on the right"></td>
<td width="50%"><img src="docs/images/gui_program.png" alt="GUI: PROGRAM workspace with taught goals and a program table"></td>
</tr>
<tr>
<td align="center"><sub>Cartesian jogging, MONITOR workspace with live joint plots</sub></td>
<td align="center"><sub>PROGRAM workspace: goals, a taught program, plan and run</sub></td>
</tr>
</table>

## What it can do

- Arm, disarm, STOP / RESUME and EMERGENCY from the GUI header, all through one state machine
- Jog in joint space or Cartesian space (base or tool frame), by slider or in 1 mm / 1° steps
- Hand guiding and compliant hold with adjustable Cartesian stiffness
- Teach joint or Cartesian goals, including **Teach & append** with the space bar while hand guiding
- Programs of PTP, LIN and OMPL steps with blend radius, per-step speed and offsets in base or tool frame
- Plan everything first and preview in RViz; nothing moves if any step fails to plan
- Jerk-limited execution: Pilz sequences are smoothed by `robotarm_trajectory_smoothing`, stops stay exact
- Live plots of position, speed and torque per joint or per Cartesian axis, plus a position bar with joints and TCP pose
- `motion` command line for everything the PROGRAM tab does
- DATA workspace (in progress): recordings and sweep runs on the firmware PC, copied back with checksums

## How it fits together

<p align="center"><img src="docs/images/architecture.svg" alt="Architecture: gui, motion CLI, motion_server, control_center, move_group and trajectory_smoother on the high-level PC; mode_manager, ros2_control controllers and moteus drives on the RT PC" width="100%"></p>

`control_center` is the only node that asks the firmware for a mode. Every motion (jogging, a
program, compliance) runs inside a *mission* it grants, so a controller is only active while
someone owns it, and STOP, a lost heartbeat or an emergency ends it.

| Package | What it is |
|---|---|
| [`control_center`](src/control_center/README.md) | State machine IDLE, CONNECTED, ARMED, MISSION, EXTERNAL, STOP, ERROR, EMERGENCY; publishes `/system_status` |
| [`gui`](src/gui/README.md) | PyQt6 operator GUI (`gui_ros_node`) |
| [`robotarm_motion`](src/robotarm_motion/README.md) | Goals and programs file, `motion_server`, `motion` CLI |
| [`robotarm_moveit_config`](src/robotarm_moveit_config/README.md) | MoveIt 2 config: SRDF, pick_ik, OMPL and Pilz, limits, launch files |
| [`robotarm_trajectory_smoothing`](src/robotarm_trajectory_smoothing/README.md) | `/smooth_trajectory`: jerk limiting for Pilz trajectories (C++) |
| `robot_bringup` | `launch_robot.py`, starts everything on the high-level side |
| `utility` | `RequestActionClient` shared by the nodes |
| `robotarm_interface` | Messages, services and actions (submodule) |
| `robotarm_description` | URDF/xacro of the arm and `robotarm_rbd` kinematics (submodule) |

## Getting started

### 1. Clone and open

```bash
git clone --recursive git@github.com:ruben01egle/robotarm_core.git
```

The easiest way in is the devcontainer ([.devcontainer](.devcontainer/README.md)): ROS 2 Jazzy,
Cyclone DDS, all rosdep dependencies, host networking and X11 for the GUI and RViz. Open the folder
in VS Code and pick *Reopen in Container*.

<details>
<summary>Without the devcontainer</summary>

On Ubuntu with ROS 2 Jazzy installed:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

</details>

### 2. Build

```bash
cd /robotarm_core && source /opt/ros/jazzy/setup.bash
colcon build --symlink-install && source install/setup.bash
```

### 3. Goals file (once)

```bash
mkdir -p ~/.ros/robotarm_motion
cp install/robotarm_motion/share/robotarm_motion/config/goals_example.yaml ~/.ros/robotarm_motion/goals.yaml
```

### 4. Try it without a robot

```bash
ros2 launch robotarm_moveit_config demo.launch.py
ros2 run robotarm_motion demo_motions
```

This MoveIt demo uses mock hardware and has no `mode_manager`, so control_center stays IDLE and
the GUI cannot arm. For the full system, start an RT side first.

### 5. Full system

Terminal 1, RT side, from the built firmware workspace (pick one):

```bash
ros2 launch robotarm_bringup robotarm_mock.launch.py tool:=axis_triad   # firmware mock
ros2 launch robotarm_mujoco sim.launch.py tool:=axis_triad              # MuJoCo sim
ros2 launch robotarm_bringup robotarm_hardware.launch.py tool:=none     # real robot
```

Terminal 2, this repo:

```bash
ros2 launch robot_bringup launch_robot.py tool:=axis_triad                      # mock
ros2 launch robot_bringup launch_robot.py tool:=axis_triad use_sim_time:=true   # sim
ros2 launch robot_bringup launch_robot.py tool:=none                            # real robot
```

| Launch argument | Default | |
|---|---|---|
| `tool` | `axis_triad` | tool on the flange, must match the RT side |
| `use_sim_time` | `false` | `true` with the MuJoCo sim, otherwise MoveIt rejects every execution |
| `moveit` | `true` | move_group, trajectory_smoother and motion_server |
| `rviz` | `true` | RViz (with MoveIt displays when `moveit:=true`) |
| `gui` | `true` | the operator GUI |

The VS Code tasks *Colcon build*, *Run Robot* and *Run Sim* do the same.

> **Warning:** run only one RT side per `ROS_DOMAIN_ID` (mock, sim, real robot or `demo.launch.py`): each
> provides `/controller_manager` and `/joint_states`. Before the first motion on the real robot,
> read [Real robot: before the first motion](src/robotarm_moveit_config/README.md#real-robot-before-the-first-motion):
> same network and domain on both PCs, synchronised clocks, e-stop in reach.

No windows ("Authorization required")? Run `xhost +local:` on the host and start again.

## Usage

**GUI.** The header shows the connection, the control_center state, which node owns the arm and
the firmware mode, with DISARM/ARM, STOP and EMERGENCY. The left column is manual control:

| Tab | Does |
|---|---|
| JOINT | jog single joints |
| CARTESIAN | jog the TCP in the base or tool frame, position or compliant execution |
| COMPLIANCE | hand guiding (arm floats) or compliant hold (virtual spring at the TCP), stiffness per axis |

The right side switches between **MONITOR** (plots per joint or Cartesian axis: position, speed,
torque) and **PROGRAM**. A typical teach session: COMPLIANCE, hand guiding, move the arm, press
**Space**, move, **Space** ... then set motion type, blend and speed per row, **PLAN** to see it
in RViz and **RUN**. The left column is locked while a program runs.

**Command line.** Everything goes through the motion_server, Ctrl-C cancels a running job:

```bash
ros2 run robotarm_motion motion list
ros2 run robotarm_motion motion teach d1_tip_aligned
ros2 run robotarm_motion motion move ready --motion PTP --scaling 0.2
ros2 run robotarm_motion motion run tip_around_demo --plan-only
```

**Programs as YAML.** Goals and programs live in `~/.ros/robotarm_motion/goals.yaml`, outside the
repo so each robot keeps its own poses. Edits by hand take effect on the next request.

```yaml
goals:
  left:
    joints_deg: [40, -74.48, 85.94, 0, 57.3, 0]
  front_left:
    xyz: [0.3818, 0.2418, 0.3558]
    rpy_deg: [180, -21.25, 30]
programs:
  square:
    - ready
    - {goal: ready, motion: LIN, offset_xyz: [0, 0, 0.05], blend: 0.01}
    - {goal: ready, motion: LIN, offset_xyz: [0, 0, -0.05], offset_frame: tcp}
```

Format, step keys, services and the `RunMotion` action are in the
[robotarm_motion README](src/robotarm_motion/README.md).

## Tests

```bash
colcon test && colcon test-result --verbose
python3 -m pytest src/control_center/test/test_transitions.py
```

`control_center` runs its state machine against a fake mode manager, `robotarm_motion` tests the
goals file and segmentation without ROS, `robotarm_trajectory_smoothing` checks jerk limits and
exact stops, `gui` tests the data transfer client.

## License

[MIT](LICENSE). Use it, change it, build on it.
