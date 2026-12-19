# SANDO: Safe Autonomous Trajectory Planning for Dynamic Unknown Environments

If you like this project, please consider starring ⭐ the repo!

**Accepted to the IEEE Transactions on Robotics (T-RO)**

📰 **Featured on MIT News:** [Planning system ensures a robot's flight path will remain collision-free](https://news.mit.edu/2026/planning-system-ensures-robots-flight-path-will-remain-collision-free-1007)

<table>
<tr>
<td width="50%"><b>Spatiotemporal SFC</b><br><video src="https://github.com/user-attachments/assets/7279e010-bde3-4061-9a28-07a145092276" width="100%" autoplay loop muted playsinline controls></video></td>
<td width="50%"><b>Hardware Heatmap</b><br><video src="https://github.com/user-attachments/assets/f9bf40c3-18ec-498c-80f7-e7ff92dcb2a6" width="100%" autoplay loop muted playsinline controls></video></td>
</tr>
<tr>
<td width="50%"><b>Sim Interactive</b><br><video src="https://github.com/user-attachments/assets/6718410a-aa0d-4726-a6ca-605a22e25b2c" width="100%" autoplay loop muted playsinline controls></video></td>
<td width="50%"><b>Sim Static</b><br><video src="https://github.com/user-attachments/assets/61e676a6-4b03-480a-90b3-4dafb19d7198" width="100%" autoplay loop muted playsinline controls></video></td>
</tr>
<tr>
<td width="50%"><b>Sim Dynamic</b><br><video src="https://github.com/user-attachments/assets/f672ad26-3e06-4cbf-99d2-fd6b2eaeac1d" width="100%" autoplay loop muted playsinline controls></video></td>
<td width="50%"><b>Hardware Single Dynamic</b><br><video src="https://github.com/user-attachments/assets/3a6a9805-078e-4b12-bc5e-d3421edce9cf" width="100%" autoplay loop muted playsinline controls></video></td>
</tr>
<tr>
<td width="50%"><b>Hardware Multiple Dynamic</b><br><video src="https://github.com/user-attachments/assets/aac54514-d8fb-4aa7-8304-63ffc71c2bad" width="100%" autoplay loop muted playsinline controls></video></td>
<td width="50%"><b>Hardware Dynamic + Static</b><br><video src="https://github.com/user-attachments/assets/175d183b-60ea-40a3-92ae-1ece3cdf40e6" width="100%" autoplay loop muted playsinline controls></video></td>
</tr>
</table>

SANDO plans safe, dynamically-feasible trajectories for UAVs in environments with both static and dynamic obstacles, including previously unseen ones detected at runtime via onboard sensors.

**Full video:** [https://youtu.be/_T10DJiLQXg](https://youtu.be/_T10DJiLQXg)

**arXiv Paper:** [https://arxiv.org/abs/2604.07599](https://arxiv.org/abs/2604.07599)

**ResearchGate Paper:** [https://www.researchgate.net/publication/403632573_SANDO_Safe_Autonomous_Trajectory_Planning_for_Dynamic_Unknown_Environments](https://www.researchgate.net/publication/403632573_SANDO_Safe_Autonomous_Trajectory_Planning_for_Dynamic_Unknown_Environments)

```bibtex
@article{kondo2026sando,
      title={SANDO: Safe Autonomous Trajectory Planning for Dynamic Unknown Environments}, 
      author={Kota Kondo and Jesús Tordesillas and Jonathan P. How},
      year={2026},
      eprint={2604.07599},
      archivePrefix={arXiv},
      primaryClass={cs.RO},
      url={https://arxiv.org/abs/2604.07599}, 
}
```

## What You Can Do

SANDO provides **four simulation modes** at three difficulty levels (50 / 100 / 200 obstacles):

| Mode | Description | Engine |
|------|-------------|--------|
| `interactive` | Click goals in RViz, drone navigates around obstacles | RViz-only |
| `static` | Pre-defined static forest | Gazebo |
| `dynamic` | Known dynamic obstacles | RViz-only |
| `unknown_dynamic` | Unknown obstacles detected via pointcloud | Gazebo |

**Docker:**
```bash
make run-interactive                           # click goals in RViz
make run-demo SCENARIO=static_easy             # auto-goal demo
make run-demo SCENARIO=dynamic_hard            # 200 dynamic obstacles
make run-demo SCENARIO=unknown_dynamic_medium  # perception-in-the-loop
```

**Native:**
```bash
python3 src/sando/scripts/run_sim.py -m interactive -s install/setup.bash
python3 src/sando/scripts/run_sim.py -m static -d easy -s install/setup.bash
python3 src/sando/scripts/run_sim.py -m dynamic -d hard -s install/setup.bash
python3 src/sando/scripts/run_sim.py -m unknown_dynamic -d medium -s install/setup.bash
```

## Installation

SANDO has been tested on Ubuntu 22.04 with ROS 2 Humble. Three installation methods are available:

| Method | Platform | Notes |
|--------|----------|-------|
| [Docker (Linux)](#docker-installation-linux) | Linux | Recommended for most users |
| [Docker (Mac)](#docker-installation-mac) | macOS (Apple Silicon / Intel) | Uses Xpra for browser-based visualization |
| [Native (Linux)](#native-installation-linux) | Ubuntu 22.04 | Best for development and hardware deployment |

---

### Docker Installation (Linux)

**1. Install Docker Engine**

Install **Docker Engine** (not Docker Desktop) by following the [official installation guide](https://docs.docker.com/engine/install/ubuntu/#install-using-the-repository).

> **Important:** You must use **Docker Engine**, not Docker Desktop. Docker Desktop for Linux runs containers inside a VM, which breaks X11 display passthrough and GPU access. If you have Docker Desktop installed, [uninstall it](https://docs.docker.com/desktop/uninstall/) first.

**2. Obtain a Gurobi WLS License**

Get a free [WLS Academic license](https://portal.gurobi.com/iam/licenses/request). Other license types (named-user, compute server) do not work inside Docker.

**3. Clone the Repository**

```bash
git clone --recursive https://github.com/mit-acl/sando.git
cd sando/docker
cp /path/to/your/gurobi.lic ./gurobi.lic   # required — change the path to your WLS license file
```

**4. Build the Docker Image**

```bash
make build                 # defaults to BUILD_JOBS=2 (safe for ~8 GB RAM)
make build BUILD_JOBS=4    # faster if you have 16+ GB RAM
make build BUILD_JOBS=1    # if you hit "killed cc1plus" or OOM errors
```

> **Note on memory:** Template-heavy files like `gazebo_ros_camera.cpp` can consume 3-4 GB RAM per compiler process. If the build fails with `cannot allocate memory` or `killed cc1plus`, either lower `BUILD_JOBS` or increase Docker's memory limit.

**5. Run Simulations**

```bash
# Interactive simulation (click goals in RViz with "2D Goal Pose" or hit "g")
make run-interactive

# Auto-goal demo
make run-demo SCENARIO=static_easy

# Interactive shell (for debugging)
make shell
```

> **GPU errors?** If you get NVIDIA/GPU-related errors (e.g., missing `nvidia-container-toolkit`), you can disable GPU with `GPU=false`:
> ```bash
> make run-interactive GPU=false
> ```
> GPU is only used for Gazebo rendering — RViz-only modes work fine without it.

See the [What You Can Do](#what-you-can-do) section above for the full list of modes.

<details>
<summary><b>Docker Make Targets Reference</b></summary>

| Target | Description |
|--------|-------------|
| `make build` | Build the Docker image |
| `make build-no-cache` | Build without cache (forces fresh build) |
| `make run-interactive` | Interactive mode — click goals in RViz |
| `make run-demo SCENARIO=...` | Auto-goal demo (see scenarios below) |
| `make run-mac-interactive` | Mac interactive mode (Xpra, browser at localhost:8080) |
| `make shell` | Open interactive shell for debugging |

**Scenarios:** `static_easy`, `static_medium`, `static_hard`, `dynamic_easy`, `dynamic_medium`, `dynamic_hard`, `unknown_dynamic_easy`, `unknown_dynamic_medium`, `unknown_dynamic_hard`

**Convenience aliases:** `make run-static-easy`, `make run-dynamic-hard`, `make run-unknown-medium`, etc.

</details>

<details>
<summary><b>Useful Docker Commands</b></summary>

- **Remove all caches:**
  ```bash
  docker builder prune
  ```

- **Remove all containers:**
  ```bash
  docker rm $(docker ps -a -q)
  ```

- **Remove all images:**
  ```bash
  docker rmi $(docker images -q)
  ```

</details>

---

### Docker Installation (Mac)

SANDO runs on macOS via Docker with [Xpra](https://xpra.org/) for browser-based visualization. Xpra is installed inside the Docker image automatically — you do **not** need to install Xpra, X11, or XQuartz on your Mac.

#### Prerequisites

**1. Install Docker Desktop**

Download and install [Docker Desktop for Mac](https://docs.docker.com/desktop/install/mac-install/).

**2. Obtain a Gurobi WLS License**

Get a free [WLS Academic license](https://portal.gurobi.com/iam/licenses/request). Other license types (named-user, compute server) do not work inside Docker.

**3. Configure Docker Desktop**

Open Docker Desktop and go to **Settings** (gear icon):

- **General** > Enable **"Use Rosetta for x86_64/amd64 emulation on Apple Silicon"** (Apple Silicon Macs only)
- **Resources** > Set **Memory** to at least **8 GB** (16 GB recommended)

#### Building

```bash
git clone --recursive https://github.com/mit-acl/sando.git
cd sando/docker
cp /path/to/your/gurobi.lic ./gurobi.lic   # required — change the path to your WLS license file
make build BUILD_JOBS=2
```

> The first build takes 30-60 min on Apple Silicon (vs ~15 min on Linux) due to amd64 emulation. Subsequent builds use Docker layer caching and are much faster. Use `make build-no-cache` to force a fresh build.

#### Running Simulations

```bash
cd sando/docker
make run-mac-interactive
```

Then open **http://localhost:8080** in your browser. RViz will appear; use "2D Goal Pose" (or hit `g`) to send goals.

<details>
<summary><b>Troubleshooting</b></summary>

- **Build fails with out-of-memory error**: Increase Docker Desktop memory allocation (Settings > Resources > Memory). 8 GB minimum, 16 GB recommended.
- **Build is very slow**: Make sure Rosetta emulation is enabled in Docker Desktop settings (General > Virtual Machine Options).
- **Browser shows nothing at localhost:8080**: Wait 10-20 seconds after launching — Xpra takes a moment to start.
- **Port 8080 already in use**: Stop the other service, or modify the `-p 8080:8080` in the Makefile to use a different port (e.g., `-p 9090:8080`).
- **Only `run-mac-interactive` is supported.** Gazebo-based demos are Linux-only because Gazebo under amd64 emulation is very slow.
- Software rendering is used (no GPU); this is fine for RViz but would be too slow for Gazebo.

</details>

---

### Native Installation (Linux)

**1. Clone the Repository**

```bash
mkdir -p ~/code/sando_ws/src && cd ~/code/sando_ws/src
git clone --recursive https://github.com/mit-acl/sando.git
cd sando
```

**2. Run the Setup Script**

```bash
./setup.sh
```

This automated script will:
- Install ROS 2 Jazzy (if not already installed; requires Ubuntu 24.04)
- Install all system dependencies and Gurobi
- Build Livox-SDK2 and livox_ros_driver2
- Build SANDO and all ROS dependencies
- Configure your `~/.bashrc` for future use

**Notes:**
- You'll be prompted for sudo password once at the start
- Safe to re-run if something fails (skips already-installed components)
- Use `./setup.sh -j 4` to increase build parallelism (default: all CPUs)
- The script appends ROS 2 sourcing, workspace sourcing, Gurobi environment variables, and library paths to `~/.bashrc`
- After completion, run `source ~/.bashrc` to use SANDO immediately

**3. Obtain a Gurobi License**

Gurobi is installed by the setup script but requires a license to run. Get a free [academic license](https://www.gurobi.com/academia/academic-program-and-licenses/), then activate it:

```bash
source ~/.bashrc
grbgetkey YOUR_LICENSE_KEY   # saves license to ~/gurobi.lic
```

> **Note:** The license is only needed to **run** SANDO, not to build it.

> **Solver backends:** SANDO builds every trajectory solver backend it finds: HiGHS + SHOT (`SolverHighsShot`), which requires [HiGHS](https://github.com/ERGO-Code/HiGHS) and [SHOT](https://github.com/coin-or/SHOT) (built with HiGHS support), and Gurobi (`SolverGurobi`), found through `GUROBI_HOME` or in `/opt/gurobi*/linux64`. At least one is required; `-DSANDO_WITH_HIGHS_SHOT=OFF` or `-DSANDO_WITH_GUROBI=OFF` leaves one out. The backend is chosen when launching, with the `solver` parameter in `config/sando.yaml` or the launch argument, e.g. `ros2 launch sando onboard_sando.launch.py solver:=gurobi` or `python3 scripts/run_sim.py ... --solver gurobi`: `highs_shot`, `gurobi`, or `auto` (the default: Gurobi if built, else HiGHS + SHOT). Gurobi needs a license at runtime.

**4. Run Simulations**

```bash
cd ~/code/sando_ws
source install/setup.bash

# Single-agent interactive simulation (click goals in RViz2 with "2D Goal Pose")
python3 src/sando/scripts/run_sim.py -m interactive -s install/setup.bash

# Demo modes
python3 src/sando/scripts/run_sim.py -m static -d easy -s install/setup.bash
python3 src/sando/scripts/run_sim.py -m dynamic -d hard -s install/setup.bash
python3 src/sando/scripts/run_sim.py -m unknown_dynamic -d medium -s install/setup.bash
```

## Configuration

All planner parameters are in `config/sando.yaml`, organized into three tiers:

| Tier | Description | Examples |
|------|-------------|---------|
| **`[CONFIGURE]`** | Must set for your vehicle/environment | `v_max`, `a_max`, `drone_bbox`, `z_min`/`z_max`, `num_P`/`num_N` |
| **`[TUNE]`** | Adjust for performance trade-offs | `inflation_hgp`, `sfc_size`, `goal_seen_radius`, `heat_alpha0/1` |
| **`[INTERNAL]`** | Safe defaults, change only if needed | Algorithm internals, debug flags |

Hardware-specific config: `config/sando_hw_quadrotor.yaml` (with inline comments explaining differences from simulation defaults).

<details>
<summary><b>Key parameters to tune</b></summary>

| Parameter | Default | Effect |
|-----------|---------|--------|
| `v_max` / `a_max` / `j_max` | 5.0 / 20.0 / 100.0 | Vehicle dynamic limits |
| `num_P` / `num_N` | 3 / 5 | More polytopes/segments = smoother but slower |
| `sfc_size` | [3.0, 3.0, 3.0] | Local planning window size (smaller = faster) |
| `inflation_hgp` | 0.45 | Static obstacle buffer for global planning [m] |
| `dynamic_factor_initial_mean` | 1.5 | Starting time-allocation factor (higher = more conservative) |
| `goal_seen_radius` | 2.0 | Distance to stop replanning (too small = very hard to plan) |
| `heat_alpha0` / `heat_alpha1` | 0.2 / 1.0 | Dynamic obstacle avoidance weights |

</details>

### Ackermann Rover (experimental)

`vehicle:=ackermann` (or `run_sim.py --vehicle ackermann`) plans for a car-like rover: trajectories
stay in the plane at `ground_plane_z`, move forward only, keep each segment's velocity within
`ackermann_heading_cone_deg` of a heading taken from the global path, and are rejected when they
turn tighter than the steering allows (`tan(ackermann_max_steering_deg) / ackermann_wheelbase`).
Obstacles inside the planning band `[z_min, z_max]` become full-height columns; ground below and
overhangs above it are ignored. `ackermann_controller` tracks the trajectory and publishes `cmd_vel`
(speed and the yaw rate the steering produces) and `steering_angle`; in simulation `fake_sim`
drives a kinematic bicycle model with it. Parameters: `config/sando_ackermann.yaml`.

From `~/sando_ws/src/sando`:

```bash
# fake_sim: kinematic bicycle model among moving and static obstacles (no Gazebo)
python3 scripts/run_sim.py --mode dynamic --difficulty easy --vehicle ackermann -s ~/sando_ws/install/setup.bash

# Gazebo: physical rover in a forest (--difficulty easy | medium | hard)
python3 scripts/run_sim.py --mode static --difficulty hard --vehicle ackermann -s ~/sando_ws/install/setup.bash
```

Useful extra flags:

| Flag | Effect |
| --- | --- |
| `--gazebo-gui` | Show the Gazebo window (off by default) |
| `--no-rviz` | Do not start RViz |
| `--web` | Start the web interface at <http://localhost:8080> (`--web-port` to change) |
| `--solver gurobi` / `--solver highs_shot` | Trajectory solver (default `auto`: Gurobi if built) |
| `--ros-domain-id N` | ROS domain (default 20); use another one when a second SANDO simulation runs on the same machine or network, otherwise they exchange state and goals |

The goal (x = 105) is sent automatically; send others with RViz's 2D Goal Pose or the web
interface's goal form. `./build.sh -p "sando global_mapper_ros"` builds and installs the rover
configuration and the mapper changes it uses (rebuild after editing them). With
`--solver highs_shot`, install the SHOT fork with its rootsearch fix (`sudo make install` in its
build directory), or the parallel solves run one at a time.

In Gazebo (`--mode static`/`gazebo`) the rover is a physical model (`urdf/rover.urdf.xacro`):
rear-wheel drive and front steering through Gazebo's AckermannSteering system, driven by the
controller's `cmd_vel`, with a level Mid-360 lidar. Its state and the `map -> NX01/base_link`
transform come from Gazebo's ground-truth odometry (`convert_odom_to_state`). It runs in the
`rover_*_forest` worlds, where the ground and the trees have contact (in the drone worlds they are
ghosts), and the mapper uses `rover_global_mapper.yaml`: a map around the ground, clearing along
lidar beams without a return (open sky) and around the rover's blind zone.

The global path comes from a Hybrid A* search (`ackermann_global_planner: "hybrid_astar"`) over
position and heading with bicycle-model arcs, so it respects the turning radius and checks the
rectangular `ackermann_footprint` along the way. With `ackermann_allow_reverse` it can reverse:
each local plan covers one direction only and ends at rest where the direction changes; a moving
rover first stops (on its current plan) before a direction change. Tight turns are split over
several replans (each local plan turns at most half of what the heading-cone chain allows).
`ackermann_global_planner: "hgp"` uses SANDO's grid planner instead (no turning radius).

When the rover is stopped or slow and a tracked obstacle is predicted to come within
`ackermann_evasion_margin` of its footprint in the next `ackermann_evasion_horizon` seconds, it
drives a short escape move (a 1.5 m or 3 m arc, forward or reverse, footprint-checked against the
map) chosen for the largest predicted clearance, then resumes planning (`ackermann_evasion_enabled`).

**Back-out.** A `std_msgs/Float64` on `backout_request` (metres; 0 cancels) reverses the rover
straight or along an arc (the full distance, else half), at most `ackermann_backout_speed`, keeping
`ackermann_backout_clearance` from mapped obstacles; parts of the footprint already touching an
obstacle may stay so (the rover backs away from what it is stuck against). The answer is on
`backout_status` as `<state> #<request number>`. With no obstacle map (`sim_env` `rviz_only`) it is
refused unless `ackermann_backout_without_map`. AutoRally's `mission_manager` uses it when stalled.

**On a real car** (the AutoRally state estimator's `/pose`, with AutoRally's
`ar_onboard_launch.py lio:=true` running the Livox driver and FAST-LIO2):

```bash
ros2 launch sando onboard_sando.launch.py vehicle:=ackermann state_odom_topic:=/pose waypoints:=true \
    lidar_topic:=/cloud_registered_body terrain_map:=true lidar_odom_topic:=/Odometry \
    base_link_height:=0.15 ackermann_wheelbase:=0.57785
```

Without `lidar_topic` SANDO plans in an empty map (`sim_env` `rviz_only`) and `map` → `odom` is the
identity. With it, a mapper builds SANDO's map from the cloud (`sim_env` `hardware`), and
`convert_odom_to_state` publishes `map` → `odom` as a vertical shift that keeps `base_link`
`base_link_height` above `map`'s z = 0 (the state is given in `map` at that height): the
estimator's height follows GPS altitude and the terrain, while SANDO's band (`z_min`..`z_max`) is
heights above the ground. The cloud must be `sensor_msgs/PointCloud2` in `lidar_frame` (default
`body`: FAST-LIO2's de-skewed scan, already without returns closer than its `blind` range).
`base_link` → `body` comes from the state estimator (`LioX`..`LioYaw`, in radians, set in
AutoRally's `ar_onboard_launch.py`); for another frame, `lidar_mount` (`x y z roll pitch yaw` in
`base_link`, which is the IMU) publishes it, e.g. `lidar_topic:=/livox/lidar lidar_frame:=livox_frame
lidar_mount:="0 0 0.3 0 0 0"` with the raw driver at `xfer_format` 0. Measure `base_link_height`
and the lidar's pose on the car.

*Traversability map* (`terrain_map:=true`, as above; AutoRally's `car_autonomy_launch.py` sets it):
`global_mapper_ros`'s `terrain_mapper_node` (`cfg/terrain_mapper.yaml`, where every threshold is
described) keeps a 2.5-D grid of the terrain in `odom` (0.2 m cells in a 40 m square around the car)
and judges each cell within 15 m. It blocks steps (`step_max` 0.12 m between neighbouring cells, or
within a cell; more beyond 6 m, where noisy returns spread more), slopes over `slope_max_deg` 20,
rough ground, and missing ground: a cell with no returns that beams crossed well below the ground
around it (a hole, ditch or drop-off), with the free cells within `hole_margin` 0.4 m of missing
ground blocked too. It lets the car drive gentle slopes and under overhangs higher than
`clearance_height`. Blocked cells go to SANDO on `occupancy_grid` as columns of points in its band,
and the hazards it saw (classes 1-4 below, without unseen ground or the margin round it) on
`obstacle_grid` for SANDO's plan check.
Unknown cells within `unknown_block_radius` 5 m of the car are blocked too, and stay so until seen;
the others go on `unknown_grid` (5-10 m away; none beyond 15 m). Each cell's height and class are on
`terrain` (`/NX01/terrain`; intensity 0 free, 1 step, 2 slope, 3 rough, 4 no ground or within
`hole_margin` of missing ground, 5 unknown, 6 unknown near the car; for a cell without returns the
height is the lowest beam that crossed it). Cell heights follow the last 2 s of returns; a person
who walks away is cleared, back to the ground seen before. The map is re-registered vertically every
scan (by the median change in height of the cells seen again), so the estimator's height drifting or
jumping with GPS altitude does not make false steps. With `lidar_odom_topic` (`/Odometry`, set by
`car_autonomy_launch.py`) the map is carried into a new ENU origin with the car's motion meanwhile.

What a lidar cannot see is assumed or blocked, and that decides where the car can go:
- At start the ground nearer than the lidar's lowest beam reaches is assumed flat (the Mid-360's
  lowest beam is 7 deg below its horizon: about 4.5 m around a level lidar 0.5 m up, 2 m with it
  tilted down 11.5 deg), so start the car on open ground with no hole or low obstacle that close.
- When the car is pitched up a slope steeper than that beam (or less steep onto a plateau), the
  ground ahead stays unknown and the car stops below the crest. Tilting the lidar down (`LioPitch`
  about 0.17-0.26 rad, in AutoRally's `ar_onboard_launch.py`) lets it see over, but then it sees no
  ground behind the car: at start it can reverse only into the 2 m assumed around it.
- The shadow behind a small down-step (up to `shadow_max` 0.6 m, the far side up to `step_max`
  below the near side's gradient) is taken as ground; a trench that narrow, seen only at grazing
  angles, looks the same.

In simulation (a ray-cast Mid-360 0.5 m up, the car following SANDO's setpoints): it climbs a 12 deg
ramp onto a plateau with the lidar tilted down 11.5 deg (with a level lidar, a 5 deg ramp only in
some runs), drives around a 1 m deep ditch (the footprint at most 0.04 m over its edge) and around a
pothole on a 5 % downhill, stops before trenches 0.4 m and 1 m wide across its way, drives over a
5 cm down-step, blocks a 0.2 m kerb, a 30 deg slope and a 6 cm stake (a wheel-sized hole stays
unknown, never free), passes under a slab 1.3 m up, clears a person who walks away within 2 s (also
one walking across 1.5 m in front, where the lidar never sees the ground), keeps flat ground clear
while the estimator's height drifts 0.15 m and jumps 0.25 m and 1.2 m, and carries the map into a
new origin after the car rolled 1 m during the restart. At about 20 000 returns per scan it takes
16-24 ms per scan. The voxel map, in the same scenes, stopped 4 m before the ramp and did not move
towards the ditch.

*Voxel map* (`terrain_map:=false`): `global_mapper_ros` (`rover_global_mapper.yaml`) keeps a 3-D
voxel grid in `map` and publishes occupied voxels above its ground cut-off: ground rising ahead of
the car (a slope, a kerb) by more than `z_min` shows as an obstacle, and holes and drop-offs look
free. On FAST-LIO2's scan (returns only: beams into the sky are dropped) it also leaves most of the
band above the lidar's height unknown in open ground, where SANDO does not plan.

When the geodetic origin on `/local_origin` changes (the AutoRally estimator restarted and picked a
new ENU origin), the voxel map is cleared and built again from the next scans (it skips scans until
TF is in the new frame; SANDO drops obstacles once the map it receives is empty); the terrain map is
carried into the new frame by the car's last pose in the old frame and first in the new one, moved
on by its motion meanwhile from `lidar_odom_topic` (without it, the map within 6 m of the car is not
carried over). SANDO itself (`origin_topic`, set on a real vehicle)
holds the vehicle when the origin changes, drops its plan and goal at the first state in the new
frame, and plans again from there when a goal arrives (`waypoint_follower` sends it, converted with
the new origin).

*Plan check* (`ackermann_plan_check`, `config/sando_ackermann.yaml`): SANDO checks a trajectory
against the map only when it makes it, and near the goal it stops replanning, so an obstacle that
appeared on the plan later (a person stepping out, a wall seen late) used to be driven into: a box
appearing 2.1 m ahead at 2 m/s in simulation, a wall appearing 3 m ahead. Now a 20 Hz check, beside
the replanning, tests the plan being driven against every new map with the car's footprint (a point
must be 0.1 m inside the body; points it already touches at the start are ignored, so it can move
away). An obstacle within the braking distance at `a_max`, plus 1 s of speed, plus the clearance
kept (3.5 m of path at 2 m/s) stops the car along its own path, its front 0.3 m before the obstacle,
braking at up to 3 m/s^2 (`ackermann_stop_decel_max`: no more than the car can brake; `fake_sim`
brakes at `a_max` at most) and slower in curves; further
away it replans, also near the goal; and a new trajectory the check would stop is not driven. With
the terrain map it checks against `obstacle_grid`, the hazards the map saw: unseen ground near the
car, which the map also blocks, is left to the planner (it creeps into it, as before, and sees it).
In simulation (the car following SANDO's setpoints exactly) the car now stops for the box and goes
round it, never closer than 0.17-0.48 m (in 8 of 9 runs; in the other it stopped in front of it and
needed a back-out); the obstacle reached SANDO's map 0.12-0.22 s after it appeared and braking
started 0.03-0.09 s later, so at 2 m/s it needs about 1.3 m to stop (0.3 s to react, then braking at
3 m/s^2), plus the 0.3 m it keeps. A car stopped
by a hazard it cannot plan round stays stopped: the mission manager's stall recovery backs it out
(a back-out the check cuts short reports `BACKOUT STOPPED`). The check reacts to the map, so it is
only as quick as the map: an obstacle the lidar sees late, or a thin one (a single 6 cm stake is
blocked, but only once the terrain map has it), is still a risk, and speed should suit the range.

Limitations: in the terrain map simulations SANDO let the footprint about 0.3 m into cells
published as blocked (hence `hole_margin`), and with earlier versions of the map, when the goal
could not be reached, it drove through blocked cells: onto a platform kerbed all round to a goal on
it, and across a trench spanning its way after looking for a way round for 20-30 s (with the final
map it did neither, in 3 runs each). The local corridors still inflate obstacles by a circle around the rover
(`drone_bbox`), so gaps the footprint fits through can still be too narrow for a trajectory; and
`obst_max_vel` matters more than for the drone: below the obstacles' real speed the corridors can
let fast obstacles graze the rover, above it a slow rover often finds no plan in dense traffic (see
the comment in `config/sando_ackermann.yaml`).

### Web Interface

A browser view of one agent: planner status, replanning performance (rate, success, timing
breakdown, live chart), parameters, and a 3D view of the planned trajectory, safe corridors,
obstacles and goal, updated live. Goals can be sent from the page (form, or Shift+click the ground).

```bash
python3 scripts/run_sim.py --mode dynamic --web          # simulation, http://localhost:8080
ros2 launch sando onboard_sando.launch.py web:=true web_port:=8080 ...   # with SANDO
ros2 run sando sando_web.py --ros-args -p namespace:=NX01 -p port:=8080  # standalone
```

It uses only the Python standard library, numpy and ROS, and serves the page itself, so it can run
on the onboard computer (open `http://<onboard-ip>:8080` from the ground station). It listens on
all interfaces and has no authentication: use `-p read_only:=true` (no parameter changes or goals)
or `-p host:=127.0.0.1` on shared networks.

Parameters in `live_parameters` (`v_max`, `a_max`, `j_max`, `horizon`, `goal_radius`,
`goal_seen_radius`, `w_max`, `w_max_yawing`, `jerk_smooth_weight`, `max_gurobi_comp_time_sec`,
`visual_level`, `debug_verbose`) can be changed while flying, from the page or with
`ros2 param set /NX01/sando_node v_max 3.0`; they are applied between replans. The others are read at
startup and SANDO rejects changes to them.

<details>
<summary><b>Benchmarking</b></summary>

### Local Trajectory Benchmarking

```bash
# 1. Generate safety corridors (once)
source install/setup.bash
tmuxp load src/sando/launch/generate_sfc.yaml

# 2. Run benchmarks
cd src/sando/benchmarking
python3 run_benchmark_suite.py                # standard benchmarks
python3 run_benchmark_suite.py --ve-comparison  # variable elimination comparison

# 3. Generate LaTeX tables
python3 generate_latex_table.py --output tables/benchmark.tex
```

### Simulation Benchmarking (Dynamic & Static)

```bash
# Dynamic obstacle benchmark
python3 src/sando/scripts/run_benchmark.py \
  -s install/setup.bash --mode rviz-only \
  --cases easy medium hard --config-name dynamic --num-trials 10

# Static forest benchmark
python3 src/sando/scripts/run_benchmark.py \
  -s install/setup.bash --mode gazebo \
  --cases easy medium hard --config-name static --num-trials 10

# Analyze results
python3 src/sando/scripts/analyze_dynamic_benchmark.py \
  --data-dir src/sando/benchmark_data/dynamic --all-cases \
  --latex-dir /path/to/tables
```

Results are saved to `benchmark_data/` with per-trial CSV, JSON, and ROS bag recordings.

</details>

<details>
<summary><b>Hover avoidance testing</b></summary>

SANDO includes hover avoidance that detects nearby dynamic obstacles when the drone is hovering and autonomously evades them.

```bash
# Hover test — trefoil obstacles orbit near a hovering drone
python3 src/sando/scripts/run_sim.py --mode hover-test -s install/setup.bash

# Adversarial test — chaser drone pursues an evader drone
python3 src/sando/scripts/run_sim.py --mode adversarial-test -s install/setup.bash
```

| Parameter | Description | Default |
|-----------|-------------|---------|
| `hover_avoidance_enabled` | Enable/disable hover avoidance | `false` |
| `hover_avoidance_d_trigger` | Danger radius [m] | `4.0` |
| `hover_avoidance_h` | Evasion distance [m] | `3.0` |

Both modes support `--dry-run` to inspect the generated tmuxp YAML without launching.

</details>

<details>
<summary><b>Architecture overview</b></summary>

### Planning Pipeline

1. **Sensor Input** — Point cloud subscriptions update the voxel grid
2. **HGP Manager** (`include/hgp/`) — Heat map-based global planner: voxel map, A* with heat costs, convex decomposition into safety corridors
3. **SANDO Core** (`include/sando/sando.hpp`) — Planning orchestrator with state machine (YAWING → TRAVELING → GOAL_SEEN → GOAL_REACHED)
4. **Gurobi Solver** (`include/sando/gurobi_solver.hpp`) — Local trajectory optimization using Hermite spline parameterization with dynamic factor adaptation
5. **SANDO Node** (`src/sando/sando_node.cpp`) — ROS 2 node wrapper

### Key Innovations

- **Spatiotemporal safe flight corridors** — convex decomposition that accounts for obstacle motion over time
- **Variable elimination** — reduces QP solve time by analytically eliminating dependent variables
- **Dynamic factor adaptation** — automatically adjusts time-scaling for reliable convergence
- **Dynamic heat maps** — soft-cost global planning that steers away from predicted obstacle trajectories

</details>

## License

BSD 3-Clause License. See [LICENSE](LICENSE) for details.
