# Autonomous USV — ocean simulation and navigation stack

**A 4.9 m twin-hull uncrewed surface vessel that plans and drives itself across open water, on waves, around traffic.** ROS 2 Humble, Gazebo Classic 11, a GPU wave ocean, and a 3D-LiDAR navigation stack — end to end, in one workspace you can clone and run.

![The vessel and its autonomy, side by side](docs/media/sidebyside.gif)

*The same instant from both sides. **Left:** the vessel routing past a buoy in sea state 3. **Right:** what it is thinking — purple is the 8 m preferred clearance, magenta the 3.2 m hard keep-out, cyan the raw LiDAR returns, green the live A\* plan bending around the hazard, orange the EKF heading, yellow the track behind. Every blob is something the LiDAR found by itself; nothing is placed from a chart.*

▶ **[Watch the full mission, both views](docs/media/sidebyside.mp4)** — standing start, three buoy gates, three drifting hazards, a moving crewed vessel, arrival on station. One take, no cuts, no operator input after the goal was given.

Single views, if you want one or the other full-frame:
[the vessel](docs/media/demo.mp4) · [the autonomy](docs/media/nav.mp4)

| | | |
|---|---|---|
| ![Cruising in sea state 3](docs/media/cruise.png) | ![Passing a moving vessel](docs/media/traffic.png) | ![Costmap and plan](docs/media/costmap.png) |
| Underway in sea state 3 (Hs ≈ 0.7 m) | Holding the line past crewed traffic | Planning around what it detects |

---

## What it does

Give it a destination — a click in RViz, an x/y in metres, or a GPS latitude and longitude — and it gets there by itself:

- **Sees** with a 32- or 64-layer 3D LiDAR, fused into a rolling evidence map that lets moving vessels clear themselves out of the map as they pass.
- **Plans** an A\* route through an inflated costmap, with a hard 3.2 m keep-out around obstacles and a preferred 8 m clearance.
- **Drives** on a line-of-sight pursuit law with a reactive heading window that deviates only when the planned bearing is actually blocked, through PD heading and speed control onto differential thrust.
- **Knows where it is** from an EKF fusing GNSS, IMU and thruster odometry.

All of it on water that behaves like water: Gerstner wave physics, strip-theory buoyancy, Fossen damping, current, gusting wind, thruster dynamics and ventilation.

### Measured, in the run above

| | |
|---|---|
| Transit | 170 m, standing start to station-keeping |
| Time to goal | 105 s of simulation at a 2.0 m/s (≈ 4 kn) cruise |
| Arrival | inside the 3.0 m goal tolerance, logged as reached |
| Obstacles cleared | 3 buoy gates, 3 drifting hazards, 1 moving crewed vessel |
| Real-time factor | ≈ 1.0 headless on an RTX 5090, 32-layer LiDAR plus two cameras |
| Operator input | one goal message |

## Packages

| package | contents |
|---|---|
| `usv_description` | xacro URDF: pontoon hull mesh (generated), deck frame, two outboards with spinning props, 32/64-layer 3D LiDAR, RGB camera, IMU, GNSS |
| `usv_gazebo` | Gerstner-wave ocean (GLSL shader, Fresnel, sun glitter, foam, ripples), USV hydrodynamics plugin (strip-theory buoyancy on waves, Fossen damping, current, gusting wind, thruster dynamics + ventilation), buoyant moored buoys, moving patrol boat, islets, pier, SkyX sky |
| `usv_navigation` | rolling LiDAR evidence map → inflated costmap → A\* → line-of-sight + reactive heading window → PD heading / speed control → differential thrust |
| `usv_bringup` | launch file, robot_localization (EKF + navsat_transform) config, RViz layout with a GPS map (rviz_satellite) |

## Install & build

```bash
sudo apt install -y ros-humble-gazebo-ros-pkgs ros-humble-xacro ros-humble-rviz-satellite \
  ros-humble-robot-localization ros-humble-joint-state-publisher python3-colcon-common-extensions
cd ~/usv_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

If the build of `usv_navigation` fails with `error: option --uninstall not recognized`, a
setuptools of 80 or newer is on the path: it dropped the `develop` command that
`--symlink-install` uses. Build that package against the distribution's own setuptools
instead, which leaves the rest of your Python environment alone:

```bash
rm -rf build/usv_navigation install/usv_navigation
PYTHONNOUSERSITE=1 colcon build --symlink-install --packages-select usv_navigation
```

## Run

```bash
ros2 launch usv_bringup sim.launch.py                  # GPU rendering + GPU LiDAR (default)
ros2 launch usv_bringup sim.launch.py lidar_layers:=64 lidar_samples:=1800  # dense 64-layer LiDAR
ros2 launch usv_bringup sim.launch.py gpu:=false       # CPU LiDAR / default adapter (no discrete GPU)
ros2 launch usv_bringup sim.launch.py gui:=false       # no Gazebo window
```

GPU mode (`gpu:=true`) makes Mesa's D3D12 driver in WSL use the NVIDIA card instead of the
integrated GPU (`gpu_adapter:=NVIDIA` is matched against the adapter name). It also simulates
the LiDAR with `gpu_ray`. The water plugin hides the sea surface from the LiDAR cameras
(`<hidden_from_sensors>` in the ocean model), so the LiDAR, like a real one, gets no sea returns.
On an RTX 5090 this runs at real time (RTF 1.0) with a 64 × 1800 LiDAR. In CPU mode the
real-time factor is about 0.6.

### Giving goals

* RViz **2D Goal Pose** → go there (replaces the mission).
* RViz **Publish Point** → add waypoints (queued, visited in order).
* Command line:
  ```bash
  ros2 run usv_navigation send_goal 170 0                     # x y metres (map frame, x = east)
  ros2 run usv_navigation send_goal --gps 36.6602 -121.8770   # latitude longitude
  ```
* Manual driving: `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/usv/cmd_vel`

Status: `ros2 topic echo /usv/nav/status`

## Main topics

| topic | type |
|---|---|
| `/usv/lidar/points` | sensor_msgs/PointCloud2 |
| `/usv/front_camera/image_raw` | sensor_msgs/Image |
| `/usv/imu/data` | sensor_msgs/Imu |
| `/usv/gps/fix` | sensor_msgs/NavSatFix |
| `/odometry/filtered` | fused odometry (EKF) |
| `/usv/ground_truth/odom` | Gazebo ground truth |
| `/usv/thrusters/{left,right}/cmd` | std_msgs/Float64, -1..1 |
| `/usv/nav/costmap`, `/usv/nav/path`, `/usv/nav/markers` | navigation visualisation |

## Recording a demo

The footage above is reproducible from a clean checkout:

```bash
scripts/record_demo.sh            # 130 s mission -> docs/media/demo.mp4 + demo.gif
scripts/record_demo.sh 60 /tmp/x  # shorter, somewhere else
scripts/record_rviz.sh            # the autonomy view -> docs/media/nav.mp4
scripts/record_sidebyside.sh      # both at once -> docs/media/sidebyside.mp4 + .gif
```

`record_sidebyside.sh` records both views from **one** run rather than stacking two existing
clips. Separate launches share the sea but not the timing, so the boat in one panel would not
be where the plan in the other panel says it is — and a side-by-side is a claim that the two
are the same moment. Both panels are paced by the wall clock, because a screen grab can be
paced by nothing else, and both start and stop together.

`record_demo.sh` runs headless on purpose. The Gazebo client is the most expensive thing in the scene and
nothing in the recording needs it: the camera renders inside `gzserver`, so the footage is
identical and the run keeps a real-time factor near 1.

A few details worth knowing if you adapt it:

* `demo_camera:=true` adds a third-person camera on a virtual boom, rigid to the hull, so the
  view pitches and rolls with the sea. It is off by default and costs the normal simulation
  nothing. It must not be named `lidar`, or the ocean plugin would hide the sea from it exactly
  as it does for the LiDAR.
* The recorder runs on `ROS_DOMAIN_ID` 71 and its own Gazebo port, so it cannot collide with
  another simulation on the same machine, and it stops only the processes it started.
* Frames are timed from image header stamps, not the wall clock, and the finished file is
  retimed to the rate actually delivered — so a run at a real-time factor below 1 still plays
  at true speed.
* `record_rviz.sh` cannot be headless, since RViz has to be on a display to be captured. It
  grabs the RViz window by its X window id, not a rectangle of the screen, so it captures
  nothing else you have open. Under WSLg that is also the only thing that works: every X
  client gets its own Wayland surface, so grabbing the root window at those coordinates
  returns pure black.

Encoding needs no root and no system package:

```bash
python3 -m pip install --user imageio imageio-ffmpeg
```

## Tuning

* Sea state: `<wave>` block in `src/usv_gazebo/models/ocean/model.sdf` (`<scale>` multiplies all
  wave heights). Visuals and physics both read it.
* Wind / current / hull coefficients: the `usv_dynamics` plugin block in `usv.urdf.xacro`.
* World location (GPS origin): `<spherical_coordinates>` in `worlds/ocean.world`.
* Navigation: `src/usv_bringup/config/navigator.yaml`.

## Honest limits

Worth saying plainly, because anyone evaluating this will find them:

* **It is a simulation.** Nothing here has been run on hardware, and the hydrodynamics are a
  credible model rather than a validated one for any specific hull.
* **The crewed patrol boat is scenery with a draft of 0.35 m and no wake**, so it sits higher in
  the water than a 7 m vessel should. It moves on waypoints and rides the wave field; it is a
  navigation obstacle, not a hydrodynamic model.
* **Obstacle detection is LiDAR only.** The camera is published and recorded but nothing in the
  navigation stack consumes it yet.
* **The sea surface tiles visibly in the middle distance.** The ocean mesh is a uniform 2 m
  grid only within ±200 m of the camera and grows geometrically beyond that, so the wave
  displacement is undersampled out there and the foam breaks into squares. It is a rendering
  artefact; the physics reads the same wave field everywhere.
* **The evidence map is the whole world model** — there is no chart, no AIS, and no COLREGs
  reasoning. It avoids what it can see, by clearance, not by the rules of the road.
