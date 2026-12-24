# Autoware CARLA Bridge

Native ROS 2 bridge between [CARLA](https://carla.org/) and [Autoware](https://autowarefoundation.github.io/autoware-documentation/). Written in Rust using [rclrs](https://github.com/ros2-rust/ros2_rust).

acb is CARLA's vehicle interface for Autoware: `acb_bridge` attaches to the CARLA vehicle
whose `role_name` is `hero`, spawns its sensors, publishes them and the vehicle status to
Autoware, and applies Autoware's control. With the two vehicle repositories it builds against
(below) it is a complete Autoware-on-CARLA system: start CARLA, launch, and the car drives
itself to a goal. [scensim](https://github.com/NEWSLabNTU/scensim)
runs the same bridge as the ego of scenario_simulator_v2 scenarios.

## Key Features

- **Single-process, native ROS 2** -- one Rust process, no multi-process coordination
- **One source of the car** -- sensors, physics and Autoware's vehicle packages are all
  generated from one vehicle spec (`sim_vehicle_spec`); acb checks that they agree
- **The spec's physics on CARLA** -- `acb_bridge` puts the spec's mass, motor, tires and
  brakes on the hero and adds the brake and motor lags CARLA's model lacks
- **Automatic localization** -- GNSS initializes Autoware's NDT localization; no manual pose estimate
- **Synchronous simulation** -- 20 Hz; whoever owns the scene ticks CARLA, the bridge follows
- **One clock** -- stamps and `/clock` are CARLA's simulation time plus a fixed 1000 s
- **Companion tools** -- vehicle monitor GUI, Lanelet2/point cloud map generators, `vehicle-check`

## The car

The car is a vehicle spec, `tesla_model3`, and lives in two repositories that acb carries as
submodules under `deps/`:

| | holds |
|---|---|
| `deps/sim_vehicle_spec` | the spec (`vehicles/tesla_model3.yaml`) and what it generates for CARLA: `generated/tesla_model3/carla_sensors.yaml` (the sensors acb spawns) and `carla_physics.yaml` (the physics acb applies) |
| `deps/autoware_sim_vehicle` | Autoware's packages for the car (`tesla_model3_description`, `_launch`, `_sensor_kit_description`, `_sensor_kit_launch`, `individual_params`), with the measured pedal maps; the Autoware profile for a simulated car (`autoware_sim_profile`); `autoware_sim_pilot` (`auto_drive`, `capture_poses`); `autoware_sim_check` (`vehicle_check`) |

Every launch selects the car with `vehicle_model:=tesla_model3` (the default).

- **Sensors**: the sensor list and blueprint attributes come from `carla_sensors.yaml`
  (parameter `vehicle_config`); their mounts come from Autoware's `/robot_description` (TF).
  A `map_origin` key in that file is refused: the origin is the map's
  (`<map dir>/carla/map_origin.yaml`).
- **Physics** (`carla_physics`, `carla_physics_mode`): `apply` (acb's own launches) puts the
  file on the hero when acb attaches, so a hero spawned by any client becomes the spec's car;
  `verify` (under scensim, whose CARLA world server applies it after the spawn) only reads it
  back. In both modes acb refuses a hero of another blueprint than the file's, and a physics
  read-back that differs from the file. `carla_physics:=none` keeps the blueprint's own
  physics (the default of `acb_bridge.launch.xml` alone). The check goes on while the hero
  drives: CARLA 0.9.16 puts a blueprint's own tire friction (3.5 for the Model 3) back on
  live cars of that blueprint whenever another one spawns, so after each frame that shows a
  new actor acb reads the hero back for up to 20 frames. `apply` re-applies the file on each
  frame it is off (back on the next frame, measured); `verify` waits for the world server,
  which re-applies it. Back on: an INFO line. Still off after 20 frames: acb **ends the
  run**, logging `Physics drift: <field>: file <expected>, actor <read>` and exiting with
  status **4** (3 is the episode change); its launch ends the Autoware stack with it. The
  exits are counted per CARLA server in `$TMPDIR/acb-physics-drift-<host>-<port>` (episode,
  hero, count): after 2 on the same hero in the same episode, a respawned acb refuses that
  hero (`Refusing the hero ...`, every 30 s) instead of attaching, so a supervisor that
  respawns the stack unconditionally (scensim's `just run`) does not loop. The next hero or
  episode is attached again. A tire friction above the file's is not taken for a road's
  factor (a road only lowers it).
  Built for CARLA 1.0 (`--no-default-features --features carla-10`), acb takes
  `carla_physics_1.0.yaml`, the spec's car on CARLA 1.0's Chaos vehicle, and refuses
  0.9.16's file; there a spawn resets no other car, and an apply, which stops a moving car,
  sets its motion back. Its car is `vehicle_model:=tesla_model3_carla_1_0` (CARLA 1.0's
  body, with `sensor_model:=tesla_model3_sensor_kit`); `just vehicle-check
  vehicle_model:=tesla_model3_carla_1_0` picks the 1.0 file from it.
- **Pedal maps**: `accel_map.csv` and `brake_map.csv` in `<vehicle_model>_description/config/`,
  measured on the spec's physics for that body.
- **spec_hash**: every generated file names the spec it came from. At start acb compares
  the hash in its sensor file with the Autoware package's (`autoware_spec_hash_file`,
  `<car>_description/config/spec_hash.yaml`) and warns when they differ: one of the two
  installs is stale.

## Quick Start

### Prerequisites

- Ubuntu 22.04 + ROS 2 Humble
- Autoware 1.5.0 (the NEWSLabNTU Debian packages, `/opt/autoware/1.5.0`; `just setup` installs them)
- [CARLA 0.9.16](https://carla.org/) installed and running
- CARLA Python API on `PYTHONPATH`
- [Map data](#map-data) downloaded

### Install

Download the latest release tarball from [GitHub Releases](https://github.com/NEWSLabNTU/autoware_carla_bridge/releases) and extract:

```bash
tar -xzf autoware-carla-bridge-0.12.0-x86_64.tar.gz
```

The tarball (`just package`) holds acb's packages and the car's from `deps/`.

### Autoware data directory (once per machine)

Autoware's TensorRT nodes write their built engines next to the model files, so
`data_path` (default `~/autoware_data`) must be a writable directory. Mirror the packaged
models into it once:

```bash
ros2 run autoware_sim_profile setup_autoware_data            # /opt/autoware/1.5.0/data -> ~/autoware_data
ros2 run autoware_sim_profile setup_autoware_data SRC DST    # other locations
```

The profile refuses to start, naming this command, when `data_path` is missing or
read-only -- otherwise those nodes would silently never load.

### Run

Start CARLA, load the town (see [Time and episodes](#time-and-episodes) for why first), then
in another terminal:

```bash
source /opt/autoware/1.5.0/setup.bash
source autoware-carla-bridge-0.12.0/setup.bash

ros2 launch acb_demo_launch single_vehicle_autoware.launch.xml \
    map_path:=/path/to/maps/Town01
```

This launches Autoware, the bridge, and a scenario script that spawns the hero in Town01 and
ticks CARLA. The vehicle appears in RViz and is ready for manual or autonomous control.

### Running Components Separately

```bash
# Terminal 1: Autoware + bridge
ros2 launch acb_launch carla_simulator.launch.xml \
    map_path:=/path/to/maps/Town01

# Terminal 2: scenario script (or any CARLA client that spawns a vehicle with role_name=hero)
ros2 launch acb_scenario single_vehicle_scenario.launch.xml

# Terminal 3 (optional): autonomous driving pilot
ros2 run autoware_sim_pilot auto_drive --ros-args \
    -p poses_file:=$(ros2 pkg prefix autoware_sim_pilot)/share/autoware_sim_pilot/config/poses/Town01.yaml
```

With the pilot, the vehicle localizes from GNSS, follows a preset route, and drives to the goal.

`carla_simulator.launch.xml` is the Autoware profile
(`autoware_sim_profile/launch/autoware.launch.xml`) plus `acb_bridge`. Every argument it
does not declare itself reaches the profile: `max_velocity`, `lidar_detection_model`,
`rviz`, `gpu`, `extra_launch`, and the simulation switches `sim_localization`,
`sim_perception`, `sim_system`, `sim_control`, `sim_planning`, `sim_clock_guard`. The
switches were called `carla_*` before; the profile's `check_launch_args` names the new
name for each old one, but ROS launch itself silently ignores an argument nobody declares,
so `carla_control:=false` given straight to `ros2 launch` has no effect.

### Map Data

Pre-converted Autoware maps (lanelet2 + PCD) for CARLA towns are available from [TUMFTM/carla-autoware-bridge](https://github.com/TUMFTM/carla-autoware-bridge) (`just setup` downloads them to `data/carla-autoware-bridge/`). Each town directory contains:

```
Town01/
  lanelet2_map.osm
  pointcloud_map.pcd
  map_config.yaml
  map_projector_info.yaml
```

Available towns: Town01, Town02, Town03, Town05, Town10HD. A town directory may also hold
`carla/traffic_lights.yaml` (CARLA's signal table, for V2X traffic lights) and
`carla/map_origin.yaml` (where CARLA's origin sits in the map frame; absent means zero, as
for every TUM town).

The pack's lanelets are linked to the wrong traffic lights: on Town01, 28 of 36 approaches had
no link to their light in their own direction, and Autoware drove through CARLA's red (issue
030). scensim's `scripts/repair_lanelet_signal_links.py <Town> --port <CARLA
port>` relinks them from CARLA's own stop waypoints (CARLA holding the town, something
ticking it); its user guide lists the other repairs the pack needs.

## Architecture

```mermaid
sequenceDiagram
    participant S as Scenario Script
    participant C as CARLA
    participant B as Bridge
    participant A as Autoware

    S->>C: Spawn hero vehicle (town already loaded)
    S->>C: Enable sync mode (20 Hz)

    B->>A: Wait for /robot_description
    A-->>B: URDF (sensor frames)
    B->>C: Find hero, apply the spec's physics, attach sensors

    loop Every tick (50 ms)
        S->>C: world.tick()
        C-->>B: Sensor data (LiDAR, camera, IMU, GNSS)
        B->>A: /sensing/*, /clock, /vehicle/status/*
        A-->>B: /control/command/*
        B->>C: Apply throttle, brake, steer (through the pedal maps and lags)
    end
```

- **Scenario script** owns the CARLA scene: spawns the hero, runs the tick loop, destroys the hero on exit
- **Bridge** attaches to the hero (it never spawns or destroys it) and owns its sensors
- **One bridge per Autoware instance**; multi-vehicle via separate `ROS_DOMAIN_ID`

## Time and episodes

Every stamp and `/clock` value is `nanos(elapsed_seconds) + BASE_NS`: CARLA's simulation
time of the frame, plus `BASE_NS` = 1000 s, which keeps ROS time away from 0 ("no clock
yet"). There is no epoch and no wall-clock component; scensim's processes compute the same value
from the same frame.

CARLA's time starts again at every *episode* (a world load, a restarted CARLA), and Autoware
cannot follow time backwards. So acb attaches to the episode it first sees, and on a frame
or a hero of another episode it logs the change (both episode ids) and exits with status
3, before publishing anything of the new episode. Its launch node is `on_exit="shutdown"`
and never respawned, so the whole Autoware stack ends with it; whoever started the stack
starts it again (scensim runs it under a supervisor). The profile's `clock_guard` ends the stack
too if `/clock` ever goes back.

Consequence: load the town before starting the stack. `just sim` does this
(`scripts/carla_load_town.py`), so the demo scenario finds its town loaded. A `load_world`
from anywhere while the stack runs ends it.

## Sensors

| Sensor | CARLA Blueprint         | ROS 2 Topic                     | Format                                    |
|--------|-------------------------|---------------------------------|-------------------------------------------|
| LiDAR  | `sensor.lidar.ray_cast_semantic` (the spec's; or `ray_cast`) | `/sensing/lidar/top/pointcloud_before_sync` | PointCloud2 (PointXYZIRC, NDT-compatible) |
| Camera | `sensor.camera.rgb`     | `/sensing/camera/*/image_raw`   | Image + CameraInfo                        |
| IMU    | `sensor.other.imu`      | `/sensing/imu/*/imu_raw`        | Imu                                       |
| GNSS   | `sensor.other.gnss`     | `/sensing/gnss/*/nav_sat_fix`   | NavSatFix                                 |
| Radar  | `sensor.other.radar`    | `/sensing/radar/*/scan`         | radar_msgs/RadarScan                      |

The lidar's points carry their beam as `channel` (0 the top beam: CARLA spaces the beams
evenly over the vertical field of view, so it is the point's elevation) and an intensity.
With the semantic lidar the intensity is the spec's reflectance of what the ray hit (its
semantic tag; `intensity.reflectance` in `carla_sensors.yaml`) times the cosine of the
incidence, 0-255: road ~2, a car 12 m ahead ~75 at the median. The ray-cast lidar's own
intensity (kept for a `ray_cast` lidar) is only the atmosphere's attenuation by range, 255
everywhere with none, which TransFusion cannot see in. A semantic lidar without
`intensity`, or `intensity` on another sensor, is refused at start.

A radar scan goes out every sensor frame, with no returns when nothing is in view. Azimuth is
positive to the left and a closing target's `doppler_velocity` is negative; `amplitude` is 0,
CARLA gives none. The velocity is the hit actor's physics body's, so an actor posed each frame
with physics off (scensim's `npc_motion: kinematic`) always reads 0. No shipped car has a radar.

The traffic light camera (`camera6`) is not spawned while traffic lights are fusion-only
(`traffic_light_fusion_only:=true`, the default); signals then come from CARLA's lights over
V2X (`/perception/traffic_light_recognition/external/traffic_signals`).

### Sensor faults

A scenario can make a sensor fail for a while (scensim's `scensim.fault`, scensim
`docs/design/sensor-faults.md`). scensim's vehicle agent calls `/scensim/vehicle/fault`
(`sim_vehicle_interfaces/srv/Fault`, from `autoware_sim_vehicle`) with a fault id, the kind
(`sensor_dropout` here; the actuator kinds below), a sensor and a duration in sim seconds. The sensor is named
by the spec's id (`id` in `carla_sensors.yaml`: `top`, `camera6`, `imu`, `gnss` on the
Model 3), or `velocity` or `steering` for the two status reports.

Asked for while the latest world frame is at sim time t, the fault drops the sensor's
messages stamped in (t, t + duration]: in lockstep the world does not step while the call is
answered, so the same frames on every repeat (30 of the lidar's for 1.5 s at 20 Hz). The
answer gives t and t + duration. One second after the end, the fault goes out on
`/scensim/vehicle/fault_done` as one JSON object, `{"id", "sensor", "affected"}`, the count
of messages it dropped. A fault is refused, with the reason in the answer, for another kind,
a duration that is not positive and finite, a sensor the car does not have (the reason lists
them), a sensor already faulted, the ECU's sensors (`ecu.*`: CARLA's physics drives the car,
not `sim_vehicle_ecu`), and before the first frame.

### Actuator faults on CARLA

The same service takes actuator faults (scensim #196, scensim
`docs/design/actuator-faults.md`, scope A). The `sensor` field names the target, and `value`
carries the kind's parameter; NaN means the default. CARLA has one throttle, one brake and one
steer, and acb's Keeper holds the physics control to the spec. So each fault acts on the
control acb is about to send, in `apply_control_command`, just before `send_control`. That
covers the free path and the lockstep path. Each one is an approximation of the fault the
ECU models on Isaac, and its record names it:

| Kind | Target | Value | On CARLA (`approximation`) |
|---|---|---|---|
| `drive_loss` | `drive` | `remaining` in [0, 1), default 0 | throttle x remaining. CARLA's engine follows the throttle through its torque curve and gears, and CARLA has no regen |
| `drive_stuck` | `drive` | none | throttle held at its value on the window's first frame; braking still works |
| `brake_loss` | `brake` | `remaining` in [0, 1), default 0 | brake x remaining |
| `steer_stuck` | `steering` | none | steer held at its value on the window's first frame |
| `steer_assist_loss` | `steering` | `rate` in (0, 1), default 0.2 | acb's steering dynamics (`SteerDynamics`) at rate x their rate limit. When that limit is off (`steer_rate_limit_deg_s:=0`, the default), CARLA's own ~150 deg/s wheel slew stands in for it, or the fault would do nothing |

`brake.front`, `brake.rear` and `brake.<fl|fr|rl|rr>` are refused by name as not available on
CARLA: a circuit or a wheel would need the physics control. An unknown kind or target is
refused with the valid ones listed, and so is a value out of range. A kind that takes no value
(`sensor_dropout`, `drive_stuck`, `steer_stuck`) ignores whatever `value` holds, so an agent
that sends none (ROS's 0.0) is never refused for it. A second fault on a target already
faulted is refused. Sensor faults and actuator faults are kept apart, so the `steering` report
and the `steering` actuator can each be faulted.

The window is the sensor faults' window, read in frames, with half a step of tolerance at its
end (scensim #363). A control applied at a frame stamped in (t, t + duration + step/2] is
faulted, where step is the world's step: the shortest interval seen between two frames. CARLA's
frame stamps gain about 1 ns a frame, so the window's last frame lands a few ns past
t + duration; the tolerance keeps it, and a window covers round(duration / step) frames, while
the frame a full step past the end stays out. The onset is exact. A hold takes the value of the window's first control and
lets go on the first frame outside the window. `affected` counts the window's frames by sim
time (30 for 1.5 s at 20 Hz), frames the main loop skipped while it fell behind included
(scensim #370). In lockstep one control is applied per frame, so the window is exact. On the
free path, controls arrive at Autoware's rate, not on frames, and CARLA keeps the last
control applied. So when a pedal fault's window starts or ends on a frame no command has come
for by the end of the spin, the main loop sends the last control again through the gate
(scensim #370): the world pauses while a fault is asked and then catches up faster than real
time, and Autoware's command for the window's first frame used to arrive only after acb had
taken the next one, which left the unfaulted control in force a tick longer. CARLA runs a
control in the tick after it is sent, so what CARLA ran is faulted over the window moved one
step later. With no fault in force, the control is the same
bit for bit. The record on `fault_done` adds `"kind"`, `"value"` (the value it ran with,
`null` for a kind without one) and `"approximation"` to `{"id", "sensor", "affected"}`.
A sensor fault's record is unchanged.

Two controls do not pass through the faults. The command watchdog's stop, when Autoware has
gone silent (docs/issues/024), brakes as specified. The scripted driver in MANUAL
(`allow_manual:=true`) drives as specified.

## Vehicle Interface

| Direction | Topic                                     | Type                        |
|-----------|-------------------------------------------|-----------------------------|
| Status    | `/vehicle/status/velocity_status`         | VelocityReport (~20 Hz)     |
| Status    | `/vehicle/status/steering_status`         | SteeringReport (~20 Hz)     |
| Status    | `/vehicle/status/control_mode`            | ControlModeReport           |
| Status    | `/vehicle/status/gear_status`             | GearReport                  |
| Status    | `/vehicle/status/turn_indicators_status`, `hazard_lights_status`, `actuation_status` | |
| Control   | `/control/command/control_cmd`            | Control (subscribed)        |
| Control   | `/control/command/gear_cmd`, `turn_indicators_cmd`, `hazard_lights_cmd`, `emergency_cmd` | (subscribed) |
| Control   | `/control/control_mode_request`           | service                     |
| Simulation | `/scensim/vehicle/fault`, `/scensim/vehicle/fault_done` | service, String (JSON): sensor faults (above) |

`acb_bridge` brakes the car to a stop when `control_cmd` is older than
`control_cmd_timeout_s` (1 s of simulation time), since CARLA would otherwise hold the last
throttle.

## Configuration

- **Sensors**: `$(find-pkg-share sim_vehicle_spec)/generated/<car>/carla_sensors.yaml` (`vehicle_config`)
- **Physics**: `$(find-pkg-share sim_vehicle_spec)/generated/<car>/carla_physics.yaml` (`carla_physics`)
- **Pedal maps**: `$(find-pkg-share <car>_description)/config/{accel,brake}_map.csv`
- **Bridge parameters**: the arguments of `src/acb_bridge/launch/acb_bridge.launch.xml`, each documented there
- **Autoware maps**: `data/carla-autoware-bridge/Town{01,02,03,05,10HD}/`

To change the car, change its spec in `sim_vehicle_spec` and regenerate both repositories'
outputs; do not edit generated files.

---

## Development

### Build from Source

Requires: Rust toolchain, [Just](https://github.com/casey/just), clang-13.

```bash
git clone https://github.com/NEWSLabNTU/autoware_carla_bridge.git
cd autoware_carla_bridge
git submodule update --init --recursive   # deps/sim_vehicle_spec, deps/autoware_sim_vehicle
just setup   # install deps, Autoware Debian, CARLA maps
just build
```

`just build` builds `src/` and both `deps/` repositories in one colcon run
(`--symlink-install`). `deps/` holds a `COLCON_IGNORE`, so a workspace that includes acb as
a submodule does not see a second copy of the car's packages.

### Run with Just

```bash
# All-in-one (loads the town, then Autoware + bridge + scenario)
just carla-start
just sim

# With autonomous driving, on another town
just sim auto_drive:=true map:=Town02

# Stop CARLA
just carla-stop
```

### Running Components Separately

```bash
just carla-start
just autoware    # Autoware + bridge (terminal 1)
just scenario    # scenario script (terminal 2)
just pilot       # autonomous driving pilot (terminal 3, optional)
```

`just autoware` does not load the town: with CARLA on another town, `just scenario`'s load
ends the stack (see [Time and episodes](#time-and-episodes)). Load it first with
`scripts/carla_load_town.py --town <town>`, or use `just sim`.

Project settings are `name:=value` arguments; host settings (`CARLA_PORT`, `CARLA_DIR`,
`DISPLAY`, `AUTOWARE_DATA_PATH`, `AUTOWARE_SETUP`, `SCENSIM_WEB_HOST`) come from the environment or `.env`.
The play_launch web UI (port 8080) listens on 127.0.0.1; `SCENSIM_WEB_HOST=<address>` opens it
to the network. It has no authentication: open it only on a trusted, isolated network (scensim #179).

```bash
just carla-start [map:=Town01] [quality:=epic|low] [render:=offscreen|window] [extra_args:="..."]
just autoware map:=Town02
```

`quality:=low` holds less memory but cannot change towns: CARLA 0.9.16 at Low segfaults on
`load_world` to another town and on `reload_world()` (carla-simulator/carla#4940).
Use it only when every run stays on the town CARLA booted on (`map:=`). The old
`MAP_NAME`, `CARLA_MAP`, `CARLA_QUALITY`, `CARLA_RENDER` and `CARLA_EXTRA_ARGS` variables
are refused.

### Checking the car

```bash
just vehicle-check [vehicle_model:=tesla_model3] [out:=<dir>]
```

Checks the car on CARLA without Autoware or a scenario. CARLA must be running and ticked by
nobody else. `scripts/vehicle_check_host.py` spawns the hero on a straight and ticks CARLA in
real time, `acb_bridge` applies the spec's physics (`carla_physics_mode:=apply`), and
`autoware_sim_check`'s `vehicle_check` checks the vehicle-interface contract (topics, types,
rates, frames, stamps, `/robot_description`) and the dynamics (acceleration and brake steps
against 0.35 m/s^2, a steering sweep against the bicycle model). It prints PASS or FAIL, writes
`<out>/report.json` (default `play_log/vehicle_check/<time>/`), and exits 0 only if every
check passed.

### Other Recipes

```bash
just run-carla      # CARLA in the foreground (same arguments as carla-start)
just bridge         # bridge only, blueprint physics (debugging)
just monitor        # vehicle monitor GUI
just capture-poses <file>  # capture poses from RViz
just generate-map <dir>    # Lanelet2 + PCD from a running CARLA (generate-lanelet2, generate-pcd)
just build-engines  # pre-build CenterPoint's TensorRT engines
just check          # rustfmt + clippy
just test           # cargo nextest
just package        # build release tarball
```

### Environment

The `.envrc` file (auto-loaded by [direnv](https://direnv.net/)) sources Autoware and the
local workspace. Edit `.env` for machine-specific vars (GPU, display, ports, paths).

## Documentation

- [Docs index](docs/README.md) (design, guides, issues, roadmap)
- [Map Generation Guide](docs/guides/automated-map-generation.md)
- The target shape of acb and its neighbours: scensim's `docs/roadmap/051-target-shape.md`

## License

Apache-2.0
