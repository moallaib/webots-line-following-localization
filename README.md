# Webots E-puck Line Following and Localization

**A R2023b Webots project combining ground-sensor line following, wheel-encoder
odometry, GPS/compass localization references, and LiDAR visualization.**

![Existing Webots world scene](media/Map.jpg)

The robot follows a track in a bounded arena, estimates planar pose from
differential-wheel encoders, and compares that estimate with GPS and compass
measurements. It also transforms valid LDS-01 range samples into world
coordinates and draws them on the e-puck display.

> This repository documents implemented and tested code precisely. It does not
> publish Webots results or sensor specifications that have not been measured
> or taken from the configured R2023b robot/world definitions.

## Table of contents

- [Project overview](#project-overview)
- [Key features](#key-features)
- [Robot and sensor configuration](#robot-and-sensor-configuration)
- [Software requirements](#software-requirements)
- [Installation](#installation)
- [Run the simulation](#run-the-simulation)
- [Control and localization algorithms](#control-and-localization-algorithms)
- [LiDAR processing](#lidar-processing)
- [Software architecture](#software-architecture)
- [Configuration](#configuration)
- [Repository structure](#repository-structure)
- [Visuals and simulation results](#visuals-and-simulation-results)
- [Testing and validation](#testing-and-validation)
- [Known limitations](#known-limitations)
- [Future improvements](#future-improvements)
- [License and contribution](#license-and-contribution)

## Project overview

The project is built around the standard Webots e-puck v1 and the
`range finders.wbt` world. It includes an active maintained controller and
historical experimental controllers. The maintained implementation preserves
the original Webots controller name, `line_following_Localization`, and the
device names used by the supplied world.

The project does not fuse encoder odometry, GPS, and compass into a state
observer. GPS and compass are ground-truth-style references in this
configuration: GPS initializes the pose and reports the position difference;
compass initializes and reports heading error. Encoder odometry is the only
continuously propagated motion estimate.

## Key features

- Three-sensor ground reading and weighted line position.
- Bounded proportional line steering.
- Last-side line-loss recovery with configurable timeout and stop behavior.
- Differential-drive encoder odometry with straight/arc pose integration.
- GPS/compass initialization and separate reference-error reporting.
- LDS-01 range filtering and world-frame coordinate projection.
- Accumulated LiDAR points on the Webots Display node.
- Required-device and sensor-metadata startup checks.
- Zero wheel velocity when the controller loop exits.
- Pure-Python mathematical unit tests without Webots dependencies.

## Robot and sensor configuration

The active world declares an e-puck v1 through the official R2023b
`E-puck.proto`. Sensor placement and hardware values below are taken from that
PROTO or the supplied world.

| Component | Configured name/value | Role |
| --- | --- | --- |
| Left motor | `left wheel motor` | Differential-drive command |
| Right motor | `right wheel motor` | Differential-drive command |
| Left encoder | `left wheel sensor` | Encoder-angle odometry input |
| Right encoder | `right wheel sensor` | Encoder-angle odometry input |
| Wheel radius | 0.020 m | Encoder distance conversion |
| Wheel track | 0.052 m | Differential steering conversion |
| Ground sensor | `gs0` | Left line reading |
| Ground sensor | `gs1` | Center line reading |
| Ground sensor | `gs2` | Right line reading |
| GPS | `gps` | Absolute X/Y reference |
| Compass | `compass` | Heading reference |
| LiDAR | `LDS-01` | 360-degree range scan |
| Display | `display` | 300 x 299 px accumulated map |

The GPS and compass are inserted in the e-puck turret slot. The world also
contains two nodes named `LDS-01`; the active controller warns about duplicate
names because Webots' Python device registry is name-keyed.

For detailed sensor mounting and coordinate conventions, see
[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Software requirements

- Webots R2023b.
- Python 3.8 or later available to Webots.
- No third-party package is required by the maintained active controller.
- The historical alternate controllers use NumPy or Matplotlib and are not
  required for the main simulation.

The world uses remote R2023b EXTERNPROTO URLs. First-time loading may require
network access or cached Webots assets.

## Installation

Clone the repository:

```bash
git clone https://github.com/moallaib/webots-line-following-localization.git
cd webots-line-following-localization
```

No Python package installation is required for the maintained controller. To
run the unit tests, use only the Python standard library:

```bash
python -m unittest discover -s tests -v
```

## Run the simulation

Open the world directly:

```text
worlds/range finders.wbt
```

In Webots:

1. Open `worlds/range finders.wbt`.
2. Confirm the e-puck controller is `line_following_Localization`.
3. Confirm the controller directory is
   `controllers/line_following_Localization`.
4. Press the Webots Run button.

The world texture is in `worlds/line_following.png`. It is referenced locally
from the world, so it should remain beside the world file.

## Control and localization algorithms

### Line following

The ground readings are ordered as:

```text
gs0 = left, gs1 = center, gs2 = right
```

Legacy 350/500 values seed the dark/light calibration:

```text
strength = clamp((light_reading - reading) /
                 (light_reading - dark_reading), 0, 1)
```

The weighted lateral error is:

```text
e = (-1 * strength[gs0] +
      0 * strength[gs1] +
      1 * strength[gs2]) / sum(strength)
```

The bounded differential commands are:

```text
left  = clamp(base_speed - proportional_gain * max_speed * e)
right = clamp(base_speed + proportional_gain * max_speed * e)
```

The 350/500 values and proportional gain are starting parameters, not measured
calibration or tuned controller gains. No claim of course-completion success
is made without a Webots run.

If no sensor crosses the configured detection strength, the controller turns
at the configured recovery speed in the most recently observed line direction.
After `recovery_timeout_seconds`, it stops rather than continuing to turn
indefinitely.

See [docs/ALGORITHMS.md](docs/ALGORITHMS.md) for the full derivation.

### Encoder odometry

Each encoder reports a wheel angle. For radius `r`, track `b`, and encoder
angle changes `delta_phi_left/right`:

```text
delta_left  = r * delta_phi_left
delta_right = r * delta_phi_right
distance    = (delta_left + delta_right) / 2
delta_theta = (delta_right - delta_left) / b
```

The implementation uses exact straight-line integration for a near-zero turn
and circular-arc integration for normal differential motion.

GPS and compass do not correct the accumulated pose. They initialize odometry
and calculate a separate position/heading difference once per second. GPS
sensor position is converted to robot-center position using the verified
turret-slot X offset of -0.0095 m.

## LiDAR processing

The active controller:

1. Reads `lidar.getRangeImage()` rather than enabling point-cloud mode.
2. Gets horizontal resolution, FOV, minimum range, and maximum range from
   the configured LDS-01.
3. Generates fixed-scan beam angles from `+FOV/2` to `-FOV/2`.
4. Filters non-finite and out-of-range samples.
5. Projects local `(x, y)` coordinates through the compass heading.
6. Translates projections by GPS X/Y.
7. Maps valid world points into the display and accumulates them.

The map uses:

```text
X: -0.2 m to 0.8 m
Y: -0.28 m to 0.72 m
```

The display is a simple accumulated point visualization, not an occupancy grid
or SLAM implementation.

See [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) for coordinate diagrams.

## Software architecture

```mermaid
flowchart LR
    W[range finders.wbt] --> R[e-puck v1]
    R --> GS[gs0 / gs1 / gs2]
    R --> EN[Wheel encoders]
    R --> GPS[GPS]
    R --> C[Compass]
    R --> LD[LDS-01]
    GS --> LF[line_follower.py]
    LF --> MOT[Wheel motors]
    EN --> O[differential_drive_odometry.py]
    GPS --> REF[Robot pose reference]
    C --> REF
    REF -->|Initialize and report error| O
    LD --> LM[lidar_mapping.py]
    GPS --> LM
    C --> LM
    LM --> D[Display]
```

The active entry point imports these modules from the same controller
directory:

- `line_follower.py`: line-position and wheel-command logic.
- `differential_drive_odometry.py`: encoder pose integration.
- `lidar_mapping.py`: beam and world/display coordinate transforms.
- `webots_devices.py`: startup device lookup/count helpers.
- `line_following_Localization.py`: Webots entry point and sensor loop.

## Configuration

All maintained tunable line-following, robot geometry, and map values are in:

```text
config/controller.json
```

Example:

```json
{
  "line_follower": {
    "base_speed": 6.28,
    "proportional_gain": 0.5,
    "recovery_timeout_seconds": 1.0
  }
}
```

The entry point resolves the project root from its own file path, loads the
JSON, and preserves the existing `line_following_Localization` controller name.
Do not change device names in JSON unless the corresponding world and controller
device declarations are changed together.

## Repository structure

```text
controllers/
  line_following_Localization/
    line_following_Localization.py
    line_follower.py
    differential_drive_odometry.py
    lidar_mapping.py
    webots_devices.py
  experiments/
    historical alternate controllers
worlds/
  range finders.wbt
  line_following.png
config/
  controller.json
docs/
  ALGORITHMS.md
  ARCHITECTURE.md
  MANUAL_VALIDATION.md
media/
  Map.jpg
  line_following.rar
tests/
  test_robotics_algorithms.py
```

The original `line_following.rar` archive is retained for source preservation.
It is not the running project layout.

## Visuals and simulation results

The repository includes the existing Webots scene image:

![Existing Webots scene image](media/Map.jpg)

The course texture is directly inspectable:

![Line-following course texture](worlds/line_following.png)

### LiDAR visualization screenshot

**PLACEHOLDER — add an actual Webots display screenshot here.**

The placeholder should show the robot, accumulated range returns, and the red
robot-position pixel after the controller is run in Webots. Do not add a
synthetic or fabricated LiDAR result.

### Algorithm flowcharts

```mermaid
flowchart TD
    A[Read gs0 gs1 gs2] --> B[Compute normalized line strengths]
    B --> C{Line detected?}
    C -->|Yes| D[Compute weighted lateral error]
    D --> E[Apply proportional differential steering]
    C -->|No| F[Search in last line direction]
    F --> G{Timeout reached?}
    G -->|Yes| H[Stop wheels]
    G -->|No| F
    E --> I[Set wheel velocities]
    H --> I
```

```mermaid
flowchart TD
    A[Read wheel encoder angles] --> B[Delta left and right wheel travel]
    B --> C[Distance and heading change]
    C --> D{Near-zero heading change?}
    D -->|Yes| E[Straight-line pose update]
    D -->|No| F[Circular-arc pose update]
    G[Read GPS and compass] -->|Initialize only| H[Reference pose]
    E --> I[Odometry pose]
    F --> I
    I --> J[Compare with GPS and compass]
    H --> J
```

## Testing and validation

Run the unit suite:

```bash
python -m unittest discover -s tests -v
```

The suite covers:

- Line-following symmetry and motor bounds.
- Line-loss recovery, timeout, and reacquisition.
- Invalid sensor readings.
- Forward and in-place differential motion.
- Circular-arc odometry.
- GPS mount-offset correction.
- LiDAR beam ordering, projection, and filtering.
- Display map bounds.
- Missing and duplicate Webots devices.

These tests validate pure mathematical/configuration behavior. They do not
replace Webots execution. See [docs/MANUAL_VALIDATION.md](docs/MANUAL_VALIDATION.md)
for the complete manual checklist.

## Known limitations

- Legacy 350/500 ground-sensor calibration values require actual Webots
  readings and gain tuning.
- Encoder odometry has no wheel-slip, encoder-noise, or drift compensation.
- GPS and compass are used as references, not fused into odometry.
- The display is accumulated and is not cleared or converted to an occupancy
  grid.
- The world declares duplicate LDS-01 device names.
- The world and robot configuration have not been runtime-executed in this
  environment.
- Historical alternate controllers contain experiments and are not maintained
  implementations.

## Future improvements

- Measure and calibrate ground-sensor thresholds and proportional gains.
- Add optional encoder-wheel calibration parameters.
- Add a small pose-estimation covariance or bounded GPS/compass drift
  comparison only after sensor behavior is measured.
- Clear the Display or maintain a timestamped LiDAR map explicitly.
- Rename duplicate LDS-01 nodes to unique names in the world.
- Add screenshot and lap/pose data only after verified Webots runs.
- Keep Webots R2023b compatibility in a documented CI or local validation script.

## License and contribution

No license file is currently present in the repository. License terms should be
chosen explicitly before reuse or redistribution. Contributions are welcome
once the maintainers add a license and contribution policy. When adding
changes, preserve the active controller name, device interfaces, world texture
path, and unit-test separation.
