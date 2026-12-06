# Planar drive and ground-truth odometry handover

The default simulation uses upstream MuJoCo slide and hinge joints to move
the base in a plane. Native force-limited velocity actuators drive those joints. The gains and
effort limits are in `src/xlerobot_sim/config/planar_base.yaml`.
Feedback comes from the resulting physics state, including collision response.
The wheel controller and shared-memory exchange still limit commands and
suppress lateral motion on the public interface. The planar backend rotates
body commands into the fixed slide frame each physics tick.

Both drive models reuse the chassis and arm collision geometry, cart inertia,
visual meshes and sensors. The planar configuration keeps the wheel joints
and animates them from simulated body motion. Those wheel measurements are
synthetic. The contact configuration retains the floating chassis, wheel
actuation, passive rollers and cart caster dynamics.

In ground-truth mode the simulator owns `/odom` and `odom → base_footprint`.
The two odometry topics and transform share a timestamp and measured chassis
sample. Odometry is relative to the initial footprint, with linear velocity
computed at that same footprint. Its source timestamps advance with physics.
RTAB-Map and SLAM Toolbox supply `map → odom` from the simulated sensors. The
database filename includes the world, drive model and odometry source. Existing
RTAB-Map databases can be selected explicitly with `database:=` or
`XLEROBOT_DATABASE`.

## Verification

- Model, body/frame, camera and viewer tests covered both drivetrains. Planar
  motion checks included forward, reverse, strafe below the public interface,
  turning, combined motion, limits, wall contact, reverse recovery and pushing
  a movable object.
- ROS checks exercised the controller and joint interfaces, the two legacy
  contact odometry modes, RGB-D tracking loss and recovery, odometry and TF
  ownership, synchronized camera feeds and measured stops. A suspended
  controller manager caused shared-memory commands to expire. A paused
  simulator could not satisfy the stationary dwell.
- Nav2 reached two measured goals and stopped after cancellation on each
  SLAM backend. The pinned
  Ringfour Agent verified navigation cancellation, teleop watchdog stops and
  teleop disconnect using the current safety policy. The existing Explore
  image reached all four configured goals with the unmodified Agent and Hello
  profile. The run used 0.45 m of frontier clearance. The isolated run wrote
  local map PNGs and had no Studio artifact or Logbook runtime.
- RTAB-Map built and reopened a localization database. A pose update shifted
  `map → odom` by more than 0.2 m while canonical odometry stayed continuous.
  SLAM Toolbox built a map
  from the depth-derived scan and serialized and reopened its pose graph.
- The image built locally in WSL2. Native Linux graphics, the macOS/Lighter
  launch and physical drivetrain behavior require their own platform runs.

## Performance

Single matched run per drive on the same Docker Desktop WSL2 host, furnished
apartment, ground-truth odometry, RTAB-Map and Nav2, and fast EGL rendering with
a 15 Hz camera. Both runs started with a fresh map. Live statistics cover a
10-second stationary interval. Physics timing uses 3,000 unpaced steps from
each compiled model with the same forward and yaw command, including simulator
control and forward-kinematics updates. CPU is expressed as a percentage of one
core. Memory is total Linux application PSS, excluding GPU allocations.

| Measurement | Contact | Planar |
|---|---:|---:|
| Physics time per step | 0.361 ms | 0.266 ms |
| Real-time factor | 1.004× | 1.004× |
| Whole-stack CPU | 289.8% | 289.5% |
| Application PSS | 1,455 MiB | 1,453 MiB |
| MuJoCo bodies | 148 | 100 |
| MuJoCo joints | 105 | 47 |
| Odometry rate | 100.4 Hz | 100.4 Hz |
| Stationary displacement | 1.62 mm | <0.001 mm |
| Stationary heading change | 0.158° | <0.001° |

Physics step time fell by about 26% in this run. Rendering and the ROS
processes account for most whole-stack CPU and memory. See the [development
checks](development.md) to repeat the comparison.

## Downstream Ringfour Hello

After publishing the XLeRobotROS commit, update `XLEROBOT_COMMIT` and the
corresponding `XLEROBOT_IMAGE` tag in Hello's `versions.env`. Hello can inherit
the new Compose defaults. If a local wrapper still explicitly selects RGB-D
odometry, remove that override for the default experience or specify
`XLEROBOT_DRIVE_MODEL=contact` to retain the earlier mode. Existing Agent profile,
SDK, App code, differential commands and safety thresholds need no changes.

The XLeRobotROS revision pin in Ringfour Hello was left untouched.
