# ROS stack

[← Back to the README](../README.md)

## Local packages

| Package | Responsibility |
|---|---|
| `xlerobot_description` | Complete robot URDF and meshes |
| `xlerobot_control` | `ros2_control` hardware adapter for MuJoCo |
| `xlerobot_sim` | Simulation, RGB-D/IMU sensors, world, launch files and SLAM/Nav2 setup |

Upstream repositories stay as pinned submodules; the integration lives in `src/`.

## Topics and TF

| Interface | Type / purpose |
|---|---|
| `/cmd_vel` | `geometry_msgs/Twist`, body-frame X/Y and yaw |
| `/joint_states` | 17: arms/tools, three wheels, head pan/tilt |
| `/left_arm_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` |
| `/right_arm_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` |
| `/head_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` |
| `/camera/color/image_raw` | 640 × 480 simulated `rgb8` for display |
| `/camera/color/image_raw/compressed` | 640 × 480 JPEG RGB, encoded only with subscribers |
| `/camera/color/camera_info` | 640 × 480 display RGB calibration |
| `/camera/mapping/image_raw` | 320 × 240 RGB matched to the depth image for mapping |
| `/camera/mapping/camera_info` | 320 × 240 mapping RGB/depth calibration, same field of view |
| `/camera/aligned_depth_to_color/image_raw` | 320 × 240 `32FC1` depth registered to mapping RGB, zero for invalid/out-of-range pixels |
| `/camera/depth_filtered/image_raw` | Same 320 × 240 depth with robot pixels masked; used for SLAM and obstacle clouds |
| `/camera/points` | Registered RGB-D point cloud |
| `/imu/data` | Ideal base IMU orientation, angular velocity and specific force |
| `/odom` | Canonical odometry from the selected source. The default is measured MuJoCo state. |
| `/visual_odometry` | RGB-D visual estimates used by the odometry filter |
| `/base_controller/odom` | Private controller odometry in ground-truth and RGB-D modes |
| `/mapping/raw_grid` | RTAB-Map occupancy grid from RGB-D and the simulated base-height range scan |
| `/map` | Display grid with the current footprint masked |
| `/ground_truth/odom` | Measured MuJoCo pose and twist in all modes |
| `/clock` | Simulation clock; all ROS consumers use simulation time |

RTAB-Map and SLAM Toolbox consume externally supplied odometry and own
`map → odom`. The latter uses `/scan` from the robot-filtered RGB-D point cloud and
currently requires ground-truth odometry. RTAB-Map preserves RGB-D and simulated
base-height scan mapping across all three odometry sources.

| Drive model | Odometry | Owner of `/odom` and `odom → base_footprint` |
|---|---|---|
| `planar` or `contact` | `ground_truth` | MuJoCo simulator |
| `contact` | `wheel` | Wheel controller |
| `contact` | `rgbd` | Wheel/visual odometry EKF |

Ground-truth mode publishes `/odom` and `/ground_truth/odom` from one physics
sample. Pose is relative to the initial footprint, twist is expressed at that
footprint in its body frame, and the same simulation timestamp stamps the
TF and both messages. The simulator publishes at 100 Hz of advancing simulation
time, with `1e-9` on the pose and twist covariance diagonals to represent
ideal measured state. SLAM corrections affect `map → odom`, leaving the local
odometry stream continuous. The RGB-D odometry process and EKF are only needed
with `odometry:=rgbd`.

Original arm joint names are `Rotation_L`, `Pitch_L`, `Elbow_L`, `Wrist_Pitch_L`,
`Wrist_Roll_L`, `Jaw_L`, with `_R` for the other arm. Head joint names are
`head_pan_joint`, `head_tilt_joint`. Standard ROS 2
`joint_trajectory_controller` instances own these actions. Named partial goals,
feedback, cancellation, and the standard trajectory/tolerance semantics are
available. Default final position tolerance is 0.08 rad. Commands are bounded
at the hardware interface; an unreachable out-of-range goal can be accepted by
the standard controller and then abort on goal tolerance.

Run these examples in a sourced container shell; see [development](development.md).

Example:

```bash
ros2 action send_goal \
  /left_arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  '{trajectory: {joint_names: [Rotation_L], points: [{positions: [0.2], time_from_start: {sec: 2}}]}}'
```

## Packages and control

`dependencies/lekiwi_ros2` is pinned at
`ba338c74def07b3e76c5095451d59876eee8d57f`. Its STS driver submodule is pinned by
that repository at `2d0eccd931262ab9d4469206ae0b2d05947785a4`.
Victor Wang's source is pinned at `dependencies/xlerobot`. The image builds
these selected packages from the LeKiwi checkout:

| Package | How XLeRobot uses it |
|---|---|
| `lekiwi_control` | Loads its omni-controller defaults with XLeRobot overrides; runs its Twist-to-TwistStamped command switch. |
| `lekiwi_mujoco` | Reuses wheel kinematics/limits and the 16-roller contact topology, adapted to the original XLeRobot wheel frames. |
| `lekiwi_description` | Installed dependency/assets for LeKiwi packages; XLeRobot retains its own complete canonical URDF. |
| `sts_hardware_interface` | Builds the upstream physical Feetech driver and its mock support; physical hardware is not started by the simulator. |
| `xlerobot_control` | Owned `hardware_interface::SystemInterface` plugin exposing the simulator's measured joints and bounded commands. |

The live controller manager runs at 50 Hz, with `joint_state_broadcaster`,
`base_controller` (`OmniWheelDriveController`), and standard trajectory controllers
for left arm, right arm, and head. It owns 17 hardware command interfaces and
34 position/velocity state interfaces. The controllers own trajectory actions and joint-state publication.

```bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
```

`/cmd_vel` enters LeKiwi's `twist_switch_node`; its default channel converts to
`/base_controller/cmd_vel` (`TwistStamped`). Keyboard and Nav2's smoothed output
retain `/cmd_vel`. The optional switched input is `/cmd_vel_external`, selected
via `/twist_switch`. The simulator only drives forward, reverses and turns,
including for commands sent directly to the base controller. Nav2 uses
Regulated Pure Pursuit to turn toward its path before driving.

One Python process owns MuJoCo physics, clock, ideal IMU and diagnostic odometry.
`SimulatorSystem` exchanges joints through `/run/xlerobot-io/control.bin`, with sequence
checks and a monotonic command watchdog. A separate read-only RGB-D process
renders atomic physics snapshots; it never advances physics. This keeps GPU
rendering out of the controller feedback loop. The container viewer reads the
read-only live state stream. MuJoCo is pinned to 3.13.0 to match the selected LeKiwi
simulation package.

The planar drive applies force-limited velocity actuators to the two slides and
yaw hinge in MuJoCo. Wheel joint feedback reflects animation driven by actual
planar body velocity and is synthetic in planar mode. Contact mode retains
wheel traction, passive omniwheel rollers and passive cart casters. Both modes
use the same ROS controller, joint names, differential command limits and
shared-memory watchdog.

A physical configuration still needs actual bus ports, motor IDs, direction
and zero calibration, and limits. The Compose simulator opens no physical
servo bus.
