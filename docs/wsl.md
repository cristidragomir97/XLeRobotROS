# WSL2 setup and use

Use a WSL2 shell with Docker Desktop WSL integration, WSLg/X11 and Git.
Follow the [README quickstart](../README.md). The default Compose file passes
`/dev/dxg`, WSL driver libraries and the X11 socket to the container. Compose
starts the MuJoCo window with the robot; the camera also renders inside the
container.

## Driving and ROS commands

To use ROS keyboard teleoperation, run this from another WSL terminal:

```bash
docker compose exec robot bash -lc 'source /opt/ros/jazzy/setup.bash; source /opt/xlerobot_ws/install/setup.bash; ros2 run teleop_twist_keyboard teleop_twist_keyboard'
```

Use `i` and `,` for forward/backward, `j` and `l` for yaw, Shift+`J` and
Shift+`L` for lateral motion, and Space or `k` to stop. The command watchdog
stops the base after 0.5 seconds without input. The same sourced shell can run
ordinary `ros2 topic`, `ros2 action`, and `ros2 control` commands.

## Worlds and maps

The default `robocasa_home` world is furnished. `room` is a smaller diagnostic
room; `empty` is a plane. Copy `.env.example` to `.env` to set
`XLEROBOT_WORLD`, `XLEROBOT_CONFIGURATION`, `XLEROBOT_ODOMETRY`,
`XLEROBOT_MODE`, `XLEROBOT_NAV`, and `XLEROBOT_CAMERA_RATE`. Run the same
`docker compose up`
command after changing them. Compose recreates the service when its command
changes.

RTAB-Map databases live in the named `xlerobot_xlerobot-maps` volume. The
standard home wheel map is `robocasa_home_wheel.db`; Mod101 uses
`robocasa_home_mod101_wheel.db`. The compiled model lives in `.runtime/lean`;
the physics and control handoff files use container-local `tmpfs`. Each world,
arm configuration and odometry mode receives its own database filename.

To reopen a map for localization, stop the project, set
`XLEROBOT_MODE=localization` in `.env`, then start it again. Preserve any
failing database: the saved-map path has previously triggered RTAB-Map's
`Memory::addLink` assertion. See [current limitations](limitations.md).

By default, measured wheel feedback owns `/odom` and
`odom -> base_footprint`; RTAB-Map owns `map -> odom`. Ground-truth odometry is
only diagnostic. See the [ROS interface](ros-stack.md).

## Graphics

The container's GLFW viewer loads the compiled `scene.mjb` and receives live
state over an internal TCP connection. It draws at up to 15 FPS. Closing the
window leaves physics and cameras running; restarting the Compose service
opens it again. No recurring viewer snapshot file is written.

`XLEROBOT_RENDER_QUALITY=standard` restores MSAA, shadows and reflections; the
default `fast` keeps camera dimensions and calibration. To inspect the active
renderer during development, see [development](development.md).
