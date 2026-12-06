# WSL2 setup and use

Use a WSL2 shell with Docker Desktop WSL integration, WSLg/X11 and Git.
Follow the [README quickstart](../README.md). The default Compose file passes
`/dev/dxg`, WSL driver libraries and the X11 socket to the container. Compose
starts the MuJoCo window with the robot; the camera also renders inside the
container.

## Driving and ROS commands

To use ROS keyboard teleoperation, run this from another WSL terminal:

```bash
docker compose -f docker/compose.yml exec robot bash -lc 'source /opt/ros/jazzy/setup.bash; source /opt/xlerobot_ws/install/setup.bash; ros2 run teleop_twist_keyboard teleop_twist_keyboard'
```

Use `i` and `,` for forward/backward, `j` and `l` for yaw, Shift+`J` and
Shift+`L` for lateral motion, and Space or `k` to stop. The command watchdog
stops the base after 0.5 seconds without input. The same sourced shell can run
ordinary `ros2 topic`, `ros2 action`, and `ros2 control` commands.

## Worlds and maps

The default `apartment` world is a compact furnished 8 × 6 m layout.
`robocasa_home` retains the earlier larger home; `room` is a diagnostic room,
and `empty` is a plane. See the [apartment layout](apartment.md). Copy
`.env.example` to `.env` only if you want to override the defaults. Set
`XLEROBOT_WORLD`, `XLEROBOT_DRIVE_MODEL`, `XLEROBOT_ODOMETRY`,
`XLEROBOT_SLAM`, `XLEROBOT_MODE`, `XLEROBOT_NAV`, and `XLEROBOT_CAMERA_RATE`. Run the same
`docker compose -f docker/compose.yml up`
command after changing them. Compose recreates the service when its command
changes.

RTAB-Map writes its database inside the container while mapping. A normal
`docker compose -f docker/compose.yml down` removes that database with the
container so repeated runs do not retain large files. The compiled model lives in `.runtime/lean`;
the physics and control handoff files use container-local `tmpfs`.

To save a map for localization, opt in **before mapping** with
`docker compose -f docker/compose.yml -f docker/compose.maps.yml up`. This
keeps a separate database per world, drive model and odometry source in
the `xlerobot_xlerobot-maps` volume. Stop with the same file pair, set
`XLEROBOT_MODE=localization` in `.env`, then start with that pair again. The
saved-map path has previously triggered RTAB-Map's `Memory::addLink`
assertion; preserve a failing database for diagnosis. See [current
limitations](limitations.md).
When a saved map is no longer needed, stop that Compose configuration with
`docker compose -f docker/compose.yml -f docker/compose.maps.yml down -v` to
remove its named map volume.

By default, planar drive uses MuJoCo ground-truth odometry and RTAB-Map.
Set `XLEROBOT_DATABASE` to select an existing database explicitly. With
`XLEROBOT_SLAM=toolbox`, serialize the pose graph to a filename that identifies
the world and drive/odometry choices, then set `XLEROBOT_MAP_FILE` to that base
path before starting localization. See the [ROS interface](ros-stack.md).

## Graphics

The container's GLFW viewer loads the compiled `scene.mjb` and receives live
state over an internal TCP connection. It draws at up to 15 FPS. Closing the
window leaves physics and cameras running; restarting the Compose service
opens it again. No recurring viewer snapshot file is written.

The display RGB stream remains 640 × 480. Depth and the matched RGB stream
used by mapping are 320 × 240 at the same field of view. The depth pass renders
at that smaller size. `XLEROBOT_RENDER_QUALITY=standard` restores MSAA,
shadows and reflections. To inspect the active
renderer during development, see [development](development.md).
