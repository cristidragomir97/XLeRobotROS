# Development

The default Compose service runs the installed ROS overlay in the robot image.
Use `docker/compose.dev.yml` only when editing source or rebuilding images. A
fresh checkout needs the pinned submodules for its first image build; see the
[README](../README.md). Default RTAB-Map databases are discarded with the
container; use [saved maps](wsl.md#worlds-and-maps) only when needed.

```bash
# Build the robot image after changing source or image dependencies.
docker compose -f docker/compose.yml -f docker/compose.dev.yml build robot
# Start with source and build/install/log mounts while developing.
docker compose -f docker/compose.yml -f docker/compose.dev.yml up -d robot
# Stop with the same project files.
docker compose -f docker/compose.yml -f docker/compose.dev.yml down
```

To run ROS commands inside the service, source Jazzy and the image overlay:

```bash
docker compose -f docker/compose.yml exec robot bash
source /opt/ros/jazzy/setup.bash
source /opt/xlerobot_ws/install/setup.bash
ros2 control list_controllers
```

For a local C++ or package rebuild, run `colcon build` from
`/workspace/xlerobot` in the development service, selecting the changed
packages. The development override mounts `build`, `install` and `log` volumes;
restart the service after a build so its entrypoint sources the local overlay.
Python source edits are visible through the development mount.

## Checks

Run model and runtime checks only against simulation. Some checks move the
base, head or arms. With the development service active, use its sourced shell:

```bash
python3 checks/check_model.py
python3 checks/check_apartment.py --runtime /run/xlerobot
python3 docker/rendering/check_rendering.py --require-accelerated
python3 checks/check_runtime.py
python3 checks/check_control_stack.py
python3 checks/check_navigation.py
# Run only against contact drive with odometry:=rgbd and slam:=rtabmap.
python3 checks/check_runtime.py --odometry rgbd
python3 checks/check_tracking_recovery.py
```

`check_model.py` tests both drivetrains by default. Select one with
`--drive-model planar` or `--drive-model contact`. Runtime checks default to
ground truth and RTAB-Map. Select `--odometry wheel`, `--odometry rgbd` or
`--slam toolbox` to match the running simulation.

On an idle isolated simulation, run `python3 checks/check_runtime.py --fault-checks`
to exercise shared-memory expiry and a paused physics process. The check resumes
the processes when it exits. In an isolated RTAB-Map localization session,
`--map-correction` checks that changing the map pose leaves odometry continuous.
Use the same world, camera rate, renderer and
odometry in both drives for comparison. From the robot container, run
`python3 checks/check_runtime.py --benchmark-seconds 10` to sample live clock,
CPU, odometry and drift, then time the identical command against the loaded
model. From the Docker host, use `python3 checks/measure_memory.py --container NAME`
to record application PSS.

The renderer check reports the actual GL renderer and checks textured RGB,
metric depth and segmentation. `checks/benchmark_camera.py` profiles camera
rendering. `checks/check_visual_meshes.py` compares generated full and reduced
models. Keep experimental measurements in the external archive, with image
revision, GPU, world, map and command recorded.

## Assets and layout

- `src/` contains owned ROS packages.
- `dependencies/` retains the pinned XLeRobot and LeKiwi source and licenses.
- `assets/robocasa/` contains prepared world assets and provenance.
- `docker/` contains the Compose files, Dockerfiles and runtime entrypoint.
- `checks/` contains offline model checks, live simulation checks and camera benchmarks.
- `tools/` contains asset preparation scripts and the native viewer source.
- `.runtime/lean` contains the compiled model used by the container viewer.
- `/run/xlerobot-io` is container-local `tmpfs` for physics and control files.

The checked-in world assets do not need preparation at startup. To regenerate
prepared assets in a development environment, run
`python3 tools/prepare_world_assets.py` from the sourced container shell.
Reduced visual assets and their checksum manifest live in the
[visual-mesh README](../src/xlerobot_description/visual_meshes/README.md).
Do not commit `mac/.venv`, `.runtime`, maps, build outputs or local `.env`.
