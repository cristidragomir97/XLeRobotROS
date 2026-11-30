# XLeRobot ROS 2

ROS 2 Jazzy control, MuJoCo simulation and RGB-D mapping with wheel odometry for
[Victor Wang's XLeRobot](https://github.com/Vector-Wangel/XLeRobot), built on
[Aditya Kamath's LeKiwi ROS 2](https://github.com/adityakamath/lekiwi_ros2).

![XLeRobot in MuJoCo](docs/media/full-robot.png)

## Run on WSL2

Install Git and Docker Desktop with WSL integration. From a WSL2 shell, clone
the `lean` branch and start the robot:

```bash
git clone --recurse-submodules -b lean https://github.com/cristidragomir97/XLeRobotROS.git
cd XLeRobotROS
docker compose up
```

Compose builds the local image when it is missing, starts the furnished
apartment simulation and opens the MuJoCo window from the container through WSLg/X11.
Launch logs remain in this terminal. For background operation, use
`docker compose up -d` and `docker compose logs -f robot`.

Stop the simulator with:

```bash
docker compose down
```

Compose sends SIGINT to the ROS launch and allows 60 seconds for RTAB-Map to
close its database. Normal runs discard their map database when the container
is removed; [saved maps](docs/wsl.md#worlds-and-maps) are opt-in. The compiled
scene lives in `.runtime/lean`.

The published, version-pinned image from the handover is still pending. The
first local build needs the pinned source submodules; subsequent starts use
the built image and do not mount source or run a ROS build. See
[current limitations](docs/limitations.md).

## Arms and ROS

Set `XLEROBOT_CONFIGURATION=mod101` in `.env` and run `docker compose up`
to switch to the Mod101 arms. Compose recreates the service when its
launch command changes. See [Mod101](docs/mod101.md) and the
[ROS interface](docs/ros-stack.md).

## Documentation

- [WSL setup and use](docs/wsl.md)
- [Apartment world](docs/apartment.md)
- [Native Linux setup](docs/linux.md)
- [Mac status](docs/macos.md)
- [ROS interface](docs/ros-stack.md)
- [Development](docs/development.md)
- [Current limitations](docs/limitations.md)
- [Credits and licenses](docs/credits.md)

Victor Wang and the XLeRobot contributors supplied the robot design and assets.
Aditya Kamath supplied LeKiwi ROS packages and STS hardware integration. See
[NOTICE](NOTICE) and [Apache-2.0](LICENSE).
