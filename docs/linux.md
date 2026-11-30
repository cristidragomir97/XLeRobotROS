# Native Linux setup

The Linux Compose override starts the MuJoCo GLFW window inside the `robot`
container. It passes the host X11 socket and `/dev/dri` through to the image.
This path has a resolved Compose configuration but has not yet been run on a
native Linux host.

Use a desktop session with X11 or Xwayland, Docker Compose, Git and a working
`DISPLAY`. Allow the container's root user to connect to the display using
your desktop's X11 access controls. For a local X server, one option is:

```bash
xhost +si:localuser:root
```

From the repository root, start the robot stack and its window together. The
local image builds automatically when missing:

```bash
docker compose -f docker-compose.yml -f docker-compose.linux.yml up
```

Stop it with `docker compose -f docker-compose.yml -f docker-compose.linux.yml down`.
The default map database is removed with the container. If you granted X11
access with the command above, revoke it when finished with
`xhost -si:localuser:root`.

GPU acceleration and X11 permissions depend on the Linux desktop and driver;
check the renderer with `xlerobot-check-rendering --require-accelerated` inside
the container before relying on camera performance. See [current
limitations](limitations.md).
