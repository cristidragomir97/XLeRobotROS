# macOS status

The Mac path is a separate final pass in the lean handover.
On Mac, the MuJoCo viewer is a host application launched by
`mac/mujoco-viewer.sh`; the robot stack runs in the container and exposes its
live state on loopback. The viewer launcher creates a local Python 3.12
environment on first use, installs the pinned MuJoCo and NumPy versions, and
starts `mjpython`.

The lighter image, Apple Silicon RGB-D renderer, Linux-generated `scene.mjb`
loading on macOS, port forwarding and viewer startup have not been validated
on a Mac yet. The prepared `docker/compose.lighter.yml` override and launcher
are development inputs for that pass, not a verified quickstart. Record the
image, GPU and viewer checks before adding Mac startup commands to the README.
