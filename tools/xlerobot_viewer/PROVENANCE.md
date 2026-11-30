# Viewer provenance

`glfw_viewer.py` is adapted from `multiros/glfw_viewer.py` at multiROS commit
`2ef5a90f8e7521348516e1b1d38175c7ce6755a6`, under Apache-2.0. It keeps the
capped GLFW drawing, camera controls and idle redraw suppression. The window
title was changed for XLeRobot. The viewer entry point and state transport are
owned by XLeRobotROS. A copy of the upstream multiROS license is retained in
`docker/rendering/LICENSE`; this repository's `LICENSE` and `NOTICE` retain
the attribution for the derived frontend.
