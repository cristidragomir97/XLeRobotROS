# Rendering base provenance

The rendering Dockerfile, Mesa 25.1.9 patches and GL/RGB-D check were copied
from multiROS commit `2ef5a90f8e7521348516e1b1d38175c7ce6755a6`, under
Apache-2.0. The paths and checker command were renamed for this repository.
`LICENSE` is the copied multiROS license. Patch history and their upstream
attribution are retained in `patches/mesa-25.1.9/README.md` and `LICENSE`.

The WSL `runtime` stage uses ROS Jazzy and distribution Mesa. The `lighter`
stage carries the patched Mesa and awaits the separate Apple Silicon checks.
