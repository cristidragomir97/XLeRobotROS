# Lean XLeRobotROS implementation handover

Make XLeRobot the easiest local robot on which to try Ringfour. A terminal user should be able to start a stock XLeRobot simulation, see it move, pair it in Studio, and run an App. A ROS developer should find a conventional Jazzy workspace, ROS launch files, and ordinary `ros2` commands.

Implement and validate on **WSL2 with Docker Desktop first**. Do the Apple Silicon work as a separate final pass on the Mac. Keep the working MuJoCo contact model, `ros2_control`, wheel odometry, RGB-D, RTAB-Map, and Nav2 in the default simulation.

## 1. Make Compose own the WSL simulator

- Use one Compose service named `robot`. Its main process is the existing stock XLeRobot ROS launch, run via an entrypoint that sources Jazzy and the installed overlay, then `exec`s the command. Use the existing `xlerobot_sim` package. Keep the WSL rendering device and driver settings in a small Compose override if the base file needs to stay platform-neutral.
- Replace the idle container and foreground `exec` launch with one lifecycle. `docker compose up -d` starts the simulator, `docker compose logs -f robot` shows its launch logs, and `docker compose down` shuts it down. If WSL needs an override, document one exact invocation and use it consistently. Give ROS launch a graceful stop signal and enough time to finish database shutdown. Verify that stopping and restarting the Compose project acts on the intended simulator instance.
- Use the installed workspace and baked-in models and assets. Put source mounts and developer rebuilds in an explicit development override. The distribution path pulls a published, version-pinned image and starts from a checkout without recursive source submodules or a local ROS build. Build those pinned sources in CI. Preserve required licenses and asset attribution in the source and distribution.
- Give persistent RTAB-Map data its own mount. Keep simulator state and generated launch artifacts in purpose-specific runtime storage. Preserve map naming per world, arm configuration, and odometry mode, and verify that a saved database can reopen. The existing `Memory::addLink` assertion on database reuse is an explicit regression case. Preserve any database that reproduces it and use a fresh one only to isolate the failure.
- Remove multiROS runner configuration, `scripts/robot.py`, and process-scanning shutdown from the normal path once the replacement passes. Bring over the viewer and the minimum graphics support the robot needs with attribution. Retire the XLeRobot multiROS submodule dependency once those pieces are in place. Leave the multiROS project parked and the ongoing platform-unification investigation independent.

## 2. Ship one native viewer with live state in memory

- Provide one host viewer implementation and launcher, proposed as `./scripts/mujoco-viewer.sh` for the WSL first pass. The viewer is an explicit second command. Use the existing capped GLFW frontend as the WSL baseline and pin its MuJoCo version to the simulator’s. If Pixi is used, limit it to the locked viewer environment and keep it out of the Compose startup requirements.
- Compile `scene.mjb` once per simulator launch and make it available in a small shared directory. Give the viewer the model hash, exact MuJoCo version, and session identity. Reuse the existing model-preparation code.
- Replace continuous `viewer.npz` writes with a read-only localhost state stream from the simulator to the viewer. Use one simple framed protocol, for example a WebSocket carrying model/session metadata and display state. Include the free base and movable props as well as joints. Bind the published host port to loopback. The renderer uses the latest complete frame and drops superseded frames. It reattaches cleanly or reports that a model or session changed.
- Copy display state only when a viewer is connected. Keep serialization and network I/O outside the physics loop, with a bounded latest-state handoff. The simulation and cameras continue when the client stalls or closes. Verify zero recurring viewer file writes both with the viewer open and closed.
- Keep the internal camera handoff separate. Stage the existing `physics.npz` and `control.bin` handoffs on container-local `tmpfs` if the current reader and writer can share it. Keep their paths explicit and validate camera freshness and controller behavior after the change. Persist RTAB-Map data on its own mount.

## 3. Check the robot and the Ringfour flow on WSL

- Keep the current furnished world for the initial before-and-after checks. Verify the stock robot’s forward, lateral, and yaw motion, head and arm trajectories, TF and clock, RGB-D and obstacle data, and a reachable Nav2 goal. Test mapping and reopening the saved map through a normal stop and restart.
- Keep the existing resolution and rate as the first baseline. If the run is slow, profile physics, the camera, the mapper, and the viewer separately. Try 320 × 240 mapping input against the same route before changing the default. Preserve the stock camera’s field of view. Check navigation with the head in its normal pose and after an inspection move. The proposed 8 × 6 m apartment can follow as a separate world change.
- Once standalone startup is dependable, use the published robot image in the dedicated Ringfour reference repo. Put Agent alongside ROS with the XLeRobot capability profile and simulation time. Run the current Daemon separately against the public API, with its durable identity and App state and access to the Docker socket. Use the private robot network for Agent and App traffic, and loopback for local pairing.
- From a clean WSL environment with prerequisites available, time the path from pulling images to pairing in Studio and completing Camera Bot with a JPEG in Logbook. The launch target is 15 minutes. Restart and confirm the same enrollment and installation. Run a Nav2 goal through Ringfour as a separate check on the same setup.

## 4. Cut the docs and move the evidence outside the repos

- The XLeRobot README owns the working quickstart. Keep a short WSL setup guide, ROS interface reference, developer guide, and current limitations. Consolidate duplicate material from `docs/running.md` and `docs/container-rendering.md`. Keep relevant Mod101 and asset provenance where it is maintained.
- Before removing old material from the working tree, copy it to a durable archive **outside both repositories**. Archive dated validation logs, proof screenshots, benchmark and performance figures, raw JSON, experiment notes, historical test counts, and experimental procedures such as the native Windows WSLC runbook. Include source commits, test conditions, and filenames so a later developer can find the evidence. Preserve the provenance and licenses of any assets or patches that still ship. The public docs should keep practical settings, requirements, current support status, and known issues.
- Fix the concrete drift in XLeRobot docs. Wheel odometry owns `/odom` and `odom → base_footprint` by default. RTAB-Map owns `map → odom`. The default Mod101 wheel-odometry database uses `_mod101_wheel.db`. Replace deleted asset-script references with the actual preparation commands. Keep the known saved-map issue visible until the restart check passes.
- Keep Robocore Viz out of the default image and quickstart after confirming the native viewer and camera checks cover the first-run flow. Retain it as optional developer tooling only if it still has a consumer. Remove stale dashboard instructions with the corresponding runtime change. In multiROS, a short status note is enough for this handover. Its forwarding pages and experiment history can be cleaned up when the project resumes.

## 5. Finish macOS on the Mac

- Keep `docs/macos.md` separate. Document the tested lighter install and context, the Compose invocation, and the GPU check. Keep platform-specific scripts and any locked viewer environment under `mac/`. `./mac/mujoco-viewer.sh` should call the same viewer and state protocol as WSL, with the appropriate native Python launcher.
- On Apple Silicon, verify the actual container RGB-D renderer, Linux-generated MJB loading, localhost port publishing through lighter, and the same viewer and first-App flow. Record the evidence in the external archive. Add Mac support to the public quickstart once this path is verified.

## Scope and starting points

The physical kit is a follow-on integration. Preserve the stock XLeRobot sensor and control interfaces so the same Ringfour App can run on hardware once device configuration, calibration, and bring-up pass. Keep `ringfour-virtual` as development context. This handover covers one robot and its reference distribution.

- [XLeRobotROS baseline at `a276d6b`](https://github.com/cristidragomir97/XLeRobotROS/tree/a276d6b4dba8c16aaa96ccba9f3e0c89f78ccb4e)
- [Pinned multiROS viewer contract](https://github.com/ringfour/multiROS/blob/2ef5a90f8e7521348516e1b1d38175c7ce6755a6/docs/simulation.md)
- [Ringfour pairing](https://github.com/ringfour/ringfour-platform/blob/main/docs/pairing-contract.md) and [Daemons running Apps](https://github.com/ringfour/ringfour-platform/blob/main/docs/apps-engine.md)

