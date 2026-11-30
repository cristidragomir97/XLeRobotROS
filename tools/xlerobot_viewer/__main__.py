"""Native XLeRobot viewer for the simulator's live display-state stream."""
import argparse
import hashlib
from pathlib import Path
import signal
import time

import mujoco
import numpy as np

from .stream import StreamClient


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runtime', type=Path, default=Path('.runtime/lean'))
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--rate', type=float, default=15.0)
    parser.add_argument('--timeout', type=float, default=30.0)
    parser.add_argument('--width', type=int, default=1280)
    parser.add_argument('--height', type=int, default=720)
    parser.add_argument('--track-body', default='chassis')
    parser.add_argument('--show-group', type=int, action='append', default=[2])
    parser.add_argument('--hide-group', type=int, action='append', default=[3])
    parser.add_argument('--check-stream', action='store_true',
                        help='Validate two live frames without opening a window')
    args = parser.parse_args()
    if args.rate <= 0 or args.timeout <= 0 or min(args.width, args.height) <= 0:
        parser.error('rate, timeout and window dimensions must be positive')
    if not 1 <= args.port <= 65535:
        parser.error('port must be between 1 and 65535')
    if any(group not in range(6) for group in args.show_group + args.hide_group):
        parser.error('geometry groups must be between 0 and 5')
    scene = args.runtime / 'scene.mjb'
    deadline = time.monotonic() + args.timeout
    while not scene.is_file():
        if time.monotonic() >= deadline:
            raise RuntimeError(f'Simulator did not publish {scene}')
        time.sleep(0.1)
    with scene.open('rb') as stream:
        digest = hashlib.file_digest(stream, 'sha256').hexdigest()
    model = mujoco.MjModel.from_binary_path(str(scene.resolve()))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    client = StreamClient(args.host, args.port, digest, model)
    running = True
    old_signals = {}

    def stop(*_):
        nonlocal running
        running = False

    for sig in (signal.SIGINT, signal.SIGTERM):
        old_signals[sig] = signal.signal(sig, stop)
    native = None
    try:
        if not args.check_stream:
            from .glfw_viewer import GlfwViewer
            model.vis.global_.offwidth = model.vis.global_.offheight = 1
            model.vis.quality.offsamples = 0
            model.vis.quality.shadowsize = 1
            native = GlfwViewer(model, data, width=args.width, height=args.height)
            with native.lock():
                for flag in (mujoco.mjtRndFlag.mjRND_SHADOW,
                             mujoco.mjtRndFlag.mjRND_REFLECTION):
                    native.user_scn.flags[flag] = 0
                native.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
                native.cam.trackbodyid = model.body(args.track_body).id
                native.cam.distance, native.cam.azimuth, native.cam.elevation = 3., 120., -20.
                for group in args.show_group:
                    native.opt.geomgroup[group] = 1
                for group in args.hide_group:
                    native.opt.geomgroup[group] = 0
        rendered = -1
        observed = 0
        announced = False
        while running and (native is None or native.is_running()):
            started = time.monotonic()
            item, received_at = client.snapshot()
            if item is not None and item[0] > rendered:
                sequence, (timestamp, qpos, qvel, ctrl) = item
                data.time = timestamp
                data.qpos[:] = qpos
                data.qvel[:] = qvel
                data.ctrl[:] = ctrl
                mujoco.mj_kinematics(model, data)
                mujoco.mj_comPos(model, data)
                mujoco.mj_camlight(model, data)
                rendered = sequence
                observed += 1
                if not announced:
                    print(f'Viewer attached: {scene} (MuJoCo {mujoco.__version__}, session {client.session})',
                          flush=True)
                    announced = True
                if args.check_stream and observed >= 2:
                    print(f'Validated two live frames; latest simulation time {timestamp:.3f}s', flush=True)
                    return
            if native is not None:
                native.sync()
            if received_at is None and time.monotonic() >= deadline:
                raise RuntimeError(f'No viewer state received from {args.host}:{args.port}')
            if received_at is not None and time.monotonic() - received_at > args.timeout:
                raise RuntimeError('Viewer state stream stalled')
            time.sleep(max(0.0, 1.0 / args.rate - (time.monotonic() - started)))
    finally:
        client.close()
        if native is not None:
            native.close()
        for sig, handler in old_signals.items():
            signal.signal(sig, handler)


if __name__ == '__main__':
    main()
