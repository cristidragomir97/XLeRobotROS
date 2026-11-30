"""Contract checks for live viewer state and session changes."""
import json
from pathlib import Path
import tempfile
import time
import unittest
from types import SimpleNamespace

import mujoco
import numpy as np

from xlerobot_sim.viewer_stream import ViewerStream
from xlerobot_viewer.stream import StreamClient


class ViewerStreamContractTests(unittest.TestCase):
    def wait_for(self, predicate, timeout=4.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.01)
        self.fail('Viewer stream did not reach expected state')

    def test_frames_and_session_change(self):
        with tempfile.TemporaryDirectory() as directory:
            metadata = Path(directory) / 'model.json'
            metadata.write_text(json.dumps({'model_sha256': 'model-a',
                'mujoco_version': mujoco.__version__, 'nq': 2, 'nv': 2, 'nu': 1}))
            model = SimpleNamespace(nq=2, nv=2, nu=1)
            state = SimpleNamespace(time=1.0, qpos=np.array([1., 2.]),
                                    qvel=np.array([3., 4.]), ctrl=np.array([5.]))
            server = ViewerStream(metadata, port=0)
            port = server.listener.getsockname()[1]
            client = None
            restarted = None
            try:
                server.offer(state)
                self.assertIsNone(server.latest)  # no state copy before a client connects
                client = StreamClient('127.0.0.1', port, 'model-a', model)
                self.wait_for(server.connected.is_set)
                server.offer(state)
                self.wait_for(lambda: client.snapshot()[0] is not None)
                sequence, frame = client.snapshot()[0]
                self.assertEqual(frame[0], 1.0)
                np.testing.assert_array_equal(frame[1], [1., 2.])
                np.testing.assert_array_equal(frame[2], [3., 4.])
                np.testing.assert_array_equal(frame[3], [5.])
                state.time = 2.0
                state.qpos[:] = [6., 7.]
                server.offer(state)
                self.wait_for(lambda: client.snapshot()[0][0] > sequence)
                self.assertEqual(client.snapshot()[0][1][0], 2.0)
                server.close()
                restarted = ViewerStream(metadata, port=port)
                def changed():
                    try:
                        client.snapshot()
                    except RuntimeError as error:
                        self.assertIn('session changed', str(error))
                        return True
                    return False
                self.wait_for(changed)
            finally:
                if client is not None:
                    client.close()
                if restarted is not None:
                    restarted.close()
                server.close()


if __name__ == '__main__':
    unittest.main()
