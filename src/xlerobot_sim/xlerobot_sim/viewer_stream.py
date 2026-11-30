"""Read-only, latest-state TCP handoff for the native viewer.

Protocol v1: a big-endian u32 length and JSON hello, followed by big-endian
u32-length frames. Each frame is a big-endian u64 sequence followed by
little-endian float64 time, qpos, qvel and ctrl. The model MJB is shared once
through the runtime directory. No network I/O happens in the physics loop.
"""
import json
import socket
import struct
import threading
import uuid

import numpy as np


class ViewerStream:
    def __init__(self, model_metadata, port=8765):
        metadata = json.loads(model_metadata.read_text())
        self.hello = json.dumps({
            'type': 'hello', 'protocol': 1,
            'model_sha256': metadata['model_sha256'],
            'mujoco_version': metadata['mujoco_version'],
            'session': uuid.uuid4().hex,
            'nq': metadata['nq'], 'nv': metadata['nv'], 'nu': metadata['nu'],
        }, separators=(',', ':')).encode()
        self.changed = threading.Condition()
        self.connected = threading.Event()
        self.closed = threading.Event()
        self.latest = None
        self.sequence = 0
        self.listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.listener.bind(('0.0.0.0', port))
        self.listener.listen(1)
        self.listener.settimeout(0.5)
        self.worker = threading.Thread(target=self._run, name='xlerobot-viewer-stream', daemon=True)
        self.worker.start()

    def offer(self, data):
        if not self.connected.is_set():
            return
        # Copy only on demand. The condition stores one frame, replacing older
        # frames if serialization or the client falls behind.
        state = (float(data.time), data.qpos.copy(), data.qvel.copy(), data.ctrl.copy())
        with self.changed:
            self.sequence += 1
            self.latest = (self.sequence, state)
            self.changed.notify()

    @staticmethod
    def _send(connection, payload):
        connection.sendall(struct.pack('!I', len(payload)) + payload)

    def _run(self):
        while not self.closed.is_set():
            try:
                connection, _ = self.listener.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            with connection:
                connection.settimeout(1.0)
                try:
                    self._send(connection, self.hello)
                    with self.changed:
                        self.latest = None
                    self.connected.set()
                    sent = 0
                    while not self.closed.is_set():
                        with self.changed:
                            self.changed.wait_for(
                                lambda: self.closed.is_set() or
                                (self.latest is not None and self.latest[0] > sent),
                                timeout=0.5)
                            item = self.latest
                        if item is None or item[0] <= sent:
                            continue
                        sequence, (time, qpos, qvel, ctrl) = item
                        values = np.concatenate((np.array([time]), qpos, qvel, ctrl))
                        payload = struct.pack('!Q', sequence) + values.astype('<f8', copy=False).tobytes()
                        self._send(connection, payload)
                        sent = sequence
                except (BrokenPipeError, ConnectionError, OSError):
                    pass
                finally:
                    self.connected.clear()
                    with self.changed:
                        self.latest = None

    def close(self):
        self.closed.set()
        with self.changed:
            self.changed.notify_all()
        self.listener.close()
        self.worker.join(timeout=2.0)
