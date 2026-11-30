"""Client for XLeRobot's read-only, length-framed display-state stream."""
import json
import socket
import struct
import threading
import time

import numpy as np


def read_exact(connection, length):
    chunks = []
    while length:
        block = connection.recv(length)
        if not block:
            raise ConnectionError('Viewer state stream closed')
        chunks.append(block)
        length -= len(block)
    return b''.join(chunks)


def read_frame(connection, maximum):
    length = struct.unpack('!I', read_exact(connection, 4))[0]
    if length > maximum or length == 0:
        raise ValueError(f'Invalid viewer frame length: {length}')
    return read_exact(connection, length)


class StreamClient:
    def __init__(self, host, port, model_digest, model):
        self.host, self.port = host, port
        self.model_digest = model_digest
        self.shape = (model.nq, model.nv, model.nu)
        self.lock = threading.Lock()
        self.closed = threading.Event()
        self.latest = None
        self.error = None
        self.session = None
        self.last_received = None
        self.worker = threading.Thread(target=self._run, name='xlerobot-viewer-client', daemon=True)
        self.worker.start()

    def _check_hello(self, payload):
        import mujoco
        hello = json.loads(payload)
        if hello.get('type') != 'hello' or hello.get('protocol') != 1:
            raise ValueError('Unsupported viewer state protocol')
        if hello.get('mujoco_version') != mujoco.__version__:
            raise ValueError('Simulator and viewer MuJoCo versions differ')
        if hello.get('model_sha256') != self.model_digest:
            raise ValueError('Simulator model differs from local scene.mjb')
        if tuple(hello.get(key) for key in ('nq', 'nv', 'nu')) != self.shape:
            raise ValueError('Simulator model dimensions changed')
        session = hello.get('session')
        if not isinstance(session, str) or not session:
            raise ValueError('Missing simulator session identity')
        if self.session is not None and session != self.session:
            raise ValueError('Simulator session changed; restart the viewer')
        self.session = session

    def _run(self):
        length = 8 + 8 * (1 + sum(self.shape))
        previous = -1
        while not self.closed.is_set():
            try:
                with socket.create_connection((self.host, self.port), timeout=2.0) as connection:
                    connection.settimeout(2.0)
                    self._check_hello(read_frame(connection, 4096))
                    while not self.closed.is_set():
                        payload = read_frame(connection, length)
                        if len(payload) != length:
                            raise ValueError('Viewer state frame has wrong length')
                        sequence = struct.unpack('!Q', payload[:8])[0]
                        if sequence <= previous:
                            raise ValueError('Viewer state sequence did not advance')
                        values = np.frombuffer(payload, dtype='<f8', offset=8)
                        if not np.isfinite(values).all():
                            raise ValueError('Viewer state contains non-finite values')
                        nq, nv, nu = self.shape
                        state = (float(values[0]), values[1:1+nq].copy(),
                                 values[1+nq:1+nq+nv].copy(),
                                 values[1+nq+nv:1+nq+nv+nu].copy())
                        with self.lock:
                            self.latest = (sequence, state)
                            self.last_received = time.monotonic()
                        previous = sequence
            except (OSError, ConnectionError):
                if not self.closed.is_set():
                    time.sleep(0.2)
            except (ValueError, TypeError, KeyError) as error:
                with self.lock:
                    self.error = error
                break

    def snapshot(self):
        with self.lock:
            if self.error is not None:
                raise RuntimeError(str(self.error)) from self.error
            return self.latest, self.last_received

    def close(self):
        self.closed.set()
        self.worker.join(timeout=2.5)
