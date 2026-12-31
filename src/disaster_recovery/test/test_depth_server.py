"""The depth server answers only with the right token, and the PC and the server understand each other (#127)."""
import http.client
import importlib.util
import os
import socket
import threading

import cv2
import numpy as np
import pytest

from disaster_recovery.scene_worker import DepthClient

HERE = os.path.dirname(os.path.abspath(__file__))
PATH = os.path.join(HERE, '..', '..', '..', 'scripts', 'server', 'depth_server.py')
spec = importlib.util.spec_from_file_location('depth_server', PATH)
assert spec is not None and spec.loader is not None
depth_server = importlib.util.module_from_spec(spec)
spec.loader.exec_module(depth_server)
JPEG = cv2.imencode('.jpg', np.full((640, 480, 3), 50, np.uint8))[1].tobytes()


@pytest.fixture
def port():
    def predict(picture):
        assert picture.shape == (640, 480, 3)
        return np.linspace(0.2, 5.0, 160 * 120).reshape(160, 120)
    server = depth_server.make_server('127.0.0.1', 0, 'right', predict)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    yield server.server_port
    server.shutdown()
    server.server_close()


def test_the_pc_gets_the_depths_in_the_right_order(port):
    client = DepthClient(f'http://127.0.0.1:{port}', 'right')
    for _ in range(2):                                              # the connection is used again
        guess = client.ask(JPEG)
        assert guess is not None and client.state == 'ok' and guess.shape == (160, 120)
        assert guess[0, 0] == pytest.approx(0.2, abs=1e-3) and guess[-1, -1] == pytest.approx(5.0, abs=1e-2)
    client.close()


def test_a_connection_the_server_has_closed_is_opened_again(port):
    client = DepthClient(f'http://127.0.0.1:{port}', 'right')
    assert client.ask(JPEG) is not None and client._conn is not None and client._conn.sock is not None
    client._conn.sock.shutdown(socket.SHUT_RDWR)                    # what a pause of 30 s without pictures leaves
    assert client.ask(JPEG) is not None and client.state == 'ok'
    client.close()


def test_a_wrong_token_or_a_broken_picture_is_refused(port):
    client = DepthClient(f'http://127.0.0.1:{port}', 'wrong')
    assert client.ask(JPEG) is None and '401' in client.state
    good: dict = {'X-Auth-Token': 'right'}
    png = cv2.imencode('.png', np.zeros((640, 480, 3), np.uint8))[1].tobytes()
    huge = cv2.imencode('.jpg', np.zeros((2000, 1500), np.uint8))[1].tobytes()
    for path, body, headers in (('/depth', b'no picture', good), ('/depth', png, good), ('/depth', huge, good),
                                ('/other', JPEG, good), ('/depth', JPEG, {})):
        conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
        conn.request('POST', path, body, headers)
        assert conn.getresponse().status in (400, 401)
        conn.close()
    with pytest.raises(ValueError):
        depth_server.make_server('127.0.0.1', 0, '', lambda p: p)
