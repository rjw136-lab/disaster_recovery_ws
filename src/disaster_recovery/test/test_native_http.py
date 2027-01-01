"""Loopback contracts for both native HTTP listeners. No ROS publisher or robot is required."""
import http.client
import importlib.util
import socket
import subprocess
import sys
import threading
import time

import pytest


@pytest.mark.parametrize('first, second', [
    ('disaster_recovery._tb3_http', '_tb3_http'),
    ('_tb3_http', 'disaster_recovery._tb3_http'),
])
def test_native_aliases_share_server_and_exit_cleanly(first, second):
    spec = importlib.util.find_spec('_tb3_http')
    if spec is None and importlib.util.find_spec('disaster_recovery') is not None:
        spec = importlib.util.find_spec('disaster_recovery._tb3_http')
    if spec is None:
        pytest.skip('native HTTP extension not built')
    # Load the exact same shared object twice. Shutdown failures can occur after pytest exits.
    code = """
import importlib.util
import sys

def load(name):
    spec = importlib.util.spec_from_file_location(name, sys.argv[1])
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module

assert load(sys.argv[2]).Server is load(sys.argv[3]).Server
"""
    result = subprocess.run([sys.executable, '-c', code, spec.origin, first, second],
                            capture_output=True, text=True, timeout=10)
    assert result.returncode == 0, result.stderr


def test_native_connection_and_shutdown():
    native = pytest.importorskip("_tb3_http")
    calls = []

    def reply(method, path, headers, body, received):
        assert received <= time.monotonic()
        calls.append((method, path, body, headers['host']))
        return 200, {'X-Test': 'OK'}, body

    server = native.Server('127.0.0.1', 0, reply, max_clients=4, read_timeout=.5, body_limit=12)
    worker = threading.Thread(target=server.serve_forever, daemon=True)
    worker.start()
    conn = http.client.HTTPConnection('127.0.0.1', server.server_port, timeout=2)
    try:
        for data in (b'one', b'two'):
            conn.request('POST', '/test', data)
            response = conn.getresponse()
            assert response.getheader('X-Test') == 'OK' and response.read() == data
            assert conn.sock is not None
        conn.request('POST', '/test', b'.' * 13)
        assert conn.getresponse().status == 400
        assert len(calls) == 2
        with socket.create_connection(('127.0.0.1', server.server_port), timeout=2) as slow:
            slow.sendall(b'GET ')
            assert slow.recv(1) == b''
    finally:
        conn.close()
        server.shutdown()
        server.server_close()
        worker.join(2)
        assert not worker.is_alive()
