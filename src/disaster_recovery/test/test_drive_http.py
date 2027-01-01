"""V100 request handling is shared by the native HTTP server and the Python fallback. No models needed."""
import http.client
import json
import sys
import threading
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts' / 'server'))
import drive_view_server as view  # noqa: E402

CAMERA = {'width': 480, 'height': 640, 'fx': 530.0, 'fy': 530.0, 'cx': 239.5, 'cy': 319.5,
          'foot_from_cam': [[0, 0, 1, 0.07], [-1, 0, 0, 0], [0, -1, 0, 0.11]]}
PHOTO = json.dumps({'run': 'test-1', 'pose': [1, 2, 0], 'camera': CAMERA, 'stamp': 2, 'waited_s': 0.1})
STATE = b'{"run":"test-1","robot":[1,2,0]}'
JPEG = b'\xff\xd8\x00picture\xff\xd9'


def test_native_limits_age_and_photo_counts(monkeypatch, capsys):
    factory = Mock()
    monkeypatch.setitem(sys.modules, '_tb3_http', SimpleNamespace(Server=factory))
    monkeypatch.setattr(view, 'time', SimpleNamespace(monotonic=lambda: 1.5))
    rates = Mock()
    monkeypatch.setattr(view, 'Rates', lambda: rates)
    drawer = Mock()
    drawer.offer.return_value = {'stamp': 1, 'models': ['wide']}
    assert view.make_server('127.0.0.1', 0, 'right', drawer, prefer_native=True) is factory.return_value
    assert 'native HTTP server' in capsys.readouterr().out
    address, port, handle = factory.call_args.args
    assert (address, port) == ('127.0.0.1', 0)
    assert factory.call_args.kwargs == dict(max_clients=view.MAX_CALLERS, read_timeout=view.Server.READ_S,
                                            body_limit=view.MAX_JPEG)
    headers = {'x-auth-token': 'right', 'x-photo': PHOTO}
    assert handle('POST', '/photo', {}, JPEG, 1.) == (401, {}, b'')
    assert handle('GET', '/photo', headers, JPEG, 1.) == (501, {}, b'')
    for path, data in [('/photo', b''), ('/photo', bytes(view.MAX_JPEG + 1)), ('/other', STATE),
                       ('/picture', b'{}'), ('/names', STATE.ljust(view.MAX_STATE + 1))]:
        assert handle('POST', path, headers, data, 1.) == (400, {}, b'')
    assert drawer.mock_calls == []
    rates.sample.assert_not_called()
    status, reply, data = handle('POST', '/photo', headers, JPEG, 1.)
    assert (status, reply, json.loads(data)) == (202, {'Content-Type': 'application/json'}, drawer.offer.return_value)
    assert drawer.offer.call_args.args[4] == pytest.approx(0.6)
    rates.sample.assert_called_once_with(1.5, 'test-1', drawer.offer.return_value)


def test_missing_native_server_warns_and_falls_back(monkeypatch, capsys):
    monkeypatch.setitem(sys.modules, '_tb3_http', None)
    with view.make_server('127.0.0.1', 0, 'right', Mock(), prefer_native=True) as server:
        assert isinstance(server, view.Server)
        assert '_tb3_http' in capsys.readouterr().out


@pytest.mark.parametrize('native', [False, True])
def test_reuse_one_connection_for_photos_names_and_pictures(native):
    if native:
        module = pytest.importorskip('_tb3_http')
    drawer = Mock()
    drawer.offer.return_value = {}
    drawer.found.return_value = {'stamp': 2}
    drawer.picture.side_effect = [None, (JPEG, {'photos': 1}), RuntimeError('render failed')]
    server = view.make_server('127.0.0.1', 0, 'right', drawer, prefer_native=native)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    client = http.client.HTTPConnection('127.0.0.1', server.server_port, timeout=3)

    def post(path, data=STATE, token='right'):
        client.request('POST', path, data, {'X-Auth-Token': token, 'X-Photo': PHOTO})
        response = client.getresponse()
        return response.status, response.headers, response.read()

    try:
        if native:
            assert isinstance(server, module.Server)
        client.connect()
        line = client.sock
        assert post('/photo', JPEG)[::2] == (202, b'{}')
        assert drawer.offer.call_args.args[0] == JPEG
        assert post('/names')[::2] == (200, b'{"stamp": 2}')
        assert post('/picture')[::2] == (204, b'')
        status, headers, data = post('/picture')
        assert (status, headers['Content-Type'], json.loads(headers['X-View']), data) == (
            200, 'image/jpeg', {'photos': 1}, JPEG)
        assert client.sock is line
        status, headers, data = post('/picture')
        assert (status, headers['Connection'].lower(), data) == (503, 'close', b'')
        assert post('/names', token='wrong')[::2] == (401, b'')
        assert post('/names', STATE.ljust(view.MAX_STATE + 1))[::2] == (400, b'')
        drawer.found.assert_called_once_with('test-1')
    finally:
        client.close()
        server.shutdown()
        server.server_close()
        thread.join(3)
    assert not thread.is_alive()
