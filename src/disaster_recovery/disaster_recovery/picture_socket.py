"""Sends pictures to a web page over one WebSocket (RFC 6455), as far as this page needs it (#129).

A browser keeps at most six HTTP connections to one server. Endless picture streams in two or three open tabs take them
all, and then the stop command waits until one is free. A WebSocket is not counted among the six.
"""
import base64
import binascii
import hashlib
import select
import socket
import struct
from http.server import BaseHTTPRequestHandler
from typing import Any, Callable, Sequence, Union
from urllib.parse import urlsplit

GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11'
SEND_S, WAITING_BYTES = 5.0, 256 * 1024     # a slow page gets fewer pictures, not old ones


def _key_is_good(key: str) -> bool:
    try:
        return len(base64.b64decode(key, validate=True)) == 16
    except (binascii.Error, ValueError):
        return False


def refusal(headers) -> int:
    """0 when the request may become a WebSocket, else the HTTP status that says no.

    Other than for pictures and requests, a browser lets any web site open a WebSocket to this address: the page that
    asks must come from here."""
    key = headers.get('Sec-WebSocket-Key', '')
    if headers.get('Upgrade', '').lower() != 'websocket' or headers.get('Sec-WebSocket-Version') != '13' \
            or not _key_is_good(key):
        return 400
    origin = headers.get('Origin')
    return 403 if origin and urlsplit(origin).netloc.lower() != headers.get('Host', '').lower() else 0


def frame(data: Union[bytes, str]) -> bytes:
    """One whole message: a picture, or text."""
    kind, data = (b'\x81', data.encode()) if isinstance(data, str) else (b'\x82', data)
    n = len(data)
    size = bytes([n]) if n < 126 else b'\x7e' + struct.pack('!H', n) if n < 65536 else b'\x7f' + struct.pack('!Q', n)
    return kind + size + data


def _left(connection: socket.socket) -> bool:
    """The page never sends anything here but its goodbye; the end of a broken line is readable as well."""
    return bool(select.select([connection], [], [], 0)[0])


def send_pictures(handler: BaseHTTPRequestHandler, next_picture: Callable[[int, float], Sequence[Any]],
                  stopped: Callable[[], bool]) -> None:
    """Runs until the page leaves. next_picture(after, seconds) -> (number, JPEG or b'' when none came in time), and
    if there is a third one: text about that picture, which goes out just before it."""
    status, line = refusal(handler.headers), handler.connection
    handler.close_connection = True
    if status:
        handler.send_error(status)
        return
    line.settimeout(SEND_S)
    for level, option, value in ((socket.SOL_SOCKET, socket.SO_SNDBUF, WAITING_BYTES),
                                 (socket.IPPROTO_TCP, socket.TCP_NODELAY, 1),
                                 (socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1),     # a page that went without a word
                                 (socket.IPPROTO_TCP, socket.TCP_KEEPIDLE, 5),
                                 (socket.IPPROTO_TCP, socket.TCP_KEEPINTVL, 2),
                                 (socket.IPPROTO_TCP, socket.TCP_KEEPCNT, 3)):
        line.setsockopt(level, option, value)
    accept = base64.b64encode(hashlib.sha1((handler.headers['Sec-WebSocket-Key'] + GUID).encode()).digest()).decode()
    try:
        line.sendall(('HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
                      f'Sec-WebSocket-Accept: {accept}\r\n\r\n').encode())
        number = 0
        while not stopped():
            number, jpeg, *about = next_picture(number, 1.0)
            if _left(line):
                return
            if jpeg:
                line.sendall(b''.join(map(frame, (*about, jpeg))))
    except OSError:
        pass
