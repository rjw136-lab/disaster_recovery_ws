#!/usr/bin/env python3
"""Guesses the depth of one camera picture on a computer with a GPU, for the web page's view from behind (#127).

  POST /depth   X-Auth-Token: <token>   body: JPEG  ->  160 x 120 depths in metres (float16, little endian), X-Shape

The web page works without this program: only the shape of things in front of the camera is missing then. Pictures are
answered and forgotten, nothing is written to disk. The token is read from DEPTH_TOKEN; without one the program does
not start. Model: Depth Anything V2 Metric Indoor Small (Apache-2.0).
"""
import argparse
import hmac
import io
import os
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Callable, Optional

import cv2
import numpy as np
from PIL import Image

MODEL = 'depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf'
ROWS, COLS = 160, 120
MAX_JPEG, MAX_PIXELS = 2 * 1024 * 1024, 2_000_000


def read_jpeg(body: bytes) -> Optional[np.ndarray]:
    """The picture, or None. The size is read before unpacking: a small file can hold a picture of many gigabytes."""
    try:
        with Image.open(io.BytesIO(body)) as head:
            if head.format != 'JPEG' or head.width * head.height > MAX_PIXELS:
                return None
    except (OSError, Image.DecompressionBombError):
        return None
    return cv2.imdecode(np.frombuffer(body, np.uint8), cv2.IMREAD_COLOR)


def make_server(address: str, port: int, token: str,
                predict: Callable[[np.ndarray], np.ndarray]) -> ThreadingHTTPServer:
    """predict: upright BGR picture -> depth in metres, ROWS x COLS."""
    if not token:
        raise ValueError('DEPTH_TOKEN is empty')
    one_at_a_time = threading.Lock()

    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'
        timeout = 30                                    # a silent connection does not hold its thread for ever

        def refuse(self, status: int) -> None:
            self.send_response(status)
            self.send_header('Content-Length', '0')
            self.send_header('Connection', 'close')     # the body was not read
            self.end_headers()
            self.close_connection = True

        def do_POST(self) -> None:
            if not hmac.compare_digest(self.headers.get('X-Auth-Token', '').encode(), token.encode()):
                return self.refuse(401)
            length = self.headers.get('Content-Length', '')
            if (self.path != '/depth' or not (length.isascii() and length.isdigit())
                    or not 0 < int(length) <= MAX_JPEG):
                return self.refuse(400)
            body = self.rfile.read(int(length))
            picture = read_jpeg(body) if len(body) == int(length) else None
            if picture is None:
                return self.refuse(400)
            if not one_at_a_time.acquire(timeout=1.0):
                return self.refuse(503)                 # the PC waits no longer than this either
            try:
                depth = predict(picture)
            finally:
                one_at_a_time.release()
            assert depth.shape == (ROWS, COLS)
            answer = depth.astype('<f2').tobytes()
            self.send_response(200)
            self.send_header('Content-Type', 'application/octet-stream')
            self.send_header('X-Shape', f'{ROWS}x{COLS}')
            self.send_header('Content-Length', str(len(answer)))
            self.end_headers()
            self.wfile.write(answer)

        def log_message(self, *args) -> None:           # five lines a second would only fill the disk
            pass

    server = ThreadingHTTPServer((address, port), Handler)
    server.daemon_threads = True                        # an open connection does not hold up the end of the program
    return server


def load_model(name: str) -> Callable[[np.ndarray], np.ndarray]:
    import torch
    from transformers import AutoModelForDepthEstimation
    net = AutoModelForDepthEstimation.from_pretrained(name).cuda().eval().half()
    mean = torch.tensor([0.485, 0.456, 0.406]).cuda()[:, None, None]
    std = torch.tensor([0.229, 0.224, 0.225]).cuda()[:, None, None]

    def predict(picture: np.ndarray) -> np.ndarray:
        with torch.inference_mode():
            x = torch.from_numpy(cv2.cvtColor(picture, cv2.COLOR_BGR2RGB)).cuda().permute(2, 0, 1).float() / 255
            x = torch.nn.functional.interpolate(((x - mean) / std)[None], (686, 518), mode='bicubic').half()
            z = net(x).predicted_depth[None].float()
            # Take single values: averaging a chair leg with the wall behind it would give a point between the two
            return torch.nn.functional.interpolate(z, (ROWS, COLS), mode='nearest-exact')[0, 0].cpu().numpy()

    predict(np.zeros((640, 480, 3), np.uint8))          # the first call is slow
    return predict


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--address', default='127.0.0.1',
                        help='address to listen on, e.g. the Tailscale address of this computer')
    parser.add_argument('--port', type=int, default=8790)
    parser.add_argument('--model', default=MODEL, help='name on Hugging Face or a local folder')
    args = parser.parse_args()
    server = make_server(args.address, args.port, os.environ.get('DEPTH_TOKEN', ''), load_model(args.model))
    print(f'depth server ready on http://{args.address}:{args.port}', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        server.server_close()


if __name__ == '__main__':
    main()
