#!/usr/bin/env python3
"""
picam_stream.py - live MJPEG stream from the Raspberry Pi camera.

Run on the Pi:     python3 picam_stream.py
Watch on laptop:   http://hexapod.local:8000/

Stop with Ctrl+C.
"""

import io
import socketserver
from http import server
from threading import Condition

from picamera2 import Picamera2
from picamera2.encoders import MJPEGEncoder
from picamera2.outputs import FileOutput

WIDTH, HEIGHT = 640, 480     # try 320, 240 if it lags
PORT = 8000

PAGE = f"""<html><head><title>Hexapod PiCam</title>
<meta name="viewport" content="width=device-width,initial-scale=1"></head>
<body style="margin:0;background:#111;text-align:center">
<img src="/stream.mjpg" style="width:100%;max-width:{WIDTH * 2}px">
</body></html>""".encode()


class FrameBuffer(io.BufferedIOBase):
    def __init__(self):
        self.frame = None
        self.condition = Condition()

    def write(self, buf):
        with self.condition:
            self.frame = buf
            self.condition.notify_all()


class Handler(server.BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path in ('/', '/index.html'):
            self.send_response(200)
            self.send_header('Content-Type', 'text/html')
            self.send_header('Content-Length', len(PAGE))
            self.end_headers()
            self.wfile.write(PAGE)
        elif self.path == '/stream.mjpg':
            self.send_response(200)
            self.send_header('Cache-Control', 'no-cache')
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=FRAME')
            self.end_headers()
            try:
                while True:
                    with output.condition:
                        output.condition.wait()
                        frame = output.frame
                    self.wfile.write(b'--FRAME\r\n')
                    self.send_header('Content-Type', 'image/jpeg')
                    self.send_header('Content-Length', len(frame))
                    self.end_headers()
                    self.wfile.write(frame)
                    self.wfile.write(b'\r\n')
            except (BrokenPipeError, ConnectionResetError):
                pass   # viewer closed the tab
        else:
            self.send_error(404)

    def log_message(self, *args):
        pass       # keep the terminal quiet


class Server(socketserver.ThreadingMixIn, server.HTTPServer):
    allow_reuse_address = True
    daemon_threads = True


picam = Picamera2()
picam.configure(picam.create_video_configuration(main={'size': (WIDTH, HEIGHT)}))
output = FrameBuffer()
picam.start_recording(MJPEGEncoder(), FileOutput(output))

print(f'PiCam streaming at http://hexapod.local:{PORT}/  (Ctrl+C to stop)')
try:
    Server(('', PORT), Handler).serve_forever()
except KeyboardInterrupt:
    pass
finally:
    picam.stop_recording()
