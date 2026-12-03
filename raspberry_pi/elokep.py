"""Élőkép a böngészőben (MJPEG): http://<a Pi IP-címe>:8080

A főprogram a frissit(kep) hívással adja át a legutóbbi (bejelölt) képet;
a böngésző folyamatosan a legfrissebbet mutatja. Nem kell hozzá semmi más,
csak egy böngésző a laptopon (a laptop és a Pi ugyanazon a hálózaton).
"""
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2

_OLDAL = b"""<!doctype html><html><head><meta charset="utf-8"><title>Robotcella - kamera</title>
<style>body{margin:0;background:#222;color:#ddd;font-family:sans-serif}
img{display:block;max-width:100%;margin:auto}p{text-align:center;margin:6px}</style></head>
<body><p>Robotcella l&aacute;t&oacute;rendszer &ndash; &eacute;l&otilde;k&eacute;p</p><img src="/stream"></body></html>"""


class Elokep:
    def __init__(self, port=8080):
        self._jpeg = None
        self._felt = threading.Condition()
        elo = self

        class Kezelo(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                if self.path.startswith("/stream"):
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=kep")
                    self.send_header("Cache-Control", "no-cache")
                    self.end_headers()
                    try:
                        while True:
                            with elo._felt:
                                elo._felt.wait(timeout=5)
                                jpeg = elo._jpeg
                            if jpeg is None:
                                continue
                            self.wfile.write(b"--kep\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                             + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
                    except (BrokenPipeError, ConnectionResetError):
                        return
                elif self.path.startswith("/kep.jpg") and elo._jpeg is not None:
                    self.send_response(200)
                    self.send_header("Content-Type", "image/jpeg")
                    self.end_headers()
                    self.wfile.write(elo._jpeg)
                else:
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.end_headers()
                    self.wfile.write(_OLDAL)

        self.szerver = ThreadingHTTPServer(("0.0.0.0", port), Kezelo)
        self.szerver.daemon_threads = True
        threading.Thread(target=self.szerver.serve_forever, name="elokep", daemon=True).start()

    def frissit(self, kep, minoseg=80):
        ok, buf = cv2.imencode(".jpg", kep, [cv2.IMWRITE_JPEG_QUALITY, minoseg])
        if ok:
            with self._felt:
                self._jpeg = buf.tobytes()
                self._felt.notify_all()
