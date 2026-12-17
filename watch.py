"""Картинка с камеры в браузере, без полётника.

Запуск на плате: python3 watch.py
Адрес: http://10.222.220.246:8080/
"""

from __future__ import annotations

import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = (
    "rtsp_transport;tcp|fflags;nobuffer|flags;low_delay|max_delay;500000"
)

import cv2

URL = "rtsp://192.168.144.25:8554/main.264"
PORT = 8080

latest = {"jpg": b"", "seq": 0}
cond = threading.Condition()


def grab() -> None:
    cap = cv2.VideoCapture(URL, cv2.CAP_FFMPEG)
    if not cap.isOpened():
        raise SystemExit(f"поток не открылся: {URL}")
    while True:
        ok, frame = cap.read()
        if not ok or frame is None:
            time.sleep(0.05)
            continue
        ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 60])
        if not ok:
            continue
        with cond:
            latest["jpg"] = bytes(buf)
            latest["seq"] += 1
            cond.notify_all()


PAGE = """<!doctype html><meta charset=utf-8>
<body style="margin:0;background:#111">
<img id=v style="width:100%">
<script>
const img = document.getElementById("v");
let seq = 0, prev = "";
async function loop() {
  try {
    const r = await fetch("/frame.jpg?after=" + seq, {cache: "no-store"});
    seq = Number(r.headers.get("X-Seq") || seq);
    const u = URL.createObjectURL(await r.blob());
    img.src = u;
    if (prev) URL.revokeObjectURL(prev);
    prev = u;
  } catch (e) {
    await new Promise(s => setTimeout(s, 300));
  }
  loop();
}
loop();
</script>
""".encode()


class Handler(BaseHTTPRequestHandler):
    def do_GET(self) -> None:
        if self.path.startswith("/frame.jpg"):
            after = 0
            if "after=" in self.path:
                try:
                    after = int(self.path.split("after=", 1)[1].split("&", 1)[0])
                except ValueError:
                    after = 0
            deadline = time.monotonic() + 2
            with cond:
                while latest["seq"] <= after and time.monotonic() < deadline:
                    cond.wait(timeout=0.2)
                jpg, seq = latest["jpg"], latest["seq"]
            if not jpg:
                self.send_error(503)
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Seq", str(seq))
            self.send_header("Content-Length", str(len(jpg)))
            self.end_headers()
            self.wfile.write(jpg)
            return
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(PAGE)))
        self.end_headers()
        self.wfile.write(PAGE)

    def log_message(self, fmt: str, *args) -> None:
        return


def main() -> None:
    threading.Thread(target=grab, daemon=True).start()
    print(f"картинка: http://10.222.220.246:{PORT}/")
    ThreadingHTTPServer(("0.0.0.0", PORT), Handler).serve_forever()


if __name__ == "__main__":
    main()
