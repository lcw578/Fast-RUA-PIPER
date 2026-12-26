"""PiPER loopback dashboard. RGB subscriptions only, no ROS command publishers."""

import argparse
import json
import os
import time
from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Thread

import cv2

from .model import CAMS, settings
from .monitor import current, interrupt


@contextmanager
def cameras(config):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data

    from .ros import decode, streams

    frames = {}
    rclpy.init(args=[])
    node = rclpy.create_node("piper_console", enable_rosout=False, start_parameter_services=False)

    def receive(name, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if name in frames and 0 <= stamp - frames[name][0] < .075:
            return
        try:
            rgb = decode("rgb", msg)
            ok, jpg = cv2.imencode(".jpg", rgb[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 85])
            if ok:
                frames[name] = stamp, jpg.tobytes()
        except (ValueError, BufferError, cv2.error):
            frames.pop(name, None)

    for name, kind, topic, cls in streams(settings(config)):
        if kind == "rgb":
            node.create_subscription(cls, topic, lambda msg, cam=name: receive(cam, msg), qos_profile_sensor_data)
    worker = Thread(target=rclpy.spin, args=(node,), daemon=True)
    worker.start()
    try:
        yield frames
    finally:
        rclpy.try_shutdown()
        worker.join(timeout=2)
        node.destroy_node()


def serve(data, port, frames):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, code, body=b"", mime="text/plain", stamp=None):
            self.send_response(code)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Cross-Origin-Resource-Policy", "same-origin")
            self.send_header("Content-Security-Policy", "default-src 'self'; img-src 'self' blob:; "
                             "frame-ancestors 'none'; base-uri 'none'; form-action 'none'")
            if stamp:
                self.send_header("X-Frame-Time", str(stamp))
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def allowed(self):
            return self.headers.get("Host") in (f"127.0.0.1:{self.server.server_port}",
                                                f"localhost:{self.server.server_port}")

        def do_GET(self):
            if not self.allowed():
                return self.send(403)
            if self.path == "/api/state":
                task = current(data)
                images = []
                if task and task.get("episode"):
                    episode = Path(task["episode"]).resolve()
                    if episode.is_relative_to(data.resolve() / "runs"):
                        pictures = episode / "pictures"
                        if pictures.is_dir():
                            images = sorted(p.name for p in pictures.iterdir()
                                            if p.is_file() and p.suffix == ".jpg")[-18:]
                return self.send(200, json.dumps(dict(task=task, model_images=images)).encode(), "application/json")
            if self.path.startswith("/api/image?"):
                from urllib.parse import parse_qs, urlsplit

                task = current(data)
                name = parse_qs(urlsplit(self.path).query).get("name", [""])[0]
                if not task or name not in self._pictures(task):
                    return self.send(404)
                return self.send(200, (Path(task["episode"]) / "pictures" / name).read_bytes(), "image/jpeg")
            if self.path.startswith("/camera/"):
                name = self.path.removeprefix("/camera/")
                if name not in CAMS:
                    return self.send(404)
                stamp, jpeg = frames().get(name, (0, None))
                if not -.1 <= time.time() - stamp < .6:
                    return self.send(503)
                return self.send(200, jpeg, "image/jpeg", stamp)
            files = {"/": ("index.html", "text/html"), "/app.js": ("app.js", "text/javascript"),
                     "/style.css": ("style.css", "text/css")}
            if self.path not in files:
                return self.send(404)
            name, mime = files[self.path]
            return self.send(200, (Path(__file__).with_name("web") / name).read_bytes(), mime + "; charset=utf-8")

        def do_POST(self):
            if (not self.allowed() or not self.headers.get("Host")
                    or self.headers.get("Origin") != "http://" + self.headers["Host"]):
                return self.send(403)
            if self.path != "/api/stop":
                return self.send(404)
            accepted = interrupt(data, self.headers.get("X-PiPER-Task"))
            self.send(202 if accepted else 409)

        @staticmethod
        def _pictures(task):
            if not task or not task.get("episode"):
                return ()
            folder = Path(task["episode"]).resolve() / "pictures"
            try:
                return {p.name for p in folder.iterdir() if p.is_file() and p.suffix == ".jpg"}
            except OSError:
                return ()

    return ThreadingHTTPServer(("127.0.0.1", port), Handler)


def main():
    from .calibration import ARCHIVE

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--data", type=Path, default=Path(os.environ["FAST_RUA_PIPER_DATA"]))
    parser.add_argument("--config", type=Path)
    args = parser.parse_args()
    with cameras(args.config or args.data / ARCHIVE) as frames:
        with serve(args.data, args.port, lambda: frames) as server:
            print(f"PiPER console http://127.0.0.1:{server.server_port}/", flush=True)
            try:
                server.serve_forever()
            except KeyboardInterrupt:
                pass


if __name__ == "__main__":
    main()
