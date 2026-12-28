"""The server of the browser interface. start.bat is a shortcut that starts it with a double-click.

    python tools/ui.py            # opens http://127.0.0.1:8765
    python tools/ui.py --no-open  # only the server

A small web server for THIS computer only: it answers 127.0.0.1 and nobody on the network. Every run is a
separate program (tools/ui_worker.py), so showing pictures does not slow the driving.

Stopping the car: the Stop button, any key, closing the page, or closing the browser. If the page does not
ask for pictures for 2 seconds while the car is driven, the run is ended.
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import re
import shutil
import socket
import struct
import subprocess
import sys
import threading
import time
import webbrowser
from collections import OrderedDict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import cv2

ROOT = Path(__file__).resolve().parents[1]
PAGE = Path(__file__).resolve().parent / "ui_page" / "index.html"
RUNS, WORK = ROOT / "runs", ROOT / "runs" / "ui"
PORT = 8765
CAR = ("172.16.11.1", 554)  # the car's video, see racer/sources/live.py
PAGE_GONE_S = 2.0  # the page is silent for this long while the car is driven: stop
CLOSE_AFTER_S = 600.0  # started by start.bat and no page for this long: the server closes itself
MAX_UPLOAD = 4 << 30
SETTINGS = {"settings_dim.toml", "settings.toml", "settings_hard.toml", "v3.13"}
KEYS = {"SPACE", "g", "q", "w", "s", "e", "d", "[", "]"}
VIDEOS = {"overlay": "overlay.mp4", "original": "original.mp4", "above": "from_above.mp4"}


class Job:
    """The run that is going on now, or the last one."""

    def __init__(self, job: dict):
        self.mode, self.drives = job["mode"], bool(job.get("drive"))
        self.new = threading.Condition()
        self.n, self.jpeg, self.info = 0, b"", {}
        self.phase, self.result, self.map = "starting", None, None
        self.seen = time.monotonic()
        env = {**os.environ, "RACER_JOB": json.dumps(job), "PYTHONIOENCODING": "utf-8", "PYTHONUTF8": "1"}
        exe = Path(sys.executable)
        exe = exe.with_name("python.exe") if exe.name.lower() == "pythonw.exe" else exe
        with open(WORK / "worker.log", "ab") as log:
            self.p = subprocess.Popen([str(exe), str(Path(__file__).with_name("ui_worker.py"))], cwd=ROOT, env=env,
                                      stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log,
                                      creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        threading.Thread(target=self._read, daemon=True).start()
        if self.drives:
            threading.Thread(target=self._watch_page, daemon=True).start()

    @property
    def running(self) -> bool:
        return self.phase != "ended"

    def _read(self) -> None:
        def block() -> bytes:
            size = self.p.stdout.read(4)
            if len(size) < 4:
                raise EOFError
            return self.p.stdout.read(struct.unpack(">I", size)[0])

        try:
            while True:
                m, jpeg = json.loads(block()), block()
                with self.new:
                    kind = m.pop("type")
                    if kind == "frame":
                        self.info, self.jpeg, self.phase = m, jpeg, "running"
                    elif kind == "map":
                        self.map = m
                    elif kind == "saving":
                        self.phase = "saving"
                    elif kind in ("done", "error"):
                        self.result = {"kind": kind, **m}
                    self.n += 1
                    self.new.notify_all()
        except (EOFError, ValueError):
            pass
        self.p.wait()
        with self.new:
            self.result = self.result or {"kind": "error", "text": "The run ended without a result. Details are in runs/ui/worker.log."}
            self.phase = "ended"
            self.n += 1
            self.new.notify_all()

    def _watch_page(self) -> None:
        while self.running:
            if time.monotonic() - self.seen > PAGE_GONE_S:
                self.key("q")
                return
            time.sleep(0.1)

    def key(self, key: str) -> None:
        try:
            self.p.stdin.write((key + "\n").encode())
            self.p.stdin.flush()
        except (OSError, ValueError):
            pass
        if key == "q":
            threading.Thread(target=self._make_sure, daemon=True).start()

    def _make_sure(self) -> None:
        """Quit normally: the program stops the car and saves the files. Only if it hangs, end it."""
        if self.phase == "starting":  # still looking for the video: nothing drives and there is nothing to save
            wait = 3
        else:
            wait = 40
        try:
            self.p.wait(wait)
        except subprocess.TimeoutExpired:
            self.p.kill()

    def wait_frame(self, after: int) -> tuple[dict, bytes]:
        self.seen = time.monotonic()
        with self.new:
            if self.n <= after and self.running:
                self.new.wait(1.0)
            self.seen = time.monotonic()
            state = {"n": self.n, "mode": self.mode, "drives": self.drives, "phase": self.phase, **self.info}
            if not self.running:
                state["result"] = self.result
            return state, self.jpeg if self.n > after else b""


class Player:
    """Single pictures from recorded videos, for the page's own player: browsers do not play these MP4 files."""

    def __init__(self):
        self.lock = threading.Lock()
        self.open: OrderedDict = OrderedDict()  # path -> [capture, next frame, last picture]
        self.used = 0.0

    def frame(self, path: Path, n: int) -> bytes | None:
        with self.lock:
            self.used = time.monotonic()
            v = self.open.pop(path, None) or [cv2.VideoCapture(str(path)), 0, None]
            self.open[path] = v
            while len(self.open) > 3:
                self.open.popitem(last=False)[1][0].release()
            cap = v[0]
            if v[2] is not None and n == v[1] - 1:
                return v[2]
            if not 0 <= n - v[1] <= 45:
                cap.set(cv2.CAP_PROP_POS_FRAMES, n)
                v[1] = n
            while v[1] < n:
                if not cap.grab():
                    return None
                v[1] += 1
            ok, image = cap.read()
            if not ok:
                return None
            h, w = image.shape[:2]
            k = min(1.0, 960 / w, 960 / h)
            if k < 1:
                image = cv2.resize(image, (int(w * k), int(h * k)), interpolation=cv2.INTER_AREA)
            v[1], v[2] = n + 1, cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
            return v[2]

    def close(self, folder: Path | None = None) -> None:
        """Let go of the files of this folder (it is written again); None: of all files, if nobody looks at them now."""
        with self.lock:
            if folder is None and time.monotonic() - self.used < 5:
                return
            for path in [p for p in self.open if folder in (None, p.parent)]:
                self.open.pop(path)[0].release()


# ---------------------------------------------------------------- recordings

def run_folders() -> dict[str, tuple[str, Path]]:
    found = {}
    for kind, pattern in (("best", "car/good_runs/*"), ("car", "car/drive/*"), ("sim", "sim/ui/*"), ("video", "v*/*")):
        for f in RUNS.glob(pattern):
            if (f / "overlay.mp4").is_file():
                found[f.relative_to(RUNS).as_posix()] = (kind, f)
    return found


def _json(path: Path) -> dict:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def describe(run_id: str, kind: str, folder: Path) -> dict:
    s = _json(folder / "summary.json")
    stamp = re.search(r"(20\d{6})_(\d{6})", folder.name)
    when = time.mktime(time.strptime("".join(stamp.groups()), "%Y%m%d%H%M%S")) if stamp else folder.stat().st_mtime
    title, note = folder.name, ""
    if kind in ("best", "car"):
        title = "Watch only" if s.get("mode") == "watch" else "Real car"
        settings = folder / "settings.toml"
        if kind == "best":
            words = re.sub(r"^\d+_|_?20\d{6}_\d{6}", "", folder.name).replace("_", " ")
            title = words[:1].upper() + words[1:]
        elif settings.is_file():
            text = settings.read_text(encoding="utf-8-sig", errors="replace")
            hard = re.search(r"\[u_turn\][^\[]*?\n\s*enabled\s*=\s*true", text)
            weak = re.search(r"\n\s*min_contrast\s*=\s*30\b", text)
            title += ", hard track" if hard else ", easy track in weak light" if weak else ", easy track"
        stops = s.get("stops") or []
        note = stops[-1]["reason"] if stops else ""
    elif kind == "sim":
        name = folder.name[16:]
        title = "Simulator, real hard track" if name == "hard_track" else "Simulator, track " + name.replace("track", "")
        if "laps" in s:
            note = f"{s['laps']} laps" if s["laps"] != 1 else "1 lap"
        elif s.get("stopped"):
            note = "stopped by key"
    else:
        note = f"checked with {folder.parent.name}"
    return {"id": run_id, "kind": kind, "title": title, "when": when, "seconds": s.get("driving_seconds") or s.get("seconds"),
            "note": note, "videos": [k for k, n in VIDEOS.items() if (folder / n).is_file()]}


def details(run_id: str, kind: str, folder: Path) -> dict:
    d = describe(run_id, kind, folder)
    d["video"] = {}
    for k in d["videos"]:
        cap = cv2.VideoCapture(str(folder / VIDEOS[k]))
        d["video"][k] = {"fps": cap.get(cv2.CAP_PROP_FPS) or 25.0, "frames": int(cap.get(cv2.CAP_PROP_FRAME_COUNT))}
        cap.release()
    rows = []
    for name in ("race.csv", "commands.csv"):
        if (folder / name).is_file():
            with open(folder / name, newline="", encoding="utf-8") as f:
                rows = [(float(r["time"]), float(r["wheel"]), float(r["speed"])) for r in csv.DictReader(f)]
            break
    step = max(1, len(rows) // 900)
    d["chart"] = rows[::step]
    d["files"] = sorted(p.name for p in folder.iterdir() if p.is_file())
    d["folder"] = folder.relative_to(ROOT).as_posix()
    return d


# ---------------------------------------------------------------- the server

class App:
    def __init__(self):
        self.job: Job | None = None
        self.lock = threading.Lock()
        self.player = Player()
        self.seen = time.monotonic()

    def start(self, job: dict) -> str | None:
        """Checks the request and starts the run. Returns a problem in words, or None."""
        mode = job.get("mode")
        clean: dict = {"mode": mode}
        try:
            if mode == "sim":
                clean.update(seed=min(9999, max(0, int(job["seed"]))), seconds=min(300, max(5, float(job["seconds"]))))
            elif mode == "real":
                clean.update(seconds=min(300, max(5, float(job["seconds"]))))
            elif mode == "video":
                path = WORK / "videos" / Path(str(job["file"])).name
                if not path.is_file():
                    return "Choose a video first."
                clean["path"] = str(path)
            elif mode == "car":
                if job["settings"] not in SETTINGS:
                    return "Unknown settings."
                clean.update(settings=job["settings"], percent=min(110, max(60, int(job["percent"]))),
                             drive=job.get("drive") is True)
            else:
                return "Unknown kind of run."
        except (KeyError, TypeError, ValueError):
            return "Something is missing in this request."
        with self.lock:
            if self.job and self.job.running:
                return "Another run is still going on. Stop it first."
            if mode == "video":
                for f in RUNS.glob(f"v*/{Path(clean['path']).stem}"):
                    self.player.close(f)
            self.job = Job(clean)
        return None


app = App()


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *_):
        pass

    def reply(self, body: bytes | dict | list | None, kind: str = "application/json", code: int = 200, **headers) -> None:
        if not isinstance(body, (bytes, type(None))):
            body = json.dumps(body).encode()
        body = body or b""
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for k, v in headers.items():
            self.send_header(k.replace("_", "-"), v)
        self.end_headers()
        self.wfile.write(body)

    def allowed(self) -> bool:
        """Only our own page: another web site open in the browser must not be able to start the car."""
        port = self.server.server_address[1]
        ok = self.headers.get("Host") in (f"127.0.0.1:{port}", f"localhost:{port}")
        if self.command == "POST":
            ok = ok and self.headers.get("X-Racer") == "1"
        if not ok:
            self.close_connection = True
            self.reply({"error": "not allowed"}, code=403)
        app.seen = time.monotonic()
        return ok

    def do_GET(self):  # noqa: N802
        if not self.allowed():
            return
        try:
            self.get()
        except (ConnectionError, TimeoutError):
            pass

    def get(self) -> None:
        url = urlparse(self.path)
        q = {k: v[0] for k, v in parse_qs(url.query).items()}
        if url.path == "/":
            self.reply(PAGE.read_bytes(), "text/html; charset=utf-8")
        elif url.path == "/api/hello":
            self.reply({"app": "racer-ui"})
        elif url.path == "/api/live":
            job = app.job
            if job is None:
                self.reply({"phase": "none"})
                return
            state, jpeg = job.wait_frame(int(q.get("after", 0)))
            head = json.dumps(state).encode()
            self.reply(struct.pack(">I", len(head)) + head + jpeg, "application/octet-stream")
        elif url.path == "/api/map":
            self.reply(app.job.map if app.job and app.job.map else {})
        elif url.path == "/api/car":
            try:
                socket.create_connection(CAR, timeout=1.0).close()
                found = True
            except OSError:
                found = False
            self.reply({"found": found})
        elif url.path == "/api/runs":
            runs = [describe(i, k, f) for i, (k, f) in run_folders().items()]
            self.reply(sorted(runs, key=lambda r: -r["when"]))
        elif url.path in ("/api/run", "/api/frame", "/api/file"):
            run = run_folders().get(q.get("id", "")) if url.path != "/api/frame" else self.known(q.get("id", ""))
            if run is None:
                self.reply({"error": "This recording is not there any more."}, code=404)
            elif url.path == "/api/run":
                self.reply(details(q["id"], *run))
            elif url.path == "/api/frame":
                jpeg = app.player.frame(run[1] / VIDEOS[q["video"]], int(q["n"])) if q.get("video") in VIDEOS else None
                self.reply(jpeg, "image/jpeg", 200 if jpeg else 404)
            else:
                self.send_file(run[1] / Path(q.get("name", "")).name)
        else:
            self.reply({"error": "not found"}, code=404)

    @staticmethod
    def known(run_id: str) -> tuple[str, Path] | None:
        """Like run_folders()[run_id], without reading all folders for every picture."""
        folder = (RUNS / run_id).resolve()
        if RUNS.resolve() not in folder.parents or not (folder / "overlay.mp4").is_file():
            return None
        return "", folder

    def send_file(self, path: Path) -> None:
        if not path.is_file():
            self.reply({"error": "not found"}, code=404)
            return
        self.send_response(200)
        self.send_header("Content-Type", "application/octet-stream")
        self.send_header("Content-Length", str(path.stat().st_size))
        name = re.sub(r"[^\w.-]", "_", path.name, flags=re.ASCII)
        self.send_header("Content-Disposition", f'attachment; filename="{name}"')
        self.end_headers()
        with open(path, "rb") as f:
            shutil.copyfileobj(f, self.wfile)

    def do_POST(self):  # noqa: N802
        if not self.allowed():
            return
        url = urlparse(self.path)
        size = int(self.headers.get("Content-Length") or 0)
        if url.path == "/api/upload":
            self.upload(parse_qs(url.query).get("name", ["video.mp4"])[0], size)
            return
        try:
            body = json.loads(self.rfile.read(min(size, 100_000)) or b"{}")
        except ValueError:
            body = {}
        if url.path == "/api/start":
            problem = app.start(body)
            self.reply({"error": problem} if problem else {"ok": True}, code=409 if problem else 200)
        elif url.path == "/api/key":
            if app.job and app.job.running and body.get("key") in KEYS:
                app.job.key(body["key"])
            self.reply({"ok": True})
        elif url.path == "/api/folder":
            run = run_folders().get(str(body.get("id")))
            if run and hasattr(os, "startfile"):
                os.startfile(run[1])
            self.reply({"ok": bool(run)})
        else:
            self.reply({"error": "not found"}, code=404)

    def upload(self, name: str, size: int) -> None:
        name = re.sub(r"[^\w .()-]", "_", Path(name).name).strip(" .") or "video.mp4"
        if not 0 < size <= MAX_UPLOAD:
            self.close_connection = True
            self.reply({"error": "This file is empty or too large."}, code=413)
            return
        folder = WORK / "videos"
        folder.mkdir(parents=True, exist_ok=True)
        part = folder / f"{name}.{threading.get_ident()}.part"
        left = size
        try:
            with open(part, "wb") as f:
                while left:
                    data = self.rfile.read(min(left, 1 << 20))
                    if not data:
                        raise ConnectionError
                    f.write(data)
                    left -= len(data)
            part.replace(folder / name)
        except (ConnectionError, TimeoutError):
            return
        except OSError:
            self.close_connection = True
            self.reply({"error": "The video could not be saved. Is it still being checked, or is the disk full?"}, code=409)
            return
        finally:
            part.unlink(missing_ok=True)
        self.reply({"file": name})


def close_when_unused(server: ThreadingHTTPServer, hidden: bool) -> None:
    while not hidden or time.monotonic() - app.seen < CLOSE_AFTER_S or (app.job and app.job.running):
        time.sleep(5)
        app.player.close()  # an open file could not be deleted or moved
    server.shutdown()


def main() -> int:
    ap = argparse.ArgumentParser(description="Browser interface")
    ap.add_argument("--no-open", action="store_true", help="do not open the browser")
    ap.add_argument("--port", type=int, default=PORT)
    args = ap.parse_args()
    WORK.mkdir(parents=True, exist_ok=True)
    hidden = sys.stdout is None  # started by start.bat, without a terminal
    if hidden:
        sys.stdout = sys.stderr = open(WORK / "ui.log", "w", encoding="utf-8", buffering=1)
    address = f"http://127.0.0.1:{args.port}/"
    ThreadingHTTPServer.allow_reuse_address = False  # on Windows it would allow two servers on one port
    try:
        server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    except OSError:  # already open: only show the page again
        print(f"Already running: {address}")
        if not args.no_open:
            webbrowser.open(address)
        return 0
    server.daemon_threads = True
    print(f"The server is running: {address}\nTo close it, press Ctrl + C.", flush=True)
    if not args.no_open:
        webbrowser.open(address)
    threading.Thread(target=close_when_unused, args=(server, hidden), daemon=True).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if app.job and app.job.running:
            app.job.key("q")
            app.job._make_sure()
    return 0


if __name__ == "__main__":
    sys.exit(main())
