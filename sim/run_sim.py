"""Desk arm simulator: builds the real arm code for the PC, runs it, and
serves a 3D view with a virtual controller at http://127.0.0.1:8765

    python sim/run_sim.py              build if needed, start, open the browser
    python sim/run_sim.py --build      only build
    python sim/run_sim.py --no-browser
    python sim/run_sim.py --port 9000

Standard library only. Needs g++ (MinGW-w64, for example WinLibs).
"""
import argparse
import glob
import os
import queue
import shutil
import subprocess
import sys
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(SIM_DIR)
CORE_DIR = os.path.join(ROOT, "esphome", "components", "desk_arm")
# The arm code without its ESP32 and ESPHome parts.
CORE = ["config", "kinematics", "motion", "robot", "console"]
BUILD_DIR = os.path.join(SIM_DIR, "build")
EXE = os.path.join(BUILD_DIR, "arm_sim.exe" if os.name == "nt" else "arm_sim")
VIEWER = os.path.join(SIM_DIR, "viewer.html")
INSTALL_GXX = "Install g++ with:\n  winget install BrechtSanders.WinLibs.POSIX.UCRT\nthen run this again."


# ---------------------------------------------------------------------------
# Build
# ---------------------------------------------------------------------------
def find_gxx():
    # A WinLibs one first: the g++ on the PATH may be an old one from another program.
    # winget puts its command links in the first place; this window's PATH may not know it yet.
    for pattern in [r"%LOCALAPPDATA%\Microsoft\WinGet\Links\g++.exe",
                    r"%LOCALAPPDATA%\Microsoft\WinGet\Packages\BrechtSanders.WinLibs*\mingw64\bin\g++.exe",
                    r"C:\msys64\ucrt64\bin\g++.exe", r"C:\msys64\mingw64\bin\g++.exe"]:
        hits = glob.glob(os.path.expandvars(pattern))
        if hits:
            return hits[0]
    return shutil.which("g++")


def sources():
    return [os.path.join(CORE_DIR, n + ".cpp") for n in CORE] + [os.path.join(SIM_DIR, "sim_main.cpp")]


def needs_build():
    if not os.path.exists(EXE):
        return True
    deps = sources() + glob.glob(os.path.join(CORE_DIR, "*.h"))
    exe_time = os.path.getmtime(EXE)
    return any(os.path.getmtime(p) > exe_time for p in deps)


def build(force=False):
    if not force and not needs_build():
        return True
    gxx = find_gxx()
    if not gxx:
        print("ERROR: g++ not found. " + INSTALL_GXX)
        return False
    os.makedirs(BUILD_DIR, exist_ok=True)
    cmd = [gxx, "-std=gnu++17", "-O2", "-Wall", "-I", CORE_DIR, *sources(), "-o", EXE, "-static"]
    if os.name == "nt":
        cmd.append("-lwinmm")
    print("Building simulator ...")
    env = dict(os.environ)
    env["PATH"] = os.path.dirname(gxx) + os.pathsep + env.get("PATH", "")
    result = subprocess.run(cmd, env=env)
    if result.returncode != 0:
        print("ERROR: build failed with " + gxx + "\nIt may be too old. " + INSTALL_GXX)
        return False
    print("Built", os.path.relpath(EXE, ROOT))
    return True


# ---------------------------------------------------------------------------
# Running firmware process and fan-out to browsers
# ---------------------------------------------------------------------------
class Board:
    def __init__(self):
        self.lock = threading.Lock()
        self.proc = None
        self.clients = []
        self.history = []  # recent serial lines for new browser tabs

    def start(self):
        env = dict(os.environ, SIM_FLASH_DIR=BUILD_DIR)
        self.proc = subprocess.Popen([EXE], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     text=True, bufsize=1, env=env, cwd=BUILD_DIR)
        threading.Thread(target=self._pump, args=(self.proc,), daemon=True).start()

    def reset(self):
        """Like pressing the board's EN button: the firmware restarts, flash is kept."""
        with self.lock:
            old = self.proc
            self.proc = None
        if old:
            old.kill()
            old.wait()
        self.broadcast("#RESET")
        self.start()

    def send(self, line):
        with self.lock:  # one whole line at a time: every browser request has its own thread
            proc = self.proc
            if not proc or proc.poll() is not None:
                return
            proc.stdin.write(line.strip() + "\n")
            proc.stdin.flush()
        if not line.startswith("#pad"):  # 20 a second would bury the log
            self.broadcast("> " + line.strip())

    def _pump(self, proc):
        for line in proc.stdout:
            self.broadcast(line.rstrip("\n"))
        if self.proc is proc:
            self.broadcast("#EXITED")

    def broadcast(self, line):
        with self.lock:
            if not line.startswith("@"):
                self.history = (self.history + [line])[-200:]
            for q in list(self.clients):
                try:
                    q.put_nowait(line)
                except queue.Full:
                    pass

    def subscribe(self):
        q = queue.Queue(maxsize=2000)
        with self.lock:
            for line in self.history:
                q.put_nowait(line)
            self.clients.append(q)
        return q

    def unsubscribe(self, q):
        with self.lock:
            if q in self.clients:
                self.clients.remove(q)


BOARD = Board()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            with open(VIEWER, "rb") as f:
                body = f.read()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/events":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            q = BOARD.subscribe()
            try:
                while True:
                    try:
                        line = q.get(timeout=10)
                        self.wfile.write(("data: " + line + "\n\n").encode())
                    except queue.Empty:
                        self.wfile.write(b": keepalive\n\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass
            finally:
                BOARD.unsubscribe(q)
        else:
            self.send_error(404)

    def do_POST(self):
        length = int(self.headers.get("Content-Length", 0))
        body = self.rfile.read(length).decode("utf-8", "replace")
        if self.path == "/cmd":
            for line in body.splitlines():
                if line.strip():
                    BOARD.send(line)
        elif self.path == "/reset":
            BOARD.reset()
        else:
            self.send_error(404)
            return
        self.send_response(204)
        self.end_headers()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--build", action="store_true", help="only build, then exit")
    ap.add_argument("--rebuild", action="store_true", help="build even if nothing changed")
    ap.add_argument("--no-browser", action="store_true")
    args = ap.parse_args()

    if not build(force=args.rebuild or args.build):
        sys.exit(1)
    if args.build:
        return

    BOARD.start()
    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    server.daemon_threads = True
    url = f"http://127.0.0.1:{args.port}"
    print(f"Simulator running at {url}  (Ctrl+C to stop)", flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if BOARD.proc:
            BOARD.proc.kill()


if __name__ == "__main__":
    main()
