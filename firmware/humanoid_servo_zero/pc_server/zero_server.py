"""Serve the pages for servo zero (/), stand and limits (/setup), leg movement (/legs), moves (/moves)
and all settings (/settings) from this PC and pass their requests to the ESP32. The moves are files in
moves/ here; the ESP32 gets a move when it is played.

    python zero_server.py                  join the Wi-Fi, find the board, open the page
    python zero_server.py --lan            also let phones on the same network open it
    python zero_server.py --robot 1.2.3.4  skip the search
    python zero_server.py --no-wifi        leave this PC's Wi-Fi alone

Network name and password come from ../wifi_secrets.h, the file the ESP32 sketch uses.
Needs Python 3.10+ and no packages. Stop with Ctrl+C. The board switches its servos off by
itself 30 s after the page or this server is gone.
"""
from __future__ import annotations

import argparse
import http.client
import json
import re
import socket
import subprocess
import sys
import tempfile
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from xml.sax.saxutils import escape

HERE = Path(__file__).resolve().parent
SECRETS = HERE.parent / "wifi_secrets.h"
FIND_PORT = 4212
FIND_QUERY, FIND_REPLY = b"KICKER-ZERO?", b"KICKER-ZERO"
BOARD_TIMEOUT_S = 1.0
BOARD_SAVE_TIMEOUT_S = 3.0          # settings are written to flash before the answer
MOVES = HERE / "moves"
MOVE_NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9 _-]{0,22}")
MAX_BODY = 100_000
PAGES = {"/": "index.html", "/setup": "setup.html", "/legs": "legs.html", "/moves": "moves.html", "/settings": "settings.html"}
BOARD_GET = {"/state": "/state", "/config": "/config", "/leg": "/leg", "/settings.json": "/settings"}
LOST_AFTER = 5                      # failed requests in a row before searching again

PROFILE = """<?xml version="1.0"?>
<WLANProfile xmlns="http://www.microsoft.com/networking/WLAN/profile/v1">
<name>{ssid}</name><SSIDConfig><SSID><name>{ssid}</name></SSID></SSIDConfig>
<connectionType>ESS</connectionType><connectionMode>manual</connectionMode>
<MSM><security><authEncryption><authentication>WPA2PSK</authentication><encryption>AES</encryption>
<useOneX>false</useOneX></authEncryption><sharedKey><keyType>passPhrase</keyType>
<protected>false</protected><keyMaterial>{password}</keyMaterial></sharedKey></security></MSM>
</WLANProfile>"""


def read_secrets() -> tuple[str, str]:
    text = SECRETS.read_text(encoding="utf-8")
    found = dict(re.findall(r'^\s*#define\s+(WIFI_SSID|WIFI_PASSWORD)\s+"(.*)"', text, re.M))
    return found["WIFI_SSID"], found["WIFI_PASSWORD"]


def netsh(*args: str) -> tuple[int, str]:
    r = subprocess.run(["netsh", "wlan", *args], capture_output=True, text=True, errors="replace")
    return r.returncode, (r.stdout + r.stderr).strip()


def current_ssid() -> str | None:
    """Network this PC is on, or None if Windows does not say (it may need location access)."""
    m = re.search(r"^\s*SSID\s*:\s*(.*?)\s*$", netsh("show", "interfaces")[1], re.M)
    return m.group(1) if m else None


def join_wifi(ssid: str, password: str) -> None:
    if current_ssid() == ssid:
        print(f"This PC is already on {ssid}")
        return
    with tempfile.TemporaryDirectory() as d:        # the password is on disk only for this call
        xml = Path(d) / "wifi.xml"
        xml.write_text(PROFILE.format(ssid=escape(ssid), password=escape(password)), encoding="utf-8")
        code, out = netsh("add", "profile", f"filename={xml}", "user=current")
    if code != 0:                                   # Windows may already hold this network under another scope
        print(f"Using the saved Windows profile for {ssid}")
    code, out = netsh("connect", f"name={ssid}", f"ssid={ssid}")
    if code != 0:
        print(f"Could not join {ssid}: {out}\nJoin it by hand in the Windows Wi-Fi menu. Continuing.")
        return
    for _ in range(20):
        if current_ssid() == ssid:
            print(f"This PC joined {ssid}")
            return
        time.sleep(0.5)
    print(f"Asked Windows to join {ssid}, but could not confirm it. Check the Wi-Fi menu.")


def read_moves() -> list[dict]:
    """All move files. The file name is the name of the move; damaged files are reported, not served."""
    out = []
    for f in sorted(MOVES.glob("*.json")):
        try:
            m = json.loads(f.read_text(encoding="utf-8"))
            if not isinstance(m, dict) or not isinstance(m.get("keys"), list):
                raise ValueError("no keys")
            out.append({**m, "name": f.stem})
        except (OSError, ValueError) as e:
            print(f"Skipped {f.name}: {e}")
    return out


def write_move(body: bytes) -> None:
    m = json.loads(body)
    name, keys, kind = m["name"], m["keys"], m["kind"]
    if not isinstance(name, str) or not MOVE_NAME.fullmatch(name) or name != name.strip():
        raise ValueError("The name may have up to 23 letters, digits, spaces, _ and -.")
    width = {"joint": 11, "foot": 7}.get(kind)
    if width is None or not isinstance(keys, list) or not keys or any(not isinstance(k, list) or len(k) != width for k in keys):
        raise ValueError("The table of the move is not complete.")
    if any(v is not None and (isinstance(v, bool) or not isinstance(v, (int, float))) for k in keys for v in k):
        raise ValueError("The table of the move holds something that is not a number.")
    head = {"name": name, "kind": kind, **{k: m[k] for k in ("scale", "dx", "dh", "hip", "one") if k in m}}
    rows = ",\n  ".join(json.dumps(k) for k in keys)
    MOVES.mkdir(exist_ok=True)
    tmp = MOVES / f"{name}.tmp"
    tmp.write_text(json.dumps(head)[:-1] + ', "keys": [\n  ' + rows + "\n]}\n", encoding="utf-8")
    tmp.replace(MOVES / f"{name}.json")


def delete_move(body: bytes) -> None:
    name = json.loads(body)["name"]
    if not isinstance(name, str) or not MOVE_NAME.fullmatch(name):
        raise ValueError("Unknown move.")
    (MOVES / f"{name}.json").replace(MOVES / f"{name}.deleted")     # kept, rename it to get the move back


class Board:
    """Address of the ESP32, searched again when it stops answering."""

    def __init__(self, fixed: str | None) -> None:
        self.fixed = fixed is not None
        self.addr = fixed
        self.fails = 0
        self.lock = threading.Lock()

    def search_forever(self) -> None:
        while not self.fixed:
            if self.addr is None and (ip := self.search_once()):
                print(f"Board found at {ip}")
                with self.lock:
                    self.addr, self.fails = ip, 0
            time.sleep(0.5)

    @staticmethod
    def search_once() -> str | None:
        # Broadcast from every network card: Windows otherwise picks only one of them.
        try:
            local = socket.gethostbyname_ex(socket.gethostname())[2]
        except OSError:
            local = []
        socks: list[socket.socket] = []
        try:
            for ip in [*local, ""]:
                s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                socks.append(s)
                try:
                    s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
                    s.bind((ip, 0))
                    s.settimeout(0.4)
                    s.sendto(FIND_QUERY, ("255.255.255.255", FIND_PORT))
                except OSError:
                    continue
            for s in socks:
                try:
                    data, (ip, _) = s.recvfrom(64)
                    if data == FIND_REPLY:
                        return ip
                except OSError:
                    continue
        finally:
            for s in socks:
                s.close()
        return None

    def request(self, method: str, path: str, body: bytes | None = None) -> tuple[int, str, bytes] | None:
        addr = self.addr
        if addr is None:
            return None
        con = http.client.HTTPConnection(addr, timeout=BOARD_TIMEOUT_S if body is None else BOARD_SAVE_TIMEOUT_S)
        try:
            con.request(method, path, body)
            r = con.getresponse()
            answer = r.status, r.getheader("Content-Type", "text/plain"), r.read()
            with self.lock:
                self.fails = 0
            return answer
        except (OSError, http.client.HTTPException):
            with self.lock:
                self.fails += 1
                if self.fails >= LOST_AFTER and not self.fixed and self.addr == addr:
                    print("Board stopped answering, searching again")
                    self.addr = None
            return None
        finally:
            con.close()


class Server(ThreadingHTTPServer):
    # On Windows, address reuse would let a second copy start on the same port unnoticed.
    allow_reuse_address = sys.platform != "win32"


def make_handler(board: Board, ssid: str) -> type[BaseHTTPRequestHandler]:
    class Handler(BaseHTTPRequestHandler):
        def send(self, code: int, kind: str, body: bytes) -> None:
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def forward(self, method: str, path: str, body: bytes | None = None) -> None:
            r = board.request(method, path, body)
            if r is None:
                text = (f"The board at {board.addr} did not answer." if board.addr else
                        f"Looking for the board on {ssid}. Is it powered, and are it and this PC on the same network?")
                self.send(503, "text/plain; charset=utf-8", text.encode())
            else:
                self.send(*r)

        def do_GET(self) -> None:
            if self.path in PAGES:
                self.send(200, "text/html; charset=utf-8", (HERE / PAGES[self.path]).read_bytes())
            elif self.path in BOARD_GET:
                self.forward("GET", BOARD_GET[self.path])
            elif self.path == "/moves.json":
                self.send(200, "application/json", json.dumps(read_moves()).encode())
            else:
                self.send(404, "text/plain", b"not found")

        def do_POST(self) -> None:
            # A web page from another site must not be able to move the servos.
            origin = self.headers.get("Origin")
            if origin is not None and origin != f"http://{self.headers.get('Host')}":
                self.send(403, "text/plain", b"wrong origin")
                return
            size = self.headers.get("Content-Length") or "0"
            if not size.isdigit() or int(size) > MAX_BODY:
                self.close_connection = True
                self.send(413, "text/plain", b"too long")
                return
            body = self.rfile.read(int(size))
            if self.path.startswith(("/cmd?", "/leg?")):
                self.forward("POST", self.path)
            elif self.path in ("/settings", "/wifi") or self.path.startswith("/move?"):
                self.forward("POST", self.path, body)
            elif self.path in ("/moves/save", "/moves/delete"):
                try:
                    (write_move if self.path.endswith("save") else delete_move)(body)
                    self.send(200, "text/plain; charset=utf-8", b"ok")
                except (ValueError, KeyError, TypeError) as e:
                    self.send(400, "text/plain; charset=utf-8", str(e).encode())
                except OSError as e:
                    self.send(500, "text/plain; charset=utf-8", f"The file could not be written: {e.strerror}".encode())
            else:
                self.send(404, "text/plain", b"not found")

        def log_message(self, *args: object) -> None:
            pass

    return Handler


def main() -> int:
    ap = argparse.ArgumentParser(description="Servo zero page, served from this PC")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--robot", help="board address, skips the search")
    ap.add_argument("--lan", action="store_true", help="let other devices on the network open the page")
    ap.add_argument("--no-wifi", action="store_true", help="do not change this PC's Wi-Fi")
    ap.add_argument("--no-browser", action="store_true")
    args = ap.parse_args()

    try:
        ssid, password = read_secrets()
    except (OSError, KeyError):
        print(f"Create {SECRETS} from wifi_secrets.example.h first")
        return 1
    board = Board(args.robot)
    try:
        server = Server(("0.0.0.0" if args.lan else "127.0.0.1", args.port), make_handler(board, ssid))
    except OSError as e:
        print(f"Port {args.port} is not free ({e}). Is the server already running? Otherwise use --port.")
        return 1
    if sys.platform == "win32" and not args.no_wifi:
        join_wifi(ssid, password)
    threading.Thread(target=board.search_forever, daemon=True).start()

    url = f"http://127.0.0.1:{args.port}"
    print(f"Page: {url}   (Ctrl+C stops the server)", flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("Stopped. The servos switch off within 30 s.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
