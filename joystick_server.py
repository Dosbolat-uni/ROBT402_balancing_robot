#!/usr/bin/env python3
"""Phone joystick bridge for the ROBT402 self-balancing robot (Task S3).

  phone browser --(WebSocket /ws, port 8080)--> this server --(UDP 127.0.0.1:5005)--> balance_robot
  phone browser <-----(status lines "S ...")---- this server <-------(UDP reply)------ balance_robot

Pure Python standard library (no pip packages). Run it next to balance_robot:
    python3 web/joystick_server.py            then open  http://<pi-address>:8080  on the phone

Phone -> robot messages (text):
    J <x> <y>                      joystick, x = turn, y = forward/back, each -1..1, sent at 20 Hz
    ARM | OFF | ESTOP | RESUME | ZERO
    <setting> <number>             live tuning, e.g. "kp 20", "vmax 0.3", "trim 0.1" (balance_robot checks it)
    SAVE                           write the current settings to robot.conf
    GETPARAMS                      ask for the current settings
Robot -> phone lines: "S ..." status (5 Hz), "P name value ..." settings, "M text" messages.
Safety: the joystick only sets references inside balance_robot (speed, limited to vmax and ramped with
amax, and turn). If the phone stops sending for 0.5 s, balance_robot ramps them to zero and keeps
balancing. When a phone disconnects, this server also sends "J 0 0" right away.
balance_robot only accepts UDP from this Pi by default, so run this bridge on the robot (or start
balance_robot with --udp-any and pass --robot-host here).
"""
import argparse
import base64
import hashlib
import os
import re
import socket
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
SIMPLE_CMDS = {"ARM", "OFF", "ESTOP", "RESUME", "ZERO", "SAVE", "GETPARAMS"}
# "<setting> <number>": any setting name; balance_robot checks the name and range itself
SETTING_NAME = re.compile(r"^[A-Za-z][A-Za-z0-9_]{0,15}$")
HERE = os.path.dirname(os.path.abspath(__file__))


class WsClient:
    """Minimal RFC 6455 server-side connection (text frames, ping/pong, close)."""

    def __init__(self, rfile, conn, peer):
        self.rfile, self.conn, self.peer = rfile, conn, peer
        self.wlock = threading.Lock()
        self.last_joy = 0.0

    def _read(self, n):
        data = self.rfile.read(n)
        if data is None or len(data) < n:
            raise ConnectionError("client closed")
        return data

    def recv(self):
        """Return the next text message, or None when the client closes."""
        while True:
            b1, b2 = self._read(2)
            opcode, masked, length = b1 & 0x0F, b2 & 0x80, b2 & 0x7F
            if length == 126:
                length = struct.unpack(">H", self._read(2))[0]
            elif length == 127:
                length = struct.unpack(">Q", self._read(8))[0]
            if length > 65536:
                raise ConnectionError("frame too large")
            mask = self._read(4) if masked else b"\x00\x00\x00\x00"
            data = bytearray(self._read(length))
            for i in range(length):
                data[i] ^= mask[i % 4]
            if opcode == 0x8:                       # close
                self.send_frame(0x8, bytes(data[:2]))
                return None
            if opcode == 0x9:                       # ping -> pong
                self.send_frame(0xA, bytes(data))
                continue
            if opcode in (0x1, 0x0):                # text (browsers do not fragment tiny messages)
                return data.decode("utf-8", errors="replace")
            # binary / pong: ignore

    def send_frame(self, opcode, payload):
        n = len(payload)
        header = bytes([0x80 | opcode]) + (bytes([n]) if n < 126 else bytes([126]) + struct.pack(">H", n))
        with self.wlock:
            self.conn.sendall(header + payload)

    def send_text(self, text):
        self.send_frame(0x1, text.encode("utf-8"))


class Bridge:
    """Forwards phone commands to balance_robot over UDP and broadcasts its status to all phones."""

    def __init__(self, robot_host, robot_port):
        self.robot = (robot_host, robot_port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", 0))
        self.sock.settimeout(0.5)
        self.clients = set()
        self.lock = threading.Lock()
        threading.Thread(target=self._rx_loop, daemon=True).start()
        threading.Thread(target=self._keepalive_loop, daemon=True).start()

    def send(self, line):
        try:
            self.sock.sendto((line + "\n").encode(), self.robot)
        except OSError as e:
            print("[bridge] UDP send failed:", e)

    def add(self, c):
        with self.lock:
            self.clients.add(c)
            n = len(self.clients)
        print(f"[bridge] phone connected from {c.peer} ({n} connected)")
        self.send("GETPARAMS")                       # fill the phone's settings panel
        if n > 1:
            print("[bridge] WARNING: more than one phone connected - both can drive the robot")

    def remove(self, c):
        with self.lock:
            self.clients.discard(c)
            n = len(self.clients)
        self.send("J 0 0")                           # stop driving immediately when a phone leaves
        print(f"[bridge] phone {c.peer} disconnected ({n} connected)")

    def broadcast(self, text):
        with self.lock:
            clients = list(self.clients)
        for c in clients:
            try:
                c.send_text(text)
            except OSError:
                pass                                 # its own reader thread will clean it up

    def handle(self, msg, client):
        parts = msg.strip().split()
        if not parts:
            return
        cmd = parts[0].upper()
        try:
            if cmd == "J" and len(parts) == 3:
                x = max(-1.0, min(1.0, float(parts[1])))
                y = max(-1.0, min(1.0, float(parts[2])))
                client.last_joy = time.time()
                self.send(f"J {x:.3f} {y:.3f}")
            elif cmd in SIMPLE_CMDS and len(parts) == 1:
                print(f"[bridge] {client.peer}: {cmd}")
                self.send(cmd)
            elif cmd not in SIMPLE_CMDS and SETTING_NAME.match(parts[0]) and len(parts) == 2:
                value = float(parts[1])
                print(f"[bridge] {client.peer}: {cmd} {value:g}")
                self.send(f"{cmd} {value:g}")
            else:
                print(f"[bridge] ignored message from {client.peer}: {msg[:60]!r}")
        except ValueError:
            print(f"[bridge] bad number from {client.peer}: {msg[:60]!r}")

    def _rx_loop(self):
        while True:
            try:
                data, _ = self.sock.recvfrom(4096)
            except (socket.timeout, OSError):
                continue
            for line in data.decode(errors="replace").splitlines():
                if line.startswith(("S ", "P ", "M ")):
                    self.broadcast(line)
                    if line.startswith("M "):
                        print("[robot]", line[2:])

    def _keepalive_loop(self):
        # balance_robot answers with status only to someone who talks to it; keep the link alive while
        # phones are connected but the joystick is idle (e.g. screen open, not touched)
        while True:
            time.sleep(0.5)
            with self.lock:
                idle = [c for c in self.clients if time.time() - c.last_joy > 0.5]
                any_clients = bool(self.clients)
            if any_clients and idle:
                self.send("PING")


bridge = None


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"                    # required for the WebSocket upgrade
    server_version = "BalanceJoystick/1.0"

    def log_message(self, fmt, *args):               # keep the console readable
        pass

    def do_GET(self):
        path = self.path.split("?")[0]
        if path in ("/", "/index.html"):
            self._serve_file("index.html", "text/html; charset=utf-8")
        elif path == "/ws":
            self._websocket()
        else:
            self.send_error(404)

    def _serve_file(self, name, ctype):
        try:
            with open(os.path.join(HERE, name), "rb") as f:
                body = f.read()
        except OSError:
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _websocket(self):
        key = self.headers.get("Sec-WebSocket-Key")
        if not key or "websocket" not in self.headers.get("Upgrade", "").lower():
            self.send_error(400, "WebSocket upgrade expected")
            return
        accept = base64.b64encode(hashlib.sha1((key + WS_GUID).encode()).digest()).decode()
        self.send_response(101, "Switching Protocols")
        self.send_header("Upgrade", "websocket")
        self.send_header("Connection", "Upgrade")
        self.send_header("Sec-WebSocket-Accept", accept)
        self.end_headers()
        self.wfile.flush()
        client = WsClient(self.rfile, self.connection, self.client_address[0])
        bridge.add(client)
        try:
            while True:
                msg = client.recv()
                if msg is None:
                    break
                bridge.handle(msg, client)
        except (ConnectionError, OSError):
            pass
        finally:
            bridge.remove(client)
            self.close_connection = True


def local_ip():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("10.255.255.255", 1))             # no packet is sent; just picks the outgoing interface
        return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        s.close()


def main():
    global bridge
    ap = argparse.ArgumentParser(description="Phone joystick bridge for balance_robot")
    ap.add_argument("--port", type=int, default=8080, help="web/WebSocket port (default 8080)")
    ap.add_argument("--robot-host", default="127.0.0.1", help="host running balance_robot")
    ap.add_argument("--robot-port", type=int, default=5005, help="balance_robot UDP port (default 5005)")
    args = ap.parse_args()

    bridge = Bridge(args.robot_host, args.robot_port)
    server = ThreadingHTTPServer(("0.0.0.0", args.port), Handler)
    server.daemon_threads = True
    print(f"Joystick page:  http://{local_ip()}:{args.port}   (or http://{socket.gethostname()}.local:{args.port})")
    print(f"Forwarding to balance_robot at UDP {args.robot_host}:{args.robot_port}.  Ctrl+C to stop.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        bridge.send("J 0 0")
        server.server_close()
        print("stopped")


if __name__ == "__main__":
    main()
