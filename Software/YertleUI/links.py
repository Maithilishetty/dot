"""
Connections from YertleUI to the robot and the simulator.

Every link reads in its own background thread and only ever pushes plain
messages onto a queue. Nothing here touches Tk: the UI drains the queue on the
main thread, which is the only thread allowed to update widgets.

Queue messages are tuples:
    ("line",   source, text)    a line of text from the robot
    ("status", source, text)    a link changed state (shown in the log)
    ("error",  source, text)
"""
import json
import os
import select
import socket
import subprocess
import sys
import threading
import time

import serial
import serial.tools.list_ports

SERIAL_BAUD = 115200

# Network settings - keep in step with Software/ESP32/firmware/yertle config.h
ROBOT_IP = "10.0.0.88"        # YERTLE_ROBOT_IP
HOST_IP = "10.0.0.13"         # YERTLE_HOST_IP (this computer)
UDP_LISTEN_PORT = 1234        # YERTLE_UDP_TX_PORT (robot -> here)
UDP_ROBOT_PORT = 24321        # YERTLE_UDP_RX_PORT (here -> robot)
UDP_ONLINE_SECONDS = 2.0      # robot counts as online if heard from this recently


def list_serial_ports():
    ports = []
    for info in serial.tools.list_ports.comports():
        # Skip the macOS built-ins nobody wants to pick.
        if "Bluetooth" in info.device or "debug-console" in info.device:
            continue
        ports.append(info.device)
    return ports


class SerialLink:
    name = "serial"

    def __init__(self, events):
        self.events = events
        self.port = None
        self._ser = None
        self._thread = None
        self._write_error_logged = False

    @property
    def connected(self):
        return self._ser is not None and self._ser.is_open

    def connect(self, port):
        self.disconnect()
        try:
            self._ser = serial.Serial(port, SERIAL_BAUD, timeout=0.1, write_timeout=0)
        except (serial.SerialException, OSError) as exc:
            self._ser = None
            self.events.put(("error", self.name, "could not open %s: %s" % (port, exc)))
            return False
        self.port = port
        self._write_error_logged = False
        self._thread = threading.Thread(target=self._reader, args=(self._ser,), daemon=True)
        self._thread.start()
        self.events.put(("status", self.name, "connected to %s" % port))
        return True

    def disconnect(self):
        ser, self._ser = self._ser, None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
            self.events.put(("status", self.name, "disconnected"))

    def send(self, line):
        if not self.connected:
            return
        try:
            self._ser.write((line + "\n").encode())
        except serial.SerialTimeoutException:
            pass  # output buffer full: drop this frame, the next one follows
        except (serial.SerialException, OSError) as exc:
            if not self._write_error_logged:
                self.events.put(("error", self.name, "write failed: %s" % exc))
                self._write_error_logged = True

    def _reader(self, ser):
        while self._ser is ser:
            try:
                raw = ser.readline()
            except (serial.SerialException, OSError, TypeError, AttributeError):
                if self._ser is ser:
                    self._ser = None
                    self.events.put(("error", self.name, "device went away"))
                return
            if raw:
                text = raw.decode("utf-8", errors="replace").strip()
                if text:
                    self.events.put(("line", self.name, text))


class UdpLink:
    name = "wifi"

    def __init__(self, events):
        self.events = events
        self.last_heard = 0.0
        self.listen_address = None
        self._send_error_logged = False
        self._rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        self._rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            self._rx.bind((HOST_IP, UDP_LISTEN_PORT))
            self.listen_address = HOST_IP
        except OSError:
            # This computer is not on the robot's network yet - listen everywhere.
            try:
                self._rx.bind(("0.0.0.0", UDP_LISTEN_PORT))
                self.listen_address = "0.0.0.0"
            except OSError as exc:
                self.events.put(("error", self.name, "cannot listen on UDP %d: %s" % (UDP_LISTEN_PORT, exc)))
                self._rx = None
        self._tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if self._rx is not None:
            threading.Thread(target=self._reader, daemon=True).start()

    @property
    def online(self):
        return time.monotonic() - self.last_heard < UDP_ONLINE_SECONDS

    def send(self, line):
        try:
            self._tx.sendto((line + "\n").encode(), (ROBOT_IP, UDP_ROBOT_PORT))
        except OSError as exc:
            if not self._send_error_logged:
                self.events.put(("status", self.name, "cannot reach %s (%s) - fine if WiFi is not set up"
                                 % (ROBOT_IP, exc.strerror or exc)))
                self._send_error_logged = True

    def _reader(self):
        while True:
            ready, _, _ = select.select([self._rx], [], [], 0.2)
            if not ready:
                continue
            try:
                data, _ = self._rx.recvfrom(1024)
            except OSError:
                continue
            self.last_heard = time.monotonic()
            self._send_error_logged = False
            text = data.decode("utf-8", errors="replace").strip()
            if text:
                self.events.put(("line", self.name, text))


class SimLink:
    """The PyBullet digital twin, running in its own process (sim_process.py).

    On macOS the PyBullet GUI window takes over the Cocoa event loop, so it
    cannot share a process with Tk."""
    name = "sim"

    def __init__(self, events, script_dir, urdf_path):
        self.events = events
        self.state = {}
        self.alive = True
        self._proc = subprocess.Popen(
            [sys.executable, os.path.join(script_dir, "sim_process.py"), urdf_path],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        for line in self._proc.stdout:
            try:
                msg = json.loads(line)
            except ValueError:
                continue  # PyBullet prints its own chatter to stdout
            evt = msg.get("evt")
            if evt == "orient":
                self.state = msg
            elif evt == "ready":
                self.events.put(("status", self.name, "simulator window open"))
            elif evt == "closed":
                break
        self.alive = False
        self.events.put(("status", self.name, "simulator closed"))

    def _send(self, msg):
        if not self.alive:
            return
        try:
            self._proc.stdin.write(json.dumps(msg) + "\n")
            self._proc.stdin.flush()
        except (BrokenPipeError, ValueError, OSError):
            self.alive = False

    def set_joints(self, targets):
        self._send({"cmd": "joints", "targets": targets})

    def reset(self):
        self._send({"cmd": "reset"})

    def stop(self):
        self._send({"cmd": "quit"})
        self.alive = False
