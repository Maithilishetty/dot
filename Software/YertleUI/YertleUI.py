"""
YertleUI - control panel for the dot quadruped (based on Yertle by Jerome Graves).

    python3 YertleUI.py

The PC is the brain: this app generates the walk, the body pose and the
balance correction, and streams foot positions (`f` commands) to the robot
over USB serial and/or WiFi. The ESP32 turns each foot position into joint
angles. The optional PyBullet simulator runs the very same maths
(kinematics.py), so what you see there is what the robot is being told to do.

Threading rule: only the Tk main thread touches widgets. Serial, WiFi and the
simulator read in background threads and hand messages over through a queue
(see links.py); the control loop runs on the main thread via `after()`.
"""
import configparser
import math
import os
import queue
import re
import time
import tkinter as tk
import traceback
from tkinter import ttk

from simple_pid import PID

import kinematics as kin
from gait import TrotGait
from links import SerialLink, SimLink, UdpLink, list_serial_ports

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, os.pardir, os.pardir))
CONFIG_PATH = os.path.join(SCRIPT_DIR, "config.ini")
URDF_PATH = os.path.join(REPO_ROOT, "Simulation", "yertle.URDF")

CONTROL_HZ = 50
KEEPALIVE_SECONDS = 0.5     # resend an unchanged pose this often
LOG_MAX_LINES = 2000

IMU_KEYS = ["magXbias", "magYbias", "magZbias", "rotXbias", "rotYbias", "rotZbias",
            "accXbias", "accYbias", "accZbias", "magXscale", "magYscale", "magZscale"]
PID_KEYS = ["x_Kp", "x_Ki", "x_Kd", "y_Kp", "y_Ki", "y_Kd"]
GAIT_KEYS = ["step_height", "stride", "side_stride", "turn", "frequency"]

LEG_NAMES = {"lf": "Left front", "rf": "Right front", "lb": "Left back", "rb": "Right back"}
JOINT_NAMES = ("Shoulder", "Femur", "Tibia")
JOINT_LIMITS = (kin.THETA1_LIMITS, kin.THETA2_LIMITS, kin.THETA3_LIMITS)
DEFAULT_ANGLES = (0.0, 0.0, kin.THETA3_LIMITS[0])

NUM = r"[-+]?\d+(?:\.\d+)?"
RE_ROT = re.compile(r"^r (%s) (%s) (%s)" % (NUM, NUM, NUM))
RE_MAG = re.compile(r"^m (%s) (%s) (%s)" % (NUM, NUM, NUM))
RE_IMU_READING = re.compile(r"^\[imu\] rot xyz: (%s) (%s) (%s)\s+mag xyz: (%s) (%s) (%s)" % ((NUM,) * 6))
RE_IMU_CONFIG = re.compile(r"^c((?: %s){12}) ewq" % NUM)
RE_PWM = re.compile(r"^PWM values:((?: \d+){12})")

# Keyboard driving: key -> (axis, value). Axes: 0 forward, 1 sideways (+ right), 2 turn (+ left)
DRIVE_KEYS = {
    "Up": (0, 1), "w": (0, 1), "Down": (0, -1), "s": (0, -1),
    "Left": (2, 1), "a": (2, 1), "Right": (2, -1), "d": (2, -1),
    "q": (1, -1), "e": (1, 1),
}

COLORS = {
    "bg": "#f4f5f7", "panel": "#ffffff", "text": "#1f2328", "muted": "#656d76",
    "accent": "#2f6feb", "ok": "#1a7f37", "warn": "#9a6700", "bad": "#cf222e",
    "stop": "#d1242f", "stop_active": "#a40e26", "console_bg": "#0d1117",
}


# ---------------------------------------------------------------------------
# Settings (config.ini)
# ---------------------------------------------------------------------------
class Settings:
    def __init__(self, path):
        self.path = path
        self.cfg = configparser.ConfigParser()
        self.cfg.optionxform = str  # keep key case as written
        self.cfg.read(path)

    def get_section(self, section, keys, default=0.0):
        out = {}
        for key in keys:
            raw = self.cfg.get(section, key, fallback=self.cfg.get(section, key.lower(), fallback=None))
            try:
                out[key] = float(raw) if raw is not None else default
            except ValueError:
                out[key] = default
        return out

    def set_section(self, section, values):
        if not self.cfg.has_section(section):
            self.cfg.add_section(section)
        # Drop older lower-case duplicates written by the previous UI.
        for key in list(self.cfg[section].keys()):
            if key.lower() in {k.lower() for k in values} and key not in values:
                self.cfg.remove_option(section, key)
        for key, value in values.items():
            self.cfg.set(section, key, "%g" % value)
        with open(self.path, "w") as fh:
            self.cfg.write(fh)


# ---------------------------------------------------------------------------
# Small widget helpers
# ---------------------------------------------------------------------------
class Slider(ttk.Frame):
    """Label, slider and live value with units. Snaps to `step`."""

    def __init__(self, parent, label, var, lo, hi, step=1.0, unit="", fmt=None, on_change=None, width=180):
        super().__init__(parent, style="Panel.TFrame")
        self.var, self.step, self.on_change = var, step, on_change
        self.fmt = fmt or ("%.0f" if step >= 1 else ("%.1f" if step >= 0.1 else "%.2f"))
        self.unit = unit
        ttk.Label(self, text=label, style="Panel.TLabel", width=14).grid(row=0, column=0, sticky="w")
        self.scale = ttk.Scale(self, from_=lo, to=hi, variable=var, orient="horizontal",
                               length=width, command=self._moved)
        self.scale.grid(row=0, column=1, sticky="ew", padx=6)
        self.value = ttk.Label(self, style="Value.TLabel", width=9, anchor="e")
        self.value.grid(row=0, column=2, sticky="e")
        self.columnconfigure(1, weight=1)
        var.trace_add("write", lambda *_: self._show())
        self._show()

    def _moved(self, _):
        raw = self.var.get()
        snapped = round(raw / self.step) * self.step
        if abs(snapped - raw) > 1e-9:
            self.var.set(snapped)
        if self.on_change:
            self.on_change()

    def _show(self):
        try:
            self.value.configure(text=(self.fmt % self.var.get()) + (" " + self.unit if self.unit else ""))
        except tk.TclError:
            pass


def section(parent, title):
    frame = ttk.LabelFrame(parent, text=title, style="Panel.TLabelframe", padding=10)
    return frame


# ---------------------------------------------------------------------------
# The app
# ---------------------------------------------------------------------------
class YertleApp:
    def __init__(self):
        self.root = tk.Tk()
        self.root.title("dot Control")
        self.root.geometry("1060x720")
        self.root.minsize(960, 640)
        self.root.report_callback_exception = self._report_exception
        self._setup_style()

        self.settings = Settings(CONFIG_PATH)
        self.events = queue.Queue()
        self.serial = SerialLink(self.events)
        self.udp = UdpLink(self.events)
        self.sim = None

        self.gait = TrotGait()
        gait_cfg = self.settings.get_section("GAIT", GAIT_KEYS, default=None) if self.settings.cfg.has_section("GAIT") else {}
        for key, value in gait_cfg.items():
            if value is not None:
                setattr(self.gait.params, key, value)

        pid_cfg = self.settings.get_section("PID_CONFIG", PID_KEYS)
        self.pid_x = PID(pid_cfg["x_Kp"], pid_cfg["x_Ki"], pid_cfg["x_Kd"], setpoint=0)
        self.pid_y = PID(pid_cfg["y_Kp"], pid_cfg["y_Ki"], pid_cfg["y_Kd"], setpoint=0)
        for pid in (self.pid_x, self.pid_y):
            pid.output_limits = (-10, 10)

        # Live state, written only on the main thread.
        self.imu = {"yaw": 0.0, "pitch": 0.0, "roll": 0.0, "mag": (0.0, 0.0, 0.0), "last": 0.0}
        self.held_keys = set()
        self._key_release_jobs = {}
        self.pad_command = [0, 0, 0]
        self.mode = "pose"           # pose | feet | servos
        self.stopped = False
        self._last_sent = None
        self._last_sent_time = 0.0
        self._manual_dirty = False
        self._last_warning = ""
        self._error_seen = set()
        self._widget_state = {}

        self._build_vars(pid_cfg)
        self._build_layout()
        self._bind_keys()
        self.refresh_ports()

        self.log("dot Control ready. Start the simulator or connect a serial port.", "info")
        self.log("Robot output starts PAUSED - tick 'Send to robot' when the robot is ready to move.", "muted")
        if self.udp.listen_address == "0.0.0.0":
            self.log("WiFi: not on the robot network yet (%s) - listening on all interfaces." % "10.0.0.x", "muted")

        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.after(0, self._control_tick)
        self.root.after(250, self._status_tick)

    # ---------------------------------------------------------------- style --
    def _setup_style(self):
        style = ttk.Style(self.root)
        style.theme_use("clam")
        c = COLORS
        self.root.configure(bg=c["bg"])
        base = ("Helvetica", 12)
        style.configure(".", font=base, background=c["bg"], foreground=c["text"])
        style.configure("TFrame", background=c["bg"])
        style.configure("Panel.TFrame", background=c["panel"])
        style.configure("TLabel", background=c["bg"])
        style.configure("Panel.TLabel", background=c["panel"])
        style.configure("Muted.TLabel", background=c["panel"], foreground=c["muted"], font=("Helvetica", 11))
        style.configure("BarMuted.TLabel", background=c["bg"], foreground=c["muted"], font=("Helvetica", 11))
        style.configure("Value.TLabel", background=c["panel"], foreground=c["accent"], font=("Menlo", 11))
        style.configure("Big.TLabel", background=c["panel"], font=("Menlo", 20, "bold"))
        style.configure("Panel.TLabelframe", background=c["panel"], bordercolor="#d0d7de")
        style.configure("Panel.TLabelframe.Label", background=c["panel"], foreground=c["muted"],
                        font=("Helvetica", 11, "bold"))
        style.configure("TNotebook", background=c["bg"], borderwidth=0)
        style.configure("TNotebook.Tab", padding=(14, 6), font=("Helvetica", 12))
        style.map("TNotebook.Tab", background=[("selected", c["panel"])])
        style.configure("TButton", padding=(10, 5))
        style.configure("Accent.TButton", background=c["accent"], foreground="white")
        style.map("Accent.TButton", background=[("active", "#1f56c4")])
        style.configure("Stop.TButton", background=c["stop"], foreground="white",
                        font=("Helvetica", 14, "bold"), padding=(18, 8))
        style.map("Stop.TButton", background=[("active", c["stop_active"])])
        style.configure("Pad.TButton", font=("Helvetica", 18), padding=(8, 8), width=4)
        style.configure("PadStop.TButton", font=("Helvetica", 18), padding=(8, 8), width=4,
                        background="#ffebe9")
        style.configure("Status.TLabel", background=c["bg"], font=("Helvetica", 12, "bold"))
        style.configure("Panel.TCheckbutton", background=c["panel"])
        style.configure("Panel.TRadiobutton", background=c["panel"])

    # ----------------------------------------------------------------- vars --
    def _build_vars(self, pid_cfg):
        p = self.gait.params
        self.v_gait = {key: tk.DoubleVar(value=getattr(p, key)) for key in GAIT_KEYS}
        self.v_body_t = [tk.DoubleVar(value=0.0) for _ in range(3)]
        self.v_body_r = [tk.DoubleVar(value=0.0) for _ in range(3)]
        self.v_feet = {leg: [tk.DoubleVar(value=0.0) for _ in range(3)] for leg in kin.LEGS}
        # 'd' sends all-zero angles; the firmware clamps the tibia up to its 13 deg minimum.
        self.v_angles = {leg: [tk.DoubleVar(value=v) for v in DEFAULT_ANGLES] for leg in kin.LEGS}
        self.v_pid = {key: tk.DoubleVar(value=pid_cfg[key]) for key in PID_KEYS}
        self.v_balance = tk.BooleanVar(value=False)
        # Off at start: the robot must not jump to a pose the moment it is connected.
        self.v_robot_live = tk.BooleanVar(value=False)
        self.v_port = tk.StringVar()

    # --------------------------------------------------------------- layout --
    def _build_layout(self):
        root = self.root
        root.columnconfigure(0, weight=1)
        root.rowconfigure(2, weight=1)

        # --- top bar: connections, output, STOP -------------------------
        bar = ttk.Frame(root, padding=(12, 10, 12, 4))
        bar.grid(row=0, column=0, sticky="ew")
        bar.columnconfigure(6, weight=1)

        ttk.Label(bar, text="Serial", style="BarMuted.TLabel").grid(row=0, column=0, padx=(0, 4))
        self.port_box = ttk.Combobox(bar, textvariable=self.v_port, width=24, state="readonly")
        self.port_box.grid(row=0, column=1)
        ttk.Button(bar, text="↻", width=2, command=self.refresh_ports).grid(row=0, column=2, padx=2)
        self.btn_connect = ttk.Button(bar, text="Connect", command=self.toggle_serial)
        self.btn_connect.grid(row=0, column=3, padx=(2, 14))

        self.btn_sim = ttk.Button(bar, text="Start simulator", style="Accent.TButton", command=self.toggle_sim)
        self.btn_sim.grid(row=0, column=4, padx=(0, 14))

        self.chk_live = ttk.Checkbutton(bar, text="Send to robot", variable=self.v_robot_live,
                                        command=self._live_toggled)
        self.chk_live.grid(row=0, column=5)

        ttk.Button(bar, text="STOP  (Esc)", style="Stop.TButton", command=self.emergency_stop).grid(
            row=0, column=7, sticky="e")

        # --- status line --------------------------------------------------
        status = ttk.Frame(root, padding=(12, 0, 12, 6))
        status.grid(row=1, column=0, sticky="ew")
        self.lbl_links = ttk.Label(status, style="Status.TLabel")
        self.lbl_links.pack(side="left")
        self.lbl_imu = ttk.Label(status, style="BarMuted.TLabel")
        self.lbl_imu.pack(side="left", padx=16)
        self.lbl_warn = ttk.Label(status, style="BarMuted.TLabel")
        self.lbl_warn.pack(side="right")

        # --- tabs ----------------------------------------------------------
        self.tabs = ttk.Notebook(root)
        self.tabs.grid(row=2, column=0, sticky="nsew", padx=12, pady=(0, 12))
        self.tab_modes = {}
        self._add_tab("Drive", self._build_drive, "pose")
        self._add_tab("Body", self._build_body, "pose")
        self._add_tab("Balance", self._build_balance, "pose")
        self._add_tab("Feet", self._build_feet, "feet")
        self._add_tab("Servos", self._build_servos, "servos")
        self._add_tab("IMU", self._build_imu, "pose")
        self._add_tab("Console", self._build_console, "pose")
        self.tabs.bind("<<NotebookTabChanged>>", self._tab_changed)

    def _add_tab(self, title, builder, mode):
        frame = ttk.Frame(self.tabs, style="Panel.TFrame", padding=14)
        builder(frame)
        self.tabs.add(frame, text=title)
        self.tab_modes[str(frame)] = mode

    # Drive ------------------------------------------------------------------
    def _build_drive(self, tab):
        tab.columnconfigure(1, weight=1)

        pad = section(tab, "Walk")
        pad.grid(row=0, column=0, sticky="nsw", padx=(0, 14))
        buttons = [
            ("↺", 0, 0, (0, 0, 1)), ("▲", 0, 1, (1, 0, 0)), ("↻", 0, 2, (0, 0, -1)),
            ("◀", 1, 0, (0, -1, 0)), ("■", 1, 1, None), ("▶", 1, 2, (0, 1, 0)),
            ("▼", 2, 1, (-1, 0, 0)),
        ]
        for text, r, c, cmd in buttons:
            style = "PadStop.TButton" if cmd is None else "Pad.TButton"
            b = ttk.Button(pad, text=text, style=style)
            b.grid(row=r, column=c, padx=3, pady=3)
            if cmd is None:
                b.configure(command=self.stand)
            else:
                b.bind("<ButtonPress-1>", lambda e, v=cmd: self._pad_press(v))
                b.bind("<ButtonRelease-1>", lambda e: self._pad_press((0, 0, 0)))
        ttk.Label(pad, text=("Hold a button, or use the keyboard:\n"
                             "  W / ↑   forward      S / ↓   back\n"
                             "  A / ←   turn left    D / →   turn right\n"
                             "  Q / E   step left / right\n"
                             "  Space   stand still   Esc   STOP"),
                  style="Muted.TLabel", justify="left").grid(row=3, column=0, columnspan=3, pady=(10, 0), sticky="w")

        right = ttk.Frame(tab, style="Panel.TFrame")
        right.grid(row=0, column=1, sticky="nsew")
        right.columnconfigure(0, weight=1)

        gait = section(right, "Gait")
        gait.grid(row=0, column=0, sticky="ew")
        Slider(gait, "Step height", self.v_gait["step_height"], 0, 6, 0.5, "cm", on_change=self._gait_changed).pack(fill="x", pady=2)
        Slider(gait, "Stride", self.v_gait["stride"], 0, 6, 0.5, "cm", on_change=self._gait_changed).pack(fill="x", pady=2)
        Slider(gait, "Side stride", self.v_gait["side_stride"], 0, 5, 0.5, "cm", on_change=self._gait_changed).pack(fill="x", pady=2)
        Slider(gait, "Turn per step", self.v_gait["turn"], 0, 25, 1, "°", on_change=self._gait_changed).pack(fill="x", pady=2)
        Slider(gait, "Step rate", self.v_gait["frequency"], 0.5, 4, 0.1, "Hz", on_change=self._gait_changed).pack(fill="x", pady=2)
        row = ttk.Frame(gait, style="Panel.TFrame")
        row.pack(fill="x", pady=(8, 0))
        ttk.Button(row, text="Save gait", command=self.save_gait).pack(side="left")
        ttk.Button(row, text="Defaults", command=self.reset_gait).pack(side="left", padx=6)

        body = section(right, "Stance")
        body.grid(row=1, column=0, sticky="ew", pady=(12, 0))
        Slider(body, "Body height", self.v_body_t[1], -5, 7, 0.5, "cm").pack(fill="x", pady=2)
        Slider(body, "Lean fwd/back", self.v_body_t[0], -5, 5, 0.5, "cm").pack(fill="x", pady=2)
        ttk.Label(body, text="Body height: + lowers the feet (taller robot). Full body pose is on the Body tab.",
                  style="Muted.TLabel").pack(anchor="w", pady=(4, 0))

        live = section(right, "Now")
        live.grid(row=2, column=0, sticky="ew", pady=(12, 0))
        self.lbl_drive = ttk.Label(live, style="Big.TLabel", text="standing")
        self.lbl_drive.pack(anchor="w")
        self.lbl_drive_cmd = ttk.Label(live, style="Muted.TLabel")
        self.lbl_drive_cmd.pack(anchor="w")

    # Body -------------------------------------------------------------------
    def _build_body(self, tab):
        tab.columnconfigure((0, 1), weight=1)
        t = section(tab, "Translation")
        t.grid(row=0, column=0, sticky="new", padx=(0, 8))
        Slider(t, "Forward/back", self.v_body_t[0], -5, 5, 0.5, "cm").pack(fill="x", pady=3)
        Slider(t, "Height", self.v_body_t[1], -5, 7, 0.5, "cm").pack(fill="x", pady=3)
        Slider(t, "Sideways", self.v_body_t[2], -5, 5, 0.5, "cm").pack(fill="x", pady=3)
        r = section(tab, "Rotation")
        r.grid(row=0, column=1, sticky="new", padx=(8, 0))
        Slider(r, "Roll", self.v_body_r[0], -10, 10, 1, "°").pack(fill="x", pady=3)
        Slider(r, "Pitch", self.v_body_r[1], -10, 10, 1, "°").pack(fill="x", pady=3)
        Slider(r, "Yaw", self.v_body_r[2], -30, 30, 1, "°").pack(fill="x", pady=3)
        foot = ttk.Frame(tab, style="Panel.TFrame")
        foot.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(14, 0))
        ttk.Button(foot, text="Centre body", command=self.reset_body).pack(side="left")
        ttk.Label(foot, text="  The pose is applied live, also while walking.", style="Muted.TLabel").pack(side="left")

    # Balance ----------------------------------------------------------------
    def _build_balance(self, tab):
        tab.columnconfigure((0, 1), weight=1)
        top = ttk.Frame(tab, style="Panel.TFrame")
        top.grid(row=0, column=0, columnspan=2, sticky="ew", pady=(0, 10))
        ttk.Checkbutton(top, text="Balance on - tilt the body against the measured roll and pitch",
                        variable=self.v_balance, style="Panel.TCheckbutton",
                        command=self._balance_toggled).pack(side="left")
        self.lbl_imu_source = ttk.Label(top, style="Muted.TLabel")
        self.lbl_imu_source.pack(side="right")

        for col, axis, title in ((0, "x", "Roll correction"), (1, "y", "Pitch correction")):
            box = section(tab, title)
            box.grid(row=1, column=col, sticky="new", padx=(0, 8) if col == 0 else (8, 0))
            for gain, hi, step in (("Kp", 2, 0.01), ("Ki", 1, 0.01), ("Kd", 0.5, 0.005)):
                Slider(box, gain, self.v_pid["%s_%s" % (axis, gain)], 0, hi, step,
                       fmt="%.3f", on_change=self._pid_changed).pack(fill="x", pady=2)
            lbl = ttk.Label(box, style="Value.TLabel")
            lbl.pack(anchor="w", pady=(8, 0))
            setattr(self, "lbl_pid_%s" % axis, lbl)

        row = ttk.Frame(tab, style="Panel.TFrame")
        row.grid(row=2, column=0, columnspan=2, sticky="ew", pady=(14, 0))
        ttk.Button(row, text="Save gains", command=self.save_pid).pack(side="left")
        ttk.Button(row, text="Reload saved", command=self.load_pid).pack(side="left", padx=6)
        ttk.Button(row, text="Reset integrators", command=self.reset_pid).pack(side="left")

    # Feet -------------------------------------------------------------------
    def _build_feet(self, tab):
        ttk.Label(tab, text=("Each foot, in cm from its shoulder: X forward, Y down (0 = 15 cm below), "
                             "Z to the right. Sent as you drag. Walking is paused on this tab."),
                  style="Muted.TLabel").grid(row=0, column=0, columnspan=2, sticky="w", pady=(0, 8))
        for i, leg in enumerate(kin.LEGS):
            box = section(tab, LEG_NAMES[leg])
            box.grid(row=1 + i // 2, column=i % 2, sticky="nsew", padx=6, pady=6)
            for axis, var in zip("XYZ", self.v_feet[leg]):
                Slider(box, axis, var, -10, 10, 0.5, "cm", on_change=self._manual_changed, width=160).pack(fill="x")
        tab.columnconfigure((0, 1), weight=1)
        ttk.Button(tab, text="All feet to neutral", command=self.reset_feet).grid(row=3, column=0, sticky="w", padx=6, pady=8)

    # Servos -----------------------------------------------------------------
    def _build_servos(self, tab):
        ttk.Label(tab, text=("Joint angles in degrees, limited exactly as the firmware limits them. "
                             "Sent as you drag. Walking is paused on this tab."),
                  style="Muted.TLabel").grid(row=0, column=0, columnspan=2, sticky="w", pady=(0, 8))
        for i, leg in enumerate(kin.LEGS):
            box = section(tab, LEG_NAMES[leg])
            box.grid(row=1 + i // 2, column=i % 2, sticky="nsew", padx=6, pady=6)
            for name, var, (lo, hi) in zip(JOINT_NAMES, self.v_angles[leg], JOINT_LIMITS):
                Slider(box, name, var, lo, hi, 1, "°", on_change=self._manual_changed, width=160).pack(fill="x")
        tab.columnconfigure((0, 1), weight=1)
        row = ttk.Frame(tab, style="Panel.TFrame")
        row.grid(row=3, column=0, columnspan=2, sticky="ew", padx=6, pady=8)
        ttk.Button(row, text="Default pose (d)", command=self.default_pose).pack(side="left")
        ttk.Button(row, text="Read PWM (p)", command=lambda: self.send_command("p")).pack(side="left", padx=6)
        ttk.Button(row, text="Servos off (k)", command=lambda: self.send_command("k")).pack(side="left")
        self.lbl_pwm = ttk.Label(tab, style="Value.TLabel", text="PWM: press Read PWM with the robot connected")
        self.lbl_pwm.grid(row=4, column=0, columnspan=2, sticky="w", padx=6)

    # IMU --------------------------------------------------------------------
    def _build_imu(self, tab):
        live = section(tab, "Live (from the robot)")
        live.grid(row=0, column=0, sticky="new")
        self.lbl_imu_live = ttk.Label(live, style="Value.TLabel", text="no IMU data yet", justify="left")
        self.lbl_imu_live.pack(anchor="w")

        cal = section(tab, "Calibration")
        cal.grid(row=1, column=0, sticky="new", pady=(12, 0))
        ttk.Label(cal, text=("1. Calibrate: hold the robot still, then wave it in a figure 8 when told.\n"
                             "   The result is saved to config.ini automatically.\n"
                             "2. After every robot restart: send the saved calibration."),
                  style="Muted.TLabel", justify="left").pack(anchor="w")
        row = ttk.Frame(cal, style="Panel.TFrame")
        row.pack(anchor="w", pady=(8, 0))
        ttk.Button(row, text="Calibrate (c)", command=lambda: self.send_command("c")).pack(side="left")
        ttk.Button(row, text="Send saved calibration (C)", command=self.send_imu_config).pack(side="left", padx=6)
        ttk.Button(row, text="Read once (i)", command=lambda: self.send_command("i")).pack(side="left")
        self.lbl_imu_saved = ttk.Label(cal, style="Value.TLabel", justify="left")
        self.lbl_imu_saved.pack(anchor="w", pady=(10, 0))
        self._show_saved_imu()
        tab.columnconfigure(0, weight=1)

    # Console ----------------------------------------------------------------
    def _build_console(self, tab):
        tab.columnconfigure(0, weight=1)
        tab.rowconfigure(1, weight=1)
        quick = ttk.Frame(tab, style="Panel.TFrame")
        quick.grid(row=0, column=0, sticky="ew", pady=(0, 8))
        for text, cmd in (("Help ?", "?"), ("Status v", "v"), ("I2C scan w", "w"), ("IMU i", "i"),
                          ("PWM p", "p"), ("Default d", "d"), ("Servos off k", "k")):
            ttk.Button(quick, text=text, command=lambda c=cmd: self.send_command(c)).pack(side="left", padx=(0, 4))
        ttk.Button(quick, text="Clear", command=self._clear_log).pack(side="right")

        wrap = ttk.Frame(tab)
        wrap.grid(row=1, column=0, sticky="nsew")
        wrap.columnconfigure(0, weight=1)
        wrap.rowconfigure(0, weight=1)
        self.console = tk.Text(wrap, bg=COLORS["console_bg"], fg="#c9d1d9", insertbackground="white",
                               font=("Menlo", 11), relief="flat", padx=8, pady=6, wrap="word", state="disabled")
        self.console.grid(row=0, column=0, sticky="nsew")
        sb = ttk.Scrollbar(wrap, command=self.console.yview)
        sb.grid(row=0, column=1, sticky="ns")
        self.console.configure(yscrollcommand=sb.set)
        for tag, color in (("tx", "#79c0ff"), ("rx", "#7ee787"), ("err", "#ff7b72"),
                           ("info", "#d2a8ff"), ("muted", "#8b949e")):
            self.console.tag_configure(tag, foreground=color)

        entry_row = ttk.Frame(tab, style="Panel.TFrame")
        entry_row.grid(row=2, column=0, sticky="ew", pady=(8, 0))
        entry_row.columnconfigure(0, weight=1)
        self.entry = ttk.Entry(entry_row, font=("Menlo", 12))
        self.entry.grid(row=0, column=0, sticky="ew")
        self.entry.bind("<Return>", self._entry_send)
        self.entry.bind("<Up>", lambda e: self._history(-1))
        self.entry.bind("<Down>", lambda e: self._history(1))
        ttk.Button(entry_row, text="Send", command=self._entry_send).grid(row=0, column=1, padx=(6, 0))
        ttk.Label(tab, text="Type any firmware command, e.g.  s 15 1200   (drive channel 15 to 1200 counts)",
                  style="Muted.TLabel").grid(row=3, column=0, sticky="w", pady=(4, 0))
        self._cmd_history, self._history_pos = [], 0

    # ------------------------------------------------------------- keyboard --
    def _bind_keys(self):
        self.root.bind_all("<KeyPress>", self._key_press)
        self.root.bind_all("<KeyRelease>", self._key_release)

    def _typing(self, event):
        return isinstance(event.widget, (tk.Entry, ttk.Entry, tk.Text, ttk.Combobox))

    def _key_press(self, event):
        if event.keysym == "Escape":
            self.emergency_stop()
            return
        if self._typing(event):
            return
        key = event.keysym if event.keysym in DRIVE_KEYS else event.keysym.lower()
        if event.keysym == "space":
            self.stand()
            return "break"
        if key in DRIVE_KEYS:
            job = self._key_release_jobs.pop(key, None)
            if job:
                self.root.after_cancel(job)
            self.held_keys.add(key)
            return "break"

    def _key_release(self, event):
        key = event.keysym if event.keysym in DRIVE_KEYS else event.keysym.lower()
        if key in DRIVE_KEYS:
            # Key auto-repeat sends release/press pairs; only count a release
            # that is not followed straight away by another press.
            self._key_release_jobs[key] = self.root.after(60, lambda k=key: self._really_released(k))

    def _really_released(self, key):
        self._key_release_jobs.pop(key, None)
        self.held_keys.discard(key)

    def _pad_press(self, cmd):
        self.pad_command = list(cmd)

    def _drive_command(self):
        cmd = list(self.pad_command)
        for key in self.held_keys:
            axis, value = DRIVE_KEYS[key]
            cmd[axis] += value
        return [max(-1, min(1, v)) for v in cmd]

    # --------------------------------------------------------------- output --
    def _robot_send(self, line):
        """Send to whichever robot links are up, unless output is paused."""
        if not self.v_robot_live.get():
            return
        self.serial.send(line)
        self.udp.send(line)

    def send_command(self, cmd):
        """A one-off command typed or clicked by the user - always logged."""
        self.log("> " + cmd, "tx")
        if not self.serial.connected and not self.udp.online:
            self.log("  (no robot connected - nothing sent)", "muted")
        self.serial.send(cmd)
        self.udp.send(cmd)

    # ---------------------------------------------------------- control loop --
    def _control_tick(self):
        start = time.monotonic()
        try:
            self._drain_events()
            self._control_step(1.0 / CONTROL_HZ)
        except Exception:
            self._log_exception()
        elapsed = time.monotonic() - start
        self.root.after(max(1, int(1000 / CONTROL_HZ - elapsed * 1000)), self._control_tick)

    def _control_step(self, dt):
        if self.mode == "pose":
            self._pose_step(dt)
        elif self.mode == "feet" and self._manual_dirty:
            self._manual_dirty = False
            feet = {leg: tuple(v.get() for v in self.v_feet[leg]) for leg in kin.LEGS}
            self._output_feet(feet, force=True)
        elif self.mode == "servos" and self._manual_dirty:
            self._manual_dirty = False
            angles = {leg: tuple(v.get() for v in self.v_angles[leg]) for leg in kin.LEGS}
            self._robot_send(kin.format_angles_command(angles))
            if self.sim and self.sim.alive:
                self.sim.set_joints(kin.angles_to_sim(angles))
            self._set_warning("")

    def _pose_step(self, dt):
        if self.stopped:
            self.gait.halt()
        else:
            self.gait.set_command(*self._drive_command())
        offsets = self.gait.update(dt)

        rotation = [v.get() for v in self.v_body_r]
        if self.v_balance.get():
            roll, pitch = self._imu_roll_pitch()
            # Same signs and axes as the original balance controller.
            x_out = self.pid_x(-roll)
            y_out = self.pid_y(pitch)
            rotation[2] += x_out
            rotation[1] += y_out
            self._set(self.lbl_pid_x, text="roll %+6.1f°  ->  correction %+5.1f°" % (roll, x_out))
            self._set(self.lbl_pid_y, text="pitch %+6.1f°  ->  correction %+5.1f°" % (pitch, y_out))

        translation = [v.get() for v in self.v_body_t]
        feet = kin.body_pose_to_feet(translation, rotation, offsets)
        self._output_feet(feet, force=self.gait.walking)

        c = self.gait.cmd
        if self.stopped:
            self._set(self.lbl_drive, text="STOPPED", foreground=COLORS["bad"])
        elif self.gait.walking:
            self._set(self.lbl_drive, text="walking", foreground=COLORS["ok"])
        else:
            self._set(self.lbl_drive, text="standing", foreground=COLORS["text"])
        self._set(self.lbl_drive_cmd, text="forward %+.2f   sideways %+.2f   turn %+.2f" % (c[0], c[1], c[2]))

    def _output_feet(self, feet, force=False):
        # Never send a foot somewhere the leg cannot reach.
        feet = {leg: kin.limit_reach(f) for leg, f in feet.items()}
        targets, problems = kin.feet_to_sim(feet)
        self._set_warning(("joint limit: " + ", ".join(p.upper() for p in problems)) if problems else "")

        line = kin.format_feet_command(feet)
        now = time.monotonic()
        if force or line != self._last_sent or now - self._last_sent_time > KEEPALIVE_SECONDS:
            if not self.stopped:
                self._robot_send(line)
            self._last_sent, self._last_sent_time = line, now
        if self.sim and self.sim.alive:
            self.sim.set_joints(targets)

    def _imu_roll_pitch(self):
        if self.sim and self.sim.alive:
            s = self.sim.state
            return s.get("roll", 0.0), s.get("pitch", 0.0)
        return self.imu["roll"], self.imu["pitch"]

    # --------------------------------------------------------------- events --
    def _drain_events(self):
        for _ in range(500):
            try:
                kind, source, text = self.events.get_nowait()
            except queue.Empty:
                return
            if kind == "line":
                self._handle_line(source, text)
            elif kind == "status":
                self.log("[%s] %s" % (source, text), "info")
                if source == "serial":
                    self._update_serial_button()
                if source == "sim" and self.sim and not self.sim.alive:
                    self.sim = None
                    self.btn_sim.configure(text="Start simulator")
            elif kind == "error":
                self.log("[%s] %s" % (source, text), "err")
                if source == "serial":
                    self._update_serial_button()

    def _handle_line(self, source, text):
        m = RE_ROT.match(text)
        if m:
            yaw, pitch, roll = (float(v) for v in m.groups())
            self.imu.update(yaw=yaw, pitch=pitch, roll=roll, last=time.monotonic())
            return
        m = RE_IMU_READING.match(text)
        if m:
            yaw, pitch, roll, mx, my, mz = (float(v) for v in m.groups())
            self.imu.update(yaw=yaw, pitch=pitch, roll=roll, mag=(mx, my, mz), last=time.monotonic())
            return
        m = RE_MAG.match(text)
        if m:
            self.imu["mag"] = tuple(float(v) for v in m.groups())
            return
        m = RE_IMU_CONFIG.match(text)
        if m:
            values = [float(v) for v in m.group(1).split()]
            self.settings.set_section("IMU_CONFIG", dict(zip(IMU_KEYS, values)))
            self._show_saved_imu()
            self.log("[%s] IMU calibration received and saved to config.ini" % source, "info")
            return
        m = RE_PWM.match(text)
        if m:
            vals = m.group(1).split()
            parts = []
            for i, leg in enumerate(kin.LEGS):
                parts.append("%s %s" % (leg.upper(), "/".join(vals[i * 3:i * 3 + 3])))
            self.lbl_pwm.configure(text="PWM:  " + "    ".join(parts))
        self.log(text, "rx" if source == "serial" else "muted")

    # --------------------------------------------------------------- status --
    def _status_tick(self):
        try:
            self._refresh_status()
        except Exception:
            self._log_exception()
        self.root.after(250, self._status_tick)

    def _refresh_status(self):
        self._poll_imu()
        bits = []
        bits.append("● USB %s" % (self.serial.port if self.serial.connected else "off"))
        bits.append("● WiFi %s" % ("robot online" if self.udp.online else "no robot"))
        bits.append("● Sim %s" % ("running" if self.sim and self.sim.alive else "off"))
        if not self.v_robot_live.get():
            bits.append("· robot output PAUSED")
        if self.stopped:
            bits.append("· STOPPED")
        mode = {"pose": "walk/pose", "feet": "foot sliders", "servos": "servo sliders"}[self.mode]
        bits.append("· mode: " + mode)
        self._set(self.lbl_links, text="   ".join(bits),
                                 foreground=COLORS["bad"] if self.stopped else COLORS["text"])

        roll, pitch = self._imu_roll_pitch()
        src = "sim" if self.sim and self.sim.alive else ("robot" if time.monotonic() - self.imu["last"] < 2 else None)
        self._set(self.lbl_imu, text=("roll %+.1f°   pitch %+.1f°  (%s)" % (roll, pitch, src)) if src else "no IMU data")
        self._set(self.lbl_imu_source, text="IMU source: " + (src or "none yet"))

        if time.monotonic() - self.imu["last"] < 2:
            mx, my, mz = self.imu["mag"]
            self._set(self.lbl_imu_live, text=("yaw   %+8.2f°\npitch %+8.2f°\nroll  %+8.2f°\nmag   %.1f  %.1f  %.1f"
                                              % (self.imu["yaw"], self.imu["pitch"], self.imu["roll"], mx, my, mz)))

    def _poll_imu(self):
        """Over USB the firmware only answers 'i', so ask for it while the IMU tab is open."""
        if not self.serial.connected or (self.sim and self.sim.alive):
            return
        try:
            on_imu_tab = self.tabs.tab(self.tabs.select(), "text") == "IMU"
        except tk.TclError:
            return
        if on_imu_tab:
            self.serial.send("i")

    def _set(self, widget, **options):
        """Configure a widget only when something changed.

        Reconfiguring labels 50 times a second makes Tk on macOS redraw
        constantly, and clicks that land mid-redraw get lost.
        """
        if self._widget_state.get(widget) != options:
            self._widget_state[widget] = options
            widget.configure(**options)

    def _set_warning(self, text):
        if text != self._last_warning:
            self._last_warning = text
            self.lbl_warn.configure(text=("⚠ " + text) if text else "",
                                    foreground=COLORS["warn"])

    # -------------------------------------------------------------- actions --
    def refresh_ports(self):
        ports = list_serial_ports()
        self.port_box.configure(values=ports or ["(no USB serial ports)"])
        if self.serial.connected:
            self.v_port.set(self.serial.port)
        elif ports:
            if self.v_port.get() not in ports:
                self.v_port.set(ports[0])
        else:
            self.v_port.set("(no USB serial ports)")

    def toggle_serial(self):
        if self.serial.connected:
            self.serial.disconnect()
        else:
            port = self.v_port.get()
            if port.startswith("("):
                self.log("Plug the ESP32 in over USB, then press ↻.", "err")
                return
            self.serial.connect(port)
        self._update_serial_button()

    def _update_serial_button(self):
        self.btn_connect.configure(text="Disconnect" if self.serial.connected else "Connect")

    def toggle_sim(self):
        if self.sim and self.sim.alive:
            self.sim.stop()
            self.sim = None
            self.btn_sim.configure(text="Start simulator")
            self.log("[sim] stopped", "info")
        else:
            self.sim = SimLink(self.events, SCRIPT_DIR, URDF_PATH)
            self.btn_sim.configure(text="Stop simulator")
            self._last_sent = None
            self._manual_dirty = True

    def emergency_stop(self):
        """Stop walking at once, cut the servos and pause robot output."""
        self.stopped = True
        self.held_keys.clear()
        self.pad_command = [0, 0, 0]
        self.gait.halt()
        self.serial.send("k")
        self.udp.send("k")
        self.v_robot_live.set(False)
        self.log("STOP - walking halted, servos off ('k'), robot output paused. "
                 "Tick 'Send to robot' to resume.", "err")

    def _live_toggled(self):
        if self.v_robot_live.get():
            self.stopped = False
            self._last_sent = None   # resend the current pose straight away
            self._manual_dirty = True
            self.log("Robot output resumed.", "info")
        else:
            self.log("Robot output paused - the simulator still follows the controls.", "info")

    def stand(self):
        self.pad_command = [0, 0, 0]
        self.held_keys.clear()
        self.gait.stop()
        if self.stopped:
            self.stopped = False
            self.log("Standing. Robot output is still paused - tick 'Send to robot' to resume.", "info")

    def default_pose(self):
        for leg in kin.LEGS:
            for v, d in zip(self.v_angles[leg], DEFAULT_ANGLES):
                v.set(d)
        self.send_command("d")

    def reset_body(self):
        for v in self.v_body_t + self.v_body_r:
            v.set(0.0)

    def reset_feet(self):
        for leg in kin.LEGS:
            for v in self.v_feet[leg]:
                v.set(0.0)
        self._manual_dirty = True

    def _manual_changed(self):
        self._manual_dirty = True

    def _gait_changed(self):
        for key in GAIT_KEYS:
            setattr(self.gait.params, key, self.v_gait[key].get())

    def save_gait(self):
        self.settings.set_section("GAIT", {k: self.v_gait[k].get() for k in GAIT_KEYS})
        self.log("Gait settings saved to config.ini", "info")

    def reset_gait(self):
        from gait import GaitParams
        defaults = GaitParams()
        for key in GAIT_KEYS:
            self.v_gait[key].set(getattr(defaults, key))
        self._gait_changed()

    def _pid_changed(self):
        g = {k: self.v_pid[k].get() for k in PID_KEYS}
        self.pid_x.tunings = (g["x_Kp"], g["x_Ki"], g["x_Kd"])
        self.pid_y.tunings = (g["y_Kp"], g["y_Ki"], g["y_Kd"])

    def _balance_toggled(self):
        self.reset_pid()
        if not self.v_balance.get():
            self._set(self.lbl_pid_x, text="")
            self._set(self.lbl_pid_y, text="")

    def save_pid(self):
        self.settings.set_section("PID_CONFIG", {k: self.v_pid[k].get() for k in PID_KEYS})
        self.log("Balance gains saved to config.ini", "info")

    def load_pid(self):
        self.settings = Settings(CONFIG_PATH)
        for key, value in self.settings.get_section("PID_CONFIG", PID_KEYS).items():
            self.v_pid[key].set(value)
        self._pid_changed()

    def reset_pid(self):
        self.pid_x.reset()
        self.pid_y.reset()

    def send_imu_config(self):
        values = self.settings.get_section("IMU_CONFIG", IMU_KEYS)
        self.send_command("C " + " ".join("%g" % values[k] for k in IMU_KEYS))

    def _show_saved_imu(self):
        v = self.settings.get_section("IMU_CONFIG", IMU_KEYS)
        self.lbl_imu_saved.configure(text=(
            "saved:  mag bias   %8.2f %8.2f %8.2f\n"
            "        gyro bias  %8.2f %8.2f %8.2f\n"
            "        acc bias   %8.2f %8.2f %8.2f\n"
            "        mag scale  %8.2f %8.2f %8.2f") % tuple(v[k] for k in IMU_KEYS))

    def _tab_changed(self, _):
        mode = self.tab_modes.get(self.tabs.select(), "pose")
        if mode != self.mode:
            if self.mode == "pose":
                self.gait.halt()
                self.pad_command = [0, 0, 0]
                self.held_keys.clear()
            self.mode = mode
            self._last_sent = None
            if mode == "pose":
                self.reset_pid()
            # Feet/servo tabs send only when a slider moves, so switching tabs
            # never makes the robot jump.

    # ---------------------------------------------------------------- log --
    def log(self, text, tag="rx"):
        c = self.console
        c.configure(state="normal")
        c.insert("end", text + "\n", tag)
        lines = int(c.index("end-1c").split(".")[0])
        if lines > LOG_MAX_LINES:
            c.delete("1.0", "%d.0" % (lines - LOG_MAX_LINES))
        c.see("end")
        c.configure(state="disabled")

    def _clear_log(self):
        self.console.configure(state="normal")
        self.console.delete("1.0", "end")
        self.console.configure(state="disabled")

    def _entry_send(self, _=None):
        cmd = self.entry.get().strip()
        if not cmd:
            return
        self._cmd_history.append(cmd)
        self._history_pos = len(self._cmd_history)
        self.entry.delete(0, "end")
        self.send_command(cmd)

    def _history(self, step):
        if not self._cmd_history:
            return "break"
        self._history_pos = max(0, min(len(self._cmd_history), self._history_pos + step))
        self.entry.delete(0, "end")
        if self._history_pos < len(self._cmd_history):
            self.entry.insert(0, self._cmd_history[self._history_pos])
        return "break"

    def _log_exception(self):
        tb = traceback.format_exc()
        key = tb.strip().splitlines()[-1]
        print(tb)
        if key not in self._error_seen:  # show each distinct error once
            self._error_seen.add(key)
            self.log("ERROR: " + key + "  (full traceback in the terminal)", "err")

    def _report_exception(self, *_):
        self._log_exception()

    # -------------------------------------------------------------- lifecycle --
    def on_close(self):
        try:
            if self.sim:
                self.sim.stop()
            self.serial.disconnect()
        finally:
            self.root.destroy()

    def run(self):
        self.root.mainloop()


if __name__ == "__main__":
    YertleApp().run()
