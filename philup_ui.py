#!/usr/bin/env python3
"""
PhilUp Robot App
----------------
Customer-facing control app for the PhilUp cleaning robot.

  1. Map your space   build a map (SLAM), drive the robot, mark the ramp,
                      save the map
  2. Plan route       generate coverage waypoints, preview them
  3. Clean            start navigation, locate the robot, follow the route

All robot commands run on the robot over SSH. Downloading and plotting the
route preview run on this computer.

Requirements on this computer: python3 + tkinter, ssh, scp, sshpass.
"""

import os
import queue
import re
import shlex
import shutil
import subprocess
import threading
import tkinter as tk
import tkinter.font as tkfont
from tkinter import ttk, messagebox

# ----------------------------------------------------------------------------
# Fixed configuration
# ----------------------------------------------------------------------------
DEFAULT_HOST = "philup@philup.wifi.local.cmu.edu"
DEFAULT_PASSWORD = "philup"
# ROS_DOMAIN_ID must match the robot's ~/.bashrc (the app doesn't read it)
DEFAULT_SETUP = ("export ROS_DOMAIN_ID=3; "
                 "source /opt/ros/$(ls /opt/ros | head -n1)/setup.bash; "
                 "cd ~/ros2_ws && source install/setup.bash")
DEFAULT_LOCAL_DIR = "~/waypoint_test"
DEFAULT_PLOT_SCRIPT = "~/waypoint_test/plot_waypoints.py"

MAP_NAME = "map"
FREE_THRESH = "0.196"
ROBOT_WIDTH = "0.254"
OBSTACLE_CLEARANCE = "0.3"      # default; adjustable on the Plan route tab
CLEARANCE_MIN, CLEARANCE_MAX = 0.17, 0.6   # 0.17 = half the robot width

ROBOT_MAP_DIR = "$HOME/ros2_ws/src/philup_clean/map"     # on the robot
ROBOT_MAP_DIR_SCP = "ros2_ws/src/philup_clean/map"       # same, for scp

COMMANDS = {
    "Bringup": "ros2 launch philup_teleop bringup.launch.py",
    "Teleop": "ros2 run teleop_twist_keyboard teleop_twist_keyboard",
    "SLAM": ("ros2 run slam_toolbox async_slam_toolbox_node --ros-args "
             "--params-file ~/ros2_ws/src/philup_teleop/config/"
             "mapper_params_online_async.yaml -p use_sim_time:=false"),
    "RampSave": f"ros2 run philup_clean record_ramp save "
                f"{ROBOT_MAP_DIR}/ramp_pose.json",
    "MapSave": (f"ros2 run nav2_map_server map_saver_cli "
                f"-f {ROBOT_MAP_DIR}/{MAP_NAME} "
                f"--ros-args -p free_thresh_default:={FREE_THRESH}"),
    "Planner": ("ros2 run philup_clean coverage_planner --ros-args "
                f"-p map_path:={ROBOT_MAP_DIR}/{MAP_NAME}.pgm "
                f"-p output_path:={ROBOT_MAP_DIR}/waypoints.json "
                f"-p robot_width:={ROBOT_WIDTH} "
                "-p obstacle_clearance:=CLEARANCE "
                f"-p ramp_file:={ROBOT_MAP_DIR}/ramp_pose.json"),
    "Nav": "ros2 launch philup_clean nav.launch.py",
    "RampInit": f"ros2 run philup_clean record_ramp initialize "
                f"{ROBOT_MAP_DIR}/ramp_pose.json",
    "Adapter": f"ros2 run philup_clean waypoint_adapter "
               f"{ROBOT_MAP_DIR}/waypoints.json",
    "EStop": "ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}'",
    "Yeehaw": "ros2 run philup_clean yeehaw_node",
    "ServoClose": "ros2 run philup_clean servo_close",
}

# The eyes node must run as root (NeoPixels on GPIO 18). It is started with
# sudo using the robot password, and re-sources ROS because sudo resets the
# environment. H = philup's home, USP = philup's pip --user packages.
# Root and normal-user ROS nodes can't exchange data over Fast DDS shared
# memory (permissions), so the eyes node uses UDP only.
UDP_ONLY_XML = (
    '<?xml version="1.0" encoding="UTF-8" ?>'
    '<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">'
    '<transport_descriptors><transport_descriptor>'
    '<transport_id>udp_only</transport_id><type>UDPv4</type>'
    '</transport_descriptor></transport_descriptors>'
    '<participant profile_name="udp_only" is_default_profile="true"><rtps>'
    '<userTransports><transport_id>udp_only</transport_id></userTransports>'
    '<useBuiltinTransports>false</useBuiltinTransports>'
    '</rtps></participant></profiles>')
EYES_INNER = ("printf '%s' " + shlex.quote(UDP_ONLY_XML) +
              " > /tmp/philup_udp_only.xml && "
              "export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/philup_udp_only.xml && "
              "source /opt/ros/$(ls /opt/ros | head -n1)/setup.bash && "
              "source \"$H/ros2_ws/install/setup.bash\" && "
              "export PYTHONPATH=\"$USP:$PYTHONPATH\" && "
              "exec ros2 run philup_clean eyes_node")
EYES_PUB_CMD = ("ros2 topic pub -t 4 -r 2 /eyes std_msgs/msg/String "
                "'{{data: {pattern}}}'")

# app button -> (pattern sent on /eyes, label, colour)
EYE_PATTERNS = [
    ("party", "🎉  Party", "#8e44ad"),
    ("searching", "Searching", "#0aa5b8"),
    ("ramp", "On ramp", "#1e9e5a"),
    ("lowbattery", "Low battery", "#d99200"),
    ("lost", "Lost", "#d64545"),
    ("off", "Off", "#4a5160"),
]

# process name -> details tab
PROCS = {"Bringup": "Robot", "SLAM": "Mapping", "Teleop": "Driving",
         "RampSave": "Ramp", "MapSave": "Map", "Planner": "Route",
         "Nav": "Navigation", "RampInit": "Ramp", "Adapter": "Cleaning",
         "EStop": "Cleaning", "Eyes": "Eyes", "Yeehaw": "Ramp test",
         "ServoClose": "Ramp test"}
LOG_TABS = ("Connection", "Eyes", "Ramp test", "Robot", "Mapping", "Driving", "Ramp", "Map",
            "Route", "Preview", "Navigation", "Cleaning")

CONTROL_PATH = os.path.expanduser("~/.ssh/philup-ui-%r@%h-%p")
ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]|\x1b\][^\x07]*\x07")

# teleop_twist_keyboard keys
PAD = [[("u", "↖"), ("i", "↑"), ("o", "↗")],
       [("j", "↺"), ("k", "■"), ("l", "↻")],
       [("m", "↙"), (",", "↓"), (".", "↘")]]
KEYBOARD_ALIASES = {"Up": "i", "Down": ",", "Left": "j", "Right": "l",
                    "space": "k"}
ALL_MOVE = {k for row in PAD for k, _ in row}
DRIVE_KEYS = ALL_MOVE - {"k"}
VALID_KEYS = ALL_MOVE | set("qzwxec")

# colours
BG = "#f3f5f9"
CARD = "#ffffff"
BORDER = "#dfe4ec"
TEXT = "#1d2433"
MUTED = "#6b7385"
ACCENT = "#2f6fed"
ACCENT_DARK = "#2459c4"
GOOD = "#1e9e5a"
BAD = "#d64545"
WARN = "#d98b00"
HEADER = "#1c2740"


def ssh_opts():
    return ["-o", "ControlMaster=auto",
            "-o", f"ControlPath={CONTROL_PATH}",
            "-o", "ControlPersist=1800",
            "-o", "ServerAliveInterval=5",
            "-o", "ConnectTimeout=8",
            "-o", "StrictHostKeyChecking=accept-new"]


def remote_shell(setup, cmd):
    return f"bash -lc {shlex.quote(setup + '; ' + cmd)}"


# ----------------------------------------------------------------------------
# Remote process (runs over the shared SSH connection with a TTY)
# ----------------------------------------------------------------------------
class RemoteProc:
    def __init__(self, name, log, out_queue):
        self.name, self.log, self.q = name, log, out_queue
        self.proc = None
        self.rc = None

    @property
    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def start(self, host, setup, cmd, shown=None):
        if self.running:
            return
        argv = ["ssh", "-tt", *ssh_opts(), host, remote_shell(setup, cmd)]
        self.q.put((self.log, f"\n$ {shown or cmd}\n"))
        self.rc = None
        self.proc = subprocess.Popen(
            argv, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, bufsize=0)
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        p = self.proc
        fd = p.stdout.fileno()
        while True:
            try:
                data = os.read(fd, 4096)
            except OSError:
                break
            if not data:
                break
            text = ANSI_RE.sub("", data.decode(errors="replace"))
            self.q.put((self.log, text.replace("\r\n", "\n").replace("\r", "")))
        self.rc = p.wait()
        self.q.put((self.log, f"[{self.name} exited with code {self.rc}]\n"))
        self.q.put(("__state__", self.name))

    def send(self, data):
        if self.running:
            try:
                self.proc.stdin.write(data.encode())
                self.proc.stdin.flush()
            except (BrokenPipeError, OSError):
                pass

    def stop(self):
        if not self.running:
            return
        p = self.proc
        self.send("\x03")  # Ctrl-C -> graceful ROS shutdown

        def killer():
            try:
                p.wait(timeout=6)
            except subprocess.TimeoutExpired:
                p.terminate()
                try:
                    p.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    p.kill()
        threading.Thread(target=killer, daemon=True).start()


# ----------------------------------------------------------------------------
# App
# ----------------------------------------------------------------------------
class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("PhilUp")
        self.geometry("1200x820")
        self.minsize(1000, 680)
        self.configure(bg=BG)

        self.q = queue.Queue()
        self.procs = {n: RemoteProc(n, log, self.q) for n, log in PROCS.items()}
        self.connected = False
        self._stop_after = None
        self._hold_after = None
        self._plot_img = None
        self._stop_requested = set()

        self.host = tk.StringVar(value=DEFAULT_HOST)
        self.password = tk.StringVar(value=DEFAULT_PASSWORD)
        self.setup = tk.StringVar(value=DEFAULT_SETUP)
        self.local_dir = tk.StringVar(value=DEFAULT_LOCAL_DIR)
        self.plot_script = tk.StringVar(value=DEFAULT_PLOT_SCRIPT)
        self.stdin_text = tk.StringVar()
        self.clearance = tk.StringVar(value=OBSTACLE_CLEARANCE)

        # name -> (start_btn, stop_btn, status_label, kind)
        self.proc_widgets = {}
        # name -> (start_btn, confirm_btn, cancel_btn) for Enter prompts
        self.confirm_btns = {}
        self._fonts()
        self._styles()
        self._build()
        self.bind_all("<KeyPress>", self._on_key_press)
        self.bind_all("<KeyRelease>", self._on_key_release)
        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self.after(50, self._poll)
        self._refresh_states()

    # ================================================================ style
    def _fonts(self):
        base = tkfont.nametofont("TkDefaultFont").actual()["family"]
        self.f_title = tkfont.Font(family=base, size=17, weight="bold")
        self.f_h = tkfont.Font(family=base, size=12, weight="bold")
        self.f_body = tkfont.Font(family=base, size=10)
        self.f_small = tkfont.Font(family=base, size=9)
        self.f_num = tkfont.Font(family=base, size=11, weight="bold")
        self.f_pad = tkfont.Font(family=base, size=20)
        self.f_big = tkfont.Font(family=base, size=13, weight="bold")

    def _styles(self):
        s = ttk.Style(self)
        try:
            s.theme_use("clam")
        except tk.TclError:
            pass
        s.configure(".", background=BG, foreground=TEXT, font=self.f_body)

        def btn(name, bg, fg, active, border=None, font=None, pad=(14, 7)):
            s.configure(name, background=bg, foreground=fg, borderwidth=1,
                        bordercolor=border or bg, lightcolor=bg, darkcolor=bg,
                        focuscolor=bg, padding=pad, font=font or self.f_body)
            s.map(name, background=[("disabled", "#e6e9ef"),
                                    ("active", active)],
                  foreground=[("disabled", "#a3aab8")],
                  bordercolor=[("disabled", "#e6e9ef")],
                  lightcolor=[("disabled", "#e6e9ef"), ("active", active)],
                  darkcolor=[("disabled", "#e6e9ef"), ("active", active)])

        btn("Primary.TButton", ACCENT, "white", ACCENT_DARK)
        btn("Secondary.TButton", CARD, TEXT, "#eef1f6", border=BORDER)
        btn("Danger.TButton", BAD, "white", "#b83838", font=self.f_h)
        btn("Header.TButton", "#2d3a5a", "white", "#3a4a70")
        btn("Pad.TButton", "#eef2fb", TEXT, "#dce5f8", border="#d3dcef",
            font=self.f_pad, pad=(4, 8))
        btn("Go.TButton", GOOD, "white", "#178049")
        for name, _, color in EYE_PATTERNS:
            btn(f"Eye_{name}.TButton", color, "white", color,
                font=self.f_big, pad=(10, 22))
        btn("Big.TButton", GOOD, "white", "#178049", font=self.f_big,
            pad=(20, 10))

        s.configure("TNotebook", background=BG, borderwidth=0,
                    tabmargins=(0, 0, 0, 0))
        s.configure("TNotebook.Tab", background=BG, foreground=MUTED,
                    padding=(20, 9), font=self.f_h, borderwidth=0)
        s.map("TNotebook.Tab", background=[("selected", CARD)],
              foreground=[("selected", ACCENT)])
        s.configure("Log.TNotebook.Tab", font=self.f_small, padding=(10, 4))
        s.configure("TEntry", fieldbackground=CARD, padding=4)

    # helpers -------------------------------------------------------------
    def card(self, parent, **pack):
        f = tk.Frame(parent, bg=CARD, highlightthickness=1,
                     highlightbackground=BORDER, padx=16, pady=12)
        f.pack(**dict({"fill": "x", "pady": 6}, **pack))
        return f

    def label(self, parent, text, font=None, fg=TEXT, **kw):
        return tk.Label(parent, text=text, font=font or self.f_body, fg=fg,
                        bg=parent["bg"], justify="left", **kw)

    def step(self, parent, num, title, desc, proc=None, start_text="Start",
             stop_text="Stop", kind="long", start_cmd=None,
             confirm_text=None, show_stop=False, wrap=400):
        c = self.card(parent)
        top = tk.Frame(c, bg=CARD)
        top.pack(fill="x")
        badge = tk.Label(top, text=str(num), font=self.f_num, fg="white",
                         bg=ACCENT, width=2)
        badge.pack(side="left", padx=(0, 10))
        self.label(top, title, self.f_h).pack(side="left")
        status = self.label(top, "", self.f_small, fg=MUTED)
        status.pack(side="right")
        self.label(c, desc, fg=MUTED, wraplength=wrap).pack(
            anchor="w", pady=(6, 0))
        if proc:
            row = tk.Frame(c, bg=CARD)
            row.pack(anchor="w", pady=(10, 0))
            start = ttk.Button(row, text=start_text, style="Primary.TButton",
                               command=start_cmd or
                               (lambda: self.start_proc(proc)))
            start.pack(side="left")
            stop = ttk.Button(row, text=stop_text, style="Secondary.TButton",
                              command=lambda: self.stop_proc(proc))
            if kind == "long" or show_stop:
                stop.pack(side="left", padx=8)
            self.proc_widgets[proc] = (start, stop, status, kind)
            if confirm_text:
                # shown only while the command waits for Enter
                confirm = ttk.Button(row, text=confirm_text,
                                     style="Go.TButton",
                                     command=lambda: self.confirm(proc))
                cancel = ttk.Button(row, text="Cancel",
                                    style="Secondary.TButton",
                                    command=lambda: self.stop_proc(proc))
                self.confirm_btns[proc] = (start, confirm, cancel)
        return c

    # ================================================================ layout
    def _build(self):
        self._build_header()

        # bottom: details (logs) toggle
        bottom = tk.Frame(self, bg=BG)
        bottom.pack(side="bottom", fill="x", padx=16, pady=(0, 10))
        bar = tk.Frame(bottom, bg=BG)
        bar.pack(fill="x")
        self.details_btn = ttk.Button(bar, text="▸ Show details",
                                      style="Secondary.TButton",
                                      command=self.toggle_details)
        self.details_btn.pack(side="left")
        self.footer_msg = self.label(bar, "", self.f_small, fg=MUTED)
        self.footer_msg.pack(side="left", padx=12)
        self.details = tk.Frame(bottom, bg=BG)
        self._build_logs(self.details)

        self.tabs = ttk.Notebook(self)
        self.tabs.pack(fill="both", expand=True, padx=16, pady=(12, 6))
        self._build_mapping_tab()
        self._build_route_tab()
        self._build_clean_tab()
        self._build_eyes_tab()

    def _build_header(self):
        h = tk.Frame(self, bg=HEADER, padx=18, pady=12)
        h.pack(fill="x")
        tk.Label(h, text="PhilUp", font=self.f_title, fg="white",
                 bg=HEADER).pack(side="left")

        ttk.Button(h, text="■  STOP ROBOT", style="Danger.TButton",
                   command=self.stop_all).pack(side="right")
        ttk.Button(h, text="⚙", width=3, style="Header.TButton",
                   command=self.open_settings).pack(side="right", padx=8)

        sep = tk.Frame(h, bg="#33415f", width=1)
        sep.pack(side="right", fill="y", padx=10)

        # robot power (bringup)
        self.power_btn = ttk.Button(h, text="Turn on robot",
                                    style="Primary.TButton",
                                    command=self.toggle_power)
        self.power_btn.pack(side="right")
        self.power_lbl = tk.Label(h, text="● Robot off", font=self.f_body,
                                  fg="#aab4cc", bg=HEADER)
        self.power_lbl.pack(side="right", padx=10)

        sep = tk.Frame(h, bg="#33415f", width=1)
        sep.pack(side="right", fill="y", padx=10)

        self.btn_connect = ttk.Button(h, text="Connect",
                                      style="Primary.TButton",
                                      command=self.connect)
        self.btn_connect.pack(side="right")
        self.status = tk.Label(h, text="● Not connected", font=self.f_body,
                               fg="#ff8a8a", bg=HEADER)
        self.status.pack(side="right", padx=10)

    # ------------------------------------------------------------- Mapping
    def _tab(self, title, intro):
        tab = tk.Frame(self.tabs, bg=BG, padx=4, pady=10)
        self.tabs.add(tab, text=title)
        self.label(tab, intro, fg=MUTED).pack(anchor="w", pady=(0, 4))
        body = tk.Frame(tab, bg=BG)
        body.pack(fill="both", expand=True)
        left = tk.Frame(body, bg=BG, width=470)
        left.pack(side="left", fill="y", padx=(0, 14))
        left.pack_propagate(False)
        right = tk.Frame(body, bg=BG)
        right.pack(side="left", fill="both", expand=True)
        return left, right

    def _build_mapping_tab(self):
        left, right = self._tab(
            "  ①  Map your space  ",
            "Connect and turn on the robot, then follow the steps in order.")
        self.step(left, 1, "Start mapping",
                  "The robot starts drawing a map of the room as it moves.",
                  proc="SLAM", start_text="Start mapping", stop_text="Stop")
        self.step(left, 2, "Drive around the room",
                  "Use the controls on the right to drive slowly through "
                  "the whole area you want cleaned.")
        self.step(left, 3, "Mark the ramp",
                  "Drive the robot onto its ramp and press Mark ramp. "
                  "When it's sitting still on the ramp, press Record ramp "
                  "position.",
                  proc="RampSave", start_text="Mark ramp", kind="once",
                  confirm_text="✓ Record ramp position")
        self.step(left, 4, "Save the map",
                  "When the whole room is covered, save the map.",
                  proc="MapSave", start_text="Save map", kind="once")

        # driving card
        c = self.card(right, fill="both", expand=True)
        top = tk.Frame(c, bg=CARD)
        top.pack(fill="x")
        self.label(top, "Drive the robot", self.f_h).pack(side="left")
        self.drive_status = self.label(top, "", self.f_small, fg=MUTED)
        self.drive_status.pack(side="right")
        self.drive_btn = ttk.Button(c, text="Enable driving",
                                    style="Primary.TButton",
                                    command=self.toggle_driving)
        self.drive_btn.pack(anchor="w", pady=(10, 0))

        pad = tk.Frame(c, bg=CARD)
        pad.pack(pady=14)
        for r, row in enumerate(PAD):
            for col, (key, sym) in enumerate(row):
                b = ttk.Button(pad, text=sym, width=4, style="Pad.TButton")
                b.grid(row=r, column=col, padx=4, pady=4)
                if key == "k":
                    b.configure(command=lambda: self.teleop_key("k"))
                else:
                    b.bind("<ButtonPress-1>",
                           lambda e, k=key: self._hold_start(k))
                    b.bind("<ButtonRelease-1>", lambda e: self._hold_end())

        sp = tk.Frame(c, bg=CARD)
        sp.pack()
        self.label(sp, "Speed").pack(side="left", padx=(0, 8))
        ttk.Button(sp, text="− Slower", style="Secondary.TButton",
                   command=lambda: self.teleop_key("z")).pack(side="left")
        ttk.Button(sp, text="+ Faster", style="Secondary.TButton",
                   command=lambda: self.teleop_key("q")).pack(side="left",
                                                               padx=6)
        self.label(c, "Hold a button to move, let go to stop.", self.f_small,
                   fg=MUTED).pack(pady=(14, 0))

    # --------------------------------------------------------------- Route
    def _build_route_tab(self):
        left, right = self._tab(
            "  ②  Plan route  ",
            "Create the cleaning route from your saved map.")
        self.step(left, 1, "Plan the cleaning route",
                  "The robot works out the best path to cover every part "
                  "of the map. Mapping and driving are turned off first.",
                  proc="Planner", start_text="Plan route", kind="once",
                  start_cmd=self.run_planner)
        card = left.winfo_children()[-1]
        btn_row = self.proc_widgets["Planner"][0].master
        row = tk.Frame(card, bg=CARD)
        row.pack(anchor="w", pady=(10, 0), before=btn_row)
        self.label(row, "Distance from walls & obstacles").pack(side="left")
        ttk.Spinbox(row, textvariable=self.clearance, from_=CLEARANCE_MIN,
                    to=CLEARANCE_MAX, increment=0.05, width=5,
                    format="%.2f").pack(side="left", padx=(8, 4))
        self.label(row, "m", fg=MUTED).pack(side="left")
        self.label(card, "Bigger keeps the route further from walls but "
                   "cleans less close to them. Press Plan route again "
                   "after changing it.", self.f_small, fg=MUTED,
                   wraplength=400).pack(anchor="w", pady=(4, 0),
                                        before=btn_row)
        c = self.step(left, 2, "Preview the route",
                      "Download the map and route to this computer and "
                      "show them on the right.")
        row = tk.Frame(c, bg=CARD)
        row.pack(anchor="w", pady=(10, 0))
        self.btn_download = ttk.Button(row, text="Show preview",
                                       style="Primary.TButton",
                                       command=self.download_and_plot)
        self.btn_download.pack(side="left")
        ttk.Button(row, text="Open full size", style="Secondary.TButton",
                   command=self.open_plot).pack(side="left", padx=8)
        self.preview_status = self.label(row, "", self.f_small, fg=MUTED)
        self.preview_status.pack(side="left")

        c = self.card(right, fill="both", expand=True)
        self.label(c, "Route preview", self.f_h).pack(anchor="w")
        self.plot_label = tk.Label(c, text="Your route will appear here.",
                                   bg="#f7f8fb", fg=MUTED, font=self.f_body)
        self.plot_label.pack(fill="both", expand=True, pady=(8, 0))

    # --------------------------------------------------------------- Clean
    def _build_eyes_tab(self):
        tab = tk.Frame(self.tabs, bg=BG, padx=4, pady=10)
        self.tabs.add(tab, text="  ④  Testing  ")
        self.label(tab, "Try out parts of the robot without running a full "
                   "clean.", fg=MUTED).pack(anchor="w", pady=(0, 4))
        body = tk.Frame(tab, bg=BG)
        body.pack(fill="both", expand=True)

        # ramp drop-off test (right column)
        side = tk.Frame(body, bg=BG, width=400)
        side.pack(side="right", fill="y", padx=(14, 0))
        side.pack_propagate(False)
        self.step(side, 1, "Ramp drop-off test",
                  "Runs only the drop-off: the robot drives forward until "
                  "it presses the ramp switch, tips the bin, then backs "
                  "up. Line it up facing the ramp first.",
                  proc="Yeehaw", start_text="Run drop-off",
                  stop_text="■ Stop", kind="once", show_stop=True, wrap=330,
                  start_cmd=self.run_yeehaw)
        self.step(side, 2, "Close the bin servo",
                  "Moves the ramp servo back to its closed position. "
                  "Nothing else moves.",
                  proc="ServoClose", start_text="Close servo", kind="once",
                  wrap=330)

        c = self.card(body, side="left", fill="both", expand=True)
        top = tk.Frame(c, bg=CARD)
        top.pack(fill="x")
        self.label(top, "Eyes", self.f_h).pack(side="left")
        self.eyes_now = self.label(top, "", self.f_small, fg=MUTED)
        self.eyes_now.pack(side="right")
        grid = tk.Frame(c, bg=CARD)
        grid.pack(fill="both", expand=True, pady=(14, 0))
        for i, (name, text, _) in enumerate(EYE_PATTERNS):
            ttk.Button(grid, text=text, style=f"Eye_{name}.TButton",
                       command=lambda n=name, t=text: self.set_eyes(n, t)
                       ).grid(row=i // 2, column=i % 2, sticky="nsew",
                              padx=6, pady=6)
        for col in range(2):
            grid.columnconfigure(col, weight=1)
        for row in range(3):
            grid.rowconfigure(row, weight=1)
        self.label(c, "If the eyes are off, the first press turns them on "
                   "(takes a few seconds).", self.f_small, fg=MUTED).pack(
            anchor="w", pady=(8, 0))

    def _build_clean_tab(self):
        left, right = self._tab(
            "  ③  Clean  ",
            "Place the robot on its ramp, then follow the steps.")
        self.step(left, 1, "Get ready",
                  "Starts the robot's navigation using the saved map.",
                  proc="Nav", start_text="Get ready", stop_text="Stop",
                  start_cmd=self.run_nav)
        self.step(left, 2, "Find the robot",
                  "With the robot on its ramp, press Locate so it knows "
                  "where it is on the map.",
                  proc="RampInit", start_text="Locate", kind="once")
        self.step(left, 3, "Turn on eyes",
                  "Starts the eye lights. While cleaning they change by "
                  "themselves: searching on the route, green at the ramp, "
                  "party when done.",
                  proc="Eyes", start_text="Turn on eyes",
                  stop_text="Turn off eyes")

        c = self.card(right, fill="both", expand=True)
        badge_row = tk.Frame(c, bg=CARD)
        badge_row.pack(fill="x")
        tk.Label(badge_row, text="4", font=self.f_num, fg="white", bg=ACCENT,
                 width=2).pack(side="left", padx=(0, 10))
        self.label(badge_row, "Clean", self.f_h).pack(side="left")
        self.clean_status = self.label(c, "",
                                       self.f_big, fg=MUTED)
        self.clean_status.pack(pady=(30, 16))
        self.clean_btn = ttk.Button(c, text="▶  Start cleaning",
                                    style="Big.TButton",
                                    command=self.toggle_cleaning)
        self.clean_btn.pack(ipadx=20)
        ttk.Button(c, text="■  EMERGENCY STOP", style="Danger.TButton",
                   command=self.estop).pack(fill="x", ipady=12,
                                            pady=(40, 4), padx=30)
        self.label(c, "Stops the robot immediately.", self.f_small,
                   fg=MUTED).pack()

    # ------------------------------------------------------------- details
    def _build_logs(self, parent):
        hdr = tk.Frame(parent, bg=BG)
        hdr.pack(fill="x", pady=(8, 4))
        self.label(hdr, "Technical details", self.f_small, fg=MUTED).pack(
            side="left")
        ttk.Button(hdr, text="Clear", style="Secondary.TButton",
                   command=self._clear_log).pack(side="right")
        ttk.Button(hdr, text="Send", style="Secondary.TButton",
                   command=self._send_stdin).pack(side="right", padx=(4, 12))
        e = ttk.Entry(hdr, textvariable=self.stdin_text, width=28)
        e.pack(side="right")
        e.bind("<Return>", lambda _e: self._send_stdin())
        self.label(hdr, "Type a reply:", self.f_small, fg=MUTED).pack(
            side="right", padx=4)

        self.nb = ttk.Notebook(parent, style="Log.TNotebook")
        self.nb.pack(fill="both", expand=True)
        self.logs = {}
        for name in LOG_TABS:
            frame = tk.Frame(self.nb, bg="#111")
            txt = tk.Text(frame, wrap="none", bg="#14181f", fg="#d6dbe5",
                          height=10, insertbackground="#ddd", relief="flat",
                          font=("Monospace", 9), padx=6, pady=4)
            ys = ttk.Scrollbar(frame, orient="vertical", command=txt.yview)
            txt.configure(yscrollcommand=ys.set, state="disabled")
            ys.pack(side="right", fill="y")
            txt.pack(fill="both", expand=True)
            self.nb.add(frame, text=name)
            self.logs[name] = txt

    def toggle_details(self, show=None):
        visible = self.details.winfo_ismapped()
        if show is None:
            show = not visible
        if show and not visible:
            self.details.pack(fill="both", expand=True)
            self.details_btn.configure(text="▾ Hide details")
        elif not show and visible:
            self.details.pack_forget()
            self.details_btn.configure(text="▸ Show details")

    # ------------------------------------------------------------ settings
    def open_settings(self):
        w = tk.Toplevel(self, bg=BG, padx=20, pady=16)
        w.title("Settings")
        w.transient(self)
        w.resizable(False, False)
        self.label(w, "Settings", self.f_h).grid(row=0, column=0,
                                                 columnspan=2, sticky="w",
                                                 pady=(0, 10))
        fields = (("Robot address", self.host, None),
                  ("Password", self.password, "•"),
                  ("Robot environment", self.setup, None),
                  ("Preview folder", self.local_dir, None),
                  ("Preview script", self.plot_script, None))
        for i, (lbl, var, show) in enumerate(fields, 1):
            self.label(w, lbl).grid(row=i, column=0, sticky="w", pady=3)
            ttk.Entry(w, textvariable=var, width=60, show=show).grid(
                row=i, column=1, sticky="we", padx=(10, 0), pady=3)
        row = tk.Frame(w, bg=BG)
        row.grid(row=len(fields) + 1, column=0, columnspan=2, sticky="e",
                 pady=(12, 0))
        ttk.Button(row, text="Open robot terminal", style="Secondary.TButton",
                   command=self.open_terminal).pack(side="left", padx=6)
        ttk.Button(row, text="Done", style="Primary.TButton",
                   command=w.destroy).pack(side="left")

    # ============================================================== logging
    def log(self, name, text):
        self.q.put((name, text))

    def show_log(self, name):
        self.nb.select(LOG_TABS.index(name))

    def _append(self, name, text):
        w = self.logs[name]
        at_end = w.yview()[1] > 0.99
        w.configure(state="normal")
        w.insert("end", text)
        if int(w.index("end-1c").split(".")[0]) > 5000:
            w.delete("1.0", "1000.0")
        w.configure(state="disabled")
        if at_end:
            w.see("end")

    def _clear_log(self):
        w = self.logs[self.nb.tab(self.nb.select(), "text")]
        w.configure(state="normal")
        w.delete("1.0", "end")
        w.configure(state="disabled")

    def _send_stdin(self):
        tab = self.nb.tab(self.nb.select(), "text")
        for p in self.procs.values():
            if p.log == tab and p.running:
                p.send(self.stdin_text.get() + "\n")
                self.stdin_text.set("")
                return
        messagebox.showinfo("Nothing running",
                            f"Nothing is running under {tab} right now.")

    def notify(self, text, color=MUTED):
        self.footer_msg.configure(text=text, fg=color)

    def _poll(self):
        try:
            while True:
                name, data = self.q.get_nowait()
                if name == "__state__":
                    self._proc_ended(data)
                elif name == "__connected__":
                    self._set_connected(data)
                elif name == "__plot__":
                    self._plot_done(data)
                else:
                    self._append(name, data)
        except queue.Empty:
            pass
        self.after(50, self._poll)

    # =========================================================== connection
    def connect(self):
        host, pw = self.host.get().strip(), self.password.get()
        self.status.configure(text="● Connecting…", fg="#ffd27a")
        self.btn_connect.configure(state="disabled")
        self.log("Connection", f"$ ssh {host}\n")

        def run(argv, env=None):
            try:
                return subprocess.run(argv, capture_output=True, text=True,
                                      timeout=25, env=env)
            except subprocess.TimeoutExpired:
                return subprocess.CompletedProcess(argv, 255, "",
                                                   "timed out\n")

        def work():
            os.makedirs(os.path.expanduser("~/.ssh"), exist_ok=True)
            r = run(["ssh", "-o", "BatchMode=yes", *ssh_opts(), host, "true"])
            if r.returncode != 0 and pw:
                if not shutil.which("sshpass"):
                    self.log("Connection", r.stderr +
                             "\nPassword login needs sshpass:\n"
                             "    sudo apt install sshpass\n")
                    self.q.put(("__connected__", "sshpass"))
                    return
                env = dict(os.environ, SSHPASS=pw)
                r = run(["sshpass", "-e", "ssh", "-M", "-N", "-f",
                         "-o", "PreferredAuthentications=password,"
                         "keyboard-interactive", *ssh_opts(), host], env=env)
            if r.returncode != 0:
                self.log("Connection", r.stdout + r.stderr)
                self.q.put(("__connected__", False))
                return
            r = run(["ssh", *ssh_opts(), host,
                     "echo CONNECTED to $(hostname); "
                     "ls /opt/ros 2>/dev/null | sed 's/^/ROS distro: /'"])
            self.log("Connection", r.stdout + r.stderr)
            self.q.put(("__connected__", r.returncode == 0))
        threading.Thread(target=work, daemon=True).start()

    def _set_connected(self, ok):
        self.connected = ok is True
        self.btn_connect.configure(state="normal")
        if ok is True:
            self.status.configure(text="● Connected", fg="#6ee7a0")
            self.btn_connect.configure(text="Reconnect",
                                       style="Header.TButton")
            self.notify("Connected to the robot. Next: turn on the robot.",
                        GOOD)
        else:
            self.status.configure(text="● Not connected", fg="#ff8a8a")
            self.btn_connect.configure(text="Connect", style="Primary.TButton")
            if ok == "sshpass":
                msg = ("This computer is missing a helper program.\n\n"
                       "Open a terminal and run:\n    sudo apt install sshpass")
            else:
                msg = ("Couldn't reach the robot.\n\nMake sure it is "
                       "switched on and on the same Wi-Fi network, then try "
                       "again.")
            messagebox.showerror("Connection failed", msg)

    def _require_connection(self):
        if not self.connected:
            messagebox.showinfo("Not connected",
                                "Press Connect at the top first.")
            return False
        return True

    def open_terminal(self):
        host = self.host.get().strip()
        for term in (["gnome-terminal", "--"], ["konsole", "-e"],
                     ["xfce4-terminal", "-x"], ["xterm", "-e"]):
            try:
                subprocess.Popen([*term, "ssh", *ssh_opts(), host])
                return
            except FileNotFoundError:
                continue
        messagebox.showerror("No terminal", "No terminal program found.")

    # ============================================================ processes
    def start_proc(self, name):
        if not self._require_connection():
            return
        if name not in ("Bringup", "EStop", "Eyes") and \
                not self.procs["Bringup"].running:
            if not messagebox.askyesno(
                    "Robot is off", "The robot isn't turned on from this app. "
                    "Continue anyway?"):
                return
        p = self.procs[name]
        self._stop_requested.discard(name)
        cmd, shown = COMMANDS.get(name), None
        if name == "Planner":
            cmd = cmd.replace("CLEARANCE", f"{self._clearance_value():.2f}")
        if name == "Eyes":
            cmd, shown = self._eyes_cmd()
        try:
            p.start(self.host.get().strip(), self.setup.get(), cmd, shown)
        except Exception as e:  # noqa: BLE001
            messagebox.showerror("Error", str(e))
        self.show_log(p.log)
        self._refresh_states()
        if name in self.confirm_btns and p.running:
            self.notify("When the robot is in position, press "
                        f"{self.confirm_btns[name][1]['text']}.", WARN)

    def stop_proc(self, name):
        p = self.procs[name]
        if name == "Teleop":
            self.teleop_key("k")
        if p.running:
            self._stop_requested.add(name)
            self.log(p.log, "\n[stopping…]\n")
        p.stop()

    def stop_all(self):
        for name in self.procs:
            if name != "EStop":
                self.stop_proc(name)
        self.notify("Everything has been stopped.", BAD)

    def _proc_ended(self, name):
        p = self.procs[name]
        kind = self.proc_widgets.get(name, (None, None, None, "long"))[3]
        stopped = name in self._stop_requested
        finished_ok = name in ("Adapter", "EStop") and p.rc == 0
        if name == "Adapter" and not stopped and p.rc != 0:
            self.clean_status.configure(text="Cleaning stopped unexpectedly.",
                                        fg=BAD)
        if not stopped and not finished_ok and (
                kind == "once" and p.rc != 0 or kind == "long"):
            # unexpected exit / failure -> show details
            self.toggle_details(True)
            self.show_log(p.log)
            self.notify("Something went wrong. See the details below.", BAD)
        elif kind == "once" and p.rc == 0:
            msgs = {"RampSave": "Ramp marked.",
                    "MapSave": "Map saved! Next: go to Plan route.",
                    "Planner": "Route planned! Press Show preview to see it.",
                    "RampInit": "Robot located. Ready to clean.",
                    "Yeehaw": "Drop-off test finished. YEEHAW!",
                    "ServoClose": "Servo closed."}
            self.notify(msgs.get(name, "Done."), GOOD)
        if name == "Adapter" and not stopped and p.rc == 0:
            self.clean_status.configure(text="✓ Cleaning finished!", fg=GOOD)
        self._refresh_states()

    def _stop_then(self, names, then, why):
        running = [n for n in names if self.procs[n].running]
        if not running:
            then()
            return
        if not messagebox.askyesno("Before we continue", why):
            return
        for n in running:
            self.stop_proc(n)

        def wait(tries=0):
            if any(self.procs[n].running for n in running) and tries < 40:
                self.after(250, lambda: wait(tries + 1))
            else:
                then()
        wait()

    def _clearance_value(self):
        try:
            v = float(self.clearance.get())
        except ValueError:
            v = float(OBSTACLE_CLEARANCE)
        v = min(max(v, CLEARANCE_MIN), CLEARANCE_MAX)
        self.clearance.set(f"{v:.2f}")
        return v

    def run_planner(self):
        try:
            float(self.clearance.get())
        except ValueError:
            messagebox.showerror("Distance from obstacles",
                                 "Enter a number of metres, e.g. 0.30.")
            return
        if self._require_connection():
            self._stop_then(["SLAM", "Teleop"],
                            lambda: self.start_proc("Planner"),
                            "Mapping and driving will be turned off to plan "
                            "the route. Continue?")

    def run_nav(self):
        if self._require_connection():
            self._stop_then(["SLAM", "Teleop"], lambda: self.start_proc("Nav"),
                            "Mapping and driving will be turned off to get "
                            "ready for cleaning. Continue?")

    def confirm(self, name):
        """Answer the command's 'press Enter' prompt."""
        self.procs[name].send("\n")
        self.log(self.procs[name].log, "\n[Enter sent]\n")

    def run_yeehaw(self):
        if not self._require_connection():
            return
        if not messagebox.askyesno(
                "Ramp drop-off test",
                "The robot will DRIVE FORWARD until it presses the ramp "
                "switch, tip the bin, then back up about 0.6 m.\n\n"
                "Is it lined up facing the ramp with nothing in the way?"):
            return
        self.start_proc("Yeehaw")

    def _eyes_cmd(self):
        pw = shlex.quote(self.password.get())
        cmd = ('USP=$(python3 -c "import site; '
               'print(site.getusersitepackages())"); '
               f"echo {pw} | sudo -S -p '' env H=\"$HOME\" USP=\"$USP\" "
               "ROS_DOMAIN_ID=\"$ROS_DOMAIN_ID\" "
               f"bash -c {shlex.quote(EYES_INNER)}")
        return cmd, cmd.replace(pw, "'********'")

    def set_eyes(self, pattern, label):
        if not self._require_connection():
            return
        if not self.procs["Eyes"].running:
            self.start_proc("Eyes")
            if not self.procs["Eyes"].running:
                return
            self.notify("Turning on the eyes…", WARN)
            delay = 5000   # give the eyes node time to start
        else:
            delay = 0
        self.eyes_now.configure(text=f"Showing: {label}", fg=GOOD)
        self.after(delay, lambda: self._publish_eyes(pattern))

    def _publish_eyes(self, pattern):
        host, setup = self.host.get().strip(), self.setup.get()
        cmd = EYES_PUB_CMD.format(pattern=pattern)

        def work():
            self.log("Eyes", f"$ {cmd}\n")
            r = subprocess.run(["ssh", *ssh_opts(), host,
                                remote_shell(setup, cmd)],
                               capture_output=True, text=True)
            if r.returncode != 0:
                self.log("Eyes", r.stdout + r.stderr)
        threading.Thread(target=work, daemon=True).start()

    def toggle_power(self):
        if self.procs["Bringup"].running:
            if messagebox.askyesno("Turn off robot",
                                   "Turn off the robot? Everything it is "
                                   "doing will stop."):
                self.stop_all()
        else:
            self.start_proc("Bringup")
            if self.procs["Bringup"].running:
                self.notify("Robot is starting. Next: Start mapping or go "
                            "to Clean.", GOOD)

    def toggle_driving(self):
        if self.procs["Teleop"].running:
            self.stop_proc("Teleop")
        else:
            self.start_proc("Teleop")

    def toggle_cleaning(self):
        if self.procs["Adapter"].running:
            self.stop_proc("Adapter")
            self.clean_status.configure(text="Cleaning stopped.", fg=MUTED)
        else:
            self.start_proc("Adapter")
            if self.procs["Adapter"].running:
                self.clean_status.configure(text="● Cleaning…", fg=GOOD)

    def estop(self):
        self.stop_proc("Adapter")
        self.teleop_key("k")
        if self.connected:
            self.procs["EStop"].start(self.host.get().strip(),
                                      self.setup.get(), COMMANDS["EStop"])
        self.clean_status.configure(text="Emergency stop pressed.", fg=BAD)

    def _refresh_states(self):
        for name, (start, stop, lbl, kind) in self.proc_widgets.items():
            p = self.procs[name]
            running = p.running
            start.configure(state="disabled" if running else "normal")
            stop.configure(state="normal" if running else "disabled")
            if running:
                txt, color = ("● Working…" if kind == "once"
                              else "● On"), (WARN if kind == "once" else GOOD)
            elif p.rc is None:
                txt, color = "", MUTED
            elif kind == "once":
                txt, color = (("✓ Done", GOOD) if p.rc == 0
                              else ("✗ Didn't work", BAD))
            else:
                txt, color = "Off", MUTED
            lbl.configure(text=txt, fg=color)

        for name, (start, confirm, cancel) in self.confirm_btns.items():
            if self.procs[name].running:
                start.pack_forget()
                confirm.pack(side="left")
                cancel.pack(side="left", padx=8)
            else:
                confirm.pack_forget()
                cancel.pack_forget()
                start.pack(side="left")

        on = self.procs["Bringup"].running
        self.power_btn.configure(
            text="Turn off robot" if on else "Turn on robot",
            style="Header.TButton" if on else "Primary.TButton")
        self.power_lbl.configure(text="● Robot on" if on else "● Robot off",
                                 fg="#6ee7a0" if on else "#aab4cc")

        driving = self.procs["Teleop"].running
        self.drive_btn.configure(
            text="Disable driving" if driving else "Enable driving",
            style="Secondary.TButton" if driving else "Primary.TButton")
        self.drive_status.configure(
            text="● Driving enabled" if driving else "Driving off",
            fg=GOOD if driving else MUTED)

        cleaning = self.procs["Adapter"].running
        self.clean_btn.configure(
            text="■  Stop cleaning" if cleaning else "▶  Start cleaning")

    # ======================================================= route preview
    def _plot_path(self):
        return os.path.join(os.path.expanduser(self.local_dir.get().strip()),
                            "waypoints_plot.png")

    def download_and_plot(self):
        if not self._require_connection():
            return
        host = self.host.get().strip()
        local = os.path.expanduser(self.local_dir.get().strip())
        script = os.path.expanduser(self.plot_script.get().strip())
        self.btn_download.configure(state="disabled")
        self.preview_status.configure(text="● Working…", fg=WARN)
        self.show_log("Preview")

        def run(argv, shown, cwd=None):
            self.log("Preview", f"$ {shown}\n")
            try:
                p = subprocess.Popen(argv, stdout=subprocess.PIPE, cwd=cwd,
                                     stderr=subprocess.STDOUT, text=True)
            except FileNotFoundError as e:
                self.log("Preview", f"{e}\n")
                return False
            for line in p.stdout:
                self.log("Preview", line)
            return p.wait() == 0

        def work():
            result = None
            try:
                os.makedirs(local, exist_ok=True)
                for src, dst in ((f"{MAP_NAME}.pgm", "map.pgm"),
                                 (f"{MAP_NAME}.yaml", "map.yaml"),
                                 ("waypoints.json", "waypoints.json")):
                    remote = f"{host}:{ROBOT_MAP_DIR_SCP}/{src}"
                    if not run(["scp", *ssh_opts(), remote,
                                os.path.join(local, dst)],
                               f"scp {remote} {local}/{dst}"):
                        self.log("Preview", f"✗ could not download {src}\n")
                        return
                if not os.path.exists(script):
                    self.log("Preview", f"✗ plot script not found: {script}\n")
                    return
                out = self._plot_path()
                if not run(["python3", script, "--map", "map.yaml",
                            "--waypoints", "waypoints.json", "--output", out],
                           f"python3 {script} --map map.yaml --waypoints "
                           "waypoints.json --output waypoints_plot.png",
                           cwd=local):
                    self.log("Preview", "✗ plotting failed\n")
                    return
                result = out
            finally:
                self.q.put(("__plot__", result))
        threading.Thread(target=work, daemon=True).start()

    def _plot_done(self, path):
        self.btn_download.configure(state="normal")
        if not path:
            self.preview_status.configure(text="✗ Didn't work", fg=BAD)
            self.toggle_details(True)
            self.show_log("Preview")
            self.notify("Couldn't create the preview. See the details below.",
                        BAD)
            return
        self.preview_status.configure(text="✓ Done", fg=GOOD)
        self.notify("Route preview ready. Next: go to Clean.", GOOD)
        try:
            img = tk.PhotoImage(file=path)
        except tk.TclError as e:
            self.plot_label.configure(text=f"Could not show image:\n{e}",
                                      image="")
            return
        self.update_idletasks()
        w = max(self.plot_label.winfo_width(), 300)
        h = max(self.plot_label.winfo_height(), 300)
        s = max(1, -(-img.width() // w), -(-img.height() // h))
        self._plot_img = img.subsample(s) if s > 1 else img
        self.plot_label.configure(image=self._plot_img, text="")

    def open_plot(self):
        path = self._plot_path()
        if not os.path.exists(path):
            messagebox.showinfo("No preview yet", "Press Show preview first.")
            return
        subprocess.Popen(["xdg-open", path])

    # =============================================================== teleop
    def teleop_key(self, key):
        self.procs["Teleop"].send(key)

    def _hold_start(self, key):
        if not self.procs["Teleop"].running:
            self.notify("Press Enable driving first.", WARN)
            return
        self._hold_end(send_stop=False)
        self.teleop_key(key)

        def repeat():
            self.teleop_key(key)
            self._hold_after = self.after(100, repeat)
        self._hold_after = self.after(100, repeat)

    def _hold_end(self, send_stop=True):
        if self._hold_after:
            self.after_cancel(self._hold_after)
            self._hold_after = None
        if send_stop:
            self.teleop_key("k")

    def _kb_active(self, event):
        if (not self.procs["Teleop"].running
                or self.tabs.index(self.tabs.select()) != 0):
            return False
        return not isinstance(event.widget, (tk.Entry, ttk.Entry))

    @staticmethod
    def _event_key(event):
        if event.keysym in KEYBOARD_ALIASES:
            return KEYBOARD_ALIASES[event.keysym]
        ch = event.char.lower() if event.char else ""
        return ch if ch in VALID_KEYS else None

    def _on_key_press(self, event):
        if event.keysym in ("Return", "KP_Enter") and not isinstance(
                event.widget, (tk.Entry, ttk.Entry)):
            for name in self.confirm_btns:
                if self.procs[name].running:
                    self.confirm(name)
                    return "break"
        if not self._kb_active(event):
            return None
        key = self._event_key(event)
        if key is None:
            return None
        if self._stop_after:  # auto-repeat: cancel the pending stop
            self.after_cancel(self._stop_after)
            self._stop_after = None
        self.teleop_key(key)
        return "break"

    def _on_key_release(self, event):
        if not self._kb_active(event):
            return
        if self._event_key(event) in DRIVE_KEYS:
            # delay so OS key auto-repeat (release+press pairs) doesn't stutter
            if self._stop_after:
                self.after_cancel(self._stop_after)

            def stop():
                self._stop_after = None
                self.teleop_key("k")
            self._stop_after = self.after(150, stop)

    # ================================================================ close
    def _on_close(self):
        if any(p.running for p in self.procs.values()):
            if not messagebox.askyesno(
                    "Quit", "Stop the robot and close the app?"):
                return
            self.stop_all()
            self.after(1500, self._final_close)
        else:
            self._final_close()

    def _final_close(self):
        for p in self.procs.values():
            if p.running:
                p.proc.terminate()
        subprocess.run(["ssh", "-o", f"ControlPath={CONTROL_PATH}", "-O",
                        "exit", self.host.get().strip()],
                       capture_output=True)
        self.destroy()


if __name__ == "__main__":
    App().mainloop()
