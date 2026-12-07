import math
import threading
import time
import tkinter as tk
from tkinter import ttk
import serial
from serial.tools import list_ports
from pynput import keyboard, mouse

# ==============================================================================
# Default Configuration
# ==============================================================================
DEFAULT_PORT = "COM5"
DEFAULT_BAUD = 115200
SEND_INTERVAL = 0.05  # 20 Hz update loop

MIN_X, MAX_X = -180.0, 180.0
MIN_Y, MAX_Y = -45.0, 45.0

DEFAULT_STEP_DEG = 5.0
DEFAULT_STEP_POS = 0.05
DEFAULT_TURRET_H = 0.945

DEFAULT_SENS_X = 1.0
DEFAULT_SENS_Y = 0.75
DEFAULT_DEADBAND_DEG = 0.25
DEFAULT_INVERT_X = False
DEFAULT_INVERT_Y = True

# Lissajous defaults:
# x(t) = x_offset + amp_x * sin(a * omega * t + phase_x)
# y(t) = y_offset + amp_y * sin(b * omega * t)
DEFAULT_X_OFFSET = 1.5
DEFAULT_Y_OFFSET = -0.5
DEFAULT_AMP_X = 0.25
DEFAULT_AMP_Y = 0.25
DEFAULT_LISSAJOUS_A = 1
DEFAULT_LISSAJOUS_B = 2
DEFAULT_OMEGA = 2.0
DEFAULT_PHASE_DEG = 90.0

HOME_X = 0.0
HOME_Y = 0.0
HOME_RETURN_DURATION = 1.0


def clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def ik_from_xy(x: float, y: float, h: float):
    """
    Compute (theta1_deg, theta2_deg) for ground target (x, y) at turret height h > 0.
    - theta1_deg in (-180, 180]
    - theta2_deg <= 0 negative downwards (0 deg = horizontal, -90 deg = straight down)
    """
    if h <= 0.0:
        raise ValueError("Turret height h must be greater than 0.")
    theta1_rad = math.atan2(y, x)
    horiz_dist = math.hypot(x, y)
    theta2_rad = -math.atan2(h, horiz_dist)
    return math.degrees(theta1_rad), math.degrees(theta2_rad)


class TurretControllerApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("Turret Multi-Mode Controller")
        self.root.geometry("760x640")
        self.root.minsize(680, 560)

        self.screen_w = max(1, self.root.winfo_screenwidth())
        self.screen_h = max(1, self.root.winfo_screenheight())

        # Shared thread-safe state
        self.state_lock = threading.Lock()
        self.running = True

        self.ser: serial.Serial | None = None
        self.serial_lock = threading.Lock()

        self.pressed_keys: set[str] = set()
        self.mouse_x = 0.0
        self.mouse_y = 0.0
        self.mouse_tracking_enabled = True

        self.x_angle = 0.0
        self.y_angle = 0.0
        self.last_sent_x: float | None = None
        self.last_sent_y: float | None = None

        self.target_x = 1.0
        self.target_y = 0.0

        self.param_running = False
        self.param_start_time = 0.0
        self.param_elapsed_offset = 0.0

        # Tk control variables
        self._init_vars()
        self._build_ui()

        # Start input listeners & control worker thread
        self._key_listener = keyboard.Listener(on_press=self._on_key_press, on_release=self._on_key_release)
        self._mouse_listener = mouse.Listener(on_move=self._on_mouse_move)
        self._key_listener.start()
        self._mouse_listener.start()

        self._worker_thread = threading.Thread(target=self._control_loop, daemon=True)
        self._worker_thread.start()

        self._refresh_ports()
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _init_vars(self):
        self.port_var = tk.StringVar(value=DEFAULT_PORT)
        self.baud_var = tk.StringVar(value=str(DEFAULT_BAUD))
        self.conn_status_var = tk.StringVar(value="Disconnected")
        self.hotkeys_active_var = tk.BooleanVar(value=True)

        # Live telemetry
        self.readout_angles_var = tk.StringVar(value="X: 0.00° | Y: 0.00°")
        self.readout_xy_var = tk.StringVar(value="Ground (x, y): N/A")
        self.status_msg_var = tk.StringVar(value="Select a serial port and click Connect.")

        # Mode 1: Keyboard Motors
        self.km_step_var = tk.StringVar(value=str(DEFAULT_STEP_DEG))
        self.km_min_x_var = tk.StringVar(value=str(MIN_X))
        self.km_max_x_var = tk.StringVar(value=str(MAX_X))
        self.km_min_y_var = tk.StringVar(value=str(MIN_Y))
        self.km_max_y_var = tk.StringVar(value=str(MAX_Y))

        # Mode 2: Mouse
        self.m_sens_x_var = tk.StringVar(value=str(DEFAULT_SENS_X))
        self.m_sens_y_var = tk.StringVar(value=str(DEFAULT_SENS_Y))
        self.m_deadband_var = tk.StringVar(value=str(DEFAULT_DEADBAND_DEG))
        self.m_inv_x_var = tk.BooleanVar(value=DEFAULT_INVERT_X)
        self.m_inv_y_var = tk.BooleanVar(value=DEFAULT_INVERT_Y)
        self.m_state_var = tk.StringVar(value="ACTIVE (Space to toggle)")

        # Mode 3: Keyboard XY
        self.xy_h_var = tk.StringVar(value=str(DEFAULT_TURRET_H))
        self.xy_step_pos_var = tk.StringVar(value=str(DEFAULT_STEP_POS))
        self.xy_step_deg_var = tk.StringVar(value=str(DEFAULT_STEP_DEG))
        self.xy_use_ik_var = tk.BooleanVar(value=True)
        self.xy_init_x_var = tk.StringVar(value="1.0")
        self.xy_init_y_var = tk.StringVar(value="0.0")

        # Mode 4: Parametric (Lissajous)
        self.p_h_var = tk.StringVar(value=str(DEFAULT_TURRET_H))
        self.p_x_off_var = tk.StringVar(value=str(DEFAULT_X_OFFSET))
        self.p_y_off_var = tk.StringVar(value=str(DEFAULT_Y_OFFSET))
        self.p_amp_x_var = tk.StringVar(value=str(DEFAULT_AMP_X))
        self.p_amp_y_var = tk.StringVar(value=str(DEFAULT_AMP_Y))
        self.p_a_var = tk.StringVar(value=str(DEFAULT_LISSAJOUS_A))
        self.p_b_var = tk.StringVar(value=str(DEFAULT_LISSAJOUS_B))
        self.p_omega_var = tk.StringVar(value=str(DEFAULT_OMEGA))
        self.p_phase_var = tk.StringVar(value=str(DEFAULT_PHASE_DEG))
        self.p_return_home_var = tk.BooleanVar(value=True)
        self.p_btn_text_var = tk.StringVar(value="Start Trajectory")

    def _build_ui(self):
        main_frame = ttk.Frame(self.root, padding=10)
        main_frame.pack(fill=tk.BOTH, expand=True)

        # --- Top Bar: Serial Connection ---
        conn_frame = ttk.LabelFrame(main_frame, text="Serial Connection", padding=8)
        conn_frame.pack(fill=tk.X, pady=(0, 8))

        ttk.Label(conn_frame, text="Port:").grid(row=0, column=0, padx=(0, 4), sticky=tk.W)
        self.port_combo = ttk.Combobox(conn_frame, textvariable=self.port_var, width=14)
        self.port_combo.grid(row=0, column=1, padx=(0, 6))

        ttk.Button(conn_frame, text="Refresh", command=self._refresh_ports).grid(row=0, column=2, padx=(0, 12))

        ttk.Label(conn_frame, text="Baud:").grid(row=0, column=3, padx=(0, 4), sticky=tk.W)
        ttk.Entry(conn_frame, textvariable=self.baud_var, width=10).grid(row=0, column=4, padx=(0, 12))

        self.connect_btn = ttk.Button(conn_frame, text="Connect", command=self._toggle_connection)
        self.connect_btn.grid(row=0, column=5, padx=(0, 10))

        ttk.Label(conn_frame, textvariable=self.conn_status_var, font=("TkDefaultFont", 9, "bold")).grid(
            row=0, column=6, sticky=tk.W
        )

        ttk.Checkbutton(
            conn_frame,
            text="Global Hotkeys",
            variable=self.hotkeys_active_var,
        ).grid(row=0, column=7, padx=(16, 0), sticky=tk.E)

        # --- Notebook Tabs ---
        self.notebook = ttk.Notebook(main_frame)
        self.notebook.pack(fill=tk.BOTH, expand=True, pady=(0, 8))
        self.notebook.bind("<<NotebookTabChanged>>", self._on_tab_changed)

        self.tab_keyboard_motors = ttk.Frame(self.notebook, padding=12)
        self.tab_mouse = ttk.Frame(self.notebook, padding=12)
        self.tab_keyboard_xy = ttk.Frame(self.notebook, padding=12)
        self.tab_parametric = ttk.Frame(self.notebook, padding=12)

        self.notebook.add(self.tab_keyboard_motors, text="Keyboard Motors")
        self.notebook.add(self.tab_mouse, text="Mouse")
        self.notebook.add(self.tab_keyboard_xy, text="Keyboard XY")
        self.notebook.add(self.tab_parametric, text="Parametric")

        self._build_keyboard_motors_tab()
        self._build_mouse_tab()
        self._build_keyboard_xy_tab()
        self._build_parametric_tab()

        # --- Bottom Telemetry & Status Bar ---
        telem_frame = ttk.LabelFrame(main_frame, text="Live Telemetry", padding=8)
        telem_frame.pack(fill=tk.X)

        ttk.Label(telem_frame, textvariable=self.readout_angles_var, font=("TkDefaultFont", 10, "bold")).pack(
            anchor=tk.W
        )
        ttk.Label(telem_frame, textvariable=self.readout_xy_var).pack(anchor=tk.W, pady=(2, 4))
        ttk.Label(telem_frame, textvariable=self.status_msg_var, foreground="#334155").pack(anchor=tk.W)

    def _build_keyboard_motors_tab(self):
        f = self.tab_keyboard_motors
        ttk.Label(
            f,
            text="Direct Motor Angle Control — Hold A / D for X angle, W / S for Y angle.",
            font=("TkDefaultFont", 10, "bold"),
        ).grid(row=0, column=0, columnspan=4, sticky=tk.W, pady=(0, 10))

        ttk.Label(f, text="Step (deg / tick):").grid(row=1, column=0, sticky=tk.W, pady=4)
        ttk.Entry(f, textvariable=self.km_step_var, width=10).grid(row=1, column=1, sticky=tk.W, padx=6)

        ttk.Label(f, text="X Limits (min, max):").grid(row=2, column=0, sticky=tk.W, pady=4)
        lim_x = ttk.Frame(f)
        lim_x.grid(row=2, column=1, columnspan=2, sticky=tk.W, padx=6)
        ttk.Entry(lim_x, textvariable=self.km_min_x_var, width=8).pack(side=tk.LEFT)
        ttk.Label(lim_x, text=" to ").pack(side=tk.LEFT)
        ttk.Entry(lim_x, textvariable=self.km_max_x_var, width=8).pack(side=tk.LEFT)

        ttk.Label(f, text="Y Limits (min, max):").grid(row=3, column=0, sticky=tk.W, pady=4)
        lim_y = ttk.Frame(f)
        lim_y.grid(row=3, column=1, columnspan=2, sticky=tk.W, padx=6)
        ttk.Entry(lim_y, textvariable=self.km_min_y_var, width=8).pack(side=tk.LEFT)
        ttk.Label(lim_y, text=" to ").pack(side=tk.LEFT)
        ttk.Entry(lim_y, textvariable=self.km_max_y_var, width=8).pack(side=tk.LEFT)

        btn_row = ttk.Frame(f)
        btn_row.grid(row=4, column=0, columnspan=4, sticky=tk.W, pady=(14, 0))
        ttk.Button(btn_row, text="Center Angles (0, 0)", command=self._center_angles).pack(side=tk.LEFT, padx=(0, 8))

    def _build_mouse_tab(self):
        f = self.tab_mouse
        ttk.Label(
            f,
            text=f"Screen Mouse Tracking ({self.screen_w}x{self.screen_h}) — Press Space to Pause/Resume.",
            font=("TkDefaultFont", 10, "bold"),
        ).grid(row=0, column=0, columnspan=4, sticky=tk.W, pady=(0, 10))

        ttk.Label(f, text="Sensitivity X:").grid(row=1, column=0, sticky=tk.W, pady=4)
        ttk.Entry(f, textvariable=self.m_sens_x_var, width=10).grid(row=1, column=1, sticky=tk.W, padx=6)

        ttk.Label(f, text="Sensitivity Y:").grid(row=2, column=0, sticky=tk.W, pady=4)
        ttk.Entry(f, textvariable=self.m_sens_y_var, width=10).grid(row=2, column=1, sticky=tk.W, padx=6)

        ttk.Label(f, text="Deadband (deg):").grid(row=3, column=0, sticky=tk.W, pady=4)
        ttk.Entry(f, textvariable=self.m_deadband_var, width=10).grid(row=3, column=1, sticky=tk.W, padx=6)

        ttk.Checkbutton(f, text="Invert X", variable=self.m_inv_x_var).grid(row=1, column=2, padx=16, sticky=tk.W)
        ttk.Checkbutton(f, text="Invert Y", variable=self.m_inv_y_var).grid(row=2, column=2, padx=16, sticky=tk.W)

        ctrl_row = ttk.Frame(f)
        ctrl_row.grid(row=4, column=0, columnspan=4, sticky=tk.W, pady=(14, 0))
        ttk.Button(ctrl_row, text="Pause / Resume", command=self._toggle_mouse_tracking).pack(
            side=tk.LEFT, padx=(0, 10)
        )
        ttk.Label(ctrl_row, textvariable=self.m_state_var, font=("TkDefaultFont", 9, "bold")).pack(side=tk.LEFT)

    def _build_keyboard_xy_tab(self):
        f = self.tab_keyboard_xy
        ttk.Label(
            f,
            text="Ground XY / IK Control — J/L: Ground X, I/K: Ground Y, R: Reset | A/D & W/S: Direct Angles",
            font=("TkDefaultFont", 10, "bold"),
        ).grid(row=0, column=0, columnspan=4, sticky=tk.W, pady=(0, 10))

        ttk.Checkbutton(f, text="Use IK Ground Control (J/L/I/K)", variable=self.xy_use_ik_var).grid(
            row=1, column=0, columnspan=2, sticky=tk.W, pady=4
        )

        ttk.Label(f, text="Turret Height h:").grid(row=2, column=0, sticky=tk.W, pady=4)
        ttk.Entry(f, textvariable=self.xy_h_var, width=10).grid(row=2, column=1, sticky=tk.W, padx=6)

        ttk.Label(f, text="Pos Step (units/tick):").grid(row=3, column=0, sticky=tk.W, pady=4)
        ttk.Entry(f, textvariable=self.xy_step_pos_var, width=10).grid(row=3, column=1, sticky=tk.W, padx=6)

        ttk.Label(f, text="Angle Step (deg/tick):").grid(row=4, column=0, sticky=tk.W, pady=4)
        ttk.Entry(f, textvariable=self.xy_step_deg_var, width=10).grid(row=4, column=1, sticky=tk.W, padx=6)

        ttk.Label(f, text="Reset Target (x, y):").grid(row=2, column=2, sticky=tk.W, padx=(16, 4))
        rst_box = ttk.Frame(f)
        rst_box.grid(row=2, column=3, sticky=tk.W)
        ttk.Entry(rst_box, textvariable=self.xy_init_x_var, width=7).pack(side=tk.LEFT)
        ttk.Label(rst_box, text=", ").pack(side=tk.LEFT)
        ttk.Entry(rst_box, textvariable=self.xy_init_y_var, width=7).pack(side=tk.LEFT)

        ttk.Button(f, text="Reset Ground XY (R)", command=self._reset_xy_target).grid(
            row=3, column=2, columnspan=2, sticky=tk.W, padx=16, pady=6
        )

    def _build_parametric_tab(self):
        f = self.tab_parametric
        ttk.Label(
            f,
            text="Parametric Lissajous Trajectory: x(t) = x0 + Ax·sin(a·ω·t + φ),  y(t) = y0 + Ay·sin(b·ω·t)",
            font=("TkDefaultFont", 10, "bold"),
        ).grid(row=0, column=0, columnspan=4, sticky=tk.W, pady=(0, 10))

        # Offsets
        ttk.Label(f, text="X Offset (x0):").grid(row=1, column=0, sticky=tk.W, pady=4)
        ttk.Entry(f, textvariable=self.p_x_off_var, width=10).grid(row=1, column=1, sticky=tk.W, padx=6)

        ttk.Label(f, text="Y Offset (y0):").grid(row=2, column=0, sticky=tk.W, pady=4)
        ttk.Entry(f, textvariable=self.p_y_off_var, width=10).grid(row=2, column=1, sticky=tk.W, padx=6)

        # Integer coefficients a and b
        ttk.Label(f, text="Coeff a (integer):").grid(row=1, column=2, sticky=tk.W, padx=(16, 4), pady=4)
        ttk.Entry(f, textvariable=self.p_a_var, width=10).grid(row=1, column=3, sticky=tk.W, padx=6)

        ttk.Label(f, text="Coeff b (integer):").grid(row=2, column=2, sticky=tk.W, padx=(16, 4), pady=4)
        ttk.Entry(f, textvariable=self.p_b_var, width=10).grid(row=2, column=3, sticky=tk.W, padx=6)

        # Amplitudes
        ttk.Label(f, text="X Amplitude (Ax):").grid(row=3, column=0, sticky=tk.W, pady=4)
        ttk.Entry(f, textvariable=self.p_amp_x_var, width=10).grid(row=3, column=1, sticky=tk.W, padx=6)

        ttk.Label(f, text="Y Amplitude (Ay):").grid(row=4, column=0, sticky=tk.W, pady=4)
        ttk.Entry(f, textvariable=self.p_amp_y_var, width=10).grid(row=4, column=1, sticky=tk.W, padx=6)

        # Frequency, Phase, Height
        ttk.Label(f, text="Base Omega (rad/s):").grid(row=3, column=2, sticky=tk.W, padx=(16, 4), pady=4)
        ttk.Entry(f, textvariable=self.p_omega_var, width=10).grid(row=3, column=3, sticky=tk.W, padx=6)

        ttk.Label(f, text="Phase Shift φ (deg):").grid(row=4, column=2, sticky=tk.W, padx=(16, 4), pady=4)
        ttk.Entry(f, textvariable=self.p_phase_var, width=10).grid(row=4, column=3, sticky=tk.W, padx=6)

        ttk.Label(f, text="Turret Height h:").grid(row=5, column=0, sticky=tk.W, pady=4)
        ttk.Entry(f, textvariable=self.p_h_var, width=10).grid(row=5, column=1, sticky=tk.W, padx=6)

        ttk.Checkbutton(f, text="Glide to Home on Stop", variable=self.p_return_home_var).grid(
            row=5, column=2, columnspan=2, sticky=tk.W, padx=16, pady=4
        )

        btn_frame = ttk.Frame(f)
        btn_frame.grid(row=6, column=0, columnspan=4, sticky=tk.W, pady=(14, 0))
        ttk.Button(btn_frame, textvariable=self.p_btn_text_var, command=self._toggle_parametric).pack(
            side=tk.LEFT, padx=(0, 8)
        )
        ttk.Button(btn_frame, text="Reset t = 0", command=self._reset_parametric_time).pack(side=tk.LEFT)

    # ==========================================================================
    # Serial & UI Actions
    # ==========================================================================
    def _refresh_ports(self):
        ports = [p.device for p in list_ports.comports()]
        if DEFAULT_PORT not in ports:
            ports.insert(0, DEFAULT_PORT)
        self.port_combo["values"] = ports
        if not self.port_var.get() and ports:
            self.port_var.set(ports[0])

    def _toggle_connection(self):
        with self.serial_lock:
            if self.ser and self.ser.is_open:
                self._disconnect_locked()
                return

            port = self.port_var.get().strip()
            try:
                baud = int(self.baud_var.get().strip())
                ser = serial.Serial(port, baudrate=baud, timeout=1)
            except Exception as exc:
                self.status_msg_var.set(f"Connection failed: {exc}")
                return

            self.ser = ser
            self.conn_status_var.set(f"Connected ({port})")
            self.connect_btn.config(text="Disconnect")
            self.status_msg_var.set(f"Connected to {port} @ {baud} baud. Waiting for board...")

        # Non-blocking settle notice; Arduino resets when serial opens
        threading.Thread(target=self._post_connect_settle, daemon=True).start()

    def _post_connect_settle(self):
        time.sleep(2.0)
        with self.serial_lock:
            if self.ser and self.ser.is_open:
                self.root.after(0, lambda: self.status_msg_var.set("Ready to send commands."))

    def _disconnect_locked(self):
        with self.state_lock:
            self.param_running = False
            self.p_btn_text_var.set("Start Trajectory")
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self.last_sent_x = None
        self.last_sent_y = None
        self.conn_status_var.set("Disconnected")
        self.connect_btn.config(text="Connect")
        self.status_msg_var.set("Disconnected.")

    def _write_angles(self, x_deg: float, y_deg: float, min_x=MIN_X, max_x=MAX_X, min_y=MIN_Y, max_y=MAX_Y):
        xc = clamp(x_deg, min_x, max_x)
        yc = clamp(y_deg, min_y, max_y)
        with self.state_lock:
            self.x_angle = xc
            self.y_angle = yc

        cmd = f"{xc:.2f},{yc:.2f}\n".encode("utf-8")
        with self.serial_lock:
            if self.ser and self.ser.is_open:
                try:
                    self.ser.write(cmd)
                except serial.SerialException as exc:
                    self._disconnect_locked()
                    self.root.after(0, lambda: self.status_msg_var.set(f"Serial error: {exc}"))
        return xc, yc

    def _on_tab_changed(self, _event):
        tab_name = self.notebook.tab(self.notebook.select(), "text")
        if tab_name != "Parametric":
            with self.state_lock:
                if self.param_running:
                    self.param_running = False
                    self.param_elapsed_offset += time.monotonic() - self.param_start_time
                    self.p_btn_text_var.set("Start Trajectory")

    def _center_angles(self):
        self._write_angles(0.0, 0.0)
        self._update_telemetry_ui("Centered angles at (0.00°, 0.00°)", xy_text="Ground (x, y): N/A")

    def _toggle_mouse_tracking(self):
        with self.state_lock:
            self.mouse_tracking_enabled = not self.mouse_tracking_enabled
            active = self.mouse_tracking_enabled
        self.m_state_var.set("ACTIVE (Space to toggle)" if active else "PAUSED (Space to toggle)")

    def _reset_xy_target(self):
        try:
            rx = float(self.xy_init_x_var.get())
            ry = float(self.xy_init_y_var.get())
            h = float(self.xy_h_var.get())
            t1, t2 = ik_from_xy(rx, ry, h)
        except Exception as exc:
            self.status_msg_var.set(f"Invalid XY/height input: {exc}")
            return

        with self.state_lock:
            self.target_x = rx
            self.target_y = ry
        self._write_angles(t1, t2)
        self._update_telemetry_ui(
            f"Reset ground target to ({rx:.2f}, {ry:.2f})",
            xy_text=f"Ground (x, y): ({rx:.2f}, {ry:.2f})",
        )

    def _toggle_parametric(self):
        with self.state_lock:
            if self.param_running:
                self.param_running = False
                self.param_elapsed_offset += time.monotonic() - self.param_start_time
                self.p_btn_text_var.set("Start Trajectory")
                should_return_home = self.p_return_home_var.get()
                cur_x, cur_y = self.x_angle, self.y_angle
            else:
                # Validate parameters before starting
                try:
                    _ = float(self.p_h_var.get())
                    _ = float(self.p_x_off_var.get())
                    _ = float(self.p_y_off_var.get())
                    _ = float(self.p_amp_x_var.get())
                    _ = float(self.p_amp_y_var.get())
                    _ = int(self.p_a_var.get())
                    _ = int(self.p_b_var.get())
                    _ = float(self.p_omega_var.get())
                    _ = float(self.p_phase_var.get())
                except ValueError as exc:
                    self.status_msg_var.set(f"Invalid Lissajous parameter: {exc}")
                    return

                self.param_start_time = time.monotonic()
                self.param_running = True
                self.p_btn_text_var.set("Stop Trajectory")
                return

        if should_return_home:
            threading.Thread(target=self._glide_home, args=(cur_x, cur_y), daemon=True).start()

    def _reset_parametric_time(self):
        with self.state_lock:
            self.param_elapsed_offset = 0.0
            self.param_start_time = time.monotonic()
        self.status_msg_var.set("Parametric time t reset to 0.00s.")

    def _glide_home(self, start_x: float, start_y: float):
        tx = clamp(HOME_X, MIN_X, MAX_X)
        ty = clamp(HOME_Y, MIN_Y, MAX_Y)
        if HOME_RETURN_DURATION <= 0.0:
            self._write_angles(tx, ty)
            return

        t0 = time.monotonic()
        while True:
            elapsed = time.monotonic() - t0
            alpha = min(1.0, elapsed / HOME_RETURN_DURATION)
            smooth = 0.5 * (1.0 - math.cos(math.pi * alpha))
            self._write_angles(start_x + smooth * (tx - start_x), start_y + smooth * (ty - start_y))
            if alpha >= 1.0:
                break
            time.sleep(SEND_INTERVAL)

    # ==========================================================================
    # Input Callbacks & Background Control Loop
    # ==========================================================================
    def _input_focused(self) -> bool:
        try:
            widget = self.root.focus_get()
            return isinstance(widget, (tk.Entry, ttk.Entry, ttk.Combobox, tk.Spinbox))
        except Exception:
            return False

    def _on_key_press(self, key):
        if not self.hotkeys_active_var.get():
            return
        if self.root.focus_displayof() is None or self._input_focused():
            return

        if key == keyboard.Key.space:
            tab_name = self.notebook.tab(self.notebook.select(), "text")
            if tab_name == "Mouse":
                self.root.after(0, self._toggle_mouse_tracking)
            return

        try:
            ch = key.char.lower() if key.char else None
        except AttributeError:
            ch = None

        if ch in ("a", "d", "w", "s", "j", "l", "i", "k", "r"):
            with self.state_lock:
                self.pressed_keys.add(ch)

    def _on_key_release(self, key):
        try:
            ch = key.char.lower() if key.char else None
        except AttributeError:
            ch = None
        if ch:
            with self.state_lock:
                self.pressed_keys.discard(ch)

    def _on_mouse_move(self, x, y):
        with self.state_lock:
            self.mouse_x = float(x)
            self.mouse_y = float(y)

    def _update_telemetry_ui(self, status: str | None = None, xy_text: str | None = None):
        with self.state_lock:
            xa, ya = self.x_angle, self.y_angle

        def _apply():
            self.readout_angles_var.set(f"X: {xa:7.2f}° | Y: {ya:6.2f}°")
            if xy_text is not None:
                self.readout_xy_var.set(xy_text)
            if status is not None:
                self.status_msg_var.set(status)

        self.root.after(0, _apply)

    def _control_loop(self):
        while True:
            with self.state_lock:
                if not self.running:
                    break
                keys = set(self.pressed_keys)
                mx, my = self.mouse_x, self.mouse_y
                mouse_active = self.mouse_tracking_enabled
                param_active = self.param_running
                param_t = self.param_elapsed_offset + (time.monotonic() - self.param_start_time if param_active else 0.0)

            try:
                tab_name = self.root.after_idle_result if False else self.notebook.tab(self.notebook.select(), "text")
            except Exception:
                tab_name = ""

            if tab_name == "Keyboard Motors":
                self._tick_keyboard_motors(keys)
            elif tab_name == "Mouse":
                self._tick_mouse(mx, my, mouse_active)
            elif tab_name == "Keyboard XY":
                self._tick_keyboard_xy(keys)
            elif tab_name == "Parametric" and param_active:
                self._tick_parametric(param_t)

            time.sleep(SEND_INTERVAL)

    def _tick_keyboard_motors(self, keys: set[str]):
        dx = (1.0 if "d" in keys else 0.0) - (1.0 if "a" in keys else 0.0)
        dy = (1.0 if "w" in keys else 0.0) - (1.0 if "s" in keys else 0.0)
        if dx == 0.0 and dy == 0.0:
            return

        try:
            step = float(self.km_step_var.get())
            min_x = float(self.km_min_x_var.get())
            max_x = float(self.km_max_x_var.get())
            min_y = float(self.km_min_y_var.get())
            max_y = float(self.km_max_y_var.get())
        except ValueError:
            return

        with self.state_lock:
            nx = self.x_angle + dx * step
            ny = self.y_angle + dy * step

        self._write_angles(nx, ny, min_x, max_x, min_y, max_y)
        self._update_telemetry_ui("Mode: Keyboard Motors", xy_text="Ground (x, y): N/A")

    def _tick_mouse(self, mx: float, my: float, enabled: bool):
        if not enabled:
            return

        try:
            sens_x = float(self.m_sens_x_var.get())
            sens_y = float(self.m_sens_y_var.get())
            deadband = float(self.m_deadband_var.get())
            inv_x = bool(self.m_inv_x_var.get())
            inv_y = bool(self.m_inv_y_var.get())
        except ValueError:
            return

        def map_axis(val, size, out_min, out_max, invert, sens):
            if size <= 1:
                return 0.5 * (out_min + out_max)
            norm = ((val / (size - 1)) * 2.0) - 1.0
            if invert:
                norm = -norm
            scaled = clamp(norm * sens, -1.0, 1.0)
            center = 0.5 * (out_min + out_max)
            half_span = 0.5 * (out_max - out_min)
            return clamp(center + scaled * half_span, out_min, out_max)

        x_ang = map_axis(mx, self.screen_w, MIN_X, MAX_X, inv_x, sens_x)
        y_ang = map_axis(my, self.screen_h, MIN_Y, MAX_Y, inv_y, sens_y)

        if (
            self.last_sent_x is None
            or self.last_sent_y is None
            or abs(x_ang - self.last_sent_x) >= deadband
            or abs(y_ang - self.last_sent_y) >= deadband
        ):
            self._write_angles(x_ang, y_ang)
            self.last_sent_x = x_ang
            self.last_sent_y = y_ang
            self._update_telemetry_ui(f"Mode: Mouse ({int(mx)}, {int(my)})", xy_text="Ground (x, y): N/A")

    def _tick_keyboard_xy(self, keys: set[str]):
        try:
            h = float(self.xy_h_var.get())
            step_pos = float(self.xy_step_pos_var.get())
            step_deg = float(self.xy_step_deg_var.get())
            use_ik = bool(self.xy_use_ik_var.get())
            reset_x = float(self.xy_init_x_var.get())
            reset_y = float(self.xy_init_y_var.get())
        except ValueError:
            return

        if "r" in keys:
            t1, t2 = ik_from_xy(reset_x, reset_y, h)
            with self.state_lock:
                self.target_x, self.target_y = reset_x, reset_y
            self._write_angles(t1, t2)
            self._update_telemetry_ui(
                "Mode: Keyboard XY (Reset)",
                xy_text=f"Ground (x, y): ({reset_x:.2f}, {reset_y:.2f})",
            )
            return

        if use_ik:
            dx_pos = (1.0 if "l" in keys else 0.0) - (1.0 if "j" in keys else 0.0)
            dy_pos = (1.0 if "i" in keys else 0.0) - (1.0 if "k" in keys else 0.0)
            if dx_pos == 0.0 and dy_pos == 0.0:
                return
            with self.state_lock:
                self.target_x += dx_pos * step_pos
                self.target_y += dy_pos * step_pos
                tx, ty = self.target_x, self.target_y
            try:
                t1, t2 = ik_from_xy(tx, ty, h)
            except ValueError as exc:
                self._update_telemetry_ui(f"IK error: {exc}")
                return
            self._write_angles(t1, t2)
            self._update_telemetry_ui("Mode: Keyboard XY (IK)", xy_text=f"Ground (x, y): ({tx:.2f}, {ty:.2f})")
        else:
            dx = (1.0 if "d" in keys else 0.0) - (1.0 if "a" in keys else 0.0)
            dy = (1.0 if "w" in keys else 0.0) - (1.0 if "s" in keys else 0.0)
            if dx == 0.0 and dy == 0.0:
                return
            with self.state_lock:
                nx = self.x_angle + dx * step_deg
                ny = self.y_angle + dy * step_deg
            self._write_angles(nx, ny)
            self._update_telemetry_ui("Mode: Keyboard XY (Direct Angles)", xy_text="Ground (x, y): N/A")

    def _tick_parametric(self, t: float):
        try:
            h = float(self.p_h_var.get())
            x_off = float(self.p_x_off_var.get())
            y_off = float(self.p_y_off_var.get())
            amp_x = float(self.p_amp_x_var.get())
            amp_y = float(self.p_amp_y_var.get())
            a = int(self.p_a_var.get())
            b = int(self.p_b_var.get())
            omega = float(self.p_omega_var.get())
            phase_rad = math.radians(float(self.p_phase_var.get()))
        except ValueError:
            return

        px = x_off + amp_x * math.sin(a * omega * t + phase_rad)
        py = y_off + amp_y * math.sin(b * omega * t)

        try:
            t1, t2 = ik_from_xy(px, py, h)
        except ValueError as exc:
            self._update_telemetry_ui(f"Parametric IK error: {exc}")
            return

        self._write_angles(t1, t2)
        self._update_telemetry_ui(
            f"Mode: Parametric Lissajous (a={a}, b={b}, t={t:.2f}s)",
            xy_text=f"Ground (x, y): ({px:.2f}, {py:.2f})",
        )

    def _on_close(self):
        with self.state_lock:
            self.running = False
            self.param_running = False
        try:
            self._key_listener.stop()
            self._mouse_listener.stop()
        except Exception:
            pass
        with self.serial_lock:
            self._disconnect_locked()
        self.root.destroy()


def main():
    root = tk.Tk()
    app = TurretControllerApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()