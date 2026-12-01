"""
GPS / IMU Interface

Reads the Pico's USB serial stream, which is the same CSV that goes to the SD card
(header: ms,utc,fix,sats,lat_deg,...,sd_ok,tx_ok, then one row per report).
Needs:  pip install pyserial tkintermapview
Close Thonny first - only one program can use the Pico's COM port at a time.
The map needs an internet connection to download map tiles.
"""

import math
import time
import threading
import tkinter as tk
from tkinter import ttk
from datetime import datetime

import serial
import serial.tools.list_ports

try:
    import tkintermapview
except ImportError:
    tkintermapview = None

# Leave as None to auto-detect the Pico, or set e.g. "COM5" or "/dev/ttyACM0"
SERIAL_PORT = None
BAUD = 115200

# Seconds without a new data line before the display reports no USB stream
NO_DATA_TIMEOUT = 5

# How often the GUI checks for new data (ms)
UPDATE_MS = 50

# The map only moves when the latitude or longitude rounded to this many
# decimal places changes (1 = tenths of a degree, about 11 km).
# Use 4 or 5 to follow someone walking around.
MAP_DECIMALS = 1
MAP_ZOOM = 11

# Order of the 12 numeric values in a row (CSV columns lat_deg ... mag_z_uT)
DATA_KEYS = [
    "latitude", "longitude", "elevation",
    "gyro_x", "gyro_y", "gyro_z",
    "accel_x", "accel_y", "accel_z",
    "mag_x", "mag_y", "mag_z",
]

# New CSV row from main.py:
# ms,utc,fix,sats,lat,lon,alt,gx,gy,gz,ax,ay,az,mx,my,mz,sd_ok,tx_ok
CSV_FIELD_COUNT = 18

# (label, key) rows shown in each section
GPS_FIELDS = [
    ("UTC time (GPS)", "utc"),
    ("Latitude (deg)", "latitude"),
    ("Longitude (deg)", "longitude"),
    ("Elevation (m, MSL)", "elevation"),
    ("Locked satellites", "satellites"),
]

IMU_FIELDS = [
    ("Angular Velocity X (rad/s)", "gyro_x"),
    ("Angular Velocity Y (rad/s)", "gyro_y"),
    ("Angular Velocity Z (rad/s)", "gyro_z"),
    ("Acceleration X (m/s²)", "accel_x"),
    ("Acceleration Y (m/s²)", "accel_y"),
    ("Acceleration Z (m/s²)", "accel_z"),
    ("Magnetic Field X (µT)", "mag_x"),
    ("Magnetic Field Y (µT)", "mag_y"),
    ("Magnetic Field Z (µT)", "mag_z"),
]

OUTPUT_FIELDS = [
    ("SD card logging", "sd_ok"),
    ("Radio transmitting", "tx_ok"),
]

# 3D model settings
MODEL_W = 480
MODEL_H = 300
MODEL_SCALE = 45                       # pixels per model unit
BOARD_HALF = (0.9, 2.1, 0.12)          # half size of the board along X, Y, Z
VIEW_AZ = math.radians(-35)            # camera angle around the vertical axis
VIEW_EL = math.radians(55)             # camera angle above the horizon
LIGHT = (0.3, -0.4, 0.85)              # light direction (world frame, Z is up)
TILT_GAIN = 2.0                        # how fast gravity corrects tilt (1/s)

# Gyro zero offset (tare). While the board sits still the GUI averages the gyro
# and subtracts that offset from then on. Set TARE_AUTO = False to skip this.
TARE_AUTO = True
TARE_SAMPLES = 20                      # readings averaged (2 s at 10 per second)
TARE_MAX_SPREAD = 0.2                  # rad/s; more movement than this = not still yet
# Rates smaller than this (after the offset is removed) are treated as zero.
# If you turn TARE_AUTO off, set this to about 0.3 to ignore the raw offset.
GYRO_DEADBAND = 0.05                   # rad/s


def empty_data():
    """A reading with nothing in it yet."""
    data = {key: None for key in DATA_KEYS}
    data["satellites"] = 0
    data["utc"] = ""
    data["sd_ok"] = None            # None = not reported by the Pico
    data["tx_ok"] = None            # None = not reported by the Pico
    return data


def parse_line(line):
    """Turn one line from the Pico into a data dict, or None if it isn't a data line."""
    parts = line.split(",")

    # New format: CSV row. The header line starts with "ms", so it is skipped here
    if len(parts) == CSV_FIELD_COUNT and parts[0].isdigit():
        try:
            data = empty_data()
            data["utc"] = parts[1]
            data["satellites"] = int(parts[3])
            for key, text in zip(DATA_KEYS, parts[4:16]):
                data[key] = float(text) if text else None
            data["sd_ok"] = int(parts[16])
            data["tx_ok"] = int(parts[17])
            return data
        except ValueError:
            return None             # partial/garbled line; skip it

    return None                     # the header line or a garbled line


# ---- Orientation math (3x3 matrices stored as lists of rows) ----
def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0]]


def normalize(v):
    n = math.sqrt(dot(v, v))
    return [v[0] / n, v[1] / n, v[2] / n] if n > 1e-9 else [0.0, 0.0, 1.0]


def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)]
            for i in range(3)]


def mat_vec(m, v):
    return [dot(m[0], v), dot(m[1], v), dot(m[2], v)]


def rotation_from_vector(v):
    """Rotation matrix for a rotation of |v| radians about the axis v."""
    angle = math.sqrt(dot(v, v))
    if angle < 1e-9:
        return [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    x, y, z = v[0] / angle, v[1] / angle, v[2] / angle
    c, s = math.cos(angle), math.sin(angle)
    t = 1 - c
    return [[t * x * x + c,     t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c,     t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c]]


def clean_up(m):
    """Keep the matrix a true rotation (stops tiny errors from adding up)."""
    r0 = normalize(m[0])
    r1 = m[1]
    k = dot(r1, r0)
    r1 = normalize([r1[0] - k * r0[0], r1[1] - k * r0[1], r1[2] - k * r0[2]])
    return [r0, r1, cross(r0, r1)]


class Orientation:
    """
    Tracks which way the board is facing.
    The gyro gives smooth turning; gravity from the accelerometer slowly pulls
    roll and pitch back so they don't drift. Yaw (heading) comes from the gyro
    only, so it will drift slowly over time.
    self.R turns body-frame vectors into world-frame vectors (world Z is up).
    """

    def __init__(self):
        self.R = None
        self.recent = []                              # latest gyro readings for the tare
        self.bias = None if TARE_AUTO else [0.0, 0.0, 0.0]

    @property
    def tared(self):
        return self.bias is not None

    def clean_gyro(self, gyro):
        """Remove the zero offset and ignore tiny rates."""
        if self.bias is None:
            # Not tared yet: wait until the last readings are steady, then
            # take their average as the offset. Hold the model still meanwhile.
            self.recent.append(list(gyro))
            self.recent = self.recent[-TARE_SAMPLES:]
            if len(self.recent) == TARE_SAMPLES:
                columns = list(zip(*self.recent))
                if all(max(c) - min(c) < TARE_MAX_SPREAD for c in columns):
                    self.bias = [sum(c) / len(c) for c in columns]
            return [0.0, 0.0, 0.0]

        rates = [gyro[i] - self.bias[i] for i in range(3)]
        return [r if abs(r) >= GYRO_DEADBAND else 0.0 for r in rates]

    def update(self, gyro, accel, dt):
        g = math.sqrt(dot(accel, accel))
        if g < 1e-6:
            return
        up_measured = [accel[0] / g, accel[1] / g, accel[2] / g]
        gyro = self.clean_gyro(gyro)

        # First sample: start from the tilt gravity shows, heading = 0
        if self.R is None:
            roll = math.atan2(accel[1], accel[2])
            pitch = math.atan2(-accel[0], math.hypot(accel[1], accel[2]))
            ry = [[math.cos(pitch), 0, math.sin(pitch)],
                  [0, 1, 0],
                  [-math.sin(pitch), 0, math.cos(pitch)]]
            rx = [[1, 0, 0],
                  [0, math.cos(roll), -math.sin(roll)],
                  [0, math.sin(roll), math.cos(roll)]]
            self.R = mat_mul(ry, rx)
            return

        # Turn by the gyro rates (body frame)
        turn = [gyro[0] * dt, gyro[1] * dt, gyro[2] * dt]
        self.R = mat_mul(self.R, rotation_from_vector(turn))

        # Then nudge "up" toward what gravity shows, but only when the
        # board isn't being shaken (accel close to 1 g)
        if 7.5 < g < 12.0:
            fix = cross(up_measured, self.R[2])
            gain = min(TILT_GAIN * dt, 0.5)
            self.R = mat_mul(self.R, rotation_from_vector([f * gain for f in fix]))

        self.R = clean_up(self.R)


def shade_color(hex_color, factor):
    r = int(hex_color[1:3], 16)
    g = int(hex_color[3:5], 16)
    b = int(hex_color[5:7], 16)
    return "#{:02x}{:02x}{:02x}".format(
        min(255, int(r * factor)), min(255, int(g * factor)), min(255, int(b * factor)))


def view(v):
    """World vector -> (screen right, screen up, depth toward the viewer)."""
    x1 = v[0] * math.cos(VIEW_AZ) - v[1] * math.sin(VIEW_AZ)
    y1 = v[0] * math.sin(VIEW_AZ) + v[1] * math.cos(VIEW_AZ)
    up = v[2] * math.cos(VIEW_EL) + y1 * math.sin(VIEW_EL)
    depth = v[2] * math.sin(VIEW_EL) - y1 * math.cos(VIEW_EL)
    return x1, up, depth


# Box corners: bit 4 = +X side, bit 2 = +Y side, bit 1 = +Z side
CORNERS = [[(1 if i & 4 else -1) * BOARD_HALF[0],
            (1 if i & 2 else -1) * BOARD_HALF[1],
            (1 if i & 1 else -1) * BOARD_HALF[2]] for i in range(8)]

# (corner indices, outward normal in the board frame, color)
FACES = [
    ([1, 5, 7, 3], (0, 0, 1),  "#2e9b4f"),    # top (the board's face)
    ([0, 2, 6, 4], (0, 0, -1), "#1a5c30"),    # bottom
    ([4, 6, 7, 5], (1, 0, 0),  "#2a8a47"),    # +X side
    ([0, 1, 3, 2], (-1, 0, 0), "#2a8a47"),    # -X side
    ([2, 3, 7, 6], (0, 1, 0),  "#b0b0b0"),    # +Y end (USB end)
    ([0, 4, 5, 1], (0, -1, 0), "#2a8a47"),    # -Y end
]


class GPSInterface:
    def __init__(self, root):
        self.root = root
        self.root.title("ECEN 4013 - GPS / IMU Status")
        self.root.geometry("1120x840")
        self.root.minsize(1060, 800)

        self.running = False
        self.after_id = None

        self.ser = None
        self.last_data = 0
        self.packets = 0
        self.packets_shown = 0
        self.latest = empty_data()

        self.orientation = Orientation()
        self.last_orient_time = None
        self.map_key = None
        self.map_marker = None

        # ---- Main menu screen ----
        self.menu_frame = ttk.Frame(root)

        ttk.Label(
            self.menu_frame,
            text="GPS / IMU Monitoring Interface",
            font=("Segoe UI", 18, "bold"),
        ).pack(pady=(200, 4))

        ttk.Label(
            self.menu_frame,
            text="Live data from the Pico over USB serial",
            foreground="#8a5a00",
        ).pack(pady=(0, 30))

        menu_buttons = ttk.Frame(self.menu_frame)
        menu_buttons.pack()

        ttk.Button(
            menu_buttons, text="Start Display", command=self.start_display
        ).grid(row=0, column=0, padx=6)

        ttk.Button(
            menu_buttons, text="Close", command=self.close_app
        ).grid(row=0, column=1, padx=6)

        # ---- Display screen ----
        self.display_frame = ttk.Frame(root)

        ttk.Label(
            self.display_frame,
            text="GPS / IMU Display",
            font=("Segoe UI", 18, "bold"),
        ).pack(pady=(14, 4))

        buttons = ttk.Frame(self.display_frame)
        buttons.pack(side="bottom", pady=(8, 14))

        ttk.Button(
            buttons, text="End Display", command=self.stop_display
        ).grid(row=0, column=0, padx=6)

        ttk.Button(
            buttons, text="Close", command=self.close_app
        ).grid(row=0, column=1, padx=6)

        body = ttk.Frame(self.display_frame)
        body.pack(fill="both", expand=True)
        left = ttk.Frame(body)
        left.pack(side="left", fill="y", anchor="n")
        right = ttk.Frame(body)
        right.pack(side="left", fill="both", expand=True)

        # Left column: status, GPS, IMU, outputs
        status_frame = ttk.LabelFrame(left, text="Status", padding=10)
        status_frame.pack(fill="x", padx=(20, 10), pady=6)

        self.status_var = tk.StringVar(value="Not started")
        self.status_label = ttk.Label(
            status_frame,
            textvariable=self.status_var,
            font=("Segoe UI", 12, "bold"),
            wraplength=400,
        )
        self.status_label.pack(anchor="w")

        self.values = {}
        self.build_section(left, "GPS Data", GPS_FIELDS)
        self.build_section(left, "IMU Data", IMU_FIELDS)
        self.build_section(left, "Outputs", OUTPUT_FIELDS)

        self.values["updated"] = tk.StringVar(value="—")
        update_row = ttk.Frame(left)
        update_row.pack(fill="x", padx=(22, 10), pady=4)
        ttk.Label(update_row, text="Last update:").pack(side="left")
        ttk.Label(
            update_row,
            textvariable=self.values["updated"],
            font=("Consolas", 11),
        ).pack(side="left", padx=10)

        # Right column: map and IMU model
        map_box = ttk.LabelFrame(right, text="Map", padding=6)
        map_box.pack(fill="both", expand=True, padx=(10, 20), pady=6)

        if tkintermapview is not None:
            self.map_widget = tkintermapview.TkinterMapView(
                map_box, width=MODEL_W, height=MODEL_H, corner_radius=0
            )
            self.map_widget.pack(fill="both", expand=True)
            self.map_widget.set_position(39.8, -98.6)    # centre of the US until there is a fix
            self.map_widget.set_zoom(4)
        else:
            self.map_widget = None
            ttk.Label(
                map_box,
                text="Map unavailable.\nInstall it with:  pip install tkintermapview",
                justify="center",
            ).pack(expand=True)

        model_box = ttk.LabelFrame(right, text="IMU Orientation", padding=6)
        model_box.pack(fill="x", padx=(10, 20), pady=6)

        self.model_canvas = tk.Canvas(
            model_box, width=MODEL_W, height=MODEL_H,
            bg="#f4f4f4", highlightthickness=0,
        )
        self.model_canvas.pack()

        self.root.protocol("WM_DELETE_WINDOW", self.close_app)
        self.show_screen(self.menu_frame)

    def build_section(self, parent, title, fields):
        section = ttk.LabelFrame(parent, text=title, padding=10)
        section.pack(fill="x", padx=(20, 10), pady=6)

        for row, (label_text, key) in enumerate(fields):
            ttk.Label(section, text=label_text + ":").grid(
                row=row, column=0, sticky="w", padx=(0, 18), pady=3
            )
            self.values[key] = tk.StringVar(value="—")
            ttk.Label(
                section,
                textvariable=self.values[key],
                font=("Consolas", 11),
            ).grid(row=row, column=1, sticky="w", pady=3)

    def show_screen(self, frame):
        self.menu_frame.pack_forget()
        self.display_frame.pack_forget()
        frame.pack(fill="both", expand=True)

    def set_status(self, text, color):
        self.status_var.set(text)
        self.status_label.configure(foreground=color)

    def reset_fields(self):
        for var in self.values.values():
            var.set("—")
        self.latest = empty_data()
        self.packets_shown = self.packets
        self.orientation = Orientation()
        self.last_orient_time = None
        self.map_key = None
        self.model_canvas.delete("all")

    # ---- Serial connection ----
    def find_port(self):
        """Return the serial port to use (SERIAL_PORT, else the first Pico found)."""
        if SERIAL_PORT:
            return SERIAL_PORT
        for p in serial.tools.list_ports.comports():
            if p.vid == 0x2E8A:          # Raspberry Pi vendor ID
                return p.device
        return None

    def serial_reader(self, ser):
        """Background thread: read lines from the Pico, keep the newest data row."""
        while self.ser is ser:
            try:
                line = ser.readline().decode("utf-8", "replace").strip()
            except (serial.SerialException, OSError):
                return                    # port unplugged/closed
            data = parse_line(line)
            if data is None:
                continue                  # header, other prints, or a garbled line
            self.latest = data
            self.last_data = time.time()
            self.packets += 1

    def get_data(self):
        """Newest readings received from the Pico."""
        return self.latest

    # ---- Map ----
    def update_map(self, lat, lon):
        """Move the map only when the rounded latitude/longitude changes."""
        if self.map_widget is None:
            return
        key = (round(lat, MAP_DECIMALS), round(lon, MAP_DECIMALS))
        if key == self.map_key:
            return
        self.map_key = key
        self.map_widget.set_position(lat, lon)
        self.map_widget.set_zoom(MAP_ZOOM)
        if self.map_marker is None:
            self.map_marker = self.map_widget.set_marker(lat, lon)
        else:
            self.map_marker.set_position(lat, lon)

    # ---- IMU model ----
    def update_model(self, data):
        gyro = [data["gyro_x"], data["gyro_y"], data["gyro_z"]]
        accel = [data["accel_x"], data["accel_y"], data["accel_z"]]
        if None in gyro or None in accel:
            return

        dt = 0.0
        if self.last_orient_time is not None:
            dt = min(max(self.last_data - self.last_orient_time, 0.0), 0.5)
        self.last_orient_time = self.last_data

        self.orientation.update(gyro, accel, dt)
        if self.orientation.R is not None:
            self.draw_model(self.orientation.R)

    def draw_model(self, R):
        canvas = self.model_canvas
        canvas.delete("all")
        cx, cy = MODEL_W / 2, MODEL_H / 2

        def to_screen(world):
            sx, up, depth = view(world)
            return cx + sx * MODEL_SCALE, cy - up * MODEL_SCALE, depth

        corners = [to_screen(mat_vec(R, c)) for c in CORNERS]
        light = normalize(LIGHT)

        # Keep only faces that point at the viewer, draw farthest first
        faces = []
        for idx, normal, color in FACES:
            world_normal = mat_vec(R, normal)
            if view(world_normal)[2] <= 0:
                continue
            depth = sum(corners[i][2] for i in idx) / 4
            brightness = 0.55 + 0.45 * max(0.0, dot(world_normal, light))
            faces.append((depth, idx, shade_color(color, brightness)))
        faces.sort(key=lambda f: f[0])

        for _, idx, color in faces:
            points = []
            for i in idx:
                points += [corners[i][0], corners[i][1]]
            canvas.create_polygon(points, fill=color, outline="#222222", width=1)

        if not self.orientation.tared:
            canvas.create_text(cx, 14, text="Hold the board still - zeroing the gyro...",
                               fill="#a35a00", font=("Segoe UI", 10, "bold"))

        # Board axes: X red, Y green, Z blue
        for axis, color, name in (((2.8, 0, 0), "#d32f2f", "X"),
                                  ((0, 2.8, 0), "#2e7d32", "Y"),
                                  ((0, 0, 2.2), "#1565c0", "Z")):
            end = to_screen(mat_vec(R, axis))
            canvas.create_line(cx, cy, end[0], end[1], fill=color, width=2)
            canvas.create_text(end[0], end[1], text=name, fill=color,
                               font=("Segoe UI", 10, "bold"))

    # ---- Buttons ----
    def start_display(self):
        if self.running:
            return

        self.reset_fields()
        self.show_screen(self.display_frame)

        port = self.find_port()
        if port is None:
            self.set_status(
                "NO USB DEVICE FOUND. Connect the Pico, then press End Display "
                "and try again.", "red")
            return
        try:
            ser = serial.Serial(port, BAUD, timeout=1)
        except (serial.SerialException, OSError):
            self.set_status(
                f"COULD NOT OPEN {port}. Close other programs using it (e.g. Thonny), "
                "then press End Display and try again.", "red")
            return

        self.ser = ser
        self.last_data = time.time()
        threading.Thread(target=self.serial_reader, args=(ser,), daemon=True).start()
        self.running = True
        self.set_status("Connected - waiting for data...", "#a35a00")
        self.update_readings()

    def update_readings(self):
        if not self.running:
            return

        # Lost or missing stream: say so, keep polling in case it comes back
        if time.time() - self.last_data > NO_DATA_TIMEOUT:
            self.set_status(
                "NO DATA FROM USB. Check the Pico connection, or press End Display "
                "to return to the main menu.", "red")
            self.after_id = self.root.after(500, self.update_readings)
            return

        # Only redraw when a new packet has arrived
        if self.packets != self.packets_shown:
            self.packets_shown = self.packets
            data = self.get_data()

            # GPS section
            self.values["satellites"].set(str(data["satellites"]))

            if data["latitude"] is not None:
                self.set_status("GPS LOCKED", "green")
                self.values["utc"].set(data["utc"] or "N/A")
                self.values["latitude"].set(f'{data["latitude"]:.6f}')
                self.values["longitude"].set(f'{data["longitude"]:.6f}')
                self.values["elevation"].set(
                    f'{data["elevation"]:.1f}' if data["elevation"] is not None else "N/A"
                )
                self.update_map(data["latitude"], data["longitude"])
            else:
                self.set_status("SEARCHING FOR SATELLITES", "#a35a00")
                self.values["utc"].set("Waiting for fix")
                self.values["latitude"].set("Waiting for fix")
                self.values["longitude"].set("Waiting for fix")
                self.values["elevation"].set("Waiting for fix")

            # IMU section
            for _, key in IMU_FIELDS:
                if data[key] is not None:
                    self.values[key].set(f"{data[key]:.2f}")
                else:
                    self.values[key].set("N/A")

            # Outputs section (sd_ok is 1 when the Pico is writing to the SD card)
            if data["sd_ok"] is None:
                self.values["sd_ok"].set("Not reported")
            elif data["sd_ok"] == 1:
                self.values["sd_ok"].set("Writing")
            else:
                self.values["sd_ok"].set("NOT WRITING (check card)")

            # tx_ok is 1 when a radio packet went out successfully in the last few seconds
            if data["tx_ok"] is None:
                self.values["tx_ok"].set("Not reported")
            elif data["tx_ok"] == 1:
                self.values["tx_ok"].set("Transmitting")
            else:
                self.values["tx_ok"].set("NOT TRANSMITTING (needs GPS fix)")

            self.values["updated"].set(
                datetime.fromtimestamp(self.last_data).strftime("%H:%M:%S"))

            # IMU model
            self.update_model(data)

        self.after_id = self.root.after(UPDATE_MS, self.update_readings)

    def stop_display(self):
        self.running = False
        if self.after_id is not None:
            self.root.after_cancel(self.after_id)
            self.after_id = None
        self.close_serial()
        self.show_screen(self.menu_frame)

    def close_serial(self):
        ser, self.ser = self.ser, None    # tells the reader thread to exit
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    def close_app(self):
        self.running = False
        self.close_serial()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    app = GPSInterface(root)
    root.mainloop()