"""
GPS / IMU Interface

Reads the Pico's USB serial stream, which is the same CSV that goes to the SD card
(header: ms,utc,fix,sats,lat_deg,...,sd_ok,tx_ok, then one row per report).
Needs:  pip install pyserial
Close Thonny first - only one program can use the Pico's COM port at a time.
"""

import time
import threading
import tkinter as tk
from tkinter import ttk
from datetime import datetime

import serial
import serial.tools.list_ports

# Leave as None to auto-detect the Pico, or set e.g. "COM5" or "/dev/ttyACM0"
SERIAL_PORT = None
BAUD = 115200

# Seconds without a new data line before the display reports no USB stream
NO_DATA_TIMEOUT = 5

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


class GPSInterface:
    def __init__(self, root):
        self.root = root
        self.root.title("ECEN 4013 - GPS / IMU Status")
        self.root.geometry("560x800")
        self.root.minsize(520, 760)

        self.running = False
        self.after_id = None

        self.ser = None
        self.last_data = 0
        self.latest = empty_data()

        # ---- Main menu screen ----
        self.menu_frame = ttk.Frame(root)

        ttk.Label(
            self.menu_frame,
            text="GPS / IMU Monitoring Interface",
            font=("Segoe UI", 18, "bold"),
        ).pack(pady=(120, 4))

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
        ).pack(pady=(18, 8))

        status_frame = ttk.LabelFrame(self.display_frame, text="Status", padding=12)
        status_frame.pack(fill="x", padx=20, pady=6)

        self.status_var = tk.StringVar(value="Not started")
        self.status_label = ttk.Label(
            status_frame,
            textvariable=self.status_var,
            font=("Segoe UI", 12, "bold"),
            wraplength=480,
        )
        self.status_label.pack(anchor="w")

        self.values = {}
        self.build_section("GPS Data", GPS_FIELDS)
        self.build_section("IMU Data", IMU_FIELDS)
        self.build_section("Outputs", OUTPUT_FIELDS)

        self.values["updated"] = tk.StringVar(value="—")
        ttk.Label(
            self.display_frame, text="Last update:"
        ).pack(side="top", anchor="w", padx=22)
        ttk.Label(
            self.display_frame,
            textvariable=self.values["updated"],
            font=("Consolas", 11),
        ).pack(side="top", anchor="w", padx=22)

        buttons = ttk.Frame(self.display_frame)
        buttons.pack(pady=(10, 14))

        ttk.Button(
            buttons, text="End Display", command=self.stop_display
        ).grid(row=0, column=0, padx=6)

        ttk.Button(
            buttons, text="Close", command=self.close_app
        ).grid(row=0, column=1, padx=6)

        self.root.protocol("WM_DELETE_WINDOW", self.close_app)
        self.show_screen(self.menu_frame)

    def build_section(self, title, fields):
        section = ttk.LabelFrame(self.display_frame, text=title, padding=12)
        section.pack(fill="x", padx=20, pady=6)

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

    def get_data(self):
        """Newest readings received from the Pico."""
        return self.latest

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

        self.values["updated"].set(datetime.fromtimestamp(self.last_data).strftime("%H:%M:%S"))

        self.after_id = self.root.after(250, self.update_readings)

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