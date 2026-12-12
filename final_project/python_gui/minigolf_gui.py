"""MiniGolf GUI (Lucas): live arena map + Lab 6 Vref/turn sending over the ESP32 link.

Started from LAB6starter full_client.py.  Run:  python minigolf_gui.py [ESP32_IP]

RedBoard -> GUI, 8 floats every 52 ms:
    x, y, bearing, ball x, ball y, hole x, hole y, status
    (m, rad; ball/hole 0,0 = not found yet; status = 10*state + sweep phase)
GUI -> RedBoard, 8 floats on Send (Lab 6 Ex 6 order):
    Vref, turn, printPY3, printPY4, printPY5, printPY6, printPY7, printPY8
    printPY3-8 = drive_speed, Kh, turn_max, KPturn, goal_tol, wall_stop_mm (0 = keep current value)
Both orders must match the Python block in SWI_isr (workspace/MiniGolf/FinalProject_main.c).
Arena frame: origin = start corner, +x along the first lane, +y to the robot's left.
"""
import math
import queue
import select
import socket
import struct
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

import matplotlib.animation as animation
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

HOST = sys.argv[1] if len(sys.argv) > 1 else '192.168.1.60'
PORT = 10001
ARENA_X = 3.175   # arena inside length along the lanes (m): 125 in
ARENA_Y = 3.3528  # arena inside width across the lanes (m): 11 ft

# (label, default), in the Lab 6 order the RedBoard reads them (fromPYvalues[0..7])
SEND_FIELDS = [
    ("Vref (m/s)", 0.0),
    ("turn", 0.0),
    # printPY3-8 set these on the RedBoard; 0 = keep its current value
    ("drive_speed (m/s)", 0.0),
    ("Kh", 0.0),
    ("turn_max", 0.0),
    ("KPturn", 0.0),
    ("goal_tol (m)", 0.0),
    ("wall_stop_mm", 0.0),
]
RECV_NAMES = ["x (m)", "y (m)", "bearing (deg)", "ball x", "ball y", "hole x", "hole y", "status"]
SWEEP_PHASES = {0: "lane", 1: "wall re-zero", 2: "turn to next lane", 3: "lane shift", 4: "turn down new lane", 5: "done"}
MAX_PATH = 20000


class MiniGolfGUI:
    def __init__(self, master):
        self.master = master
        self.closing = threading.Event()
        self.received_values = queue.Queue()
        self.latest = None
        self.path_x, self.path_y = [], []
        master.protocol("WM_DELETE_WINDOW", self.close)
        master.title("MiniGolf: map + Vref/turn")

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            self.sock.connect((HOST, PORT))
        except Exception as e:
            messagebox.showerror("Connection Error", f"Failed to connect to {HOST}:{PORT}: {e}")
            self.close()
            return

        # Lab 6 values sent to the RedBoard (Vref, turn, printPY3-8)
        self.send_entries = []
        for i, (label, default) in enumerate(SEND_FIELDS):
            ttk.Label(master, text=label).grid(row=i, column=0, sticky="w", padx=4)
            entry = ttk.Entry(master, width=8)
            entry.insert(0, str(default))
            entry.grid(row=i, column=1)
            self.send_entries.append(entry)
        ttk.Button(master, text="Send", command=self.send_floats).grid(
            row=len(SEND_FIELDS), column=0, columnspan=2, pady=4)
        # The RedBoard keeps the last Vref/turn it got, so Stop has to send zeros
        ttk.Button(master, text="Stop", command=self.send_stop).grid(
            row=len(SEND_FIELDS) + 1, column=0, columnspan=2)

        # Values from the RedBoard
        self.recv_vars = []
        for i, name in enumerate(RECV_NAMES):
            ttk.Label(master, text=name).grid(row=i, column=2, sticky="w", padx=4)
            var = tk.StringVar(value="-")
            ttk.Entry(master, textvariable=var, width=9, state='readonly').grid(row=i, column=3)
            self.recv_vars.append(var)
        self.status_var = tk.StringVar(value="waiting for data")
        ttk.Label(master, textvariable=self.status_var).grid(
            row=len(RECV_NAMES), column=2, columnspan=2, sticky="w", padx=4)
        ttk.Button(master, text="Clear path", command=self.clear_path).grid(
            row=len(RECV_NAMES) + 1, column=2, columnspan=2)

        # Arena map
        self.fig = Figure(figsize=(6, 6))
        self.ax = self.fig.add_subplot(111)
        ax = self.ax
        ax.set_title("Arena")
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")
        ax.set_xlim(-0.2, ARENA_X + 0.2)
        ax.set_ylim(-0.2, ARENA_Y + 0.2)
        ax.set_aspect('equal')
        ax.plot([0, ARENA_X, ARENA_X, 0, 0], [0, 0, ARENA_Y, ARENA_Y, 0], 'k-', lw=2)
        self.path_line, = ax.plot([], [], '-', lw=1, color='tab:blue', label='path')
        self.robot_dot, = ax.plot([], [], 'o', ms=10, color='tab:blue')
        self.robot_heading, = ax.plot([], [], '-', lw=3, color='tab:red')
        self.ball_dot, = ax.plot([], [], 'o', ms=9, color='orange', label='ball')
        self.hole_dot, = ax.plot([], [], 'X', ms=12, color='black', label='hole')
        ax.legend(loc='upper right', fontsize=8)
        self.canvas = FigureCanvasTkAgg(self.fig, master)
        self.canvas.get_tk_widget().grid(row=0, column=4, rowspan=20, padx=10, pady=10)

        self.ani = animation.FuncAnimation(self.fig, self.update_plot, interval=100,
                                           cache_frame_data=False)
        self.recv_thread = threading.Thread(target=self.receive_loop, daemon=True)
        self.recv_thread.start()

    def close(self):
        if self.closing.is_set():
            return
        self.closing.set()
        if hasattr(self, 'ani') and self.ani.event_source is not None:
            self.ani.event_source.stop()
        if hasattr(self, 'recv_thread'):
            self.recv_thread.join(timeout=1)
        # Reset the connection right away so the ESP32 doesn't hang on a graceful close.
        try:
            linger_format = 'HH' if sys.platform == 'win32' else 'ii'
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER,
                                 struct.pack(linger_format, 1, 0))
        except OSError as e:
            print(f"Could not enable immediate socket close: {e}")
        self.sock.close()
        self.master.destroy()

    # ---- sending ----
    def send_floats(self):
        try:
            values = [float(e.get()) for e in self.send_entries]
            # The ESP32 expects 0xFD, space-separated text, 0xFF
            message = " ".join(f"{v:.3f}" for v in values).encode('ascii')
            self.sock.sendall(b'\xFD' + message + b'\xFF')
        except ValueError:
            messagebox.showerror("Send Error", "Every field must be a number.")
        except Exception as e:
            messagebox.showerror("Send Error", str(e))

    def send_stop(self):
        # Vref = turn = 0 (the first two fields), then send; printPY3-8 stay as typed
        for entry in self.send_entries[:2]:
            entry.delete(0, tk.END)
            entry.insert(0, "0.0")
        self.send_floats()

    # ---- receiving ----
    def receive_loop(self):
        try:
            buffer = b''
            while not self.closing.is_set():
                readable, _, _ = select.select([self.sock], [], [], 0.2)
                if self.closing.is_set():
                    break
                if not readable:
                    continue
                data = self.sock.recv(1024)
                if not data:
                    break
                buffer += data
                while b'\r\n' in buffer and not self.closing.is_set():
                    line, buffer = buffer.split(b'\r\n', 1)
                    try:
                        values = [float(v) for v in line.decode().split()]
                    except (ValueError, UnicodeDecodeError):
                        continue
                    if len(values) == 8:
                        self.received_values.put(values)
        except Exception as e:
            if not self.closing.is_set():
                print(f"Receive loop error: {e}")

    def clear_path(self):
        self.path_x, self.path_y = [], []

    def update_plot(self, frame):
        if self.closing.is_set():
            return
        while True:
            try:
                values = self.received_values.get_nowait()
            except queue.Empty:
                break
            self.latest = values
            x, y = values[0], values[1]
            # only store points that moved > 5 mm
            if not self.path_x or math.hypot(x - self.path_x[-1], y - self.path_y[-1]) > 0.005:
                self.path_x.append(x)
                self.path_y.append(y)
                if len(self.path_x) > MAX_PATH:
                    del self.path_x[0], self.path_y[0]
        if self.latest is None:
            return
        x, y, b, bx, by, hx, hy, status = self.latest
        shown = [x, y, math.degrees(b), bx, by, hx, hy, status]
        for var, v in zip(self.recv_vars, shown):
            var.set(f"{v:.2f}")
        s = int(round(status))
        state, sweep_phase, avoid_performed = s // 100, (s // 10) % 10, s % 10
        self.status_var.set(f"state {state}, sweep: {SWEEP_PHASES.get(sweep_phase, sweep_phase)}, avoid_performed: {avoid_performed}")

        self.path_line.set_data(self.path_x, self.path_y)
        self.robot_dot.set_data([x], [y])
        self.robot_heading.set_data([x, x + 0.25 * math.cos(b)], [y, y + 0.25 * math.sin(b)])
        self.ball_dot.set_data(([bx], [by]) if (bx, by) != (0.0, 0.0) else ([], []))
        self.hole_dot.set_data(([hx], [hy]) if (hx, hy) != (0.0, 0.0) else ([], []))
        self.canvas.draw_idle()


if __name__ == "__main__":
    root = tk.Tk()
    app = MiniGolfGUI(root)
    try:
        root.mainloop()
    finally:
        app.close()
