#!/usr/bin/env python3
"""
================================================================================
  ground_station.py  —  Ground Station GUI for rocket_server.py
  Ground Support Equipment (GSE) Control System
================================================================================

  Run this on the laptop / PC at the control table.  It connects to
  rocket_server.py on the Raspberry Pi over TCP and speaks the same 5-byte
  binary protocol:

      [float32 value, little-endian (4 bytes)] + [type_id (1 byte)]
      type_id = (port << 2) | command

  Features:
    • Connect / disconnect to the Pi (host + port)
    • Relay 1–3 toggles; the igniter relay needs ARM + confirmation
    • Vent servo open / close
    • "All outputs OFF" (safe state, server keeps running)
    • EMERGENCY STOP (button or Esc key): all outputs off, then CMD_SHUTDOWN,
      which makes rocket_server.py exit
    • Live plots of thrust (N) and temperature (°C), with current / peak values
    • Stale-telemetry warning when no data arrives for STALE_AFTER_S seconds
    • Optional CSV recording of received telemetry on this machine
    • Event log
    • Heartbeat: a CMD_HEARTBEAT packet every HEARTBEAT_MS while connected.
      It is sent from the GUI thread, so if this program freezes the
      heartbeats stop and the server's watchdog turns every output OFF.

  Requirements: Python 3.8+ with Tkinter, and matplotlib.
  Usage:        python ground_station.py [host] [port]
================================================================================
"""

import csv
import datetime
import queue
import socket
import struct
import sys
import threading
import time
from collections import deque

import tkinter as tk
from tkinter import ttk, messagebox, filedialog

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg


# ════════════════════════════════════════════════════════════════════════════
#  CONFIGURATION
# ════════════════════════════════════════════════════════════════════════════

DEFAULT_HOST = "raspberrypi.local"   # or the Pi's IP address, e.g. 192.168.1.50
DEFAULT_PORT = 5000                  # must match PORT in rocket_server.py

PLOT_WINDOW_S = 30.0     # seconds of history shown on the plots
UI_REFRESH_MS = 100      # GUI / plot refresh period
STALE_AFTER_S = 1.0      # warn if a sensor sends nothing for this long
CONNECT_TIMEOUT_S = 3.0
HEARTBEAT_MS = 200       # keep-alive period; must be well under the server's
                         # HEARTBEAT_TIMEOUT_S (1.0 s by default)

# ── Protocol (must match rocket_server.py) ───────────────────────────────────
RELAY_1, RELAY_2, RELAY_3 = 1, 2, 3
SERVO = 4
THRUST = 5
THERMO = 6

CMD_READ = 0b00
CMD_SET = 0b01
CMD_HEARTBEAT = 0b10    # keep-alive for the server's watchdog
CMD_SHUTDOWN = 0b11

PACKET_SIZE = 5

RELAYS = [
    (RELAY_1, "Relay 1 — Fuel valve"),
    (RELAY_2, "Relay 2 — Oxidiser valve"),
    (RELAY_3, "Relay 3 — Igniter"),
]
IGNITER = RELAY_3

SENSORS = {
    THRUST: ("Thrust", "N", "#1f77b4"),
    THERMO: ("Temperature", "°C", "#d62728"),
}


def make_packet(port, command, value=0.0):
    """Build one 5-byte packet."""
    return struct.pack("<f", float(value)) + bytes([((port & 0x3F) << 2) | (command & 0b11)])


def parse_packet(packet):
    """Return (port, command, value) from one 5-byte packet."""
    value = struct.unpack("<f", packet[:4])[0]
    type_id = packet[4]
    return (type_id >> 2) & 0x3F, type_id & 0b11, value


# ════════════════════════════════════════════════════════════════════════════
#  NETWORK LINK  (socket + receiver thread; never touches Tk directly)
# ════════════════════════════════════════════════════════════════════════════

class Link:
    """
    One TCP connection to rocket_server.py.

    The receiver thread puts messages on `events` for the GUI thread:
      ("data",   port, value, t_monotonic)
      ("closed", reason, sock)
    """

    def __init__(self, events):
        self.events = events
        self.sock = None
        self._lock = threading.Lock()

    @property
    def connected(self):
        return self.sock is not None

    def connect(self, host, port):
        s = socket.create_connection((host, port), timeout=CONNECT_TIMEOUT_S)
        s.settimeout(None)
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        with self._lock:
            self.sock = s
        threading.Thread(target=self._receive, args=(s,), name="rx", daemon=True).start()

    def send(self, port, command, value=0.0):
        """Send one packet. Returns True on success."""
        with self._lock:
            s = self.sock
            if s is None:
                return False
            try:
                s.sendall(make_packet(port, command, value))
                return True
            except OSError:
                # The receiver thread will notice the dead socket and report it.
                self._close_locked()
                return False

    def close(self):
        with self._lock:
            self._close_locked()

    def _close_locked(self):
        s, self.sock = self.sock, None
        if s is not None:
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            s.close()

    def _receive(self, s):
        buf = b""
        reason = "connection closed"
        try:
            while True:
                chunk = s.recv(4096)
                if not chunk:
                    reason = "server closed the connection"
                    break
                buf += chunk
                now = time.monotonic()
                while len(buf) >= PACKET_SIZE:
                    pkt, buf = buf[:PACKET_SIZE], buf[PACKET_SIZE:]
                    port, _cmd, value = parse_packet(pkt)
                    self.events.put(("data", port, value, now))
        except OSError as e:
            reason = str(e) or e.__class__.__name__
        self.events.put(("closed", reason, s))


# ════════════════════════════════════════════════════════════════════════════
#  GUI
# ════════════════════════════════════════════════════════════════════════════

class GroundStation:
    def __init__(self, root, host=DEFAULT_HOST, port=DEFAULT_PORT):
        self.root = root
        self.events = queue.Queue()
        self.link = Link(self.events)
        self.session_sock = None     # socket of the current session, if any

        self.t0 = time.monotonic()
        maxlen = int(PLOT_WINDOW_S * 25 * 2)
        self.data = {p: deque(maxlen=maxlen) for p in SENSORS}
        self.last_rx = {p: None for p in SENSORS}
        self.peak = {p: None for p in SENSORS}
        self.packets = 0
        self._plot_dirty = False

        self.relay_on = {p: False for p, _ in RELAYS}
        self.servo_open = False

        self.rec_file = None
        self.rec_writer = None

        root.title("GSE Ground Station")
        root.geometry("1200x780")
        root.minsize(1000, 650)
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        root.bind("<Escape>", lambda e: self.emergency_stop())

        self.host_var = tk.StringVar(value=host)
        self.port_var = tk.StringVar(value=str(port))
        self.arm_var = tk.BooleanVar(value=False)

        self._build_ui()
        self._set_controls_enabled(False)
        self._no_keyboard_activation(self.root)
        self.log("Ground station ready. Enter the Pi's address and press Connect.")
        self._tick_id = self.root.after(UI_REFRESH_MS, self._tick)
        self._hb_id = self.root.after(HEARTBEAT_MS, self._heartbeat)

    # ── Layout ────────────────────────────────────────────────────────────

    def _build_ui(self):
        style = ttk.Style()
        style.configure("Big.TLabel", font=("Segoe UI", 20, "bold"))
        style.configure("Head.TLabel", font=("Segoe UI", 10, "bold"))

        # Connection bar
        bar = ttk.Frame(self.root, padding=8)
        bar.pack(side=tk.TOP, fill=tk.X)
        ttk.Label(bar, text="Pi host").pack(side=tk.LEFT)
        self.host_entry = ttk.Entry(bar, textvariable=self.host_var, width=22)
        self.host_entry.pack(side=tk.LEFT, padx=(4, 10))
        ttk.Label(bar, text="Port").pack(side=tk.LEFT)
        self.port_entry = ttk.Entry(bar, textvariable=self.port_var, width=7)
        self.port_entry.pack(side=tk.LEFT, padx=(4, 10))
        self.connect_btn = ttk.Button(bar, text="Connect", command=self.toggle_connection)
        self.connect_btn.pack(side=tk.LEFT)
        self.status_lbl = tk.Label(bar, text="●  Disconnected", fg="grey30",
                                   font=("Segoe UI", 11, "bold"))
        self.status_lbl.pack(side=tk.LEFT, padx=16)
        self.rate_lbl = ttk.Label(bar, text="")
        self.rate_lbl.pack(side=tk.LEFT)

        main = ttk.Frame(self.root, padding=(8, 0, 8, 8))
        main.pack(fill=tk.BOTH, expand=True)

        # Left column: controls
        left = ttk.Frame(main, width=330)
        left.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 8))
        left.pack_propagate(False)

        self.estop_btn = tk.Button(
            left, text="EMERGENCY STOP\n(Esc)", command=self.emergency_stop,
            bg="#c00000", fg="white", activebackground="#ff2020", activeforeground="white",
            font=("Segoe UI", 18, "bold"), height=3, relief=tk.RAISED, bd=4,
        )
        self.estop_btn.pack(fill=tk.X, pady=(0, 10))

        relays = ttk.LabelFrame(left, text="Relays (commanded state)", padding=8)
        relays.pack(fill=tk.X, pady=(0, 8))
        self.relay_btns = {}
        for port, name in RELAYS:
            row = ttk.Frame(relays)
            row.pack(fill=tk.X, pady=3)
            ttk.Label(row, text=name).pack(side=tk.LEFT)
            b = tk.Button(row, text="OFF", width=7, font=("Segoe UI", 10, "bold"),
                          command=lambda p=port: self.toggle_relay(p))
            b.pack(side=tk.RIGHT)
            self.relay_btns[port] = b
            if port == IGNITER:
                arm_row = ttk.Frame(relays)
                arm_row.pack(fill=tk.X, pady=(0, 3))
                self.arm_chk = ttk.Checkbutton(arm_row, text="ARM igniter",
                                               variable=self.arm_var, command=self._update_buttons)
                self.arm_chk.pack(side=tk.RIGHT)

        servo = ttk.LabelFrame(left, text="Vent valve (servo)", padding=8)
        servo.pack(fill=tk.X, pady=(0, 8))
        self.servo_lbl = ttk.Label(servo, text="CLOSED", style="Head.TLabel")
        self.servo_lbl.pack(side=tk.LEFT)
        self.servo_close_btn = ttk.Button(servo, text="Close", command=lambda: self.set_servo(False))
        self.servo_close_btn.pack(side=tk.RIGHT)
        self.servo_open_btn = ttk.Button(servo, text="Open", command=lambda: self.set_servo(True))
        self.servo_open_btn.pack(side=tk.RIGHT, padx=4)

        self.alloff_btn = ttk.Button(left, text="All outputs OFF (safe, keep server running)",
                                     command=self.all_off)
        self.alloff_btn.pack(fill=tk.X, pady=(0, 8))

        rec = ttk.LabelFrame(left, text="Recording / plots", padding=8)
        rec.pack(fill=tk.X, pady=(0, 8))
        self.rec_btn = ttk.Button(rec, text="Start CSV recording", command=self.toggle_recording)
        self.rec_btn.pack(fill=tk.X)
        ttk.Button(rec, text="Clear plots and peaks", command=self.clear_plots).pack(fill=tk.X, pady=(4, 0))

        logf = ttk.LabelFrame(left, text="Event log", padding=4)
        logf.pack(fill=tk.BOTH, expand=True)
        self.log_txt = tk.Text(logf, height=8, wrap=tk.WORD, font=("Consolas", 9), state=tk.DISABLED)
        self.log_txt.pack(fill=tk.BOTH, expand=True)

        # Right column: readouts + plots
        right = ttk.Frame(main)
        right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        readouts = ttk.Frame(right)
        readouts.pack(fill=tk.X)
        self.value_lbls, self.peak_lbls, self.stale_lbls = {}, {}, {}
        for port, (name, unit, color) in SENSORS.items():
            box = ttk.LabelFrame(readouts, text=name, padding=8)
            box.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 8))
            v = ttk.Label(box, text=f"— {unit}", style="Big.TLabel", foreground=color)
            v.pack(side=tk.LEFT)
            right_side = ttk.Frame(box)
            right_side.pack(side=tk.RIGHT)
            pk = ttk.Label(right_side, text="peak —")
            pk.pack(anchor=tk.E)
            st = tk.Label(right_side, text="", fg="#c00000", font=("Segoe UI", 9, "bold"))
            st.pack(anchor=tk.E)
            self.value_lbls[port], self.peak_lbls[port], self.stale_lbls[port] = v, pk, st

        self.fig = Figure(figsize=(8, 6), dpi=100, layout="constrained")
        self.axes, self.lines = {}, {}
        for i, (port, (name, unit, color)) in enumerate(SENSORS.items()):
            ax = self.fig.add_subplot(len(SENSORS), 1, i + 1)
            ax.set_ylabel(f"{name} ({unit})")
            ax.grid(True, alpha=0.3)
            (line,) = ax.plot([], [], color=color, linewidth=1.5)
            self.axes[port], self.lines[port] = ax, line
        list(self.axes.values())[-1].set_xlabel("Time since connect (s)")
        self.canvas = FigureCanvasTkAgg(self.fig, master=right)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True, pady=(8, 0))

    # ── Helpers ───────────────────────────────────────────────────────────

    def _no_keyboard_activation(self, widget):
        """
        Keep every button / checkbox out of keyboard focus, so a stray Space or
        Enter can never toggle a relay.  Only the host/port entries take focus,
        and Esc (E-STOP) is bound on the window.
        """
        for child in widget.winfo_children():
            if isinstance(child, (tk.Button, ttk.Button, ttk.Checkbutton)):
                child.configure(takefocus=0)
            self._no_keyboard_activation(child)

    def log(self, msg):
        ts = datetime.datetime.now().strftime("%H:%M:%S")
        self.log_txt.configure(state=tk.NORMAL)
        self.log_txt.insert(tk.END, f"[{ts}] {msg}\n")
        self.log_txt.see(tk.END)
        self.log_txt.configure(state=tk.DISABLED)

    def _set_status(self, text, color):
        self.status_lbl.configure(text=f"●  {text}", fg=color)

    def _set_controls_enabled(self, enabled):
        self._controls_enabled = enabled
        state = tk.NORMAL if enabled else tk.DISABLED
        for b in (self.servo_open_btn, self.servo_close_btn, self.alloff_btn, self.arm_chk):
            b.configure(state=state)
        self._update_buttons()

    def _update_buttons(self):
        for port, b in self.relay_btns.items():
            on = self.relay_on[port]
            b.configure(text="ON" if on else "OFF",
                        bg="#2e9e44" if on else "SystemButtonFace" if sys.platform == "win32" else "#d9d9d9",
                        fg="white" if on else "black")
            allowed = self._controls_enabled
            if port == IGNITER and not on and not self.arm_var.get():
                allowed = False   # can always turn the igniter OFF, only ON when armed
            b.configure(state=tk.NORMAL if allowed else tk.DISABLED)
        self.servo_lbl.configure(text="OPEN" if self.servo_open else "CLOSED",
                                 foreground="#c06000" if self.servo_open else "black")

    def _reset_outputs_display(self):
        """The server sets every output safe when a session ends; mirror that."""
        for p in self.relay_on:
            self.relay_on[p] = False
        self.servo_open = False
        self.arm_var.set(False)
        self._update_buttons()

    # ── Connection ────────────────────────────────────────────────────────

    def toggle_connection(self):
        if self.link.connected:
            self.disconnect("disconnected by operator")
        else:
            self.connect()

    def connect(self):
        host = self.host_var.get().strip()
        try:
            port = int(self.port_var.get())
        except ValueError:
            messagebox.showerror("Port", "Port must be a number.")
            return
        self._set_status(f"Connecting to {host}:{port}…", "#b08000")
        self.connect_btn.configure(state=tk.DISABLED)
        self.root.update_idletasks()
        try:
            self.link.connect(host, port)
        except OSError as e:
            self._set_status("Disconnected", "grey30")
            self.connect_btn.configure(state=tk.NORMAL)
            self.log(f"Connect to {host}:{port} failed: {e}")
            messagebox.showerror("Connection failed",
                                 f"Could not connect to {host}:{port}\n\n{e}\n\n"
                                 "Is rocket_server.py running, and is the address right?")
            return

        self.session_sock = self.link.sock
        self.connect_btn.configure(state=tk.NORMAL, text="Disconnect")
        self.host_entry.configure(state=tk.DISABLED)
        self.port_entry.configure(state=tk.DISABLED)
        self._set_status(f"Connected to {host}:{port}", "#2e9e44")
        self.log(f"Connected to {host}:{port}")
        self.clear_plots()
        self._reset_outputs_display()
        self._set_controls_enabled(True)

        # Ask the server to stream both sensors
        for p in SENSORS:
            self.link.send(p, CMD_READ)
        self.log("Requested thrust and temperature telemetry")

    def disconnect(self, reason):
        self.link.close()
        self._on_disconnected(reason)

    def _on_disconnected(self, reason):
        self.session_sock = None
        self.connect_btn.configure(text="Connect", state=tk.NORMAL)
        self.host_entry.configure(state=tk.NORMAL)
        self.port_entry.configure(state=tk.NORMAL)
        self._set_status("Disconnected", "grey30")
        self._set_controls_enabled(False)
        self._reset_outputs_display()
        self.log(f"Disconnected: {reason}. The server sets all outputs OFF when a session ends.")

    def _send(self, port, command, value=0.0):
        if not self.link.send(port, command, value):
            self.log("Send failed: not connected")
            return False
        return True

    # ── Commands ──────────────────────────────────────────────────────────

    def toggle_relay(self, port):
        name = dict(RELAYS)[port]
        turn_on = not self.relay_on[port]
        if port == IGNITER and turn_on:
            if not self.arm_var.get():
                return
            if not messagebox.askyesno("Fire igniter?",
                                       "Energise the IGNITER relay now?\n\nMake sure the area is clear.",
                                       icon=messagebox.WARNING, default=messagebox.NO):
                return
        if self._send(port, CMD_SET, 1.0 if turn_on else 0.0):
            self.relay_on[port] = turn_on
            self.log(f"{name} → {'ON' if turn_on else 'OFF'}")
            if port == IGNITER and not turn_on:
                self.arm_var.set(False)
            self._update_buttons()

    def set_servo(self, open_):
        if self._send(SERVO, CMD_SET, 1.0 if open_ else 0.0):
            self.servo_open = open_
            self.log(f"Vent servo → {'OPEN' if open_ else 'CLOSED'}")
            self._update_buttons()

    def all_off(self):
        ok = True
        for port, _ in RELAYS:
            ok &= self._send(port, CMD_SET, 0.0)
        ok &= self._send(SERVO, CMD_SET, 0.0)
        if ok:
            self._reset_outputs_display()
            self.log("All outputs OFF (relays off, vent closed)")

    def emergency_stop(self):
        if not self.link.connected:
            self.log("E-STOP pressed but NOT CONNECTED")
            messagebox.showwarning(
                "Not connected",
                "E-STOP could not reach the Pi because the ground station is not connected.\n\n"
                "If the stand may be live, cut power to the relays by hand.")
            return
        # Belt and braces: explicit OFF commands first, then the shutdown command.
        for port, _ in RELAYS:
            self.link.send(port, CMD_SET, 0.0)
        self.link.send(SERVO, CMD_SET, 0.0)
        sent = self.link.send(0, CMD_SHUTDOWN)
        self._reset_outputs_display()
        self.log("EMERGENCY STOP sent: all outputs OFF + SHUTDOWN. "
                 "rocket_server.py will exit; restart it on the Pi to reconnect.")
        self._set_status("E-STOP sent", "#c00000")
        if not sent:
            messagebox.showerror("E-STOP", "Sending the shutdown command failed. Cut power by hand.")

    # ── Recording ─────────────────────────────────────────────────────────

    def toggle_recording(self):
        if self.rec_file:
            self.rec_file.close()
            self.rec_file = self.rec_writer = None
            self.rec_btn.configure(text="Start CSV recording")
            self.log("Recording stopped")
            return
        default = datetime.datetime.now().strftime("ground_%Y%m%d_%H%M%S.csv")
        path = filedialog.asksaveasfilename(defaultextension=".csv", initialfile=default,
                                            filetypes=[("CSV", "*.csv")])
        if not path:
            return
        self.rec_file = open(path, "w", newline="")
        self.rec_writer = csv.writer(self.rec_file)
        self.rec_writer.writerow(["Timestamp", "Elapsed_s", "Sensor", "Value", "Unit"])
        self.rec_btn.configure(text="Stop CSV recording")
        self.log(f"Recording to {path}")

    def clear_plots(self):
        self.t0 = time.monotonic()
        for p in SENSORS:
            self.data[p].clear()
            self.peak[p] = None
            self.last_rx[p] = None
        self._plot_dirty = True

    # ── Periodic update (GUI thread) ──────────────────────────────────────

    def _heartbeat(self):
        try:
            if self.link.connected:
                self.link.send(0, CMD_HEARTBEAT)
        finally:
            self._hb_id = self.root.after(HEARTBEAT_MS, self._heartbeat)

    def _tick(self):
        try:
            self._drain_events()
            self._refresh_readouts()
            if self._plot_dirty:
                self._redraw_plots()
                self._plot_dirty = False
        finally:
            self._tick_id = self.root.after(UI_REFRESH_MS, self._tick)

    def _drain_events(self):
        while True:
            try:
                ev = self.events.get_nowait()
            except queue.Empty:
                return
            if ev[0] == "data":
                _, port, value, t = ev
                if port not in SENSORS:
                    continue
                self.packets += 1
                self.data[port].append((t - self.t0, value))
                self.last_rx[port] = t
                if self.peak[port] is None or value > self.peak[port]:
                    self.peak[port] = value
                self._plot_dirty = True
                if self.rec_writer:
                    name, unit, _ = SENSORS[port]
                    self.rec_writer.writerow([
                        datetime.datetime.now().isoformat(timespec="milliseconds"),
                        f"{t - self.t0:.3f}", name, f"{value:.4f}", unit])
            elif ev[0] == "closed":
                _, reason, sock = ev
                # Ignore reports from a socket the operator already closed
                if sock is self.session_sock:
                    self.link.close()
                    self._on_disconnected(reason)

    def _refresh_readouts(self):
        now = time.monotonic()
        for port, (name, unit, _) in SENSORS.items():
            pts = self.data[port]
            self.value_lbls[port].configure(text=f"{pts[-1][1]:.2f} {unit}" if pts else f"— {unit}")
            pk = self.peak[port]
            self.peak_lbls[port].configure(text=f"peak {pk:.2f} {unit}" if pk is not None else "peak —")
            stale = ""
            if self.link.connected:
                last = self.last_rx[port]
                if last is None or now - last > STALE_AFTER_S:
                    stale = "NO DATA"
            self.stale_lbls[port].configure(text=stale)
        if self.rec_file:
            self.rec_file.flush()
        self.rate_lbl.configure(text=f"packets received: {self.packets}" if self.link.connected else "")

    def _redraw_plots(self):
        now = time.monotonic() - self.t0
        x_min = max(0.0, now - PLOT_WINDOW_S)
        for port, line in self.lines.items():
            pts = [pt for pt in self.data[port] if pt[0] >= x_min]
            line.set_data([p[0] for p in pts], [p[1] for p in pts])
            ax = self.axes[port]
            ax.set_xlim(x_min, max(now, PLOT_WINDOW_S if x_min == 0 else now))
            ax.relim()
            ax.autoscale_view(scalex=False, scaley=True)
        self.canvas.draw_idle()

    # ── Exit ──────────────────────────────────────────────────────────────

    def on_close(self):
        if self.link.connected and (any(self.relay_on.values()) or self.servo_open):
            if not messagebox.askyesno("Quit?", "Outputs are ON. Quitting disconnects, and the server "
                                                "will then turn every output OFF.\n\nQuit anyway?"):
                return
        self.root.after_cancel(self._tick_id)
        self.root.after_cancel(self._hb_id)
        self.link.close()
        if self.rec_file:
            self.rec_file.close()
        self.root.destroy()


def main():
    host = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_HOST
    port = int(sys.argv[2]) if len(sys.argv) > 2 else DEFAULT_PORT
    root = tk.Tk()
    GroundStation(root, host, port)
    root.mainloop()


if __name__ == "__main__":
    main()
