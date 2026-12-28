# GSE_io

Control software for a rocket **Ground Support Equipment (GSE)** test stand, in two parts:

- **`rocket_server.py`** runs on a Raspberry Pi at the stand.
- **`ground_station.py`** is a desktop GUI for the laptop at the control table.

The server lets the Ground Station:

- read **thrust** from an HX711 load cell and **temperature** from a MAX31855 thermocouple,
- switch **three relays** (for example fuel valve, oxidiser valve and igniter power),
- open and close a **vent-valve servo**,

all over a single TCP connection that uses a small 5-byte binary protocol. Every
sensor reading is also logged to CSV on the Pi.

The server is built to fail safe:

- When the Ground Station disconnects (or the link drops), every relay is set LOW
  and the servo goes back to closed before the server waits for the next connection.
- A **heartbeat watchdog** does the same if the Ground Station goes silent for more than
  1 s while the connection still looks open: a frozen laptop, Wi-Fi out of range, a
  laptop going to sleep. The GUI sends a small keep-alive packet 5 times a second.
- On Ctrl+C, SIGTERM (for example `systemctl stop`), the shutdown command, an
  unhandled exception or normal exit, it does the same and then releases the GPIO pins.


## Requirements

- Raspberry Pi running Raspberry Pi OS, with SPI enabled (for the thermocouple)
- Python 3.7+
- Hardware (all optional, see [Stub mode](#stub-mode)):
  - HX711 load-cell amplifier and load cell
  - MAX31855 thermocouple amplifier and thermocouple
  - 3 relay channels driven active-HIGH from GPIO
  - Hobby servo on a hardware-PWM pin
- Python packages, listed in [`requirements.txt`](requirements.txt):
  `RPi.GPIO`, `gpiozero`, `pigpio`, `adafruit-circuitpython-max31855`, `adafruit-blinka`
- The `hx711py` library ([tatobari/hx711py](https://github.com/tatobari/hx711py)) in a
  folder named `hx711py` next to the script. It is not installed from PyPI.

## Setup

On the Raspberry Pi:

```bash
git clone https://github.com/stephk1921/GSE_io.git
cd GSE_io

# HX711 driver, loaded from ./hx711py by the script
git clone https://github.com/tatobari/hx711py.git hx711py

# Python dependencies
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

# pigpio daemon, used by gpiozero for jitter-free servo PWM
sudo apt install pigpio
sudo systemctl enable --now pigpiod   # or: sudo pigpiod

# Enable SPI for the MAX31855 (Interface Options -> SPI)
sudo raspi-config
```

## Usage

```bash
python3 rocket_server.py
```

The server listens on `0.0.0.0:5000`, tares the load cell at startup (**remove all
weight from the stand first**), starts logging, and waits for one Ground Station to
connect. When that client disconnects it turns all outputs off and goes back to
waiting for the next one; sensors keep logging in between.
Stop it with Ctrl+C; the safety shutdown runs on the way out.

Example startup output:

```
============================================================
  GSE Rocket Controller Server  —  rocket_server.py
  Binding to 0.0.0.0:5000
  Protocol: 5-byte binary packets
============================================================
[GPIO] RELAY_1 on pin 17 → LOW (off)
...
[HX711] Taring load cell — remove all weight...
[SERVER] Listening on 0.0.0.0:5000 — waiting for Ground Station…
```

### Stub mode

Each hardware library is imported in a `try` block. If one is missing (for example
on a laptop), the script prints a `[WARN]` line and carries on: relays and servo
commands are only printed, the load cell sends random values (0–250 N) and the
thermocouple sends about 25 °C with noise. This lets you test a Ground Station
against the server without any hardware:

```bash
python3 rocket_server.py   # on any machine, no packages needed
```

## Ground Station GUI

`ground_station.py` is a desktop app (Tkinter + matplotlib) that connects to the
server and gives you:

- **Connect / Disconnect** to the Pi's host and port, with a connection status light
- **Relay 1–3 switches** (fuel valve, oxidiser valve, igniter). The **igniter can only
  be switched on after ticking "ARM igniter"** and confirming a dialog; it disarms
  itself when switched off.
- **Vent valve** Open / Close
- **All outputs OFF**: relays off and vent closed, server keeps running
- **EMERGENCY STOP** (big red button, or the **Esc** key): sends every output OFF, then
  `CMD_SHUTDOWN`, so `rocket_server.py` makes everything safe and **exits**. Restart it
  on the Pi to reconnect. If the GUI is not connected, it warns you to cut power by hand.
- **Live plots** of thrust (N) and temperature (°C) over the last 30 s, with current and
  peak values, and a red **NO DATA** warning if a sensor goes quiet for more than 1 s
- **CSV recording** of the received telemetry on the laptop, and an event log
- **Heartbeat** every 200 ms (`HEARTBEAT_MS`), sent from the GUI's own event loop, so if
  the GUI freezes the heartbeats stop and the server turns every output off within 1 s

Buttons never take keyboard focus, so a stray Space or Enter can't toggle a relay.
Switch states are what the GUI **commanded**: the server does not report relay state
back. When the connection drops, the server turns every output off, and the GUI resets
its switches to OFF to match.

### Install and run (laptop / PC)

You need Python 3.8+ with Tkinter (included in the python.org installers for Windows
and macOS; on Linux, `sudo apt install python3-tk`).

```bash
pip install -r requirements-ground-station.txt
python ground_station.py                     # then type the Pi's address and press Connect
python ground_station.py 192.168.1.50 5000   # or pass host and port
```

Settings such as `DEFAULT_HOST`, `PLOT_WINDOW_S` and `STALE_AFTER_S` are constants at the
top of `ground_station.py`. The relay names in the GUI are in `RELAYS`.

## Testing without hardware

The server runs in [stub mode](#stub-mode) on any computer, so you can try the whole
system on one laptop:

1. Open a terminal in the repo and start the server:
   ```bash
   python rocket_server.py
   ```
   It prints `[WARN] ... stubbed` lines and `Listening on 0.0.0.0:5000`.
2. Open a **second** terminal and start the GUI pointed at your own machine:
   ```bash
   python ground_station.py 127.0.0.1
   ```
3. Press **Connect**. The status turns green, the plots start moving (random thrust
   0–250 N, temperature around 25 °C), and the server terminal shows
   `Ground Station connected`.
4. Flip the relays and the vent. Each click shows up in the server terminal, for example
   `[CMD] RELAY_1 → ON  (pin 17)`. Try the igniter with and without **ARM**.
5. Press **Disconnect**: the server prints `Session ended — setting outputs to safe state`.
   Connect again and the plots carry on.
6. Press **EMERGENCY STOP** (or Esc): the server prints `EMERGENCY SHUTDOWN INITIATED`
   and exits, and the GUI shows Disconnected.
7. To see the **watchdog**, restart the server and run this one-line client. It turns
   Relay 1 on and then stays connected without sending anything:
   ```bash
   python -c "import socket,struct,time; s=socket.create_connection(('127.0.0.1',5000)); s.sendall(struct.pack('<f',1.0)+bytes([5])); time.sleep(5)"
   ```
   About a second later the server prints `[WATCHDOG] No data from Ground Station ...`
   and `Session ended — setting outputs to safe state`.

To test against the real Pi, start `rocket_server.py` on the Pi and connect to its
address (`raspberrypi.local` or its IP). The laptop and the Pi must be on the same
network, and port 5000 must not be blocked. Do your first hardware test **with the
igniter disconnected**.

> On Windows, if you redirect the server's output to a file, set
> `PYTHONIOENCODING=utf-8` first: the log lines contain characters such as `→` that
> the default file encoding cannot print. Running it normally in a terminal is fine.

## Protocol

Every packet, in both directions, is exactly **5 bytes**:

| Bytes | Content |
|-------|---------|
| 0–3   | `float32` value, little-endian |
| 4     | `type_id = (port << 2) \| command` |

**Ports**

| ID | Port    | Value meaning |
|----|---------|---------------|
| 1  | Relay_1 | > 0 = on, otherwise off |
| 2  | Relay_2 | > 0 = on, otherwise off |
| 3  | Relay_3 | > 0 = on, otherwise off |
| 4  | Servo   | > 0 = open, otherwise closed |
| 5  | Thrust  | thrust in newtons (telemetry) |
| 6  | Thermo  | temperature in °C (telemetry) |

**Commands**

| Bits | Command        | Effect |
|------|----------------|--------|
| `00` | `CMD_READ`     | Start streaming the port's value back at `TELEMETRY_HZ` (Thrust and Thermo only) |
| `01` | `CMD_SET`      | Set a relay or the servo from the value |
| `10` | `CMD_HEARTBEAT`| Keep-alive, no other effect (port and value ignored). Any packet resets the watchdog; if none arrives for `HEARTBEAT_TIMEOUT_S`, the server ends the session and sets every output safe |
| `11` | `CMD_SHUTDOWN` | Emergency stop: relays off, servo closed, then the server exits (port and value ignored) |

A client must send something at least every `HEARTBEAT_TIMEOUT_S` (1 s), or the
server drops it. `ground_station.py` sends `CMD_HEARTBEAT` every 200 ms.

Example client in Python:

```python
import socket, struct

def packet(port, command, value=0.0):
    return struct.pack("<f", value) + bytes([(port << 2) | command])

s = socket.create_connection(("raspberrypi.local", 5000))
s.sendall(packet(1, 0b01, 1.0))   # Relay_1 on
s.sendall(packet(5, 0b00))        # start thrust telemetry
value, type_id = struct.unpack("<fB", s.recv(5))
print(f"thrust = {value:.2f} N")
s.sendall(packet(1, 0b01, 0.0))   # Relay_1 off
s.sendall(packet(0, 0b10))        # heartbeat: repeat this at least every second to stay connected
```

## Configuration

There are no environment variables or config files. All settings are constants
near the top of [`rocket_server.py`](rocket_server.py), under
"HARDWARE CONFIGURATION":

| Setting | Default | Meaning |
|---------|---------|---------|
| `HOST`, `PORT` | `0.0.0.0`, `5000` | Listen address; must match the Ground Station |
| `HX711_DOUT_PIN`, `HX711_SCK_PIN` | 5, 6 (BCM) | Load-cell amplifier pins |
| `HX711_REF_UNIT` | 114 | Load-cell calibration (raw counts per gram) |
| `THERMO_CS_PIN` | `board.D24` | MAX31855 chip-select pin |
| `RELAY_PINS` | 17, 27, 22 (BCM) | Relay 1–3 outputs, active-HIGH |
| `SERVO_PIN` | 18 (BCM) | Servo signal (hardware PWM) |
| `SERVO_MIN_PULSE`, `SERVO_MAX_PULSE` | 1 ms, 2 ms | Closed and open servo positions |
| `TELEMETRY_HZ` | 20 | Telemetry packets per second per stream |
| `HEARTBEAT_TIMEOUT_S` | 1.0 | End the session and set outputs safe if the Ground Station is silent this long (`None` disables) |
| `LOADCELL_LOG`, `THERMO_LOG` | next to the script | CSV log paths |

**Calibrating the load cell:** set `HX711_REF_UNIT = 1`, run the server, put a known
mass on the cell and note the raw reading, then set
`HX711_REF_UNIT = raw_reading / mass_in_grams`.

## Output

Two CSV files are created next to the script (and appended to on later runs):

- `loadcell_log.csv`: `Timestamp, Thrust_N`
- `thermo_log.csv`: `Timestamp, Temp_C`

They are ignored by git (see `.gitignore`).

## Project layout

```
GSE_io/
├── rocket_server.py                  # the Pi server: sensors, relays, servo, TCP protocol, safety shutdown
├── ground_station.py                 # laptop GUI: switches, live plots, E-STOP, recording
├── requirements.txt                  # Python dependencies for the Pi server
├── requirements-ground-station.txt   # Python dependencies for the GUI
├── README.md
├── .gitignore
├── LICENSE                           # MIT
└── hx711py/                          # (you add this) HX711 driver, see Setup
```

## License

Released under the [MIT License](LICENSE).
