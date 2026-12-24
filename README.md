# GSE_io

Raspberry Pi server for a rocket **Ground Support Equipment (GSE)** test stand.
It runs on the Pi at the stand and lets a remote Ground Station:

- read **thrust** from an HX711 load cell and **temperature** from a MAX31855 thermocouple,
- switch **three relays** (for example fuel valve, oxidiser valve and igniter power),
- open and close a **vent-valve servo**,

all over a single TCP connection that uses a small 5-byte binary protocol. Every
sensor reading is also logged to CSV on the Pi.

The server is built to fail safe:

- When the Ground Station disconnects (or the link drops), every relay is set LOW
  and the servo goes back to closed before the server waits for the next connection.
- On Ctrl+C, SIGTERM (for example `systemctl stop`), the shutdown command, an
  unhandled exception or normal exit, it does the same and then releases the GPIO pins.

> The matching Ground Station client (`ground_station.py`, referred to in the
> script) is not in this repository.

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
| `10` | `CMD_SERVO`    | Reserved, not used |
| `11` | `CMD_SHUTDOWN` | Emergency stop: relays off, servo closed, then the server exits (port and value ignored) |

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
├── rocket_server.py   # the Pi server: sensors, relays, servo, TCP protocol, safety shutdown
├── requirements.txt   # Python dependencies
├── README.md
├── .gitignore
├── LICENSE            # MIT
└── hx711py/           # (you add this) HX711 driver, see Setup
```

## License

Released under the [MIT License](LICENSE).
