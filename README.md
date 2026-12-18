# paxini6D-can-readout

Real-time readout for the **PaXini PX6D six-axis force/torque sensor** over classic CAN, using a
**Damiao USB2CAN** adapter. It shows live plots of Fx, Fy, Fz, Mx, My, Mz and a 3D view of the
force and torque direction, and it can record to CSV.

There are two front ends that use the same protocol:

| | Web app `paxini6d.html` | Python app `python/` |
|---|---|---|
| Install | none, one HTML file | Python 3.10+ and packages |
| Runs on | Chrome or Edge on Windows, macOS, Linux | Windows, macOS, Linux |
| Live plots + 3D view | yes | yes (OpenGL) |
| CSV recording, save rate, auto-stop | yes | no |
| Filter (adaptive / low-pass) | yes | no |
| Automatic CANFD → CAN switch | yes | yes |

![Web app reading a real PX6D-75 that is pushed by hand](docs/images/px6d_real_sensor.gif)

*Web app reading a **real PX6D-75**, firmware L1.0.1, polled at 200 Hz. The sensor is zeroed, then pushed and twisted by hand
while a CSV recording runs. (The sample rate shown is a little under 200 Hz because this capture ran the app in
headless Chrome over a serial bridge.)*

## Hardware

| Item | Value |
|---|---|
| Sensor | PaXini PX6D (tested: PX6D-75, firmware L1.0.1), range ±50 N, ±2 N·m |
| Sensor supply | 9–24 V DC, separate from USB |
| Sensor cable | brown = +V, black = GND, blue = CANH, white = CANL |
| Adapter | Damiao USB2CAN (USB CDC serial, VID:PID 2E88:4603), classic CAN only, no CANFD |
| Bus | CAN 2.0, 1 Mbps, 120 Ω termination at both ends, sensor device ID 0x7F |

**Drivers:** none are needed. The adapter is a standard USB CDC serial device. On Windows 10/11 it
appears as a COM port (driver `usbser`), on macOS as `/dev/cu.usbmodem…`, on Linux as `/dev/ttyACM…`.

**Sensor axes:** look at the load face with the cable at the bottom. X+ points up, Y+ points left, and Z+
points out of the face toward you (right-hand rule). The cable leaves on −Y.

## Quick start: web app (Windows, macOS, Linux)

1. Wire the sensor, plug the adapter into USB, and switch on the 9–24 V supply.
2. Open `paxini6d.html` in **Chrome** or **Edge** (double-click it, or drag it into the browser).
   Firefox and Safari do not support Web Serial. In those browsers only **Demo** works.
3. Press **Connect** and choose the adapter: "USB Serial Device (COMx)" on Windows, or `usbmodem…` on macOS.
4. The status bar turns green and shows the sample rate, the firmware version and the mode (polling).

The browser remembers the port. Later it reconnects on its own when the page opens or the adapter is
plugged in again. Close the Python app before you connect, because only one program can open the port at a time.

### Controls

| Control | What it does |
|---|---|
| **Rate** | Acquisition rate: Max (~800–880 Hz), 500, 200, 100, 50 Hz |
| **Filter** | Off, **Adaptive** (One Euro filter), or **Low-pass** (2nd-order Butterworth). The slider sets the strength. With a filter on, the raw signal is drawn faintly behind the filtered one. |
| **Zero / Clear zero** | Software zero: averages the last 0.3 s and subtracts it from the display and from new recordings. Nothing is sent to the sensor. |
| **Pause** (Space) | Freezes the display. Hover over the plots to read past values, and the 3D view follows the cursor. |
| **Save / Stop** | Starts recording at once with the settings in the Recording panel, then becomes **Stop mm:ss** |
| **Recording ▸** | Opens the recording panel on the right |
| **Device ▾** | Sensor tare (hardware zero, sensor must be unloaded), manual switch to CAN 2.0, auto-switch on/off, disconnect, device ID |
| 3D view | Drag to rotate, scroll to zoom, double-click to reset. The white arrow is force; the amber arrow is torque (right-hand rule). |

### Recording (CSV)

Open **Recording ▸** once and set it up:

- **Save to:** press **Choose…** and select the `data/` folder of this project. Chrome or Edge asks
  for write permission once and remembers the folder. If no folder is chosen, or the browser cannot
  write to folders, the file goes to *Downloads* when you press Stop.
- **Save rate:** every sample, or 1000/500/200/100/50/20/10/1 Hz. Rows are spaced at this rate in
  sensor time. A save rate above the sensor rate gives one row per sample, and the panel warns about it.
- **Columns:** raw values, filtered values, or both. *Subtract zero offset* applies the current
  software zero.
- **Stop automatically after (s):** for fixed-length trials. 0 means record until you press Stop.
- **Label:** added to the file name.

Files are named `paxini6d_YYYYMMDD_HHMMSS[_label].csv`. Data is written to disk about every 0.5 s while
recording. A recording keeps running at full rate when the browser tab is in the background.

```text
time_s,unix_time_s,Fx_N,Fy_N,Fz_N,Mx_Nm,My_Nm,Mz_Nm[,Fx_N_filt,…,Mz_Nm_filt]
0.000000,1797599697.8307,-18.01104,-0.39088,21.25935,-0.306074,-1.140733,-0.277344
```

`time_s` counts from the first row. `unix_time_s` is wall-clock time in seconds since 1970.

### Filters

- **Adaptive (One Euro, recommended).** Smooths strongly while the force is steady and opens up
  when it changes, so it removes noise at rest with little lag on fast pushes. The slider sets the
  minimum cut-off, from 20 Hz down to 0.5 Hz. Speed is normalised to each axis' full scale, so one setting
  suits both forces and torques.
- **Low-pass (Butterworth, 2nd order).** Fixed cut-off from 100 Hz down to 1 Hz. Its response is
  predictable, which suits analysis. The sample rate is measured continuously, because polling is
  timed by the host.

## CANFD vs CAN: automatic switch and power cycle

The PX6D can run its CAN port in **CANFD** or in **classic CAN 2.0** mode. The Damiao USB2CAN only
speaks classic CAN. In CANFD mode the sensor still answers short commands, so the firmware version can be
read. Its 24-byte force frames are CANFD frames, however, and the adapter cannot receive them. The
symptom is *"Sensor online (firmware …) but no force data"*. In CANFD mode a single-frame request can
also drop the sensor off the bus until it is power-cycled.

The switch command is in manual section 5.5 (screenshot from PaXini:
[docs/ref/px6d_manual_5.5_can_canfd_switch.png](docs/ref/px6d_manual_5.5_can_canfd_switch.png)):

| Mode | Command to ID 0x200 + device ID | Reply on 0x180 + ID |
|---|---|---|
| CAN 2.0, 1 Mbps | `11 00 00 01 03 00 00 00` | `00 11 …` |
| CANFD | `11 01 00 01 03 01 00 00` | `00 11 …` |

**The new mode only takes effect after the sensor is power-cycled.**

### What the software does automatically

Both apps follow these steps on every connection, unless *Auto-switch* is off (Device ▾) or
`--no-auto-can` is given:

1. Send *stop*, then ask for the firmware version. A reply proves the wiring, bit rate and device ID are right.
2. Try the stream command for 1 s.
3. If no force data arrives, send the **CAN 2.0 switch command** first, then start polling with
   single-frame requests. A sensor already in CAN mode keeps working; this was tested on the hardware.
   A sensor in CANFD mode is now set to switch at its next power-up.
4. If polling gets no data for 2 s, the status bar says:
   *"…switched to CAN 2.0. Power-cycle the sensor now…"*

### What you do (manual step, once per sensor)

1. Leave the USB adapter plugged in and the app running.
2. **Turn off the sensor's 9–24 V supply** (or unplug the brown wire), wait **3 s**, then turn it on again.
3. The app reconnects on its own. The status turns green: *"Receiving (polling) · ~880 Hz · firmware L1.0.1"*.
4. The setting is stored in the sensor. You do not need to repeat it, and you can turn *Auto-switch* off.

If it still shows no data after the power cycle:

- Web app: **Device ▾ → Set sensor to CAN 2.0, 1 Mbps…**, wait for "Sensor confirmed", then power-cycle again.
- Python: `python python/px6d.py --set-can`, then power-cycle.
- Check the 120 Ω termination and that the device ID is 0x7F.

To switch back to CANFD (for a CANFD adapter), send `11 01 00 01 03 01 00 00` to 0x27F and power-cycle.
This project does not offer that in the UI.

## Python app

```bash
python -m venv .venv
```

Activate the environment (Windows: `.venv\Scripts\activate`; macOS/Linux: `source .venv/bin/activate`), then:

```bash
pip install -r python/requirements.txt
```

```bash
python python/px6d_viewer.py              # live plots + 3D view, port auto-detected
python python/px6d_viewer.py --rate 500   # poll rate in Hz
python python/px6d_viewer.py --demo       # simulated sensor
python python/px6d.py                     # print samples in the terminal
python python/px6d.py --list              # list serial ports
python python/px6d.py --dump              # print every CAN frame
python python/px6d.py --set-can           # switch the sensor to CAN 2.0, then power-cycle
```

Add `--port COM5` (Windows) or `--port /dev/cu.usbmodemXXXX` when more than one USB serial device is
connected. To use it as a library, put `python/` on the import path:

```python
from px6d import PX6D
with PX6D(rate=500) as sensor:
    for t, (fx, fy, fz, mx, my, mz) in sensor.stream():
        print(f"{fz:+.2f} N")
```

## Protocol summary

**Damiao USB2CAN serial framing** at 921600 baud (from Damiao's open-source `DM_CAN.py`):

- Host → adapter, 30 bytes: `55 AA 1E 03 | count u32=1 | interval u32=10 | IDE 0 | CAN ID u32 LE | RTR 0 | DLC | 0 | 0 | data[8] | 0`
- Adapter → host, 16 bytes: `AA kind fmt | CAN ID u32 LE | data[8] | 55`. kind `0x11` = frame received from the bus.

**PX6D** (manual chapter 5), device ID `0x7F`:

| Command (to 0x27F) | Meaning |
|---|---|
| `02 n` | stream at n × 4 Hz |
| `03` | stream at 1 kHz |
| `04` | stop |
| `05` | send one sample |
| `07` | firmware version (reply on 0x1FF) |
| `10 01` | tare (sensor must be unloaded) |
| `11 …` | CAN port mode, see above |

A sample is three 8-byte frames on `0x2FF`, `0x3FF` and `0x4FF`. Together they hold six little-endian float32
values: Fx, Fy, Fz in N, then Mx, My, Mz in N·m.

## Known limitations

- With firmware L1.0.1 in CAN mode, the sensor acknowledges the stream commands (`02`, `03`) but sends no
  data. Both apps therefore poll with `05`. The maximum is about 880 Hz with ~1 ms latency per sample.
  This has been reported to PaXini.
- The torque unit (N·m) and the sign of Z have not yet been checked with a calibration weight.
- Unloaded, the sensor shows an offset of a few newtons on Fz. Use **Zero** (software) or **Sensor tare**.
- The manual does not say whether the sensor writes its flash each time it receives the switch command.
  After the sensor is in CAN mode, you can turn auto-switch off.

## Project layout

```text
paxini6d.html            web app (single file, no dependencies)
python/
  px6d.py                protocol library and command-line reader
  px6d_viewer.py         PySide6 / pyqtgraph viewer
  px6d_sim.py            byte-level simulated adapter + sensor
  requirements.txt
tests/
  test_px6d.py           Python tests        python -m unittest discover -s tests
  test_web_core.mjs      web app core tests  node --test tests/test_web_core.mjs
docs/
  images/                README animation (real sensor)
  ref/                   reference material (manual section 5.5 from PaXini)
data/                    CSV recordings (ignored by git)
```

None of the tests need hardware. The simulator models the measured behaviour: streaming does not
work, polling does, and a sensor in CANFD mode switches mode after a power cycle.
