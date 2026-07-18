# Remote ID (OpenDroneID + ArduRemoteID)

Setup and tooling for broadcasting Remote ID from our Pixhawk 2.4.8 (ArduCopter)
via an ESP32-S3 running ArduRemoteID.

- FCU: Pixhawk 2.4.8 (`fmuv3`, STM32F427), ArduCopter 4.6.3
- Module: ESP32-S3-WROOM-1 running ArduRemoteID v1.14
- Transport FCU <-> module: MAVLink over serial on TELEM2

Refs: [Remote ID (Copter)](https://ardupilot.org/copter/docs/common-remoteid.html) ·
[ArduRemoteID](https://github.com/ArduPilot/ArduRemoteID) ·
[OpenDroneID build](https://ardupilot.org/dev/docs/opendroneid.html) ·
[MAVLink OpenDroneID](https://mavlink.io/en/services/opendroneid.html)

---

## 1. What it is

Remote ID = the drone broadcasts its ID + position over WiFi/Bluetooth so anyone
nearby (and authorities) can identify it in flight. Two independent pieces:

- **OpenDroneID** — the open standard (ASTM F3411 / ASD-STAN prEN 4709). ArduPilot
  implements the FCU side; it feeds ID + telemetry to a transmitter module.
- **ArduRemoteID** — ArduPilot's firmware for ESP32-S3/C3 that receives that MAVLink
  data and does the actual over-the-air broadcast (WiFi Beacon/NaN, BT4/BT5).

Two legal systems exist and are **not interchangeable** — confirm which the event
requires:
- EU Remote ID (ASTM F3411, what OpenDroneID/ArduRemoteID implement).
- French national *signalement electronique* (WiFi 2.4 GHz, AlphaTango registration).
  A drone >= 800 g in France may need **both**. Confirm with IMAV 
---

## 2. Architecture

```mermaid
flowchart LR
  fc["Pixhawk 2.4.8<br/>ArduCopter + OpenDroneID"]
  esp["ESP32-S3<br/>ArduRemoteID"]
  phone["Phone<br/>OpenDroneID OSM"]
  gcs["GCS w/ GPS<br/>Mission Planner or odid.py gcs"]
  fc -->|"TELEM2 MAVLink 57600"| esp
  esp -->|"WiFi / Bluetooth broadcast"| phone
  gcs -->|"BasicID + operator location (live)"| fc
```

The FCU supplies BasicID + LOCATION. The **GCS supplies operator location + SYSTEM
+ (usually) BasicID, live, every flight** — this cannot be baked into the vehicle
(see section 5).

---

## 3. Parameters added by the OpenDroneID build

Stock `fmuv3` firmware ships with `!AP_OPENDRONEID_ENABLED`, so the `DID_` group is
**absent**. Building with `--enable-opendroneid` adds these (source:
[`AP_OpenDroneID.cpp`](https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_OpenDroneID/AP_OpenDroneID.cpp)):

| Param | Our value | Meaning |
|-------|-----------|---------|
| `DID_ENABLE` | `1` | master enable for the ODID subsystem |
| `DID_MAVPORT` | `2` | SERIALx that talks to the module (TELEM2 = SERIAL2); `-1` if DroneCAN |
| `DID_CANDRIVER` | `0` | DroneCAN driver index; `0` = off (we use serial) |
| `DID_OPTIONS` | `1` | bitmask: `0`=EnforceArming, `1`=AllowNonGPSPosition, `2`=LockUASIDOnFirstBasicIDRx |
| `DID_BARO_ACC` | `-1` | baro vertical accuracy (m); `-1` disabled |

> ! **Never set `DID_OPTIONS` bit 2 (value 4).** It calls `flash_bootloader()` on the
> FCU to persist the UAS ID. On our board that path corrupted the bootloader and
> required DFU recovery. Use `DID_OPTIONS = 1` outdoors with enforcement, `3`
> indoors with non-GPS navigation + enforcement, or `0` for local flights where
> Remote ID prearm enforcement is intentionally disabled.

Serial-link params (not new, but required):

| Param | Value | Meaning |
|-------|-------|---------|
| `SERIAL2_PROTOCOL` | `2` | MAVLink2 on TELEM2 |
| `SERIAL2_BAUD` | `57` | 57600 baud (matches module `BAUDRATE`) |

---

## 4. Wiring + module config

ESP32-S3 pins (from the ArduRemoteID README): **UART TX = GPIO18, RX = GPIO17**.
Cross to TELEM2:

| Pixhawk TELEM2 | ESP32-S3 |
|----------------|----------|
| pin 2 TX | GPIO 17 (RX) |
| pin 3 RX | GPIO 18 (TX) |
| pin 6 GND | GND |
| pin 1 +5V | 5V (or power the ESP separately) |

Module baud: ArduRemoteID param `BAUDRATE`, **default 57600**, applied to the TELEM UART. Must equal `SERIAL2_BAUD`.
The `RID_xxxx` WiFi AP (`http://192.168.4.1`) is **status/firmware only** — it does
not broadcast Remote ID and is not used for baud/param config.

---

## 5. BasicID + prearm requirements

With `DID_OPTIONS=1` (EnforceArming), `AP_OpenDroneID::pre_arm_check` requires, every
flight:

1. `DID_ENABLE = 1`
2. **BasicID** set (`id_type != NONE`) — UA type + ID type + UAS ID
3. **Operator location** set (`operator_lat/lon != 0`)
4. **ARM_STATUS** from the module, fresh < 3 s
5. **SYSTEM** message fresh < 3 s
6. module reports `GOOD_TO_ARM`
7. valid **GPS/position** (else `Need Position Estimate` + `OpenDroneID: LOC`)

Where the data comes from (verified in source):
- BasicID: from a GCS `OPEN_DRONE_ID_BASIC_ID`, or persistent params (the risky
  bit-2 lock flow). The **ESP module does not send BasicID to the FCU** — setting
  `UAS_ID` only on the module does **not** clear the FCU prearm.
- Operator location + SYSTEM: **GCS only** (`OPEN_DRONE_ID_SYSTEM` /
  `SYSTEM_UPDATE`), must be refreshed < 3 s.

=> A GCS with GPS (Mission Planner Drone ID tab, or `odid.py gcs`) must be connected
during flight. This is by design — operator location is where the pilot is.

BasicID field values (a quadcopter):
- UA type = `2` (Helicopter/Multirotor). Enum: 0 None, 1 Aeroplane, 2 Multirotor, 6 Glider, 15 Other.
- ID type = `1` (Serial CTA-2063-A) or `2` (CAA registration).
- UAS ID = the real registered serial/registration for the event (test value is a placeholder).

### Indoor VSLAM operation

OpenDroneID can use the FCU's **AHRS global location**, not only raw GPS:
`send_location_message()` calls `AP::ahrs().get_location()`. The Nectar VSLAM
pipeline sends `VISION_POSITION_ESTIMATE`; EKF3 can turn that local pose into a
global location once a global EKF origin is set.

Requirements:

1. VSLAM configured as ExternalNav (`VISO_TYPE=1`, `EK3_SRC1_* = 6`) and publishing
   at >= 4 Hz (see `nectar-sdk/.../control/localization/README.md`).
2. A global EKF origin set via `SET_GPS_GLOBAL_ORIGIN`, saved/restored
   `AHRS_OPTIONS`, Lua, or an outdoor GPS lock.
3. `DID_OPTIONS = 3` (bit 0 EnforceArming + bit 1 AllowNonGPSPosition). Without
   bit 1, ArduPilot marks ODID status **Emergency** whenever armed without GPS.
4. A real global operator location still supplied by the GCS. VSLAM estimates the
   **aircraft**, not the pilot.

With no GPS, ODID location timestamp and GPS-derived accuracy fields remain
unknown in the current ArduPilot implementation even when AHRS location is valid.
Confirm whether that is acceptable under the IMAV rules / applicable regulation.
Also give `odid.py` its own MAVLink-router/MAVProxy UDP output; do not have it and
the Nectar localization process independently bind the same `127.0.0.1:14551`
listener.
Refs: [non-GPS position estimation](https://ardupilot.org/dev/docs/mavlink-nongps-position-estimation.html) ·
[non-GPS navigation](https://ardupilot.org/copter/docs/common-non-gps-navigation-landing-page.html).

---

## 6. Build + flash procedure

Source is cloned at `~/ros2_ws/src/ardupilot` (tag `Copter-4.6.3`). Toolchain
(`arm-none-eabi-gcc`, `ccache`, `waf`) already installed.

```bash
cd ~/ros2_ws/src/ardupilot
# once, if not cloned:
# git clone --branch Copter-4.6.3 --depth 1 --recurse-submodules --shallow-submodules \
#   https://github.com/ArduPilot/ardupilot.git

./Tools/scripts/build_bootloaders.py fmuv3           # matched bootloader
./waf configure --board fmuv3 --enable-opendroneid   # enable OpenDroneID
./waf copter                                         # -> build/fmuv3/bin/arducopter.apj
```

Verify the build actually has it:

```bash
./Tools/scripts/extract_features.py build/fmuv3/bin/arducopter | grep OPENDRONEID
# expect: AP_OPENDRONEID_ENABLED
```

Flash (normal, board enumerates on USB):

```bash
~/ros2_ws/.venv/bin/python Tools/scripts/uploader.py \
  --port /dev/ttyACM0 build/fmuv3/bin/arducopter.apj
```

Flash over TELEM1 with a 3.3 V USB-TTL (if USB is unavailable). The fmuv3
bootloader listens on USB + TELEM1 (USART2) only:

```bash
~/ros2_ws/.venv/bin/python Tools/scripts/uploader.py \
  --port /dev/ttyUSB0 --baud-bootloader 115200 --baud-flightstack 57600 \
  build/fmuv3/bin/arducopter.apj
```
Running Mission Planner "Bootloader Update" or `MAV_CMD_FLASH_BOOTLOADER`
after flashing — the firmware already carries a matching bootloader; re-running it
is what bricked our board one time.

### DFU recovery (only if the board no longer enumerates on USB or TELEM1)

STM32 ROM DFU cannot be erased, so this always works. Needs the **BOOT0 / FMU-BOOT**
pad pulled to 3.3 V at power-on (internal pad on the 2.4.8; identify with a
multimeter to STM32 pin 94). Refs:
[bootloader](https://ardupilot.org/dev/docs/bootloader.html) ·
[DFU](https://ardupilot.org/dev/docs/using-DFU-to-load-bootloader.html) ·
[Schematic](https://raw.githubusercontent.com/PX4/Hardware/master/FMUv2/PX4FMUv2.4.5.pdf)
[advanced hw](https://ardupilot.org/dev/docs/pixhawk-advanced-hardware-info.html).

```bash
sudo apt install dfu-util
# hold BOOT0 -> 3.3V, plug USB, release
dfu-util --list                                       # expect 0483:df11
dfu-util -a 0 --dfuse-address 0x08000000 \
  -D ~/ros2_ws/src/ardupilot/Tools/bootloaders/fmuv3_bl.bin
# unplug, power up WITHOUT the pad -> enumerates as PX4 BL (26ac:0011), then flash the .apj
```

---

## 7. odid.py usage

Run with the workspace venv (`pymavlink` already installed there):

```bash
PY=~/ros2_ws/.venv/bin/python
CLI="$PY ~/ros2_ws/src/remote_id/odid.py"
```

Transports (pick one per call):

| Flag | Endpoint | When |
|------|----------|------|
| `--telem` | `/dev/ttyUSB0` @ 57600 | SiK telemetry radio on TELEM1 |
| `--usb` | `/dev/ttyACM0` @ 115200 | direct micro-USB |
| `--udp` | `udp:127.0.0.1:14551` | on the Jetson (TELEM2), see localization README |
| `--conn <str> [--baud N]` | any | custom (e.g. `--conn /dev/ttyUSB1 --baud 921600`) |

Commands:

```bash
# 1. health + current prearms (read-only)
$CLI --telem status

# 2. one-time serial config (writes DID_* + SERIAL2_*, then reboot FCU)
$CLI --usb configure --port 2 --baud-code 57

# 3. act as the GCS: stream BasicID + operator location (keeps prearms cleared)
$CLI --telem gcs --follow-vehicle       # bench only: one vehicle-position snapshot
$CLI --telem gcs --uas-id REAL_REGISTERED_ID --id-type 1 \
  --lat <operator-lat> --lon <operator-lon> --alt <operator-alt-amsl>

# 4. verify: inject briefly, run prearm checks, PASS/FAIL table
$CLI --telem verify --follow-vehicle    # bench verification
```

`gcs` runs continuously until Ctrl-C and sends:

- GCS `HEARTBEAT`
- `OPEN_DRONE_ID_BASIC_ID`
- `OPEN_DRONE_ID_OPERATOR_ID`
- `OPEN_DRONE_ID_SELF_ID`
- `OPEN_DRONE_ID_SYSTEM`
- `OPEN_DRONE_ID_SYSTEM_UPDATE`

at `rate_hz` (default 3 Hz). It does **not** write FCU parameters. It only keeps
the live GCS-owned ODID messages fresh. `verify` sends the same messages for about
12 seconds, runs `MAV_CMD_RUN_PREARM_CHECKS`, prints PASS/FAIL, then exits; its
injected data expires after approximately 3 seconds.

Operator coordinates are never implicit:

- `--lat/--lon/--alt` = the **real pilot/GCS global location**, not aircraft
  position and not comparison data.
- `--follow-vehicle` = bench-only convenience: takes one snapshot of the vehicle's
  global position at startup and reports it as operator location. It is reasonable
  only when the operator is next to the aircraft; it does not continuously follow.
- If neither is supplied, the tool stops instead of sending invented coordinates.

Defaults (UA type, ID type, Black Bee test IDs, rate) are in the `CFG` block at
the top of `odid.py`; replace the placeholder ID before regulatory/event use.

### Local flight without ODID prearm enforcement

```bash
$CLI --telem configure --options 0   # no ODID arming block; reboot
$CLI --telem configure --options 1   # outdoor enforcement; reboot
$CLI --telem configure --options 3   # indoor non-GPS + enforcement; reboot
```

`DID_OPTIONS=0` leaves the subsystem enabled but makes its prearm check return
success immediately. Use only where Remote ID is not required.

Confirm the actual broadcast with the **OpenDroneID OSM** Android app (passive scan;
enable phone Bluetooth + WiFi + Location; do **not** join the `RID_xxxx` WiFi). Phone
must support BT Long Range / WiFi NaN:
[supported phones](https://github.com/opendroneid/receiver-android/blob/master/supported-smartphones.md).

---

## 8. Troubleshooting

| Symptom | Cause | Fix |
|---------|-------|-----|
| `ODID: lost transmitter` | module not heard on TELEM2 | check `RID_xxxx` WiFi = powered; cross TX/RX; `SERIAL2_BAUD=57` = module `BAUDRATE` |
| `PreArm: OpenDroneID: UA_TYPE required in BasicID` | no BasicID | run `odid.py ... gcs` (or MP Drone ID tab) |
| `Need Position Estimate` / `OpenDroneID: LOC` | no GPS fix | go outdoors, wait for 3D fix |
| `operator location must be set` / `SYSTEM not available` | no live GCS | keep a GCS streaming (`gcs`) |
| USB `device descriptor read/64, error -71` | bad/again cable or port | try another data cable / USB port; TELEM radio still works |
| `PreArm: CrashDump data detected` | firmware faulted (often after brick chaos) | re-flash the `.apj` (erases it); do not set `ARMING_CRSDP_IGN` unless you understand the risk |
| board dead on USB + TELEM1 | corrupt bootloader | DFU recovery (section 6) |
| Mission Planner Drone ID tab missing | old MP | update to >= 1.3.78; or use `odid.py gcs` |

Do not re-run a bootloader update to "fix" things — it is the most common way to
brick the board.
