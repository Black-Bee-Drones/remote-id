#!/usr/bin/env python3
"""OpenDroneID / ArduRemoteID helper: status, configure, gcs, verify.

python odid.py <cmd> [opts]
"""
from __future__ import annotations

import argparse
import sys
import time

from pymavlink import mavutil

# Config defaults 
CFG = {
    "serial_port": 2,  # DID_MAVPORT / SERIALx that the ESP32 is on (TELEM2 = 2)
    "serial_baud_code": 57,  # SERIALx_BAUD code, 57 = 57600 (must match module BAUDRATE)
    "ua_type": 2,  # MAV_ODID_UA_TYPE: 2 = Helicopter/Multirotor
    "id_type": 1,  # MAV_ODID_ID_TYPE: 1 = Serial (CTA-2063-A), 2 = CAA reg
    "uas_id": "BLACKBEEDRONE001",  # bench placeholder; replace with the registered ID
    "operator_id": "BLACKBEE-OP-TEST",
    "self_id": "BLACK BEE TEST",
    "rate_hz": 3.0,  # GCS send rate; keep >0.5 Hz (firmware needs <3s freshness)
}

ODID_TXRX_COMPS = (236, 237, 238)  # MAV_COMP_ID_ODID_TXRX_1..3
FIX = {
    0: "NO_GPS",
    1: "NO_FIX",
    2: "2D",
    3: "3D",
    4: "DGPS",
    5: "RTK_FLOAT",
    6: "RTK_FIXED",
}
_EPOCH_2019 = 1546300800.0  # ODID timestamps are seconds since 2019-01-01


# ANSI
def _c(s, code):
    return f"\033[{code}m{s}\033[0m" if sys.stdout.isatty() else s


OK = lambda s: _c(s, "32")
BAD = lambda s: _c(s, "31")
WARN = lambda s: _c(s, "33")
HDR = lambda s: _c(s, "1;36")

def connect(args):
    if args.udp:
        conn, baud = "udp:127.0.0.1:14551", None
    elif args.telem:
        conn, baud = "/dev/ttyUSB0", 57600
    elif args.usb:
        conn, baud = "/dev/ttyACM0", 115200
    else:
        conn = args.conn
        baud = args.baud
    if conn is None:
        sys.exit(
            "no connection: pass --telem | --usb | --udp | --conn <str> [--baud N]"
        )
    is_net = any(conn.startswith(p) for p in ("udp:", "udpin:", "udpout:", "tcp:"))
    print(f"connecting {conn}" + ("" if is_net else f" @ {baud or 57600}"))
    m = (
        mavutil.mavlink_connection(conn, source_system=255, source_component=190)
        if is_net
        else mavutil.mavlink_connection(
            conn, baud=baud or 57600, source_system=255, source_component=190
        )
    )
    if not m.wait_heartbeat(timeout=args.timeout):
        sys.exit(BAD(f"no heartbeat in {args.timeout}s"))
    # target the autopilot (sysid 1); fall back to whatever answered
    m.target_system = m.target_system or 1
    print(OK(f"heartbeat: sys={m.target_system} comp={m.target_component}"))
    return m


# Param helpers
def get_param(m, name, timeout=3.0):
    m.mav.param_request_read_send(m.target_system, 1, name.encode(), -1)
    end = time.time() + timeout
    while time.time() < end:
        x = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
        if not x:
            continue
        n = (
            x.param_id.decode().rstrip("\0")
            if isinstance(x.param_id, bytes)
            else x.param_id
        )
        if n == name:
            return x.param_value
    return None


def set_param(m, name, value, ptype, timeout=4.0):
    m.mav.param_set_send(m.target_system, 1, name.encode(), float(value), ptype)
    end = time.time() + timeout
    while time.time() < end:
        x = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
        if not x:
            continue
        n = (
            x.param_id.decode().rstrip("\0")
            if isinstance(x.param_id, bytes)
            else x.param_id
        )
        if n == name:
            return x.param_value
    return None


# GCS injection (BasicID + Operator + SelfID + System + SystemUpdate)
def _pad20_int(s):
    return list(s.encode()[:20].ljust(20, b"\0"))


def _pad_bytes(s, n):
    return s.encode()[:n].ljust(n, b"\0")


def gcs_burst(m, cfg, lat_i, lon_i, alt, operator_location_type):
    ts = int(time.time() - _EPOCH_2019)
    tgt = m.target_system
    idmac = [0] * 20
    m.mav.heartbeat_send(
        mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0
    )
    m.mav.open_drone_id_basic_id_send(
        tgt, 0, idmac, cfg["id_type"], cfg["ua_type"], _pad20_int(cfg["uas_id"])
    )
    m.mav.open_drone_id_operator_id_send(
        tgt,
        0,
        idmac,
        mavutil.mavlink.MAV_ODID_OPERATOR_ID_TYPE_CAA,
        _pad_bytes(cfg["operator_id"], 20),
    )
    m.mav.open_drone_id_self_id_send(
        tgt,
        0,
        idmac,
        mavutil.mavlink.MAV_ODID_DESC_TYPE_TEXT,
        _pad_bytes(cfg["self_id"], 23),
    )
    m.mav.open_drone_id_system_send(
        target_system=tgt,
        target_component=0,
        id_or_mac=idmac,
        operator_location_type=operator_location_type,
        classification_type=mavutil.mavlink.MAV_ODID_CLASSIFICATION_TYPE_UNDECLARED,
        operator_latitude=lat_i,
        operator_longitude=lon_i,
        area_count=1,
        area_radius=0,
        area_ceiling=0.0,
        area_floor=0.0,
        category_eu=mavutil.mavlink.MAV_ODID_CATEGORY_EU_UNDECLARED,
        class_eu=mavutil.mavlink.MAV_ODID_CLASS_EU_UNDECLARED,
        operator_altitude_geo=alt,
        timestamp=ts,
    )
    m.mav.open_drone_id_system_update_send(tgt, 0, lat_i, lon_i, alt, ts)


def vehicle_position(m, timeout=5.0):
    m.mav.request_data_stream_send(
        m.target_system,
        m.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_POSITION,
        2,
        1,
    )
    p = m.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=timeout)
    if p and (p.lat != 0 or p.lon != 0):
        return p.lat, p.lon, p.alt / 1000.0
    return None


def resolve_location(m, cfg, follow):
    if follow:
        pos = vehicle_position(m)
        if pos:
            print(
                WARN(
                    "test mode: using one vehicle-position snapshot as operator location"
                )
            )
            print(f"operator loc = {pos[0]/1e7:.7f}, {pos[1]/1e7:.7f}, {pos[2]:.1f}m")
            return (*pos, mavutil.mavlink.MAV_ODID_OPERATOR_LOCATION_TYPE_TAKEOFF)
        sys.exit(BAD("no global vehicle position; cannot use --follow-vehicle"))
    if cfg.get("lat") is None or cfg.get("lon") is None or cfg.get("alt") is None:
        sys.exit(
            BAD(
                "operator location required: pass --lat, --lon and --alt, "
                "or use --follow-vehicle for bench testing"
            )
        )
    return (
        int(cfg["lat"] * 1e7),
        int(cfg["lon"] * 1e7),
        cfg["alt"],
        mavutil.mavlink.MAV_ODID_OPERATOR_LOCATION_TYPE_FIXED,
    )


# Readers
def collect(m, seconds):
    """Gather transmitter/arm-status/gps/statustext over a window."""
    out = {"txrx": None, "arm": None, "gps": None, "texts": set()}
    end = time.time() + seconds
    while time.time() < end:
        msg = m.recv_match(blocking=True, timeout=1)
        if not msg:
            continue
        t = msg.get_type()
        if t == "HEARTBEAT" and (
            msg.get_srcComponent() in ODID_TXRX_COMPS
            or getattr(msg, "type", None) == 40
        ):
            out["txrx"] = msg.get_srcComponent()
        elif t == "OPEN_DRONE_ID_ARM_STATUS":
            out["arm"] = msg
        elif t == "GPS_RAW_INT":
            out["gps"] = msg
        elif t == "STATUSTEXT":
            txt = (
                msg.text
                if isinstance(msg.text, str)
                else msg.text.decode(errors="replace")
            )
            out["texts"].add(txt)
    return out


def run_prearm(m):
    m.mav.command_long_send(
        m.target_system,
        1,
        mavutil.mavlink.MAV_CMD_RUN_PREARM_CHECKS,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
    )


# Commands
def cmd_status(m, args):
    print(HDR("== firmware =="))
    m.mav.command_long_send(
        m.target_system,
        m.target_component,
        mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,
        0,
        mavutil.mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION,
        0,
        0,
        0,
        0,
        0,
        0,
    )
    av = m.recv_match(type="AUTOPILOT_VERSION", blocking=True, timeout=5)
    if av:
        v = av.flight_sw_version
        print(f"  ArduPilot {v>>24}.{(v>>16)&255}.{(v>>8)&255}")

    print(HDR("== params =="))
    for name in (
        "DID_ENABLE",
        "DID_MAVPORT",
        "DID_CANDRIVER",
        "DID_OPTIONS",
        f"SERIAL{args.port}_PROTOCOL",
        f"SERIAL{args.port}_BAUD",
    ):
        print(f"  {name} = {get_param(m, name)}")

    print(HDR("== live (8s) =="))
    run_prearm(m)
    info = collect(m, 8)
    tx = info["txrx"]
    print(
        f"  transmitter (comp 236): {OK('LINKED comp='+str(tx)) if tx else BAD('not seen')}"
    )
    if info["arm"]:
        st = info["arm"].status
        print(
            f"  ARM_STATUS: {st} "
            + (OK("GOOD") if st == 0 else WARN(str(info["arm"].error)))
        )
    else:
        print("  ARM_STATUS: " + BAD("not received"))
    g = info["gps"]
    if g:
        s = f"fix={FIX.get(g.fix_type, g.fix_type)} sats={g.satellites_visible} hdop={g.eph/100.0:.2f}"
        print("  GPS: " + (OK(s) if g.fix_type >= 3 else WARN(s)))
    else:
        print("  GPS: " + BAD("no GPS_RAW_INT"))
    pre = sorted(t for t in info["texts"] if "PreArm" in t or "Arm" in t or "ODID" in t)
    print("  prearm msgs: " + (BAD(", ".join(pre)) if pre else OK("none")))


def cmd_configure(m, args):
    I8 = mavutil.mavlink.MAV_PARAM_TYPE_INT8
    I32 = mavutil.mavlink.MAV_PARAM_TYPE_INT32
    if args.options & 0b100:
        sys.exit(
            BAD("refusing DID_OPTIONS bit2 (LockUASID) - it calls flash_bootloader()")
        )
    targets = [
        ("DID_ENABLE", 1, I8),
        ("DID_MAVPORT", args.port, I8),
        ("DID_CANDRIVER", 0, I8),
        ("DID_OPTIONS", args.options, I8),
        (f"SERIAL{args.port}_PROTOCOL", 2, I32),
        (f"SERIAL{args.port}_BAUD", args.baud_code, I32),
    ]
    print(HDR("== configure =="))
    for name, val, pt in targets:
        got = set_param(m, name, val, pt)
        ok = got is not None and abs(got - val) < 0.5
        print(f"  {name} = {got} " + (OK("ok") if ok else BAD("FAILED")))
    print(WARN("reboot the FC for SERIAL/DID changes to take effect"))


def cmd_gcs(m, args):
    cfg = _cfg_from_args(args)
    lat_i, lon_i, alt, location_type = resolve_location(m, cfg, args.follow_vehicle)
    period = 1.0 / cfg["rate_hz"]
    print(HDR(f"== gcs: streaming ODID @ {cfg['rate_hz']} Hz (Ctrl-C to stop) =="))
    print(f"  UAS_ID={cfg['uas_id']} ua_type={cfg['ua_type']} id_type={cfg['id_type']}")
    last = 0.0
    try:
        while True:
            now = time.time()
            if now - last >= period:
                gcs_burst(m, cfg, lat_i, lon_i, alt, location_type)
                last = now
            msg = m.recv_match(type="STATUSTEXT", blocking=True, timeout=period)
            if msg:
                txt = (
                    msg.text
                    if isinstance(msg.text, str)
                    else msg.text.decode(errors="replace")
                )
                if any(k in txt for k in ("ODID", "OpenDroneID", "PreArm", "RemoteID")):
                    print("  FC:", txt)
    except KeyboardInterrupt:
        print("\nstopped")


def cmd_verify(m, args):
    cfg = _cfg_from_args(args)
    lat_i, lon_i, alt, location_type = resolve_location(m, cfg, args.follow_vehicle)
    print(HDR("== verify: injecting ODID + running prearm =="))
    end = time.time() + 6
    while time.time() < end:
        gcs_burst(m, cfg, lat_i, lon_i, alt, location_type)
        time.sleep(0.3)
    run_prearm(m)
    end = time.time() + 6
    info = {"txrx": None, "arm": None, "gps": None, "texts": set()}
    while time.time() < end:
        gcs_burst(m, cfg, lat_i, lon_i, alt, location_type)
        got = collect(m, 0.4)
        for k in ("txrx", "arm", "gps"):
            info[k] = got[k] or info[k]
        info["texts"] |= got["texts"]
    rows = [
        ("transmitter linked", info["txrx"] is not None),
        ("ARM_STATUS present", info["arm"] is not None),
        ("GPS 3D fix", bool(info["gps"]) and info["gps"].fix_type >= 3),
    ]
    print(HDR("== result =="))
    for label, ok in rows:
        print(f"  [{OK('PASS') if ok else BAD('FAIL')}] {label}")
    pre = sorted(t for t in info["texts"] if "PreArm" in t)
    if pre:
        print(HDR("== remaining prearm failures =="))
        for t in pre:
            print("  " + BAD(t))
    else:
        print(OK("  no PreArm failures - OpenDroneID satisfied"))


def _cfg_from_args(args):
    cfg = dict(CFG)
    for k in ("ua_type", "id_type", "uas_id", "operator_id", "self_id", "rate_hz"):
        v = getattr(args, k, None)
        if v is not None:
            cfg[k] = v
    cfg["lat"] = args.lat
    cfg["lon"] = args.lon
    cfg["alt"] = args.alt
    return cfg


def main():
    p = argparse.ArgumentParser(description="OpenDroneID / ArduRemoteID helper")
    p.add_argument(
        "--telem", action="store_true", help="/dev/ttyUSB0 @57600 (SiK radio)"
    )
    p.add_argument(
        "--usb", action="store_true", help="/dev/ttyACM0 @115200 (direct USB)"
    )
    p.add_argument("--udp", action="store_true", help="udp:127.0.0.1:14551 (Jetson)")
    p.add_argument("--conn", help="pymavlink connection string / serial device")
    p.add_argument("--baud", type=int, help="serial baud for --conn (default 57600)")
    p.add_argument("--timeout", type=float, default=20.0, help="heartbeat wait (s)")

    sub = p.add_subparsers(dest="cmd", required=True)

    ps = sub.add_parser("status", help="show DID params, GPS, transmitter, prearms")
    ps.add_argument("--port", type=int, default=CFG["serial_port"])

    pc = sub.add_parser(
        "configure", help="set DID_* + SERIALx params for the serial module"
    )
    pc.add_argument("--port", type=int, default=CFG["serial_port"])
    pc.add_argument(
        "--baud-code", type=int, default=CFG["serial_baud_code"], dest="baud_code"
    )
    pc.add_argument(
        "--options", type=int, default=1, help="DID_OPTIONS (1=EnforceArming)"
    )

    for name in ("gcs", "verify"):
        sp = sub.add_parser(name, help="act as stand-in GCS (inject ODID data)")
        sp.add_argument(
            "--follow-vehicle",
            action="store_true",
            help="bench only: snapshot vehicle global position as operator location",
        )
        sp.add_argument("--ua-type", type=int, dest="ua_type")
        sp.add_argument("--id-type", type=int, dest="id_type")
        sp.add_argument("--uas-id", dest="uas_id")
        sp.add_argument("--operator-id", dest="operator_id")
        sp.add_argument("--self-id", dest="self_id")
        sp.add_argument("--rate-hz", type=float, dest="rate_hz")
        sp.add_argument("--lat", type=float)
        sp.add_argument("--lon", type=float)
        sp.add_argument("--alt", type=float)

    args = p.parse_args()
    m = connect(args)
    {
        "status": cmd_status,
        "configure": cmd_configure,
        "gcs": cmd_gcs,
        "verify": cmd_verify,
    }[args.cmd](m, args)


if __name__ == "__main__":
    main()
