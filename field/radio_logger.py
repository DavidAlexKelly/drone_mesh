#!/usr/bin/env python3
"""Measures the radio link between nodes: run one copy on each drone's computer and one at the ground.

On a drone, with a GPS receiver:
    python3 field/radio_logger.py --node 1 --wifi wlan0 --gps /dev/ttyACM0

On a drone, reading position and lean from its autopilot (needs: pip install pymavlink):
    python3 field/radio_logger.py --node 1 --wifi wlan0 --autopilot /dev/serial0

At the ground station, whose place is known (latitude, longitude, height above sea):
    python3 field/radio_logger.py --node 0 --wifi wlan0 --at 51.5601,-0.1600,98.5

Every node sends small numbered packets to all others and writes down which ones it hears and how
strong they were. Stop with Ctrl-C. Copy the folders from every node into one folder, then run
analysis/field_test.py on it. Linux only, for the signal strength. See docs/field-tests.md.
"""
import argparse, csv, json, os, re, socket, struct, subprocess, sys, termios, threading, time
from datetime import datetime, timezone
from pathlib import Path

HEAD = struct.Struct("!4sBId6s")  # mark, node, number, time sent, Wi-Fi address
MARK = b"DMR1"


class Table:
    """A CSV file that loses at most a second if the power goes."""

    def __init__(self, path, columns):
        self.f = open(path, "w", newline="")
        self.w, self.lock, self.saved = csv.writer(self.f), threading.Lock(), 0.0
        self.w.writerow(columns)

    def add(self, *row):
        with self.lock:
            self.w.writerow(row)
            if time.monotonic() - self.saved > 1:
                self.f.flush()
                self.saved = time.monotonic()

    def close(self):
        with self.lock:
            self.f.close()


def nmea(line):
    """The fields of a GPS sentence, or None if it is damaged."""
    m = re.fullmatch(r"\$([^*]+)\*([0-9A-Fa-f]{2})", line.strip())
    if not m:
        return None
    x = 0
    for c in m[1].encode():
        x ^= c
    return m[1].split(",") if x == int(m[2], 16) else None


def degrees(value, side):
    v = float(value)
    d = int(v / 100)
    return (d + (v - d * 100) / 60) * (-1 if side in "SW" else 1)


def gps_time(clock, day):
    t = datetime.strptime(day + clock[:6], "%d%m%y%H%M%S").replace(tzinfo=timezone.utc).timestamp()
    return t + float("0" + clock[6:] if clock[6:] else 0)


def read_gps(port, baud, note):
    speed = getattr(termios, f"B{baud}")
    fd = os.open(port, os.O_RDONLY | os.O_NOCTTY)
    if os.isatty(fd):
        a = termios.tcgetattr(fd)
        a[0], a[1], a[2], a[3] = 0, 0, termios.CS8 | termios.CREAD | termios.CLOCAL, 0
        a[4] = a[5] = speed
        termios.tcsetattr(fd, termios.TCSANOW, a)
    behind = ""
    with os.fdopen(fd, "r", encoding="ascii", errors="replace") as f:
        for line in f:
            now, p = time.time(), nmea(line)
            if not p:
                continue
            try:
                if p[0].endswith("RMC") and p[2] == "A":
                    behind = round(gps_time(p[1], p[9]) - now, 3)
                elif p[0].endswith("GGA") and p[6] != "0":
                    note(now, degrees(p[2], p[3]), degrees(p[4], p[5]), float(p[9]), "", "", "", behind)
            except (ValueError, IndexError):
                pass  # an empty field: no fix yet


def read_autopilot(link, baud, note):
    from pymavlink import mavutil

    m = mavutil.mavlink_connection(link, baud=baud)
    m.wait_heartbeat()
    # Position, attitude and clock, ten times a second.
    for message in (33, 30, 2):
        m.mav.command_long_send(m.target_system, m.target_component, 511, 0, message, 100000, 0, 0, 0, 0, 0)
    lean, behind = (0.0, 0.0, 0.0), ""
    while True:
        r = m.recv_match(type=["GLOBAL_POSITION_INT", "ATTITUDE", "SYSTEM_TIME"], blocking=True)
        now, kind = time.time(), r.get_type()
        if kind == "ATTITUDE":
            lean = tuple(round(v * 57.29578, 2) for v in (r.roll, r.pitch, r.yaw))
        elif kind == "SYSTEM_TIME" and r.time_unix_usec > 1.5e15:
            behind = round(r.time_unix_usec / 1e6 - now, 3)
        elif kind == "GLOBAL_POSITION_INT" and (r.lat or r.lon):
            note(now, r.lat / 1e7, r.lon / 1e7, r.alt / 1000, *lean, behind)


def strengths(dump):
    """Wi-Fi address, strength in dBm and age in seconds, for each neighbour `iw` lists."""
    for part in re.split(r"^Station ", dump, flags=re.M)[1:]:
        s = re.search(r"^\s*signal:\s*(-?\d+)", part, re.M)
        age = re.search(r"^\s*inactive time:\s*(\d+)", part, re.M)
        if s and age:
            yield part.split()[0].lower(), int(s[1]), int(age[1]) / 1000


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--node", type=int, required=True, help="0 for the ground station, 1 upwards for drones")
    a.add_argument("--wifi", default="wlan0", help="the radio that carries the mesh")
    where = a.add_mutually_exclusive_group(required=True)
    where.add_argument("--gps", help="serial port of a GPS receiver")
    where.add_argument("--autopilot", help="serial port or network address of the autopilot")
    where.add_argument("--at", help="a fixed place: LAT,LON,HEIGHT")
    a.add_argument("--baud", type=int, default=0, help="serial speed [default: 9600 for GPS, 115200 for an autopilot]")
    a.add_argument("--rate", type=float, default=10, help="packets a second")
    a.add_argument("--bytes", type=int, default=40, help="size of each packet")
    a.add_argument("--port", type=int, default=47800)
    a.add_argument("--to", default="255.255.255.255", help="broadcast address of the mesh")
    a.add_argument("--seconds", type=float, default=0, help="stop after this long")
    a.add_argument("--out", default="field-logs")
    o = a.parse_args()
    if not 0 <= o.node <= 250 or o.bytes < HEAD.size or not 0 < o.rate <= 50:
        sys.exit(f"Use a node number from 0 to 250, at least {HEAD.size} bytes and up to 50 packets a second.")

    try:
        mac = bytes.fromhex(Path(f"/sys/class/net/{o.wifi}/address").read_text().strip().replace(":", ""))
    except (OSError, ValueError):
        mac = b""
    if len(mac) != 6:
        sys.exit(f"There is no radio called {o.wifi}. List them with: iw dev")
    iw = os.environ.get("DRONEMESH_IW", "iw")

    out = Path(o.out) / f"node{o.node}-{datetime.now():%Y%m%d-%H%M%S}"
    out.mkdir(parents=True)
    sent = Table(out / "sent.csv", ["time_s", "number"])
    heard = Table(out / "heard.csv", ["time_s", "from", "number", "sent_s"])
    signal = Table(out / "signal.csv", ["time_s", "from", "rx_dbm"])
    position = Table(out / "position.csv", ["time_s", "lat", "lon", "height_m", "roll_deg", "pitch_deg", "yaw_deg", "clock_behind_s"])
    count, last_place = {"sent": 0, "heard": 0, "signal": 0}, [None]

    def note(now, lat, lon, height, roll, pitch, yaw, behind):
        last_place[0] = now
        position.add(f"{now:.3f}", f"{lat:.7f}", f"{lon:.7f}", f"{height:.2f}", roll, pitch, yaw, behind)

    try:
        info = subprocess.run([iw, "dev", o.wifi, "info"], capture_output=True, text=True).stdout
    except OSError:
        sys.exit("The `iw` program is needed. Install it with: sudo apt install iw")
    channel = re.search(r"channel \d+ \((\d+) MHz\)", info)
    power = re.search(r"txpower ([\d.]+) dBm", info)
    about = {"node": o.node, "rate_hz": o.rate, "bytes": o.bytes, "frequency_mhz": channel and int(channel[1]), "power_dbm": power and float(power[1])}
    (out / "about.json").write_text(json.dumps(about, indent=2) + "\n")
    print(f"Node {o.node} on {o.wifi}, {about['frequency_mhz']} MHz at {about['power_dbm']} dBm. Writing to {out}")

    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    if o.to == "255.255.255.255":  # otherwise it could leave by another network
        try:
            s.setsockopt(socket.SOL_SOCKET, 25, o.wifi.encode() + b"\0")  # SO_BINDTODEVICE
        except PermissionError:
            sys.exit("Run this with sudo, or give the mesh's broadcast address with --to.")
    s.bind(("", o.port))
    s.settimeout(0.5)
    names, stop = {}, threading.Event()

    def guard(work, *args):
        """A thread that says why it stopped."""
        def go():
            try:
                work(*args)
                if not stop.is_set():
                    print(f"{work.__name__} ended", file=sys.stderr)
            except Exception as e:
                if not stop.is_set():
                    print(f"{work.__name__} stopped: {e}", file=sys.stderr)
        threading.Thread(target=go, daemon=True).start()

    def listen():
        while not stop.is_set():
            try:
                data = s.recv(2048)
            except socket.timeout:
                continue
            now = time.time()
            if len(data) < HEAD.size or data[:4] != MARK:
                continue
            _, node, number, when, address = HEAD.unpack_from(data)
            if node != o.node:
                names[":".join(f"{b:02x}" for b in address)] = node
                heard.add(f"{now:.4f}", node, number, f"{when:.4f}")
                count["heard"] += 1

    def watch_signal():
        every = 0.2
        while not stop.wait(every):
            r = subprocess.run([iw, "dev", o.wifi, "station", "dump"], capture_output=True, text=True)
            now = time.time()
            for address, dbm, age in strengths(r.stdout):
                # Without a new packet since the last look, the reading is an old one.
                if address in names and age < every:
                    signal.add(f"{now - age:.3f}", names[address], dbm)
                    count["signal"] += 1

    guard(listen)
    guard(watch_signal)
    if o.at:
        lat, lon, height = (float(v) for v in o.at.split(","))
        note(time.time(), lat, lon, height, "", "", "", "")
    elif o.gps:
        guard(read_gps, o.gps, o.baud or 9600, note)
    else:
        guard(read_autopilot, o.autopilot, o.baud or 115200, note)

    begun = due = time.monotonic()
    number, told = 0, begun
    try:
        while not o.seconds or time.monotonic() - begun < o.seconds:
            now = time.time()
            try:
                s.sendto(HEAD.pack(MARK, o.node, number, now, mac).ljust(o.bytes, b"\0"), (o.to, o.port))
                sent.add(f"{now:.4f}", number)
                count["sent"] += 1
            except OSError as e:
                if time.monotonic() - told > 5:
                    print(f"cannot send: {e}", file=sys.stderr)
            number += 1
            due += 1 / o.rate
            if time.monotonic() - told > 5:
                told = time.monotonic()
                place = "fixed place" if o.at else "no position yet" if last_place[0] is None else f"position {time.time() - last_place[0]:.0f} s old"
                print(f"sent {count['sent']}, heard {count['heard']}, strengths {count['signal']}, {place}", flush=True)
            time.sleep(max(0.0, due - time.monotonic()))
    except KeyboardInterrupt:
        pass
    stop.set()
    time.sleep(0.6)
    for t in (sent, heard, signal, position):
        t.close()
    print(f"\nSaved {out}")


if __name__ == "__main__":
    main()
