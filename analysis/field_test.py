#!/usr/bin/env python3
"""Compares a real radio test with DroneMesh's prediction of the same flight.

    python3 analysis/field_test.py LOGS             LOGS holds the folders made by field/radio_logger.py
    python3 analysis/field_test.py --self-test      made-up logs with a known answer

It lines up the nodes' clocks, flies the logged tracks again in the simulator, and compares signal
strength and the share of packets that arrive. The test passes when strength is within 3 dB on
average and delivery is within 10 points at every distance.

The prediction covers open ground: no buildings, trees or hills. See docs/field-tests.md.
"""
import argparse, bisect, csv, json, math, os, random, statistics as st, subprocess, sys, tempfile
from collections import defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import radio_check as rc

ROOT = Path(__file__).resolve().parent.parent
EXE = os.environ.get("DRONEMESH_EXE", str(ROOT / "target/release/dronemesh"))
WINDOW = 5  # seconds
MAST = 2.0  # height of the ground antenna in the replay, metres
EDGES = [0, 25, 50, 100, 150, 200, 300, 400, 500, 750, 1000, 1500, 2000, 5000]


def rows(path):
    if not path.is_file():
        return []
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def numbers(r, *names):
    return tuple(float(r[n] or 0) for n in names)


class Node:
    def __init__(self, folder):
        self.about = json.loads((folder / "about.json").read_text())
        self.id = self.about["node"]
        self.sent, self.heard, self.signal, self.place, behind = {}, [], [], [], []
        for r in rows(folder / "sent.csv"):
            try:
                self.sent[int(r["number"])] = float(r["time_s"])
            except (ValueError, TypeError):
                pass  # the last line can be cut short
        for r in rows(folder / "heard.csv"):
            try:
                self.heard.append((float(r["time_s"]), int(r["from"]), int(r["number"]), float(r["sent_s"])))
            except (ValueError, TypeError):
                pass
        for r in rows(folder / "signal.csv"):
            try:
                self.signal.append((float(r["time_s"]), int(r["from"]), float(r["rx_dbm"])))
            except (ValueError, TypeError):
                pass
        for r in rows(folder / "position.csv"):
            try:
                t, lat, lon, h, *lean = numbers(r, "time_s", "lat", "lon", "height_m", "roll_deg", "pitch_deg", "yaw_deg")
                self.place.append((t, lat, lon, h, lean))
                if r["clock_behind_s"]:
                    behind.append(float(r["clock_behind_s"]))
            except (ValueError, TypeError):
                pass
        # GPS receivers report late, never early, so the largest value is nearest the truth.
        self.shift = max(behind) if behind else None


def load(folder):
    nodes = {}
    for f in sorted(Path(folder).glob("*/about.json")):
        n = Node(f.parent)
        if n.id in nodes:
            sys.exit(f"There are two logs from node {n.id}. Put each test in its own folder.")
        nodes[n.id] = n
    if 0 not in nodes or len(nodes) < 2:
        sys.exit(f"{folder} needs a log from the ground station (node 0) and from at least one drone.")
    drones = sorted(set(nodes) - {0})
    if drones != list(range(1, len(drones) + 1)):
        sys.exit(f"Number the drones 1, 2, 3 and so on. These logs have {drones}.")
    for n in nodes.values():
        if not n.place:
            sys.exit(f"Node {n.id} has no positions.")
    return nodes


def set_clocks(nodes):
    """Gives every node GPS time. One without GPS is set by the packets it heard from one that has it."""
    if all(n.shift is None for n in nodes.values()):
        nodes[max(nodes)].shift = 0.0  # no true time anywhere, so agree on one clock
    waiting = [n for n in nodes.values() if n.shift is None]
    while waiting:
        for n in waiting:
            gaps = []
            for m in nodes.values():
                if m.shift is not None:
                    gaps += [sent + m.shift - t for t, who, _, sent in n.heard if who == m.id]
                    gaps += [t + m.shift - sent for t, who, _, sent in m.heard if who == n.id]
            if gaps:
                n.shift = st.median(gaps)
        left = [n for n in waiting if n.shift is None]
        if len(left) == len(waiting):
            sys.exit(f"Nodes {[n.id for n in left]} have no GPS time and exchanged no packets, so their clocks cannot be set.")
        waiting = left
    for n in nodes.values():
        n.sent = {k: t + n.shift for k, t in n.sent.items()}
        n.heard = [(t + n.shift, who, k, s) for t, who, k, s in n.heard]
        n.signal = [(t + n.shift, who, d) for t, who, d in n.signal]
        n.place = [(p[0] + n.shift, *p[1:]) for p in n.place]
        print(f"  Node {n.id}: {len(n.sent)} packets sent, {len(n.heard)} heard, {len(n.signal)} strengths, clock moved {n.shift:+.2f} s")


class Track:
    """Where a node was, in metres from the ground station's antenna mast."""

    def __init__(self, node, origin):
        lat0, lon0, h0 = origin
        k = math.cos(math.radians(lat0))
        self.t, self.p = [], []
        for t, lat, lon, h, lean in sorted(node.place, key=lambda p: p[0]):
            if self.t and t - self.t[-1] < 0.001:
                continue
            self.t.append(t)
            self.p.append((((lat - lat0) * 111320, (lon - lon0) * 111320 * k, h - h0 + MAST), lean))

    def at(self, t):
        i = min(max(bisect.bisect(self.t, t), 1), len(self.t) - 1) if len(self.t) > 1 else 0
        if not i:
            return self.p[0]
        (a, la), (b, _) = self.p[i - 1], self.p[i]
        f = min(1.0, max(0.0, (t - self.t[i - 1]) / (self.t[i] - self.t[i - 1])))
        return tuple(x + (y - x) * f for x, y in zip(a, b)), la


def write_replay(out, nodes, tracks, origin, begin, end, o):
    drones = sorted(set(nodes) - {0})
    with open(out / "track.csv", "w") as f:
        print("time_s,drone,north_m,east_m,height_m,roll_deg,pitch_deg,yaw_deg", file=f)
        for d in drones:
            t = begin
            while t <= end:
                (n, e, h), lean = tracks[d].at(t)
                print(f"{t - begin:.2f},{d},{n:.2f},{e:.2f},{max(h, 0):.2f},{','.join(f'{v:.1f}' for v in lean)}", file=f)
                t += 0.2
    about = nodes[1].about
    settings = "\n".join(o.set)
    (out / "replay.toml").write_text(f"""# Made by analysis/field_test.py from logged flights.
schema = 1
name = "replay"
seed = 1
duration_s = {end - begin:.1f}

[site]
latitude = {origin[0]:.7f}
longitude = {origin[1]:.7f}
altitude_m = {origin[2] - MAST:.2f}

[ground]
antenna_height_m = {MAST}
ping_every_s = 0

[[vehicles]]
kind = "path"
count = {len(drones)}
track = "track.csv"
finish = "hold"

[collisions]
enabled = false

[drone_messages]
position_hz = {about['rate_hz']:g}

[network]
backend = "ns3"
preset = "{o.preset}"
frequency_mhz = {o.frequency:g}
tx_power_dbm = {o.power:g}
{settings}
""")


def simulate(out, runs):
    """Broadcasts sent by each drone, by time, with who heard them."""
    got = defaultdict(list)
    for seed in range(1, runs + 1):
        d = out / f"replay-{seed}"
        subprocess.run([EXE, "run", out / "replay.toml", "-q", "--seed", str(seed), "--out", d], check=True, cwd=ROOT)
        for r in rows(d / "packets.csv"):
            if r["result"] == "broadcast":
                got[int(r["from"])].append((float(r["sent_s"]), {int(x) for x in r["heard_by"].split()}))
    net, section = {}, ""
    for line in (out / "replay-1/settings.toml").read_text().splitlines():
        if line.startswith("["):
            section = line
        elif section == "[network]" and " = " in line:
            k, v = line.split(" = ", 1)
            net[k] = v.strip('"') if v.startswith('"') else float(v) if v[0].isdigit() else v
    return got, net


def compare(folder, o, out):
    nodes = load(folder)
    print("Logs")
    set_clocks(nodes)
    g = nodes[0].place
    origin = tuple(st.median(p[i] for p in g) for i in (1, 2, 3))
    tracks = {k: Track(n, origin) for k, n in nodes.items()}
    drones = sorted(set(nodes) - {0})
    begin = max(max(tracks[d].t[0], min(nodes[d].sent.values())) for d in drones)
    end = min(min(tracks[d].t[-1], max(nodes[d].sent.values())) for d in drones)
    if end - begin < 2 * WINDOW:
        sys.exit("The logs overlap for less than 10 seconds. Were the nodes running at the same time?")
    for name, key in (("frequency", "frequency_mhz"), ("power", "power_dbm")):
        if getattr(o, name) is None:
            value = nodes[1].about.get(key)
            if value is None:
                sys.exit(f"The logs do not say the {name}. Give it with --{name}.")
            setattr(o, name, value)
    out.mkdir(parents=True, exist_ok=True)
    write_replay(out, nodes, tracks, origin, begin, end, o)
    print(f"\nReplaying {end - begin:.0f} s of flight {o.runs} times at {o.power:g} dBm, preset {o.preset}")
    sim, net = simulate(out, o.runs)

    # Share delivered, in short windows, from each drone to every other node.
    def shares(sent, heard):
        w = defaultdict(lambda: [0, 0])
        for t, ok in ((t, k in heard) for k, t in sent):
            if 0 <= t < end - begin:
                w[int(t // WINDOW)][0] += 1
                w[int(t // WINDOW)][1] += ok
        return {k: v[1] / v[0] for k, v in w.items() if v[0] >= 5}

    windows = []  # distance, measured share, predicted share
    good = {}
    for a in drones:
        for b in nodes:
            if a == b:
                continue
            real = shares([(k, t - begin) for k, t in nodes[a].sent.items()], {k for _, who, k, _ in nodes[b].heard if who == a})
            made = shares(list(enumerate(t for t, _ in sim[a])), {i for i, (_, who) in enumerate(sim[a]) if b in who})
            for k in real.keys() & made.keys():
                mid = begin + (k + 0.5) * WINDOW
                windows.append((math.dist(tracks[a].at(mid)[0], tracks[b].at(mid)[0]), real[k], made[k]))
                good[a, b, k] = real[k]

    # Strength, only where most packets arrive: elsewhere the weak ones are missing from the log.
    checks = []
    for b, n in nodes.items():
        for t, a, dbm in n.signal:
            if a in nodes and a != 0 and good.get((a, b, int((t - begin) // WINDOW)), 0) >= 0.8 and begin <= t < end:
                here, lean = tracks[a].at(t)
                checks.append(rc.Row("test", here, rc.antenna(*lean), tracks[b].at(t)[0], dbm))
    checks = checks[:: max(1, len(checks) // 20000)]
    if not windows or len(checks) < 20:
        sys.exit("Too few packets arrived to compare anything.")
    loss = rc.losses(checks, o.frequency, net["loss_exponent"], net["antenna"] == "dipole", net["ground_reflection"])
    # Fading lowers the average of a signal in dB, even though its average power is unchanged.
    m = net["nakagami_m"] if net["fading"] == "nakagami" else 1e6
    down = -4.3429 * (digamma(m) - math.log(m))
    errs = [o.power - l - down - r.dbm for l, r in zip(loss, checks)]

    print(f"\n  {'Distance':<16}{'strength error':>15}{'measured':>12}{'predicted':>11}{'difference':>12}")
    worst = 0.0
    for lo, hi in zip(EDGES, EDGES[1:]):
        w = [x for x in windows if lo <= x[0] < hi]
        if len(w) < 3:
            continue
        e = [x for x, r in zip(errs, checks) if lo <= r.distance < hi]
        real, made = 100 * st.fmean(x[1] for x in w), 100 * st.fmean(x[2] for x in w)
        worst = max(worst, abs(made - real))
        print(f"  {f'{lo} to {hi} m':<16}{f'{st.fmean(e):+.1f} dB' if len(e) >= 5 else '-':>15}{real:>10.0f} %{made:>9.0f} %{made - real:>+8.0f} points")
    mean = st.fmean(errs)
    ok = abs(mean) <= 3 and worst <= 10
    print(f"\nStrength is {mean:+.1f} dB out on average, spread {st.pstdev(errs):.1f} dB   (aim: within 3)")
    print(f"Delivery is at most {worst:.0f} points out at any distance   (aim: within 10)")
    write_radio_check(out, nodes, tracks, o)
    print(f"\n{'PASS' if ok else 'FAIL'}. The replay is in {out}")
    if not ok:
        print("To fit the radio settings to several flights, see \"When it does not match\" in docs/field-tests.md.")
    return ok, mean, worst


def digamma(x):
    t = 0.0
    while x < 8:
        t, x = t - 1 / x, x + 1
    return t + math.log(x) - 1 / (2 * x) - 1 / (12 * x**2) + 1 / (120 * x**4)


def write_radio_check(out, nodes, tracks, o):
    """The same strengths in the form analysis/radio_check.py reads. Each minute counts as a flight."""
    with open(out / "signal.csv", "w") as f:
        print("flight,lat,lon,height,roll,pitch,yaw,station_lat,station_lon,station_height,rx_dbm", file=f)
        for b, n in nodes.items():
            for t, a, dbm in n.signal:
                if a in nodes and a != 0:
                    spot = lambda p: (p[0] / 111320, p[1] / 111320, p[2])  # near the equator, so it stays in metres
                    here, lean = tracks[a].at(t)
                    print(int(t // 60), *(f"{v:.8f}" for v in spot(here)), *lean, *(f"{v:.8f}" for v in spot(tracks[b].at(t)[0])), dbm, sep=",", file=f)
    names = {k: k for k in ("flight", "lat", "lon", "height", "roll", "pitch", "yaw", "station_lat", "station_lon", "station_height", "rx_dbm")}
    (out / "radio_check.json").write_text(json.dumps({"signal": "signal.csv", "frequency_mhz": o.frequency, "power_dbm": o.power, "columns": {"signal": names}}, indent=2) + "\n")


def make_logs(folder, exponent):
    """Flies one drone out and back in the simulator and writes what the loggers would have."""
    folder.mkdir(parents=True)
    lat0, lon0, h0, start = 51.56, -0.16, 98.0, 1_790_000_000.0
    (folder / "truth.toml").write_text(f"""schema = 1
name = "truth"
seed = 99
duration_s = 240
[ground]
ping_every_s = 0
[[vehicles]]
kind = "path"
formation = {{ type = "line", spacing_m = 3, start = [5, 5] }}
route_from = "site"
route = [[30, 0, 40], [1100, 0, 40]]
speed_ms = 11
[drone_messages]
position_hz = 10
[network]
backend = "ns3"
loss_exponent = {exponent}
""")
    d = folder / "truth"
    subprocess.run([EXE, "run", folder / "truth.toml", "-q", "--out", d], check=True, cwd=ROOT)
    way = [(float(r["time_s"]), float(r["north_m"]), float(r["east_m"]), float(r["height_m"])) for r in rows(d / "trajectory.csv")]
    times, rng = [w[0] for w in way], random.Random(4)
    slow = {0: 7.3, 1: -1200.5}  # how far each node's clock is behind
    make = lambda k: (folder / f"node{k}").mkdir()
    lat = lambda n: lat0 + n / 111320
    lon = lambda e: lon0 + e / (111320 * math.cos(math.radians(lat0)))
    for k in (0, 1):
        make(k)
        about = {"node": k, "rate_hz": 10, "bytes": 40, "frequency_mhz": 2437, "power_dbm": 16}
        (folder / f"node{k}/about.json").write_text(json.dumps(about))
    head = "time_s,lat,lon,height_m,roll_deg,pitch_deg,yaw_deg,clock_behind_s"
    (folder / "node0/position.csv").write_text(f"{head}\n{start - slow[0]},{lat0},{lon0},{h0 + MAST},,,,\n")
    with open(folder / "node1/position.csv", "w") as f:
        print(head, file=f)
        for t, n, e, h in way[::4]:
            wobble = [rng.gauss(0, 0.5) for _ in range(3)]
            print(f"{start + t - slow[1]:.3f},{lat(n + wobble[0]):.8f},{lon(e + wobble[1]):.8f},{h0 + h + wobble[2]:.2f},0,0,0,{slow[1] - rng.uniform(0, 0.1):.3f}", file=f)
    sent = [r for r in rows(d / "packets.csv") if r["result"] == "broadcast"]
    arrived = [(i, float(r["sent_s"])) for i, r in enumerate(sent) if "0" in r["heard_by"].split()]
    with open(folder / "node1/sent.csv", "w") as f:
        print("time_s,number", *(f"{start + float(r['sent_s']) - slow[1]:.4f},{i}" for i, r in enumerate(sent)), sep="\n", file=f)
    (folder / "node0/sent.csv").write_text("time_s,number\n")
    with open(folder / "node0/heard.csv", "w") as f:
        print("time_s,from,number,sent_s", *(f"{start + t + 0.002 - slow[0]:.4f},1,{i},{start + t - slow[1]:.4f}" for i, t in arrived), sep="\n", file=f)
    places = [way[min(bisect.bisect(times, t), len(way) - 1)][1:] for _, t in arrived]
    loss = rc.losses([rc.Row("", p, rc.UP, (0, 0, MAST), 0) for p in places], 2437, exponent)
    with open(folder / "node0/signal.csv", "w") as f:
        print("time_s,from,rx_dbm", file=f)
        for (_, t), l in zip(arrived, loss):
            print(f"{start + t - slow[0]:.3f},1,{16 - l + 10 * math.log10(rng.gammavariate(3, 1 / 3)):.0f}", file=f)


def self_test():
    d = Path(tempfile.mkdtemp(prefix="field-"))
    results = []
    for name, truth in (("the same radio", 2.118), ("a worse radio", 2.8)):
        print(f"\n--- Made-up logs from {name} ---\n")
        logs = d / f"logs-{truth}"
        make_logs(logs, truth)
        o = argparse.Namespace(power=None, frequency=None, preset="open_field", set=[], runs=2)
        results.append(compare(logs, o, d / f"out-{truth}")[0])
    print(f"\nThe same radio should pass and the worse one should fail: {'as expected' if results == [True, False] else 'NOT as expected'}")
    return results == [True, False]


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("logs", nargs="?")
    a.add_argument("--self-test", action="store_true")
    a.add_argument("--power", type=float, help="transmit power in dBm plus antenna gains, if not as logged")
    a.add_argument("--frequency", type=float, help="channel in MHz, if not as logged")
    a.add_argument("--preset", default="open_field")
    a.add_argument("--set", action="append", default=[], help="another [network] setting, such as loss_exponent=2.3")
    a.add_argument("--runs", type=int, default=3, help="simulated repeats to average")
    a.add_argument("--out", help="folder for the replay [default: LOGS/compared]")
    o = a.parse_args()
    if o.self_test:
        sys.exit(not self_test())
    if not o.logs:
        a.print_help()
        return
    sys.exit(not compare(o.logs, o, Path(o.out) if o.out else Path(o.logs) / "compared")[0])


if __name__ == "__main__":
    main()
