#!/usr/bin/env python3
"""Checks DroneMesh's radio model against measured signal strength.

    python3 analysis/radio_check.py --self-test                    made-up flights with a known answer
    python3 analysis/radio_check.py --averages FILE.csv --power 8  averages by distance and height
    python3 analysis/radio_check.py --columns FILE.csv ...         show a file's columns
    python3 analysis/radio_check.py measurements/NAME.json         whole flights; see measurements/README.md

Losses come from the real adapter, not from a copy of its formula. Needs only Python 3 and a
finished setup.
"""
import argparse, bisect, csv, json, math, os, random, statistics as st, subprocess, sys, tempfile
from collections import defaultdict
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ADAPTER = os.environ.get("DRONEMESH_NS3_ADAPTER", str(ROOT / "external/bin/dronemesh-ns3"))
UP = (0.0, 0.0, 1.0)


class Row:
    __slots__ = ("flight", "a", "aim", "b", "dbm", "distance", "height", "tilt")

    def __init__(self, flight, drone, aim, station, dbm):
        self.flight, self.a, self.aim, self.b, self.dbm = flight, drone, aim, station, dbm
        self.distance = max(1.0, math.dist(drone, station))
        self.height = drone[2]
        self.tilt = math.degrees(math.acos(max(-1.0, min(1.0, aim[2]))))


def losses(rows, mhz, exponent=2.0, rods=True, ground=0.0):
    with tempfile.NamedTemporaryFile("w", suffix=".txt", delete=False) as f:
        for r in rows:
            print(*r.a, *r.aim, *r.b, *UP, file=f)
    cmd = [ADAPTER, f"--frequency={mhz}", f"--exponent={exponent}", f"--dipole={int(rods)}", f"--ground={ground}", "--null=12", f"--losses={f.name}"]
    out = subprocess.run(cmd, check=True, capture_output=True, text=True).stdout.split()
    os.unlink(f.name)
    assert len(out) == len(rows), "the adapter did not answer every line"
    return [float(x) for x in out]


def line_fit(x, y):
    """Least squares for y = a + b x."""
    mx, my = st.fmean(x), st.fmean(y)
    sxx = sum((v - mx) ** 2 for v in x)
    b = sum((p - mx) * (q - my) for p, q in zip(x, y)) / sxx if sxx else 0.0
    return my - b * mx, b


def decades(rows):
    return [10 * math.log10(r.distance) for r in rows]


def log_tail(z):
    """Log of the chance that a normal value is above z."""
    return math.log(0.5 * math.erfc(z / math.sqrt(2))) if z < 30 else -z * z / 2 - math.log(z * math.sqrt(math.tau))


def smallest(f, start, steps):
    """Nelder-Mead: the lowest point of f near start."""
    pts = [start] + [[v + (s if i == k else 0) for i, v in enumerate(start)] for k, s in enumerate(steps)]
    pts = sorted((f(p), p) for p in pts)
    for _ in range(400):
        if pts[-1][0] - pts[0][0] < 1e-7:
            break
        mid = [st.fmean(p[i] for _, p in pts[:-1]) for i in range(len(start))]
        go = lambda t: (lambda p: (f(p), p))([m + t * (m - w) for m, w in zip(mid, pts[-1][1])])
        new = go(1)
        if new[0] < pts[0][0]:
            new = min(new, go(2))
        elif new[0] >= pts[-2][0]:
            new = min(new, go(-0.5))
        if new[0] < pts[-1][0]:
            pts[-1] = new
        else:
            pts = [pts[0]] + [(lambda q: (f(q), q))([(a + b) / 2 for a, b in zip(p, pts[0][1])]) for _, p in pts[1:]]
        pts.sort()
    return pts[0]


def fit_one(rows, mhz, rods, ground, weakest, exponent=None):
    """The best offset, spread and (unless given) exponent. With `weakest`, allows for packets that
    were too weak to arrive: each reading is judged against what could have been received."""
    ten = decades(rows)
    y = [r.dbm + l - 2 * d for r, l, d in zip(rows, losses(rows, mhz, 2.0, rods, ground), ten)]  # all but distance and offset
    if exponent is None:
        offset, slope = line_fit(ten, y)
    else:
        slope = -exponent
        offset = st.fmean(v - slope * d for v, d in zip(y, ten))
    spread = st.pstdev(v - offset - slope * d for v, d in zip(y, ten))
    score = math.log(spread)
    if weakest is not None:
        cut = [weakest + v - r.dbm for v, r in zip(y, rows)]

        def f(p):
            at = p[0] - offset_scale * (p[2] if exponent is None else -exponent)
            n = p[2] if exponent is None else -exponent
            size = math.exp(p[1])
            t = 0.0
            for v, d, c in zip(y, ten, cut):
                m = at + n * d
                t += ((v - m) / size) ** 2 / 2 + p[1] + log_tail((c - m) / size)
            return t / len(y)

        offset_scale = st.fmean(ten)  # keeps the offset and exponent independent, which helps the search
        start = [offset + slope * offset_scale, math.log(spread)] + ([slope] if exponent is None else [])
        score, p = smallest(f, start, [-2, 0.2, -0.5][: len(start)])
        slope = p[2] if exponent is None else -exponent
        offset, spread = p[0] - offset_scale * slope, math.exp(p[1])
    return dict(exponent=-slope, offset=offset, rods=rods, ground=ground, spread=spread, score=score, weakest=weakest)


def fit(rows, mhz, weakest=None):
    """The best exponent, fixed offset, antenna choice and ground reflection for these rows."""
    best = None
    for rods in (True, False):
        for ground in (0.0, 0.3, 0.6, 0.9):
            m = fit_one(rows, mhz, rods, ground, weakest)
            if best is None or m["score"] < best["score"] - 0.01:  # prefer the simpler, earlier choice
                best = m
    return best


def errors(rows, mhz, m):
    out = []
    for l, r in zip(losses(rows, mhz, m["exponent"], m["rods"], m["ground"]), rows):
        x = m["offset"] - l
        if m["weakest"] is not None:  # the average of what gets through is above the true average
            z = (m["weakest"] - x) / m["spread"]
            x += m["spread"] * math.exp(-z * z / 2 - math.log(math.sqrt(math.tau)) - log_tail(z))
        out.append(x - r.dbm)
    return out


def fading(spread_db):
    """The Nakagami m whose power, in dB, varies this much."""
    def trigamma(x):
        t = 0.0
        while x < 8:
            t, x = t + 1 / x**2, x + 1
        return t + 1 / x + 1 / (2 * x**2) + 1 / (6 * x**3) - 1 / (30 * x**5)
    lo, hi = 0.5, 100.0
    for _ in range(60):
        mid = math.sqrt(lo * hi)
        lo, hi = (mid, hi) if 4.3429 * math.sqrt(trigamma(mid)) > spread_db else (lo, mid)
    return lo


def table(title, rows, errs, key, edges, unit):
    print(f"\n  {title:<16}{'samples':>9}{'mean error':>12}{'spread':>9}")
    for lo, hi in zip(edges, edges[1:]):
        e = [x for r, x in zip(rows, errs) if lo <= key(r) < hi]
        if len(e) >= 5:
            print(f"  {f'{lo:g} to {hi:g} {unit}':<16}{len(e):>9}{st.fmean(e):>+9.1f} dB{st.pstdev(e):>6.1f} dB")


def check(rows, mhz, power, name, weakest=None):
    flights = sorted({r.flight for r in rows})
    if len(flights) < 2:
        sys.exit("At least two flights are needed: one to fit and one to test.")
    learn_on = set(flights[::2])
    learn = [r for r in rows if r.flight in learn_on]
    unseen = [r for r in rows if r.flight not in learn_on]
    if weakest is not None:
        learn, unseen = ([r for r in v if r.dbm >= weakest] for v in (learn, unseen))
        learn = learn[:: max(1, len(learn) // 4000)]  # enough to fit, and much quicker
    m = fit(learn, mhz, weakest)
    errs = errors(unseen, mhz, m)
    plain = errors(unseen, mhz, fit_one(learn, mhz, False, 0.0, weakest))
    mean, spread, simple = st.fmean(errs), st.pstdev(errs), st.pstdev(plain)
    print(f"Fitted on {len(learn_on)} flights ({len(learn)} samples), tested on {len(flights) - len(learn_on)} others ({len(unseen)} samples)")
    print(f"  Distance exponent      {m['exponent']:.2f}")
    print(f"  Rod antennas           {'help' if m['rods'] else 'do not help'}")
    print(f"  Ground reflection      {m['ground'] or 'does not help'}")
    print(f"  Power plus gains       {m['offset']:.1f} dBm, against {power:g} dBm sent")
    print(f"\nOn the unseen flights\n  Average error          {mean:+.2f} dB   (aim: within 2)")
    print(f"  Spread                 {spread:.2f} dB, against {simple:.2f} dB for distance alone")
    print("\n  The shipped open_field exponent, with only the power fitted")
    for rods in (True, False):
        e = errors(unseen, mhz, fit_one(learn, mhz, rods, 0.0, weakest, 2.118))
        print(f"  {'Rod antennas' if rods else 'Even antennas':<22} average error {st.fmean(e):+.2f} dB, spread {st.pstdev(e):.2f} dB")
    table("Distance", unseen, errs, lambda r: r.distance, [0, 25, 50, 100, 150, 200, 300, 500, 1000, 5000], "m")
    table("Height", unseen, errs, lambda r: r.height, [0, 10, 20, 30, 50, 75, 100, 150, 500], "m")
    table("Tilt", unseen, errs, lambda r: r.tilt, [0, 2, 5, 10, 20, 90], "deg")
    ok = abs(mean) <= 2 and spread <= simple + 0.05
    if not m["rods"] and not m["ground"]:
        print("\nThe best fit uses distance alone, so its spread cannot differ from the comparison's.")
    print(f"\n{'PASS' if ok else 'FAIL'}. Settings to paste under [network]:")
    print(f"# From {name}, {len(learn_on)} flights\nloss_exponent = {m['exponent']:.3f}\nantenna = \"{'dipole' if m['rods'] else 'isotropic'}\"\nground_reflection = {m['ground']}")
    print(f"fading = \"nakagami\"\nnakagami_m = {fading(m['spread']):.1f}  # assumes all remaining spread is fading")
    return ok, m


def self_test():
    """Invented flights, exponent 2.4, 5 dBm in all, fading m = 3."""
    rng, rows = random.Random(1), []
    for flight in range(6):
        for _ in range(1500):
            tilt, turn = math.radians(rng.uniform(0, 20)), rng.uniform(0, math.tau)
            aim = (math.sin(tilt) * math.cos(turn), math.sin(tilt) * math.sin(turn), math.cos(tilt))
            r, way = rng.uniform(20, 400), rng.uniform(0, math.tau)
            rows.append(Row(flight, (r * math.cos(way), r * math.sin(way), rng.uniform(5, 100)), aim, (0, 0, 1.5), 0))
    for r, l in zip(rows, losses(rows, 2450, 2.4)):
        r.dbm = 5 - l + 10 * math.log10(rng.gammavariate(3, 1 / 3))
    ok, m = check(rows, 2450, 5, "made-up flights")
    return ok and abs(m["exponent"] - 2.4) < 0.1 and m["rods"] and m["ground"] == 0


def averages(path, mhz, power):
    rows = []
    for r in csv.DictReader(open(path)):
        rows.append(Row("all", (float(r["displacement_m"]), 0.0, float(r["height_m"])), UP, (0.0, 0.0, 0.5), float(r["rx_dbm"])))
    print("Published averages. The antennas' gain is unknown, so only the shape is tested.\n")
    print(f"  {'across':>7}{'up':>6}{'measured':>10}{'rods':>8}{'no rods':>9}")
    out, off = {}, {}
    for rods in (True, False):
        p = [power - l for l in losses(rows, mhz, 2.118, rods)]
        off[rods] = st.fmean(r.dbm - x for r, x in zip(rows, p))
        out[rods] = [x + off[rods] for x in p]
    for i, r in enumerate(rows):
        print(f"  {r.a[0]:>5.0f} m{r.height:>4.0f} m{r.dbm:>10.1f}{out[True][i]:>8.1f}{out[False][i]:>9.1f}")
    for rods in (True, False):
        e = [x - r.dbm for x, r in zip(out[rods], rows)]
        print(f"\n{'With rod antennas' if rods else 'Without'}: typical error {math.sqrt(st.fmean(x * x for x in e)):.1f} dB, worst {max(map(abs, e)):.1f} dB, after a {off[rods]:+.1f} dB shift")


# --- reading whole flights ---


def seconds(text):
    try:
        return float(text)
    except ValueError:
        return datetime.fromisoformat(text.strip().replace("Z", "+00:00")).timestamp()


def antenna(roll, pitch, yaw):
    """Which way a rod fixed upright on the drone points, as north, east, up."""
    r, p, y = (math.radians(v) for v in (roll, pitch, yaw))
    return (-(math.cos(r) * math.sin(p) * math.cos(y) + math.sin(r) * math.sin(y)),
            -(math.cos(r) * math.sin(p) * math.sin(y) - math.sin(r) * math.cos(y)), math.cos(r) * math.cos(p))


def read(path, names):
    with open(path, newline="") as f:
        table = csv.DictReader(f)
        missing = [c for c in names.values() if c not in (table.fieldnames or [])]
        if missing:
            sys.exit(f"{path} has no column {missing}. It has: {', '.join(table.fieldnames or [])}")
        for r in table:
            yield {k: r[c] for k, c in names.items()}


def flights(path):
    spec = json.loads(Path(path).read_text())
    here, cols = Path(path).parent, spec["columns"]
    origin = []

    def place(lat, lon, up):
        lat, lon = float(lat), float(lon)
        if not origin:
            origin.extend((lat, lon))
        return ((lat - origin[0]) * 111320, (lon - origin[1]) * 111320 * math.cos(math.radians(origin[0])), float(up))

    track, stations = defaultdict(list), {}
    if "track" in spec:
        for r in read(here / spec["track"], cols["track"]):
            try:
                track[r.get("flight", "")].append((seconds(r["time"]), place(r["lat"], r["lon"], r["height"]), antenna(*(float(r.get(k) or 0) for k in ("roll", "pitch", "yaw")))))
            except ValueError:
                pass  # blank or damaged line
        for t in track.values():
            t.sort(key=lambda x: x[0])
        times = {k: [x[0] for x in v] for k, v in track.items()}
    if "stations" in spec:
        for r in read(here / spec["stations"], cols["stations"]):
            stations[r.get("flight", ""), r["station"]] = place(r["lat"], r["lon"], r["height"])
    keep, drop = spec.get("only", {}), spec.get("leave_out", {})
    extra = {f"_{c}": c for c in (*keep, *drop)}
    signal = [r for r in read(here / spec["signal"], {**cols["signal"], **extra})
              if all(r[f"_{c}"] in v for c, v in keep.items()) and not any(r[f"_{c}"] in v for c, v in drop.items())]
    every = max(1, len(signal) // spec.get("samples", 100000))
    rows, skipped = [], 0
    for r in signal[::every]:
        try:
            flight = r["flight"]
            if track:
                key = flight if flight in track else ""
                t, when = times[key], seconds(r["time"])
                i = bisect.bisect(t, when)
                i = min((j for j in (i - 1, i) if 0 <= j < len(t)), key=lambda j: abs(t[j] - when))
                if abs(t[i] - when) > 1:
                    raise KeyError
                _, at, aim = track[key][i]
            else:
                at, aim = place(r["lat"], r["lon"], r["height"]), antenna(*(float(r.get(k) or 0) for k in ("roll", "pitch", "yaw")))
            if stations:
                to = stations.get((flight, r["station"])) or stations["", r["station"]]
            else:
                to = place(r["station_lat"], r["station_lon"], r["station_height"])
            rows.append(Row(flight, at, aim, to, spec.get("rx_scale", 1) * float(r["rx_dbm"])))
        except (KeyError, ValueError):
            skipped += 1
    print(f"Read {len(rows)} samples; {skipped} had no matching position or were damaged.")
    if not rows:
        sys.exit("Nothing to check. Look at the times, flight names and station names.")
    return check(rows, spec.get("frequency_mhz", 2450), spec.get("power_dbm", 0), Path(path).stem, spec.get("weakest_dbm"))[0]


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("settings", nargs="?")
    a.add_argument("--self-test", action="store_true")
    a.add_argument("--averages")
    a.add_argument("--columns", nargs="+")
    a.add_argument("--power", type=float, default=0)
    a.add_argument("--frequency", type=float, default=2450)
    o = a.parse_args()
    if o.columns:
        for p in o.columns:
            with open(p, newline="") as f:
                table_ = csv.reader(f)
                head, first = next(table_), next(table_, [])
            print(f"\n{p}")
            for name, value in zip(head, first):
                print(f"  {name:<30} for example {value}")
    elif o.self_test:
        sys.exit(not self_test())
    elif o.averages:
        averages(o.averages, o.frequency, o.power)
    elif o.settings:
        sys.exit(not flights(o.settings))
    else:
        a.print_help()


if __name__ == "__main__":
    main()
