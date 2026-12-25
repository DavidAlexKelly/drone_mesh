#!/usr/bin/env python3
"""Runs the plan's pass tests on this computer. Needs only Python 3 and a finished setup.

    python3 scripts/acceptance.py            all tests
    python3 scripts/acceptance.py delay mesh only tests whose names contain these words
"""
import csv, json, math, os, signal, subprocess, sys, tempfile, time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
EXE = ROOT / "target/release/dronemesh"
TMP = Path(tempfile.mkdtemp(prefix="dronemesh-"))
TESTS = []


def test(f):
    TESTS.append(f)
    return f


def run(scenario, name, *sets, seed=None):
    out = TMP / name
    cmd = [EXE, "run", ROOT / "scenarios" / scenario, "-q", "--out", out]
    for s in sets:
        cmd += ["--set", s]
    if seed is not None:
        cmd += ["--seed", str(seed)]
    subprocess.run(cmd, check=True, cwd=ROOT)
    return Run(out)


class Run:
    def __init__(self, d):
        self.dir = d
        self.summary = json.loads((d / "summary.json").read_text())

    def rows(self, name):
        with open(self.dir / f"{name}.csv") as f:
            return list(csv.DictReader(f))

    def path(self):
        return {(r["time_s"], r["drone"]): tuple(float(r[k]) for k in ("north_m", "east_m", "height_m")) for r in self.rows("trajectory")}


def furthest_apart(a, b):
    a, b = a.path(), b.path()
    assert abs(len(a) - len(b)) <= 20, f"flights lasted different times: {len(a)} and {len(b)} samples"
    return max(math.dist(a[k], b[k]) for k in a.keys() & b.keys())


WIND = ["wind.speed_ms=4", "wind.gust_ms=1", "network.simple.delay_ms=20", "network.simple.loss=0.05"]


@test
def delay_adds_up():
    """200 ms each way gives a round trip of about 400 ms"""
    r = run("02-single-link.toml", "delay")
    ms = r.summary["round_trips"]["mean_ms"]
    assert 398 < ms < 412, f"round trip {ms} ms"
    assert r.summary["drones_completed"] == 1, "route not finished"
    return f"{ms:.0f} ms"


@test
def failsafe_on_lost_link():
    """Cutting the link triggers ArduPilot's own failsafe"""
    r = run("02-single-link.toml", "failsafe", 'events=[{at_s=30,action="radio_off",node=1}]')
    t = [float(e["time_s"]) for e in r.rows("events") if "GCS Failsafe" in e["detail"]]
    assert t and 33 < t[0] < 38, f"failsafe times {t}"
    return f"{t[0] - 30:.1f} s after the cut"


@test
def same_seed_same_flight():
    """Repeat flights in gusty wind stay within 0.5 m"""
    runs = [run("02-single-link.toml", f"same{i}", *WIND) for i in range(4)]
    worst = max(furthest_apart(runs[0], r) for r in runs[1:])
    assert worst < 0.5, f"paths differ by {worst:.2f} m"
    return f"largest difference {worst:.3f} m"


@test
def pausing_changes_nothing():
    """Freezing the coordinator for 3 s does not change the flight"""
    a = run("02-single-link.toml", "nopause", *WIND)
    out = TMP / "pause"
    cmd = [EXE, "run", ROOT / "scenarios/02-single-link.toml", "-q", "--out", out]
    for s in WIND:
        cmd += ["--set", s]
    p = subprocess.Popen(cmd, cwd=ROOT)
    # Wait until the flight has been going for a little while.
    f = out / "events.csv"
    while p.poll() is None and not (f.exists() and ",armed," in f.read_text()):
        time.sleep(0.01)
    assert p.poll() is None, "the run finished before it could be paused"
    os.kill(p.pid, signal.SIGSTOP)
    time.sleep(3)
    os.kill(p.pid, signal.SIGCONT)
    assert p.wait() == 0
    worst = furthest_apart(a, Run(out))
    assert worst < 0.5, f"paths differ by {worst:.2f} m"
    return f"largest difference {worst:.3f} m"


@test
def mesh_free_space_loss():
    """ns-3 gives about 80 dB of loss at 100 m and 2.4 GHz"""
    out = subprocess.run(
        [ROOT / "external/bin/dronemesh-ns3", "--exponent=2", "--dipole=0", "--lossAt=100"], check=True, capture_output=True, text=True
    ).stdout
    db = float(out)
    assert abs(db - 80.2) < 0.3, f"{db} dB"
    return f"{db:.1f} dB"


@test
def mesh_finds_another_way():
    """When a relay's radio fails, traffic takes a different route"""
    r = run("03-mesh-relay.toml", "mesh")
    p = [x for x in r.rows("packets") if x["from"] == "5" and x["kind"] == "mavlink"]
    during = lambda a, b: [x for x in p if a <= float(x["sent_s"]) < b]
    before, after = during(90, 130), during(150, 200)
    ok = lambda v: [x for x in v if x["result"] == "delivered"]
    share = lambda v: len(ok(v)) / len(v)
    assert all("3" not in x["relays"].split(">") for x in ok(after)), "still using the failed drone"
    relayed = sum(bool(x["relays"]) for x in ok(before)) / max(1, len(ok(before)))
    via3 = sum("3" in x["relays"].split(">") for x in ok(before))
    assert relayed > 0.9, f"only {relayed:.0%} relayed before the failure"
    assert via3 > 0, "drone 3 was never used before the failure"
    assert share(after) > 0.8, f"only {share(after):.0%} delivered after the failure"
    return f"{share(before):.0%} delivered before, {share(after):.0%} after"


@test
def satellite_saves_the_mission():
    """The drone switches to satellite, finishes its route and returns to the mesh"""
    r = run("04-satellite-backup.toml", "sat")
    s = r.summary
    assert s["drones_completed"] == 1 and s["drones"][0]["landed"], "route not finished"
    assert s["switches_to_satellite"] >= 2 and s["switches_to_mesh"] >= 2, "did not switch there and back"
    assert not any("Failsafe" in e["detail"] for e in r.rows("events")), "the failsafe fired"
    without = run("04-satellite-backup.toml", "nosat", "satellite.enabled=false")
    assert without.summary["drones_completed"] == 0, "finished without the satellite, so it proves nothing"
    return f"went {s['drones'][0]['farthest_m']:.0f} m out; without satellite it turned back at {without.summary['drones'][0]['farthest_m']:.0f} m"


@test
def mesh_repeats():
    """Two ns-3 runs with one seed deliver the same packets"""
    a, b = (run("06-large-swarm.toml", f"swarm{i}") for i in range(2))
    same = (a.dir / "packets.csv").read_text() == (b.dir / "packets.csv").read_text()
    assert same, "packet logs differ"
    return "identical packet logs"


def main():
    words = sys.argv[1:]
    failed = 0
    for t in TESTS:
        if words and not any(w in t.__name__ for w in words):
            continue
        begun = time.time()
        try:
            note, state = t(), "PASS"
        except (AssertionError, subprocess.CalledProcessError, FileNotFoundError) as e:
            note, state, failed = str(e), "FAIL", failed + 1
        print(f"{state}  {t.__doc__}\n      {note} ({time.time() - begun:.0f} s)", flush=True)
    print(f"\nResults kept in {TMP}")
    sys.exit(bool(failed))


if __name__ == "__main__":
    main()
