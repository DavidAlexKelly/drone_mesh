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


def mean_error(r):
    return r.summary["following"][0]["error_m_mean"]


@test
def losses_are_explained():
    """At least 95% of lost packets have a known cause"""
    why = run("06-large-swarm.toml", "why", 'network.routing="olsr"').summary["links"]["mesh"]["lost_because"]
    known = 1 - why.get("unknown", 0) / sum(why.values())
    assert known >= 0.95, f"only {known:.1%} known"
    return f"{known:.1%} known: " + ", ".join(f"{n} {k.replace('_', ' ')}" for k, n in sorted(why.items(), key=lambda x: -x[1]))


@test
def following_over_the_mesh():
    """Drone 2 follows drone 1 using mesh messages alone"""
    r = run("07-follow-the-leader.toml", "follow")
    f = r.summary["following"][0]
    assert r.summary["drones_completed"] == 2 and all(d["landed"] for d in r.summary["drones"]), "not all landed"
    assert f["error_m_mean"] < 2, f"{f['error_m_mean']} m from its place on average"
    return f"{f['error_m_mean']:.1f} m from its place on average, {f['error_m_max']:.1f} m at worst"


@test
def following_gets_worse_with_loss():
    """Losing more messages makes the follower less accurate"""
    simple = ["network.backend=simple", "network.routing=direct"]
    e = [mean_error(run("07-follow-the-leader.toml", f"loss{l}", *simple, f"network.simple.loss={l}")) for l in (0, 0.3, 0.5)]
    assert e[0] < e[1] < e[2], f"errors {e}"
    return "0%, 30% and 50% lost: " + ", ".join(f"{x:.2f} m" for x in e)


@test
def losing_the_leader_is_safe():
    """If the leader's radio dies, the follower goes home and lands"""
    r = run("07-follow-the-leader.toml", "leader", 'events=[{at_s=50,action="radio_off",node=1}]')
    t = [float(e["time_s"]) for e in r.rows("events") if e["node"] == "2" and "Recall" in e["detail"]]
    assert t and t[0] < 65, "the follower was not called home"
    assert all(d["landed"] for d in r.summary["drones"]), "not all landed"
    return f"called home {t[0] - 50:.0f} s after the cut, both landed"


@test
def formation_of_five():
    """Four drones hold their places round a leader"""
    r = run("08-formation.toml", "formation")
    worst = max(f["error_m_mean"] for f in r.summary["following"])
    assert len(r.summary["following"]) == 4 and all(d["landed"] for d in r.summary["drones"]), "not all followed and landed"
    assert worst < 3, f"{worst} m"
    return f"largest average error {worst:.1f} m"


@test
def drones_talk_by_satellite():
    """Drones without a radio path message each other by satellite"""
    p = [x for x in run("13-talk-by-satellite.toml", "talk").rows("packets") if x["kind"] == "direct" and float(x["sent_s"]) > 6 and x["result"] != "unfinished"]
    for to, link in (("2", "mesh"), ("3", "satellite")):
        mine = [x for x in p if x["to"] == to]
        good = [x for x in mine if x["result"] == "delivered" and x["link"] == link]
        assert len(good) > 0.95 * len(mine) > 0, f"{len(good)} of {len(mine)} to drone {to} by {link}"
    return "near drone by mesh, far drone by satellite"


@test
def radio_check_works():
    """The radio check recovers a known answer from made-up flights"""
    r = subprocess.run([sys.executable, ROOT / "analysis/radio_check.py", "--self-test"], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout[-300:] + r.stderr[-300:]
    return "found the exponent, antenna and offset (this does not use real flights)"


@test
def hop_count_matches_ns3():
    """Our routing copy, counting hops, behaves the same as ns-3's own"""
    a, b = (sorted(run("06-large-swarm.toml", x, f"network.routing={x}").rows("packets"), key=lambda p: int(p["id"])) for x in ("olsr", "hops"))
    for x in a + b:  # ours can also say why a packet was lost when it came back to its sender
        x.pop("reason"), x.pop("lost_at")
    assert a == b, "packet logs differ"
    return "same result and latency for every packet"


@test
def better_routes():
    """Link-quality routing delivers at least 95% with 25 drones, without lasting loops"""
    rs = [run("06-large-swarm.toml", f"etx{s}", seed=s) for s in range(1, 6)]
    share = sum(r.summary["links"]["mesh"]["delivered_share_settled"] for r in rs) / 5
    loop = max(r.summary["loops"]["longest_s"] for r in rs)
    assert share >= 0.95, f"{share:.1%}"
    assert loop <= 1, f"a loop lasted {loop} s"
    return f"{share:.1%} over 5 seeds, longest loop {loop:.2f} s"


@test
def empty_map_changes_nothing():
    """A map with nothing in the way gives exactly the same results"""
    far = "world.boxes=[{centre=[9000,9000],size=[5,5],height_m=5}]"
    a, b = (run("06-large-swarm.toml", f"map{i}", *x) for i, x in enumerate(([], [far])))
    for f in ("packets.csv", "trajectory.csv"):
        assert (a.dir / f).read_text() == (b.dir / f).read_text(), f"{f} differs"
    return "identical packets and paths"


@test
def building_blocks_and_relay_restores():
    """A building breaks the link and a relay above the roof restores it"""
    def share(r):
        p = [x for x in r.rows("packets") if x["from"] == "1" and x["kind"] == "mavlink" and 60 <= float(x["sent_s"]) < 140 and x["result"] != "unfinished"]
        return sum(x["result"] == "delivered" for x in p) / len(p)
    alone = share(run("09-behind-a-building.toml", "alone", "vehicles.1.count=0"))
    helped = share(run("09-behind-a-building.toml", "relay"))
    assert alone < 0.05 and helped > 0.95, f"{alone:.0%} alone, {helped:.0%} with the relay"
    return f"{alone:.0%} delivered alone, {helped:.0%} with the relay"


@test
def hitting_a_building():
    """Flying into a building is recorded as a crash"""
    r = run("02-single-link.toml", "crash", "world.boxes=[{centre=[40,0],size=[20,400],height_m=100}]")
    assert r.summary["drones"][0]["crashed"], "no crash recorded"
    return f"crashed at {r.summary['drones'][0]['finished_at_s']:.0f} s"


@test
def ridge_blocks_the_mesh():
    """Behind a ridge the drone carries on by satellite"""
    r = run("10-over-the-ridge.toml", "ridge")
    assert r.summary["drones_completed"] == 1 and r.summary["switches_to_satellite"] >= 2, "route not finished by satellite"
    without = run("10-over-the-ridge.toml", "ridge-flat", "satellite.enabled=false")
    assert without.summary["drones_completed"] == 0, "finished without the satellite, so it proves nothing"
    return "finished its route; without the satellite it turned back"


def satellite_delays(r):
    return [(float(p["sent_s"]), float(p["latency_ms"])) for p in r.rows("packets") if p["link"] == "satellite" and p["result"] == "delivered"]


@test
def starlink_delay():
    """Starlink's round trip is mostly 35 to 50 ms, with spikes every 15 s"""
    r = run("11-starlink-congestion.toml", "starlink", "satellite.congestion.background_load=0")
    d = satellite_delays(r)
    trip = [2 * ms for _, ms in d]
    inside = sum(35 <= t <= 50 for t in trip) / len(trip)
    near = [ms for t, ms in d if (t - 12) % 15 < 0.4]
    middle = sorted(ms for t, ms in d if 4 < (t - 12) % 15 < 11)
    typical = middle[len(middle) // 2]
    assert inside > 0.6, f"only {inside:.0%} inside"
    assert max(near) > 2 * typical, f"no spike: {max(near):.0f} ms against {typical:.0f} ms"
    return f"{inside:.0%} inside, spikes up to {2 * max(near):.0f} ms"


@test
def busy_satellite():
    """As demand passes capacity, delay rises first and then packets drop"""
    out = []
    for kbps in (20000, 100, 40):  # half of it used by others; the drone needs about 25
        r = run("11-starlink-congestion.toml", f"busy{kbps}", f"satellite.congestion.capacity_kbps={kbps}", "satellite.congestion.background_load=0.5")
        d = sorted(ms for _, ms in satellite_delays(r))
        out.append((d[len(d) // 2], 1 - r.summary["links"]["satellite"]["delivered_share"]))
    (d1, l1), (d2, l2), (d3, l3) = out
    assert d2 > 2 * d1 and l2 < 0.03, f"{out}"
    assert d3 > d2 and l3 > 0.05, f"{out}"
    return "; ".join(f"{d:.0f} ms and {l:.0%} lost" for d, l in out)


@test
def iridium_across_the_world():
    """Iridium links a drone in Australia to a gateway in Arizona"""
    r = run("12-iridium.toml", "iridium")
    assert r.summary["drones_completed"] == 1 and r.summary["drones"][0]["landed"], "route not finished"
    d = sorted(ms for _, ms in satellite_delays(r))
    return f"route finished with {d[len(d) // 2]:.0f} ms each way"


@test
def orbit_download():
    """Orbit files download politely: cached for 2 hours, and no retry after an error"""
    import http.server, threading
    asked = []

    class Fake(http.server.BaseHTTPRequestHandler):
        def do_GET(self):
            asked.append(self.path)
            good = len(asked) > 1
            self.send_response(200 if good else 403)
            self.end_headers()
            self.wfile.write((ROOT / "crates/satellite/testdata/check.csv").read_bytes() if good else b"Forbidden")

        def log_message(self, *_):
            pass

    server = http.server.HTTPServer(("127.0.0.1", 0), Fake)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    env = {**os.environ, "DRONEMESH_CELESTRAK": f"http://127.0.0.1:{server.server_port}", "DRONEMESH_ORBITS": str(TMP / "orbits"), "NO_PROXY": "127.0.0.1", "no_proxy": "127.0.0.1"}
    codes = [subprocess.run([EXE, "orbits", "fetch", "iridium"], env=env, cwd=ROOT, capture_output=True).returncode for _ in range(3)]
    server.shutdown()
    assert codes[0] != 0 and codes[1:] == [0, 0], f"exit codes {codes}"
    assert len(asked) == 2 and "GROUP=iridium-NEXT" in asked[0], f"requests {asked}"
    return "tested against a stand-in server, not CelesTrak itself"


TOWN = {"terrain": "terrain.asc", "buildings": "buildings.geojson", "trees": "trees.asc"}


def on_town_map():
    return [f'world.{k}="{ROOT}/maps/stand-in-town/{f}"' for k, f in TOWN.items()] + ["site.latitude=51.50496", "site.longitude=-0.01955"]


@test
def map_from_survey_data():
    """Survey downloads become a map with towers, trees and ground, and drones fly on it"""
    import http.server, io, shutil, threading, zipfile
    from urllib.parse import unquote

    data = ROOT / "crates/world/testdata/town"
    asked = []
    z = io.BytesIO()
    with zipfile.ZipFile(z, "w") as f:
        f.write(next(data.glob("*.shp")), "OSOpenMapLocal/data/TQ_Building.shp")
        f.writestr("OSOpenMapLocal/data/TQ_ImportantBuilding.shp", "not this one")

    class Fake(http.server.BaseHTTPRequestHandler):
        def do_GET(self):
            asked.append(unquote(self.path))
            body = (data / "ground.tif").read_bytes() if "terrain" in self.path else (data / "surface.tif").read_bytes() if "surface" in self.path else z.getvalue()
            self.send_response(200)
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *_):
            pass

    for old in ("maps/downloads/stand-in", "maps/stand-in-town"):
        shutil.rmtree(ROOT / old, ignore_errors=True)
    server = http.server.HTTPServer(("127.0.0.1", 0), Fake)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    env = {**os.environ, "DRONEMESH_MAPS": f"http://127.0.0.1:{server.server_port}", "NO_PROXY": "127.0.0.1", "no_proxy": "127.0.0.1"}
    fetch = [EXE, "map", "fetch", "stand-in-town", "--at", "51.50496,-0.01955", "--size", "300"]
    for _ in range(2):
        subprocess.run(fetch, env=env, cwd=ROOT, check=True, capture_output=True)
    server.shutdown()
    assert len(asked) == 3, f"asked for {asked}"
    assert "subset=E(5373" in asked[0] and "area=TQ" in asked[2], f"asked for {asked}"
    drawn = json.loads((ROOT / "maps/stand-in-town/buildings.geojson").read_text())["features"]
    r = run("04-satellite-backup.toml", "town", *on_town_map(), "world.keep_clear_m=10")
    crashed = [e for e in r.rows("events") if e["event"] == "crashed"]
    assert not crashed, f"{crashed}"
    shown = json.loads((r.dir / "map.json").read_text())
    assert len(shown["buildings"]) == len(drawn) and shown["trees"], "the run did not use the map"
    return f"{len(drawn)} roofs; invented data from a stand-in server, not the real services"


CITY = """schema = 1
name = "watched"
seed = 5
duration_s = 40
[ground]
position = [-60, -60]
[[vehicles]]
kind = "path"
count = 25
formation = { type = "grid", spacing_m = 20, columns = 5, start = [-60, -60] }
route = [[40, 30, 25], [0, 0, 30]]
[world]
keep_clear_m = 8
[drone_messages]
position_hz = 2
[network]
backend = "ns3"
routing = "etx"
[satellite]
enabled = true
system = "starlink"
gateway = [51.0, -2.0]
"""


@test
def watching_changes_nothing():
    """A run watched in the browser gives exactly the same results as one that is not"""
    import urllib.error, urllib.request

    if not (ROOT / "maps/stand-in-town").is_dir():
        map_from_survey_data()
    scene = TMP / "watched.toml"
    scene.write_text(CITY)
    sets = [x for s in on_town_map() for x in ("--set", s)]
    subprocess.run([EXE, "run", scene, "-q", "--out", TMP / "unwatched", *sets], check=True, cwd=ROOT)
    env = {**os.environ, "DRONEMESH_NO_BROWSER": "1"}
    web = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def watch(cmd):
        """Reads pictures like the page does, then closes the viewer."""
        p = subprocess.Popen(cmd, env=env, stderr=subprocess.PIPE, text=True, cwd=ROOT)
        try:
            address = next(l for l in p.stderr if l.startswith("Viewer:")).split()[1]
            frames, end = [], time.time() + 120
            while time.time() < end:
                r = json.load(web.open(f"{address}/frames?from={len(frames)}"))
                frames += r["frames"]
                if r["over"] and len(frames) == r["total"]:
                    break
                time.sleep(0.05)
            assert "<title>" in web.open(address).read().decode() and web.open(f"{address}/three.js").status == 200
            assert json.load(web.open(f"{address}/map"))["buildings"], "no map"
            try:
                web.open(urllib.request.Request(f"{address}/about", headers={"Host": "elsewhere.example"}))
                raise AssertionError("another website could read the run")
            except urllib.error.HTTPError as e:
                assert e.code == 403
            return frames
        finally:
            p.terminate()
            p.wait()

    live = watch([EXE, "run", scene, "-q", "--view", "--out", TMP / "watched", *sets])
    for f in ("trajectory.csv", "packets.csv", "events.csv", "round_trips.csv", "encounters.csv"):
        assert (TMP / "unwatched" / f).read_bytes() == (TMP / "watched" / f).read_bytes(), f"{f} differs"
    assert len(live) >= 390 and any(f["l"] for f in live) and any(f.get("s") for f in live), f"{len(live)} pictures"
    again = watch([EXE, "view", TMP / "watched"])
    rebuilt = watch([EXE, "view", TMP / "unwatched"])
    assert again == live, "the saved pictures differ"
    assert abs(len(rebuilt) - len(live)) < 5 and any(f["l"] for f in rebuilt), f"{len(rebuilt)} rebuilt pictures"
    return f"{len(live)} pictures of 25 drones"


def meeting(file, name, method, *sets):
    return run(file, name, f'avoidance.method="{method}"', *sets).summary


@test
def head_on_without_avoidance():
    """Two drones that fly straight at each other collide when nothing prevents it"""
    s = meeting("16-head-on.toml", "head-off", "off")["separation"]
    assert s["collisions"] == 1, f"{s}"
    return f"closest {s['closest_m']:.1f} m"


@test
def drones_give_way():
    """Neither way of keeping apart lets the pair collide"""
    out = []
    for file in ("16-head-on.toml", "17-crossing.toml"):
        for method in ("ardupilot", "agree"):
            s = meeting(file, f"{file[:2]}-{method}", method)["separation"]
            assert s["collisions"] == 0 and s["avoided"] > 0, f"{file} {method}: {s}"
            out.append(f"{s['closest_m']:.1f}")
    return f"closest {', '.join(out)} m"


@test
def ten_drones_swap_places():
    """Ten drones cross in one place with the agreed rule, and all finish"""
    s = meeting("18-swap-places.toml", "swap", "agree")
    assert s["separation"]["collisions"] == 0 and s["drones_completed"] == 10, f"{s['separation']}, {s['drones_completed']} finished"
    return f"closest {s['separation']['closest_m']:.1f} m, {s['separation']['avoided']} times gave way"


JAMMED = """schema = 1
name = "jammed"
seed = 1
duration_s = 60
[ground]
ping_every_s = 0
[[vehicles]]
kind = "path"
route = [[200, 0, 30, 100]]
speed_ms = 20
[[jammers]]
position = [150, 80]
power_dbm = POWER
from_s = 30
to_s = 45
shadowing_db = 0
[link_policy]
kind = "mesh_only"
[network]
backend = "ns3"
routing = "etx"
"""


@test
def jamming_breaks_the_mesh():
    """A jammer cuts a 200 m link only while it is on, and only if it is strong enough"""
    said = []
    for power in (20, -20):
        scene = TMP / f"jammed{power}.toml"
        scene.write_text(JAMMED.replace("POWER", str(power)))
        subprocess.run([EXE, "run", scene, "-q", "--out", TMP / f"jammed{power}"], check=True, cwd=ROOT)
        rows = [r for r in Run(TMP / f"jammed{power}").rows("packets") if r["kind"] == "mavlink" and r["from"] == "1"]
        share = lambda a, b: sum(r["result"] == "delivered" for r in rows if a <= float(r["sent_s"]) < b) / sum(a <= float(r["sent_s"]) < b for r in rows)
        got = [share(20, 29), share(31, 44), share(52, 58)]
        want = [True, power < 0, True]
        assert all((g > 0.95) == w for g, w in zip(got, want)) and (power < 0 or got[1] < 0.05), f"at {power} dBm: {got}"
        said.append(f"{power} dBm: {got[1]:.0%}")
    return f"delivered while on, {', '.join(said)}"


@test
def a_team_finds_a_jammer():
    """Ten drones find most hidden jammers from shared noise readings, and nobody is lost"""
    errors = []
    for seed in (101, 102, 103):
        r = run("19-find-a-jammer.toml", f"hunt{seed}", 'search.method="bold"', seed=seed)
        q = r.summary["search"]
        assert q["drones_lost"] == 0 and q["reports_at_ground"] > 200 and len(r.rows("jamming_map")) == 32 * 32, f"{q}"
        errors.append(q["error_m"])
    assert sorted(errors)[1] < 75, f"{errors} m from the truth"
    again = run("19-find-a-jammer.toml", "hunt-again", 'search.method="bold"', seed=103)
    assert again.summary["search"] == q, "the same seed gave another result"
    return f"{', '.join(f'{e:.0f}' for e in errors)} m from the truth"


@test
def real_autopilots_search():
    """Four ArduPilots take part in a search, come home and land"""
    r = run("19-find-a-jammer.toml", "hunters", 'vehicles.0.kind="arducopter"', "vehicles.0.count=4", 'search.method="bold"', "search.size_m=500", "search.time_s=150",
            "ground.position=[-280,0]", 'vehicles.0.formation={type="line",spacing_m=12,direction_deg=90,start=[-270,-18]}', "jammers=[{position=[60,40],power_dbm=10}]")
    q = r.summary["search"]
    assert q["drones_lost"] == 0 and q["reports_made"] > 100 and not r.summary["separation"]["collisions"], f"{q}"
    return f"{q['reports_made']} readings, {q['error_m']:.0f} m from the truth"


NO_GPS = ['vehicles.0.kind="arducopter"', "vehicles.0.count=4", "search.size_m=500", "search.time_s=150", "ground.position=[-280,0]",
          'vehicles.0.formation={type="line",spacing_m=12,direction_deg=90,start=[-270,-18]}', "jammers=[{position=[60,40],power_dbm=10,gps_power_dbm=2}]"]


@test
def gps_jamming_brings_drones_down():
    """ArduPilots that ignore GPS jamming fly into it and land; ones that watch for it get home"""
    out = []
    for heed in ("false", "true"):
        q = run("21-jammer-and-gps.toml", f"gps-{heed}", *NO_GPS, f"search.heed_gps={heed}").summary["search"]
        out.append(q)
    blind, aware = out
    assert blind["gps_failures"] >= 2 and blind["drones_lost"] >= 2, f"ignoring it: {blind}"
    assert aware["drones_lost"] <= 1 and aware["gps_turned_back"] > 0, f"watching for it: {aware}"
    return f"lost {blind['drones_lost']} of 4 ignoring it, {aware['drones_lost']} of 4 watching for it"


@test
def simple_drones_lose_gps_like_ardupilot():
    """Simple drones and ArduPilot react alike: some seconds of flying on, then landing"""
    scene = TMP / "gps.toml"
    said = []
    for kind in ("path", "arducopter"):
        scene.write_text(f"""schema = 1
name = "gps"
seed = 1
duration_s = 150
[ground]
ping_every_s = 0
[[vehicles]]
kind = "{kind}"
formation = {{ type = "line", spacing_m = 12, start = [-250, 0] }}
speed_ms = 8
[[jammers]]
position = [0, 300]
power_dbm = -50
gps_power_dbm = 40
from_s = 45
[search]
method = "bold"
size_m = 500
heed_gps = false
[network]
backend = "simple"
[link_policy]
kind = "mesh_only"
""")
        subprocess.run([EXE, "run", scene, "-q", "--out", TMP / f"gps-{kind}"], check=True, cwd=ROOT)
        r = Run(TMP / f"gps-{kind}")
        lost = next(float(e["time_s"]) for e in r.rows("events") if e["event"] == "gps_lost")
        lands = next(float(e["time_s"]) for e in r.rows("events") if e["event"] == "search_over")
        assert 7 < lands - lost < 10, f"{kind} began landing {lands - lost:.1f} s after losing GPS"
        said.append(f"{lands - lost:.1f} s")
    return f"simple {said[0]}, ArduPilot {said[1]}"


@test
def logger_and_comparison():
    """The radio logger writes logs that the comparison tool reads, and that tool finds a wrong radio"""
    import threading
    from datetime import datetime, timezone

    if not sys.platform.startswith("linux"):
        # The logger runs on a drone's Linux computer. The comparison tool runs anywhere.
        subprocess.run([sys.executable, ROOT / "analysis/field_test.py", "--self-test"], check=True, stdout=subprocess.DEVNULL, cwd=ROOT)
        return "comparison tool only: the logger needs Linux, so it was not tested here"

    logs = TMP / "field"
    logs.mkdir()
    iw = logs / "iw"  # stands in for the real program, which needs a radio
    iw.write_text("""#!/bin/sh
case "$*" in
  *info) printf '\\tchannel 6 (2437 MHz), width: 20 MHz\\n\\ttxpower 16.00 dBm\\n';;
  *) printf 'Station 00:00:00:00:00:00 (on lo)\\n\\tinactive time:\\t12 ms\\n\\tsignal:  \\t-47 [-50, -52] dBm\\n';;
esac
""")
    iw.chmod(0o755)
    gps = logs / "gps"
    os.mkfifo(gps)

    def sentences():
        with open(gps, "w") as f:
            for i in range(45):
                now = datetime.now(timezone.utc)
                clock = now.strftime("%H%M%S.%f")[:9]
                for body in (f"GNRMC,{clock},A,5133.6000,N,00009.6000,W,0.1,,{now:%d%m%y},,,A", f"GNGGA,{clock},5133.{6000 + i},N,00009.6000,W,1,09,1.0,101.0,M,46.0,M,,"):
                    x = 0
                    for c in body.encode():
                        x ^= c
                    f.write(f"${body}*{x:02X}\r\n")
                f.flush()
                time.sleep(0.2)

    feeder = threading.Thread(target=sentences, daemon=True)
    feeder.start()
    common = [sys.executable, ROOT / "field/radio_logger.py", "--wifi", "lo", "--to", "127.255.255.255", "--seconds", "11", "--out", logs]
    env = {**os.environ, "DRONEMESH_IW": str(iw)}
    both = [subprocess.Popen(common + extra, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            for extra in (["--node", "0", "--at", "51.56,-0.16,100"], ["--node", "1", "--gps", gps])]
    said = [p.communicate(timeout=60)[0] for p in both]
    assert all(p.returncode == 0 for p in both), f"the logger failed: {said}"
    sys.path.insert(0, str(ROOT / "analysis"))
    import field_test

    nodes = field_test.load(logs)
    ground, drone = nodes[0], nodes[1]
    assert 95 < len(drone.sent) < 115 and len(ground.heard) > 90, f"{len(drone.sent)} sent, {len(ground.heard)} heard"
    assert len(ground.signal) > 20 and ground.signal[0][2] == -47, f"{len(ground.signal)} strengths"
    assert abs(drone.place[0][1] - 51.56) < 1e-4 and abs(drone.place[0][2] + 0.16) < 1e-6 and drone.place[0][3] == 101, f"position {drone.place[0]}"
    assert abs(drone.shift) < 0.2, f"clock {drone.shift}"
    subprocess.run([sys.executable, ROOT / "analysis/field_test.py", "--self-test"], check=True, stdout=subprocess.DEVNULL, cwd=ROOT)
    return f"{len(ground.heard)} of {len(drone.sent)} packets logged on one computer; no real radio was used"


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
