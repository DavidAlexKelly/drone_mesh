#!/usr/bin/env python3
"""Compares ways of keeping drones apart as more position messages are lost.

    python3 analysis/compare_avoidance.py                              the full comparison (hours)
    python3 analysis/compare_avoidance.py --scenarios head-on --runs 10 --loss 0

Each run has its own speeds, heights and timing, so that no two meetings are the same.
"""
import argparse, csv, json, os, random, shutil, subprocess, sys, tempfile, threading
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
FILES = {"head-on": ("16-head-on.toml", 2), "crossing": ("17-crossing.toml", 2), "swap-places": ("18-swap-places.toml", 10)}
a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
a.add_argument("--scenarios", default="head-on,crossing,swap-places")
a.add_argument("--methods", default="off,ardupilot,agree")
a.add_argument("--loss", default="0,0.3,0.6,0.9")
a.add_argument("--runs", type=int, default=20)
a.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) // 3))
a.add_argument("--first-port-set", type=int, default=0, help="first ArduPilot instance number")
a.add_argument("--out", default=str(ROOT / "runs/avoidance.csv"))
a.add_argument("--exe", default=str(ROOT / "target/release/dronemesh"))
o = a.parse_args()
tmp = Path(tempfile.mkdtemp(prefix="avoid-"))
free, lock = list(range(o.jobs)), threading.Lock()


def one(job):
    scene, method, loss, seed = job
    file, drones = FILES[scene]
    with lock:
        slot = free.pop()
    r = random.Random(seed * 1000 + drones)
    sets = [f'avoidance.method="{method}"', f"drone_messages.position_loss={loss}", "wind.speed_ms=3", "wind.gust_ms=1"]
    for i in range(drones):
        sets += [f"vehicles.{i}.speed_ms={r.uniform(6, 10):.2f}", f"vehicles.{i}.route.0.3={r.uniform(1, 5):.2f}"]
        lift = r.uniform(-1, 1)
        base = 40 if scene == "swap-places" else 30
        for k in range(2):
            sets.append(f"vehicles.{i}.route.{k}.2={base + lift:.2f}")
    out = tmp / "-".join(map(str, job))
    cmd = [o.exe, "run", str(ROOT / "scenarios" / file), "-q", "--seed", str(seed), "--out", str(out), "--instance-base", str(o.first_port_set + slot * 10)]
    for s in sets:
        cmd += ["--set", s]
    p = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    with lock:
        free.append(slot)
    if p.returncode:
        print(p.stderr, file=sys.stderr)
        os._exit(1)
    s = json.loads((out / "summary.json").read_text())
    if not os.environ.get("KEEP"):
        shutil.rmtree(out)
    else:
        print(out)
    x = s["separation"]
    return dict(scenario=scene, method=method, loss=loss, seed=seed, collisions=x["collisions"], near_misses=x["near_misses"], closest_m=x["closest_m"],
                avoided=x["avoided"], finished=s["drones_completed"], drones=drones, time_s=s["simulated_s"])


jobs = [(c, m, float(l), s) for c in o.scenarios.split(",") for m in o.methods.split(",") for l in o.loss.split(",") for s in range(1, o.runs + 1)]
Path(o.out).parent.mkdir(exist_ok=True)
groups = {}
with open(o.out, "w") as f, ThreadPoolExecutor(o.jobs) as pool:
    w = None
    print(f"{'scenario':12} {'method':10}{'lost':>5}{'runs':>6}{'with a collision':>18}{'near miss':>11}{'closest':>9}{'all finished':>14}")
    for row in pool.map(one, jobs):
        if w is None:
            w = csv.DictWriter(f, row.keys())
            w.writeheader()
        w.writerow(row)
        f.flush()
        g = groups.setdefault((row["scenario"], row["method"], row["loss"]), [])
        g.append(row)
        if len(g) == o.runs:
            n = len(g)
            hit = sum(r["collisions"] > 0 for r in g)
            print(f"{row['scenario']:12} {row['method']:10}{row['loss']:>5.0%}{n:>6}{hit:>12} ({hit / n:>3.0%}){sum(r['near_misses'] > 0 for r in g):>11}"
                  f"{min(r['closest_m'] for r in g):>7.1f} m{sum(r['finished'] == r['drones'] for r in g):>14}", flush=True)
print(f"\nEvery run: {o.out}")
