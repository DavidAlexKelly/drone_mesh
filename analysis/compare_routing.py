#!/usr/bin/env python3
"""Compares ways of choosing mesh routes, over swarm sizes and random seeds.

    python3 analysis/compare_routing.py                       the full comparison (hours)
    python3 analysis/compare_routing.py --drones 25 --seeds 5 --moving yes
"""
import argparse, csv, json, os, shutil, statistics, subprocess, sys, tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
a.add_argument("--drones", default="10,25,50")
a.add_argument("--routing", default="olsr,etx,etx_speed,best_possible")
a.add_argument("--moving", default="yes,no")
a.add_argument("--seeds", type=int, default=20)
a.add_argument("--duration", type=int, default=40)
a.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 1))
a.add_argument("--out", default=str(ROOT / "runs/routing.csv"))
a.add_argument("--exe", default=str(ROOT / "target/release/dronemesh"))
o = a.parse_args()
tmp = Path(tempfile.mkdtemp(prefix="routing-"))
COLUMNS = {10: 4, 25: 5, 50: 7}


def one(job):
    drones, moving, routing, seed = job
    out = tmp / "-".join(map(str, job))
    cols = COLUMNS.get(drones, round(drones**0.5))
    sets = [f"vehicles.0.count={drones}", f'vehicles.0.formation={{type="grid",spacing_m=60,columns={cols}}}',
            f'network.routing="{routing}"', f"duration_s={o.duration}", "stop_when_landed=false"]
    if moving == "no":
        sets.append("vehicles.0.route=[[0,0,30]]")
    cmd = [o.exe, "run", "scenarios/06-large-swarm.toml", "-q", "--seed", str(seed), "--out", str(out)]
    for s in sets:
        cmd += ["--set", s]
    r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    if r.returncode:
        sys.exit(r.stderr)
    s = json.loads((out / "summary.json").read_text())
    shutil.rmtree(out)
    m = s["links"]["mesh"]
    return dict(drones=drones, moving=moving, routing=routing, seed=seed, delivered=m["delivered_share_settled"], median_ms=m["latency_ms_median"],
                p95_ms=m["latency_ms_p95"], loops=s["loops"]["packets"], longest_loop_s=s["loops"]["longest_s"],
                lost=sum(m["lost_because"].values()), unknown=m["lost_because"].get("unknown", 0),
                why=json.dumps(m["lost_because"]))


jobs = [(int(d), m, r, s) for d in o.drones.split(",") for m in o.moving.split(",") for r in o.routing.split(",") for s in range(1, o.seeds + 1)]
Path(o.out).parent.mkdir(exist_ok=True)
groups = {}
with open(o.out, "w") as f, ThreadPoolExecutor(o.jobs) as pool:
    w = None
    print(f"{'drones':>6} {'moving':>6}  {'routing':14}{'delivered':>10}{'worst':>8}{'p95 ms':>8}{'longest loop':>14}")
    for row in pool.map(one, jobs):
        w = w or csv.DictWriter(f, row.keys())
        if f.tell() == 0:
            w.writeheader()
        w.writerow(row)
        f.flush()
        g = groups.setdefault((row["drones"], row["moving"], row["routing"]), [])
        g.append(row)
        if len(g) == o.seeds:
            d = [r["delivered"] for r in g]
            print(f"{row['drones']:>6} {row['moving']:>6}  {row['routing']:14}{statistics.mean(d):>10.1%}{min(d):>8.1%}"
                  f"{statistics.mean(r['p95_ms'] for r in g):>8.0f}{max(r['longest_loop_s'] for r in g):>12.2f} s", flush=True)
print(f"\nEvery run: {o.out}")
