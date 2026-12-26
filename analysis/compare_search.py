#!/usr/bin/env python3
"""Compares ways of searching for a hidden jammer: how well they find it, and how many drones they lose.

    python3 analysis/compare_search.py                                   30 runs of each, open ground
    python3 analysis/compare_search.py --scenario scenarios/20-jammer-canary-wharf.toml --runs 10
    python3 analysis/compare_search.py --methods cautious --risk 0.2,0.5,0.8

Each seed hides the jammer somewhere else. All methods get the same hiding places.
"""
import argparse, csv, json, math, os, statistics as st, subprocess, sys, tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def share(k, n):
    """A 95% range for the true share behind k of n (Wilson)."""
    p, z = k / n, 1.96
    mid, half = p + z * z / (2 * n), z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return f"{max(0.0, mid - half) / (1 + z * z / n):.0%} to {min(1.0, (mid + half) / (1 + z * z / n)):.0%}"


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--scenario", default=str(ROOT / "scenarios/19-find-a-jammer.toml"))
    a.add_argument("--methods", default="sweep,cautious,bold")
    a.add_argument("--risk", default="", help="also vary the largest accepted chance of losing the link")
    a.add_argument("--runs", type=int, default=30)
    a.add_argument("--first-seed", type=int, default=101)
    a.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) // 2))
    a.add_argument("--set", action="append", default=[], help="any other setting")
    a.add_argument("--near", type=float, default=50, help="metres that count as found")
    a.add_argument("--out", default=str(ROOT / "runs/search.csv"))
    a.add_argument("--exe", default=str(ROOT / "target/release/dronemesh"))
    o = a.parse_args()
    tmp = Path(tempfile.mkdtemp(prefix="search-"))
    choices = [(m, r) for m in o.methods.split(",") for r in (o.risk.split(",") if o.risk else [""])]

    def one(job):
        (method, risk), seed = job
        out = tmp / f"{method}-{risk}-{seed}"
        sets = [f'search.method="{method}"'] + ([f"search.max_risk={risk}"] if risk else []) + o.set
        cmd = [o.exe, "run", o.scenario, "-q", "--seed", str(seed), "--out", str(out)] + [x for s in sets for x in ("--set", s)]
        p = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
        if p.returncode:
            print(p.stderr, file=sys.stderr)
            os._exit(1)
        s = json.loads((out / "summary.json").read_text())
        q = {k: v for k, v in s["search"].items() if k not in ("lost", "method")}
        for f in ("packets.csv", "trajectory.csv"):
            (out / f).unlink()  # large, and not needed here
        return dict(method=method, max_risk=risk, seed=seed, **q, collisions=s["separation"]["collisions"], simulated_s=s["simulated_s"])

    jobs = [(c, s) for c in choices for s in range(o.first_seed, o.first_seed + o.runs)]
    Path(o.out).parent.mkdir(exist_ok=True)
    print(f"{'method':14}{'runs':>5}{'typical error':>15}{f'within {o.near:g} m':>14}{'range':>14}{'lost of ' :>10}{'lost at most 1':>16}{'both':>6}")
    done = {}
    with open(o.out, "w", newline="") as f, ThreadPoolExecutor(o.jobs) as pool:
        w = None
        for r in pool.map(one, jobs):
            if w is None:
                w = csv.DictWriter(f, r.keys())
                w.writeheader()
            w.writerow(r)
            f.flush()
            g = done.setdefault((r["method"], r["max_risk"]), [])
            g.append(r)
            if len(g) == o.runs:
                n, near = len(g), [x["error_m"] <= o.near for x in g]
                few = [x["drones_lost"] <= 1 for x in g]
                name = r["method"] + (f" {r['max_risk']}" if r["max_risk"] else "")
                print(f"{name:14}{n:>5}{st.median(x['error_m'] for x in g):>13.0f} m{sum(near):>14}{share(sum(near), n):>14}"
                      f"{st.fmean(x['drones_lost'] for x in g):>6.1f}/{g[0]['drones']}{sum(few):>16}{sum(a and b for a, b in zip(near, few)):>6}", flush=True)
    print(f"\nEvery run: {o.out}")


if __name__ == "__main__":
    main()
