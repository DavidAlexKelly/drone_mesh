"""Regenerate the satellite positions the Rust tests compare against. Needs skyfield."""
from datetime import timedelta
from skyfield.api import EarthSatellite, load, wgs84

ts = load.timescale(builtin=True)
site = wgs84.latlon(-35.363262, 149.165237, 584)
lines = open("crates/satellite/testdata/check.tle").read().splitlines()
print("name,utc,elevation_deg,range_km")
for i in range(0, len(lines), 3):
    sat = EarthSatellite(lines[i + 1], lines[i + 2], lines[i], ts)
    for minutes in (0, 17, 60, 143, 720, 1440, 2880):
        when = (sat.epoch.utc_datetime() + timedelta(minutes=minutes)).replace(microsecond=0)
        alt, _, dist = (sat - site).at(ts.from_datetime(when)).altaz()
        print(f"{lines[i]},{when:%Y-%m-%dT%H:%M:%SZ},{alt.degrees:.4f},{dist.km:.3f}")
