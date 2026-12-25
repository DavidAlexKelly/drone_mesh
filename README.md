# DroneMesh

Simulates drones, their mesh radio network and satellite links together, so that a bad link really
does affect the flight. Each drone runs the real ArduPilot software. Drones can follow each other,
terrain and buildings block signals, and satellites can behave like Starlink or Iridium.

```
ArduPilot (one per drone)  ⇄  Rust coordinator  ⇄  ns-3 (Wi-Fi mesh)
                               flight physics, clock,
                               satellites, terrain
```

## Set up a Mac

1. `xcode-select --install`
2. Install [Homebrew](https://brew.sh) and [Rust](https://rustup.rs), then open a new terminal.
3. In this folder, run:

```bash
scripts/setup.sh
```

This downloads ArduPilot and ns-3 into `external/` and builds them. The first build takes a
while; later runs are quick. It also works on Linux. **After updating DroneMesh, run it again**, because
the two halves of the mesh must match.

## Run something

```bash
target/release/dronemesh run scenarios/01-quick-start.toml       # no ArduPilot or ns-3 needed
target/release/dronemesh run scenarios/04-satellite-backup.toml
python3 scripts/acceptance.py                                    # checks everything on your computer
```

| Scenario | Shows |
| --- | --- |
| `01-quick-start` | Simple drones on a simple network |
| `02-single-link` | One ArduPilot drone with 200 ms of delay each way |
| `03-mesh-relay` | Drones relaying for each other, then losing one |
| `04-satellite-backup` | Leaving mesh range and carrying on by satellite |
| `05-crowded-airwaves` | Other transmitters on the same channel |
| `06-large-swarm` | 25 simple drones on the ns-3 mesh |
| `07-follow-the-leader` | One drone following another using only mesh messages |
| `08-formation` | Five drones in formation |
| `09-behind-a-building` | A building cuts the link and a relay restores it |
| `10-over-the-ridge` | A hill blocks the mesh, so the drone uses satellite |
| `11-starlink-congestion` | Control over a busy Starlink-like link |
| `12-iridium` | A drone in Australia, a gateway in Arizona |
| `13-talk-by-satellite` | Two drones messaging by satellite |

## Change things

Every setting can be changed in the scenario file or on the command line:

```bash
dronemesh check scenarios/04-satellite-backup.toml --show        # every setting and its value
dronemesh run scenarios/04-satellite-backup.toml --set satellite.enabled=false
dronemesh sweep scenarios/05-crowded-airwaves.toml \
    --vary network.interferers.count=0,10,20 --seeds 1..5        # many runs, one table
```

(`dronemesh` here means `target/release/dronemesh`.) Notes on each setting are in
`crates/config/src/model.rs`.

**Routes through the mesh:** set `network.routing`.

| Value | Chooses |
| --- | --- |
| `olsr` | Fewest hops, using ns-3's own OLSR. The default |
| `etx` | Fewest expected transmissions, which avoids weak links |
| `etx_speed` | The same, also avoiding drones that are moving apart |
| `best_possible` | A benchmark that knows every link perfectly. No real network can do this |
| `direct` | No relaying |

Average share of packets delivered after the first 5 seconds, over 20 seeds of 40 seconds each:

| Swarm | `olsr` | `etx` | `etx_speed` | `best_possible` |
| --- | --- | --- | --- | --- |
| 10 moving | 95.9% | 99.8% | 100.0% | 100.0% |
| 25 moving | 86.3% | 99.9% | 99.9% | 100.0% |
| 50 moving | 73.1% | 99.8% | 99.8% | 99.9% |
| 10 still | 99.8% | 99.9% | 100.0% | 100.0% |
| 25 still | 94.4% | 100.0% | 100.0% | 100.0% |
| 50 still | 85.8% | 99.9% | 99.9% | 99.9% |

This is one layout, with drones 60 m apart, so repeat it for yours with
`python3 analysis/compare_routing.py`. No packets kept looping for more than 1 second. In these
tests `etx_speed` was no better than `etx`.

**Drones together:** `[drone_messages]` sets how often drones share positions, who follows whom, and
any other messages between them. If a follower hears nothing for 3 seconds, ArduPilot stops following.
If the ground station loses the leader for 10 seconds, it calls the follower home.

**Terrain and buildings:** in `[world]`, `terrain` reads GeoTIFF, `.hgt` or `.asc` heights in latitude and longitude,
`buildings` reads GeoJSON outlines, and `boxes` adds simple blocks. All heights in a route are above
the takeoff point. `maps/example-ridge.asc` is invented.

**Real satellites:** download today's orbits, then use them:

```bash
dronemesh orbits fetch starlink      # or iridium; at most once every 2 hours
dronemesh run scenarios/11-starlink-congestion.toml \
    --set satellite.orbits=../orbits/starlink.csv --set satellite.start_utc=orbits
```

Without a file, an evenly spread made-up constellation is used. Old two-line (TLE) files still work.

**Watch live:** open QGroundControl, then add
`--set time.speed=1 --set ground.qgroundcontrol=true`. Its commands also cross the simulated radio.

## Results

Each run gets a folder in `runs/`:

| File | Holds |
| --- | --- |
| `summary.json` | Totals |
| `trajectory.csv` | Where each drone was |
| `packets.csv` | Every packet: link, result, latency and relays |
| `neighbours.csv`, `following.csv` | How old shared positions were, and how well drones followed |
| `events.csv` | Waypoints, link changes and ArduPilot's messages |
| `round_trips.csv` | Command round-trip times |
| `settings.toml` | Every setting used. Run it again to repeat the run. |

`python3 analysis/plot_run.py runs/<folder>` draws a picture (needs `pip install matplotlib`).

## How it works

Every 2 ms of simulated time (`time.network_window_ms`), the coordinator flies all drones
forward, sends their MAVLink packets by mesh or satellite, runs the networks to the same moment,
and hands over what arrived. Nothing moves on until everything has caught up, so a slow computer
gives the same answer, only later. Packets reach a drone at most one window late.

Before time zero, drones are prepared over a perfect connection, as if by cable: missions are
uploaded and ArduPilot's own checks must pass.

| Part | Folder | To replace it |
| --- | --- | --- |
| Shared types and interfaces | `crates/core` | |
| Settings | `crates/config` | |
| Drones and physics | `crates/vehicle` | implement `Vehicle` |
| Mesh | `crates/network`, `ns3-adapter` | implement `Network`, or follow `docs/ns3-protocol.md` |
| Terrain and buildings | `crates/world` | implement `World` |
| Satellites | `crates/satellite` | implement `Satellite` |
| Mesh or satellite? | `crates/policy` | implement `LinkPolicy` |
| Clock and ground station | `crates/engine` | |
| Results | `crates/record` | |

## Checking the radio model

`python3 analysis/radio_check.py` compares the radio model with measurements. See
`measurements/README.md`.

- **Distance:** on real 2.4 GHz flights not used for fitting, the average error was 0.5 dB, within
  the 2 dB aim. The `open_field` exponent (2.118) did as well as the best fit.
- **Limits of that result:** transmit power was fitted, not predicted. The level shifts by about 2 dB
  between flights, and 2 of 19 repeat checks with other data landed just outside 2 dB. The model did
  no better than distance alone. The data covers open ground out to 270 m, and is not Wi-Fi.
- **Antennas:** rod antennas are wrong for radios with small built-in ones. They raised the spread
  from 4.4 to 5.3 dB. For those, use `preset = "open_field_built_in"`. Real rod antennas are untested.
- **Fading:** signals varied more than `open_field` assumes, about 4.5 dB rather than 2.7 dB. Some of
  that is the drone turning. `open_field_built_in` includes it.
- `suburban` and `urban` are assumptions.

## Limits

- The mesh is Wi-Fi at 2.4 GHz with a fixed data rate.
- Signals bend over hills and roofs and round corners, and weaken through walls, but do not reflect
  between buildings.
- Drones can hit buildings and the ground, but pass through each other.
- Starlink does not publish how it picks satellites or shares capacity. Those parts, and Iridium's
  equipment delay, are estimates. Weather is limited to steady rain.
- Only four-motor drones have a physics model.

ns-3 is GPLv2 and ArduPilot is GPLv3. `ns3-adapter/` links with ns-3. Check the terms before sharing builds.
