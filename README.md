# DroneMesh

Simulates drones, their mesh radio network and a satellite backup together, so that a bad
link really does affect the flight. Each drone runs the real ArduPilot software.

```
ArduPilot (one per drone)  ⇄  Rust coordinator  ⇄  ns-3 (Wi-Fi mesh)
                               flight physics, clock,
                               satellites, link choice
```

## Set up a Mac

1. `xcode-select --install`
2. Install [Homebrew](https://brew.sh) and [Rust](https://rustup.rs), then open a new terminal.
3. In this folder, run:

```bash
scripts/setup.sh
```

This downloads ArduPilot and ns-3 into `external/` and builds them. The first build takes a
while; later runs are quick. It also works on Linux.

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

**Real satellites:** save two-line orbit data (from [CelesTrak](https://celestrak.org), for
example) in `orbits/`, then set `satellite.orbits = "../orbits/<file>"` and a `satellite.start_utc`
within a few days of that data. Without it, an evenly spread made-up constellation is used.

**Watch live:** open QGroundControl, then add
`--set time.speed=1 --set ground.qgroundcontrol=true`. Its commands also cross the simulated radio.

## Results

Each run gets a folder in `runs/`:

| File | Holds |
| --- | --- |
| `summary.json` | Totals |
| `trajectory.csv` | Where each drone was |
| `packets.csv` | Every packet: link, result, latency and relays |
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
| Satellites | `crates/satellite` | implement `Satellite` |
| Mesh or satellite? | `crates/policy` | implement `LinkPolicy` |
| Clock and ground station | `crates/engine` | |
| Results | `crates/record` | |

## Limits

- Results have been checked against theory and an independent satellite tracker, not real flights.
- No buildings, terrain, or collisions between drones.
- The mesh uses Wi-Fi at 2.4 GHz with a fixed data rate, and OLSR chooses paths by fewest hops. With
  fading, OLSR often picks weak long links; that is how it behaves in reality too.
- Satellites have orbits, delay, handovers, a data rate and random loss, but no weather or congestion.
- Only four-motor drones have a physics model.

ns-3 is GPLv2 and ArduPilot is GPLv3. `ns3-adapter/` links with ns-3. Check the terms before sharing builds.
