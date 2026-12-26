# DroneMesh

Simulates drones, their mesh radio network and satellite links together, so that a bad link really
does affect the flight. Each drone runs the real ArduPilot software. Drones can follow each other,
real places and buildings block signals, and satellites can behave like Starlink or Iridium. You can
watch any run in 3D.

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
target/release/dronemesh run scenarios/08-formation.toml --view  # watch it in the browser
python3 scripts/acceptance.py                                    # checks everything on your computer
```

(`dronemesh` below means `target/release/dronemesh`.)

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
| `14-canary-wharf` | Ten drones between London towers. Needs its map |
| `15-parliament-hill` | An open hill with trees. Needs its map |
| `16-head-on`, `17-crossing` | Two drones on course to collide |
| `18-swap-places` | Ten drones that all cross in one place |
| `19-find-a-jammer` | Ten drones find a hidden jammer over open ground |
| `20-jammer-canary-wharf` | The same among London towers. Needs its map |
| `21-jammer-and-gps` | A hidden jammer that also blocks GPS |

## Watch in 3D

```bash
dronemesh run scenarios/18-swap-places.toml --view    # while it runs
dronemesh view runs/<folder>                          # afterwards; the latest run if you name none
```

It shows the ground, buildings, trees, drones, radio links and satellite links. Click a drone, or press
its number, for its details and the satellites above it. Drag to turn, scroll to zoom. The coloured
marks on the time line are crashes, near misses, link changes and drones giving way. Watching never changes the
results. Only your own computer can open the page. A run made without `--view` can still be watched
later, but does not show where satellites are.

## Finding a jammer

```bash
dronemesh run scenarios/19-find-a-jammer.toml --view
dronemesh run scenarios/19-find-a-jammer.toml --view --seed 2    # another hiding place
```

A jammer fills the mesh's channel with noise. The drones are not told where it is. They measure the noise
around them, share readings over the mesh that is being jammed, and build a map of where it may be. In the
view, pink squares are possible places and the ring holds 90% of the chance. Tick the box to see the truth.

| `search.method` | Does |
| --- | --- |
| `sweep` | Flies back and forth over everything, whatever happens |
| `cautious` | Goes where the map is least certain, but only where a link home should survive |
| `bold` | Also flies out of contact, but only as deep as it can get out again in time |

A drone that hears nothing from the ground station for `gcs_failsafe_s` lands where it is. A drone counts as lost
if it crashes or lands more than 30 m from home.

Ten drones, 420 seconds of searching, and the jammer somewhere new in each run. Every method gets the same
hiding places, and none of these runs were used for tuning. "Found" means the ground station's map is
within 50 m.

| Place | Method | Silence allowed | Runs | Typical error | Found | Average lost | Found, with at most 1 lost |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Open ground | `sweep` | 120 s | 30 | 37 m | 20 | 3.0 | 18 |
| Open ground | `cautious` | 120 s | 30 | 88 m | 9 | 0 | 9 |
| Open ground | `bold` | 120 s | 30 | 31 m | 23 | 0.3 | 22 |
| Open ground | `bold` | 60 s | 30 | 78 m | 8 | 0.3 | 8 |
| Open ground | `bold` | 30 s | 30 | 79 m | 7 | 0.3 | 7 |
| Invented city | `sweep` | 120 s | 15 | 112 m | 5 | 10 | 0 |
| Invented city | `cautious` | 120 s | 15 | 86 m | 5 | 1.0 | 3 |
| Invented city | `bold` | 120 s | 15 | 61 m | 6 | 1.1 | 5 |

- **How long a drone may stay silent matters most.** Readings from close in are what pin a jammer down, and
  drones cannot talk there.
- **A team is lost when the jammer covers its launch site.** `bold` lost one drone or none in 29 of 30 runs on
  open ground, and all ten in the other.
- **The city is much harder.** Buildings hide the jammer and break the mesh. There the drones are also too
  sure of themselves: with `cautious` and `bold`, the ring missed the jammer in 19 of 30 runs.

These runs used version 0.4. A repeat of `bold` on open ground with version 0.5 gave 38 m, 18 found and
0.3 lost, which is within the range that chance allows for 30 runs.

Repeat it with `python3 analysis/compare_search.py`.

### When it blocks GPS too

```bash
dronemesh run scenarios/21-jammer-and-gps.toml --view
dronemesh run scenarios/21-jammer-and-gps.toml --view --set search.heed_gps=false    # drones that ignore it
```

Real ArduPilot (4.7.3) steers on for 8 seconds without GPS, then lands where it is. Simple drones copy that.
So drones that watch for GPS jamming do four things: they measure it, add it to the shared map, turn back before it
breaks their fix, and fly on if the fix returns while they are still landing.

30 runs each on open ground, with the jammer at least 400 m from the launch site:

| Method | Typical error | Within 50 m | Within 100 m | Average lost | At most 1 lost |
| --- | --- | --- | --- | --- | --- |
| `sweep` | 168 m | 2 | 8 | 6.8 | 0 |
| `bold`, ignoring GPS jamming | 170 m | 2 | 7 | 7.3 | 0 |
| `bold`, watching for it | 103 m | 9 | 15 | 1.2 | 21 |
| `bold`, keeping further away (`search.gps_room_db=9`) | 111 m | 7 | 13 | 1.0 | 25 |

- **Watching for it saves most of the drones.** But they cannot get close, so the jammer is harder to place than
  one that leaves GPS alone.
- In 17 of the 30 hiding places, some drones could not take off because GPS was jammed at the launch site.
- Two drones collided in 2 of the 30 runs with each `bold` setting that watches for it. A drone landing without GPS can
  drop through the heights that others fly at.

`gps_power_dbm` under `[[jammers]]` turns this on, and `[gps]` holds how receivers behave. Those levels are typical
figures, not measurements of one product. Drones without GPS only head back and land. They do not
navigate by camera or by dead reckoning, which some real drones can.

Place your own with `[[jammers]]`, giving `position`, `power_dbm` and on and off times. Leave `position` out
to hide it. The settings under `[search]` in `crates/config/src/model.rs` cover the area, heights, time and risk. For
real autopilots, add `--set vehicles.0.kind=arducopter`.

| File | Holds |
| --- | --- |
| `summary.json`, under `search` | Error, drones lost and time to find |
| `jamming_map.csv` | Chance, expected noise and true noise for each square, in both bands |
| `readings.csv` | Every reading |
| `search_progress.csv` | The ground station's best guess over time |

What it leaves out:

- It covers jamming, which drowns GPS out, but not spoofing, which feeds it a false position.
- It assumes one jammer that does not move, and sends evenly in all directions.
- Local signal bumps are random, 4 dB in size. That is an assumption, and it sets how close anyone can get.
- Drones know their own position and carry the site map. Turn the map off with `search.know_the_map=false`.

## Real places in England

```bash
dronemesh map fetch canary-wharf
dronemesh map fetch parliament-hill
dronemesh map fetch my-field --at 51.4700,-0.4500 --size 800      # any other place
```

This downloads open survey data and makes `maps/<name>/`: 1 m ground heights, buildings with each roof
level, and trees. The building outlines come as one file of over 100 MB for all of London, downloaded
once. `site.toml` in that folder holds the lines to paste into a scenario.

- `keep_clear_m = 15` lifts routes that far above whatever is below, and moves starting places out of
  buildings. Without it, `dronemesh check` warns about routes that meet a building.
- `street_reflections = true` reduces losses near the ground, where signals bounce along streets. It
  uses the 3GPP street model, which is an average, not this street.
- Trees weaken signals by 0.35 dB a metre, up to 36 dB. Drones fly through them.
- The survey is a few years old, so new buildings are missing. Heights should be within a metre or two.

`dronemesh map build` makes a map from files you already have, for sites the download does not cover.

## Change things

Every setting can be changed in the scenario file or on the command line:

```bash
dronemesh check scenarios/04-satellite-backup.toml --show        # every setting and its value
dronemesh run scenarios/04-satellite-backup.toml --set satellite.enabled=false
dronemesh sweep scenarios/05-crowded-airwaves.toml \
    --vary network.interferers.count=0,10,20 --seeds 1..5        # many runs, one table
```

Notes on each setting are in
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

**Keeping drones apart:** drones that touch crash. Set `avoidance.method`:

| Value | Does |
| --- | --- |
| `off` | Nothing. The default |
| `ardupilot` | Uses ArduPilot's own avoidance, meant for crewed aircraft. Needs its developer option, which is set for you |
| `agree` | Each drone tells the others the height it will use, and the higher number gives way |

Both need `drone_messages.position_hz` of 1 or more. Results with real ArduPilot in light wind. Every run
has its own speeds, heights and timing, and "lost" is the share of position messages not heard:

| Scenario | Method | Lost | Runs | Collided | Closest | All drones finished |
| --- | --- | --- | --- | --- | --- | --- |
| Head-on | `off` | 0% | 20 | 9 | hit | 11 |
| Head-on | `ardupilot` | 0% | 100 | 0 | 5.8 m | 83 |
| Head-on | `agree` | 0% | 100 | 0 | 6.1 m | 100 |
| Head-on | `ardupilot` | 98% | 20 | 0 | 1.8 m | 20 |
| Head-on | `agree` | 98% | 20 | 2 | hit | 18 |
| Crossing | `off` | 0% | 20 | 0 | 1.5 m | 20 |
| Crossing | `ardupilot` | 0% | 100 | 0 | 12.1 m | 79 |
| Crossing | `agree` | 0% | 100 | 0 | 6.9 m | 100 |
| Crossing | `ardupilot` | 98% | 20 | 0 | 5.7 m | 20 |
| Crossing | `agree` | 98% | 20 | 0 | 1.5 m | 20 |
| Ten swap places | `off` | 0% | 20 | 20 | hit | 0 |
| Ten swap places | `ardupilot` | 0% | 10 | 0 | 3.8 m | 0 |
| Ten swap places | `agree` | 0% | 100 | 0 | 2.6 m | 100 |
| Ten swap places | `agree` | 60% | 20 | 0 | 2.3 m | 20 |
| Ten swap places | `agree` | 90% | 20 | 1 | hit | 19 |

With two drones, neither method had a collision at 60% or 90% lost (20 runs each). No collision in 100 runs
still allows a true rate of up to about 3%. `ardupilot` runs that did not finish reached the scenario's time limit
while still dodging. Repeat these with `python3 analysis/compare_avoidance.py`.

**Following a log:** a `path` drone can copy a flight log exactly. Use `track = "file.csv"` instead of `route`. The
columns are those of `trajectory.csv`.

**Terrain and buildings:** in `[world]`, `terrain` reads GeoTIFF, `.hgt` or `.asc` heights in latitude and longitude,
`buildings` reads GeoJSON outlines, `trees` reads tree heights, and `boxes` adds simple blocks. All heights in a route are above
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
| `packets.csv` | Every packet: link, result, latency, relays, and who heard a broadcast |
| `encounters.csv` | Each time two drones came within 5 m, or hit |
| `map.json`, `view.jsonl` | What the 3D view draws |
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
| Clock, ground station and search | `crates/engine` | |
| 3D view | `crates/view` | |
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

To test it with your own radios, see `docs/field-tests.md`.

## Limits

- The mesh is Wi-Fi at 2.4 GHz with a fixed data rate.
- Signals bend over hills and roofs and round corners, and weaken through walls, but do not reflect
  between buildings.
- Drones collide when their centres come within 0.5 m, and both then fall. They do not feel each other's
  downwash. Those following one leader are not kept apart by avoidance.
- Drones do not see buildings. Nothing steers them round one.
- Starlink does not publish how it picks satellites or shares capacity. Those parts, and Iridium's
  equipment delay, are estimates. Weather is limited to steady rain.
- The map maker was tested with invented survey data. London's real data has not been checked against
  known building heights.
- Only four-motor drones have a physics model.

## Credits

Maps made by `dronemesh map` contain Environment Agency LIDAR data (© Environment Agency) and OS
OpenMap Local data (© Crown copyright and database right), both under the
[Open Government Licence v3.0](https://www.nationalarchives.gov.uk/doc/open-government-licence/version/3/).
Keep the map's `CREDITS.txt` with anything you share. The 3D view uses [three.js](https://threejs.org) (MIT).

ns-3 is GPLv2 and ArduPilot is GPLv3. `ns3-adapter/` links with ns-3. Check the terms before sharing builds.
