# Measured radio data

`ucsb-table1.csv` holds average signal strengths from Table 1 of Nekrasov and others, *Sensors*
2019 ([PMC6721032](https://pmc.ncbi.nlm.nih.gov/articles/PMC6721032)): 2.4 GHz, transmitter on a
0.5 m pole, receiver on a drone. Distances are the middle of each group; 35 and 200 m are guesses
for "under 50 m" and "over 175 m". The radios had small built-in antennas of unknown gain and are
not Wi-Fi. Weak packets that never arrived are missing from the averages, which flattens the
results at long range.

```bash
python3 analysis/radio_check.py --averages measurements/ucsb-table1.csv --power 8
```

## Checking against whole flights

The raw flights are at <https://zenodo.org/records/4963701> (261 MB, CC0; the same files as
[Dryad](https://datadryad.org/dataset/doi:10.25349/D9KS3W)). Put them in `measurements/ucsb/`. The page does not describe the columns, so look at them first:

```bash
python3 analysis/radio_check.py --columns measurements/ucsb/*.csv
```

Then write a small settings file naming the columns, and run it:

```json
{
  "signal": "ucsb/signal.csv",
  "track": "ucsb/drone.csv",
  "stations": "ucsb/static_transmitters.csv",
  "frequency_mhz": 2450,
  "power_dbm": 8,
  "columns": {
    "signal":   { "time": "...", "station": "...", "flight": "...", "rx_dbm": "..." },
    "track":    { "time": "...", "flight": "...", "lat": "...", "lon": "...", "height": "...",
                  "roll": "...", "pitch": "...", "yaw": "..." },
    "stations": { "station": "...", "flight": "...", "lat": "...", "lon": "...", "height": "..." }
  }
}
```

```bash
python3 analysis/radio_check.py measurements/ucsb.json
```

`flight` may be left out of `track` and `stations`, and the angles (in degrees) out of `track`.
Leave out `track` and `stations` if the signal file already has `lat`, `lon` and `height` for the
drone, plus `station_lat`, `station_lon` and `station_height`. Times are numbers of seconds or dates
such as `2019-05-01 10:00:00`. Every other flight is used for fitting and the rest for testing.
