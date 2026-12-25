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

```bash
mkdir -p measurements/ucsb
curl -L -o measurements/ucsb/signal.csv "https://zenodo.org/records/4963701/files/signal.csv?download=1"
python3 analysis/radio_check.py measurements/ucsb.json
```

The flights are the [UCSB set](https://zenodo.org/records/4963701) (CC0). `ucsb.json` uses the raised,
upright transmitter and the upright receiver, which suit our model best. What to know about the data:

- `Rssi` is stored without its minus sign.
- Flight groups 1 and 4 are left out: their transmitter positions are rounded to about 15 m. In
  group 4, transmitter A's longitude is also 8.5 km out, probably a typing mistake.
- Packets too weak to arrive are missing. Ignoring that makes distance look far less important than
  it is. `weakest_dbm` drops readings below -92 dBm and corrects for what is missing.
- Every other flight group is used for fitting and the rest for testing.
- Cut-offs from -94 to -88 dBm move the fitted exponent from 1.6 to 2.3, so it is not precise.
- The files do not say which way the drone was facing or leaning.

## Using other measurements

`python3 analysis/radio_check.py --columns FILE.csv` shows a file's columns. Copy `ucsb.json` and
name them. Besides the names used there, `columns` may have:

- `roll`, `pitch` and `yaw` in degrees
- a separate `track` file of drone positions, matched by `time`, with a `track` file name beside `signal`
- a separate `stations` file of transmitter positions, matched by `station`

`only` and `leave_out` choose rows by column value.
