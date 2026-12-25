# Testing the radio with real drones

This compares a real flight with DroneMesh's prediction of the same flight. The aim is signal
strength within 3 dB on average, and delivery within 10 points at every distance.

Nothing here has been tried on real radios yet. The logger was tested on one computer with a stand-in
for `iw`, and the comparison with made-up logs.

## What you need

At least two nodes: one at the ground and one on a drone. Each needs:

- a small Linux computer, such as a Raspberry Pi
- a USB Wi-Fi adapter that supports **ad hoc (IBSS)** mode, with an external aerial. The Pi's own radio
  has a hidden aerial that our model does not cover. Check with `iw list`, under "Supported interface modes"
- on the drone, a GPS receiver, or an autopilot connection for position and lean

**RadioMaster Pocket:** its ELRS control link uses the same 2.4 GHz band as the mesh. It can carry
manual control during a test, but the two disturb each other. Do one flight with the mesh
quiet, one with it busy, and check your control link's signal in both. Keep the transmitter a few
metres from the ground node.

Check the rules before you fly. In the UK the CAA covers the flight and Ofcom the radio power.

## 1. Set up the mesh on each node

With the adapter as `wlan1`, on channel 6. Give each node a different address:

```bash
sudo iw dev wlan1 set type ibss
sudo ip link set wlan1 up
sudo iw dev wlan1 set txpower fixed 1500          # 15 dBm
sudo iw dev wlan1 ibss join dronemesh 2437 HT20
sudo ip addr add 10.10.0.1/24 dev wlan1           # ground .1, first drone .2, and so on
```

If something else manages the Wi-Fi, such as NetworkManager, tell it to leave the adapter alone.

The simulator sends at a fixed 6 Mbit/s. Broadcast packets usually go at the network's lowest rate,
which can be 1 Mbit/s and reaches much further. To match, add `basic-rates 6 mcast-rate 6` to the
`ibss join` line if your adapter accepts it.

## 2. Record

```bash
sudo python3 field/radio_logger.py --node 0 --wifi wlan1 --at 51.5601,-0.1600,98.5
sudo python3 field/radio_logger.py --node 1 --wifi wlan1 --gps /dev/ttyACM0
```

`--at` is the ground aerial's latitude, longitude and height above sea level. Take the height from the
same kind of GPS as the drone's if you can, as phones and maps may measure from a different zero. Use
`--autopilot /dev/serial0` instead of `--gps` to record lean as well.

Every node sends 10 small packets a second and notes which it hears and how strong they are. The
line printed every 5 seconds shows whether positions and packets are arriving. Do these in order:

1. Both nodes on a table, for a minute.
2. Carry one node away on foot, to the edge of range, and back.
3. Fly out and back slowly over open ground, at two heights.

## 3. Compare

Copy the `field-logs` folders of all nodes from **one** test into one folder, then:

```bash
python3 analysis/field_test.py that-folder
```

It lines up the clocks, repeats the flight in the simulator three times, and prints a table by
distance and a PASS or FAIL. `--power` sets the true power, including any gain of the aerials above a
plain rod. `--preset` chooses other radio settings.

`python3 analysis/field_test.py --self-test` shows it working on made-up logs.

## When it does not match

The comparison also writes `compared/radio_check.json`. This fits distance, aerial and ground
reflection to the logged strengths:

```bash
python3 analysis/radio_check.py that-folder/compared/radio_check.json
```

Then try the settings it prints on a **different** flight, for example
`python3 analysis/field_test.py another-folder --set loss_exponent=2.3`.

## What to know about the results

- Weak packets that never arrive have no strength, so strength is compared only where at least 80% arrive.
- `iw` gives the strength of the latest packet, looked up 5 times a second.
- The replay assumes open, level ground.
- A node without GPS gets its clock from the packets it exchanges with one that has it.
