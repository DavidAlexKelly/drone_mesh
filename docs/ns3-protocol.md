# Messages between the coordinator and ns-3

The coordinator creates a local (Unix) stream socket and starts the network program with
`--socket=<path>`. The program connects, says hello, then answers one STEP at a time. Any
program that follows this page can replace `dronemesh-ns3`; point `DRONEMESH_NS3_ADAPTER` at it.

All numbers are little-endian. Every message starts with a 4-byte body length and a 1-byte kind.

**HELLO (kind 0), network → coordinator**

| Field | Type |
| --- | --- |
| magic `0x48534D44` | u32 |
| protocol version, now 3 | u16 |

**STEP (kind 1), coordinator → network**

| Field | Type |
| --- | --- |
| run until this time, ns | u64 |
| number of nodes | u16 |
| per node: id | u16 |
| per node: radio on (1) or off (0) | u8 |
| per node: jamming at its radio, dBm. -200 means none | f64 |
| per node: position, velocity, antenna direction | 9 × f64 |
| number of blocked pairs | u32 |
| per pair: the two node ids | 2 × u16 |
| per pair: extra loss from terrain and buildings, dB | f64 |
| number of packets | u32 |
| per packet: id | u64 |
| per packet: from, to, size in bytes | 3 × u16 |
| per packet: time sent, ns | u64 |

Axes are north, east, up in metres. Send times are after the previous step's end and no later
than this step's end. Every step lists all blocked pairs; a pair left out is clear. A packet sent
to `65535` is a broadcast for direct neighbours, and is not passed on.

**RESULT (kind 2), network → coordinator**

| Field | Type |
| --- | --- |
| the same time as in STEP | u64 |
| number of packets that arrived | u32 |
| per packet: id | u64 |
| per packet: arrival time, ns | u64 |
| per packet: node that received it | u16 |
| per packet: number of relays | u16 |
| per relay: node id | u16 |
| number of packets lost | u32 |
| per packet: id | u64 |
| per packet: reason | u8 |
| per packet: node that lost it | u16 |

A broadcast arrives once for each node that heard it. Reasons are 1 no route, 2 looped, 3 no reply
after repeated tries, 4 queue full, 5 waited too long, 6 radio off, 7 jammed. Reporting losses is optional: the
coordinator gives up on a packet after 10 seconds and marks its reason unknown. An arrival counts
even if a loss was reported first, because only the acknowledgement may have been lost.

The coordinator closes the socket when the run ends.

Raise `VERSION` in both `crates/network/src/ns3.rs` and `ns3-adapter/dronemesh-ns3.cc` when
this format changes.
