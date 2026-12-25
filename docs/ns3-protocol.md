# Messages between the coordinator and ns-3

The coordinator creates a local (Unix) stream socket and starts the network program with
`--socket=<path>`. The program connects, says hello, then answers one STEP at a time. Any
program that follows this page can replace `dronemesh-ns3`; point `DRONEMESH_NS3_ADAPTER` at it.

All numbers are little-endian. Every message starts with a 4-byte body length and a 1-byte kind.

**HELLO (kind 0), network → coordinator**

| Field | Type |
| --- | --- |
| magic `0x48534D44` | u32 |
| protocol version, now 1 | u16 |

**STEP (kind 1), coordinator → network**

| Field | Type |
| --- | --- |
| run until this time, ns | u64 |
| number of nodes | u16 |
| per node: id | u16 |
| per node: radio on (1) or off (0) | u8 |
| per node: position, velocity, antenna direction | 9 × f64 |
| number of packets | u32 |
| per packet: id | u64 |
| per packet: from, to, size in bytes | 3 × u16 |
| per packet: time sent, ns | u64 |

Axes are north, east, up in metres. Send times are after the previous step's end and no later
than this step's end.

**RESULT (kind 2), network → coordinator**

| Field | Type |
| --- | --- |
| the same time as in STEP | u64 |
| number of packets that arrived | u32 |
| per packet: id | u64 |
| per packet: arrival time, ns | u64 |
| per packet: number of relays | u16 |
| per relay: node id | u16 |

Lost packets are never reported; the coordinator gives up on them after 10 seconds.
The coordinator closes the socket when the run ends.

Raise `VERSION` in both `crates/network/src/ns3.rs` and `ns3-adapter/dronemesh-ns3.cc` when
this format changes.
