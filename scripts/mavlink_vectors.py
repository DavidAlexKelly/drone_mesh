"""Regenerate the frames that the Rust MAVLink tests compare against. Needs pymavlink."""
import os
os.environ["MAVLINK20"] = "1"
from pymavlink.dialects.v20 import ardupilotmega as m

w = m.MAVLink(None, srcSystem=255, srcComponent=190)
S = m.MAV_SYS_STATUS_PREARM_CHECK
for msg in [
    m.MAVLink_heartbeat_message(6, 8, 0, 0, 4, 3),
    m.MAVLink_command_long_message(3, 1, 400, 2, 1, 0, 0, 0, 0, 0, 0.5),
    m.MAVLink_request_data_stream_message(3, 1, 0, 4, 1),
    m.MAVLink_mission_count_message(3, 1, 7),
    m.MAVLink_mission_item_int_message(3, 1, 2, 6, 16, 0, 1, 2, 0, 0, 0, -355000000, 1492500000, 30),
    m.MAVLink_timesync_message(0, 123456789),
    m.MAVLink_command_ack_message(400, 0),
    m.MAVLink_sys_status_message(S, S, S, 0, 12500, -1, -1, 0, 0, 0, 0, 0, 0),
    m.MAVLink_attitude_message(1000, 0.1, 0.2, 0.3, 0, 0, 0),
    m.MAVLink_set_position_target_global_int_message(5000, 3, 1, 5, 0x0DC7, 0, 0, 0, 1.5, -2.0, 0.5, 0, 0, 0, 0, 0),
]:
    print(msg.pack(w).hex())
    w.seq = (w.seq + 1) % 256
