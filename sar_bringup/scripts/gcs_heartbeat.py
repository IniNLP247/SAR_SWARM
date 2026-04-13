#!/usr/bin/env python3
"""
Sends a MAVLink GCS heartbeat to PX4 SITL so the "No connection to GCS"
preflight check passes. PX4's MAVLink GCS link listens on UDP 18570.
"""
from pymavlink import mavutil
import time

mav = mavutil.mavlink_connection('udpout:localhost:18570', source_system=255)

print('[gcs_heartbeat] Sending GCS heartbeat to PX4 on udp:18570')
while True:
    mav.mav.heartbeat_send(
        mavutil.mavlink.MAV_TYPE_GCS,
        mavutil.mavlink.MAV_AUTOPILOT_INVALID,
        0, 0, 0,
    )
    time.sleep(1)
