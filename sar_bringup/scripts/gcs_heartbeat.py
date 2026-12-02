#!/usr/bin/env python3
"""
Sends a MAVLink GCS heartbeat to PX4 SITL so the "No connection to GCS"
preflight check passes. PX4's MAVLink GCS link listens on UDP 18570.
"""
from pymavlink import mavutil
import time
from typing import Any
import struct

conn = mavutil.mavlink_connection('udpout:localhost:18570', source_system=255)
mav: Any = getattr(conn, 'mav')

print('[gcs_heartbeat] Registering with PX4...')
for i in range(5):
    mav.heartbeat_send(
        mavutil.mavlink.MAV_TYPE_GCS,
        mavutil.mavlink.MAV_AUTOPILOT_INVALID,
        0, 0, 0,
    )
    time.sleep(1)

def int_param(value: int) -> float:
    return struct.unpack('<f', struct.pack('<i', value))[0]

def float_param(value: float) -> float:
    return float(value)

# GPS_MODE=True : GNSS aiding, baro height reference, EV fusion off (LIO runs passively).
#                 Baro as HGT_REF so a mid-flight GNSS cut does not swap the height reference.
# GPS_MODE=False: original EV-only configuration (LIO drives EKF2).
GPS_MODE = True

def set_int(name: bytes, value: int) -> None:
    mav.param_set_send(1, 1, name, int_param(value), mavutil.mavlink.MAV_PARAM_TYPE_INT32)
    time.sleep(0.5)

def set_float(name: bytes, value: float) -> None:
    mav.param_set_send(1, 1, name, float_param(value), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    time.sleep(0.5)

print(f'[gcs_heartbeat] Setting parameters (GPS_MODE={GPS_MODE})...')
if GPS_MODE:
    set_int(b'EKF2_GPS_CTRL', 7)   # lat/lon | alt | 3D vel
    set_int(b'EKF2_EV_CTRL', 0)    # EV off until GNSS cut ('G')
    set_int(b'EKF2_EV_QMIN', 0)    # Allow EV without quality gating
    set_int(b'EKF2_HGT_REF', 0)    # 0 = baro (survives GNSS cut cleanly)
    set_float(b'EKF2_EVP_GATE', 50.0)
    set_float(b'EKF2_EVV_GATE', 50.0)
else:
    set_int(b'EKF2_EV_CTRL', 3)
    set_int(b'EKF2_EV_QMIN', 0)
    set_int(b'EKF2_GPS_CTRL', 0)
    set_int(b'EKF2_HGT_REF', 2)
    set_float(b'EKF2_EVP_GATE', 50.0)
    set_float(b'EKF2_EVV_GATE', 50.0)
print('[gcs_heartbeat] Parameters sent.')

while True:
    mav.heartbeat_send(
        mavutil.mavlink.MAV_TYPE_GCS,
        mavutil.mavlink.MAV_AUTOPILOT_INVALID,
        0, 0, 0,
    )
    time.sleep(1)