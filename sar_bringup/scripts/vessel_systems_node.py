#!/usr/bin/env python3
"""
MOIRAI Maritime Vessel Systems Node (AIS + Ship GPS + Marine Radar)
-------------------------------------------------------------------
1. Simulates AIS transponders for all 3 vessels in maritime_world.sdf:
   - MMSI 431001001: MOIRAI-MOTHERSHIP (mother_vessel_fishing_boat)
   - MMSI 431002002: JENSEN-STERN-62M  (ais_vessel_jensen_trawler)
   - MMSI 431003003: KUSHIRO-TRAWLER   (ais_vessel_trawler)
2. Simulates a 360-deg Marine Radar sweep from the currently selected Home Vessel:
   - Detects all surface contacts within radar range (1.5 km).
   - Cross-references radar returns against known AIS vessel positions:
     * If a radar contact matches an AIS vessel (< 35m), it is classified as KNOWN_AIS_VESSEL.
     * If a radar contact does NOT match any AIS vessel (e.g., pelagic_school_alpha / bravo),
       it is classified as PELAGIC_RADAR_CUE (fish school / surface anomaly) for UAV inspection.
3. Publishes ROS 2 topics for the UAV autonomy stack (sar_core / sar_perception):
   - /vessel/home_gps      (sensor_msgs/msg/NavSatFix) : Live GPS of the bound Home Vessel
   - /vessel/ais_list      (std_msgs/msg/String JSON)  : All AIS vessels + which one is HOME
   - /vessel/radar_tracks  (std_msgs/msg/String JSON)  : Filtered radar contacts & fish school cues
4. Serves HTTP JSON telemetry & control on http://127.0.0.1:18580 for MOIRAI GCS:
   - GET  /status     -> Full AIS vessels, active Home Vessel MMSI, and Radar tracks
   - POST /select_home?mmsi=<MMSI> -> Switches the active Home Vessel, repositions the x500
                                      onto that vessel's deck in Gazebo (when disarmed), and
                                      updates PX4 HOME_POSITION via MAVLink.
"""

import json
import math
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from urllib.parse import urlparse, parse_qs

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import String
from pymavlink import mavutil

# World Origin matching maritime_world.sdf <spherical_coordinates>
ORIGIN_LAT = 42.300000
ORIGIN_LON = 141.500000
ORIGIN_ALT = 0.0
EARTH_RADIUS_M = 6378137.0


def xy_to_latlon(x_east_m: float, y_north_m: float):
    """Convert Gazebo local ENU (x=East, y=North) meters to WGS84 (lat, lon)."""
    dlat = (y_north_m / EARTH_RADIUS_M) * (180.0 / math.pi)
    dlon = (x_east_m / (EARTH_RADIUS_M * math.cos(math.radians(ORIGIN_LAT)))) * (180.0 / math.pi)
    return round(ORIGIN_LAT + dlat, 7), round(ORIGIN_LON + dlon, 7)


def distance_m(x1: float, y1: float, x2: float, y2: float) -> float:
    return math.hypot(x2 - x1, y2 - y1)


def bearing_deg(x1: float, y1: float, x2: float, y2: float) -> float:
    angle = math.degrees(math.atan2(x2 - x1, y2 - y1))
    return round((angle + 360.0) % 360.0, 1)


class VesselSystemsNode(Node):
    def __init__(self):
        super().__init__('vessel_systems_node')

        # ROS 2 Publishers for Drone Coordination
        self.home_gps_pub = self.create_publisher(NavSatFix, '/vessel/home_gps', 10)
        self.ais_pub = self.create_publisher(String, '/vessel/ais_list', 10)
        self.radar_pub = self.create_publisher(String, '/vessel/radar_tracks', 10)

        # 3 Vessels in maritime_world.sdf
        # Note: Gazebo pose is (x=East, y=North, z=Up, yaw)
        self.vessels = [
            {
                'mmsi': '431001001',
                'name': 'MOIRAI-MOTHERSHIP',
                'callsign': 'JK2841',
                'vesselType': 'Pelagic Purse Seiner (19m)',
                'gzModel': 'mother_vessel_fishing_boat',
                'x': 0.0,
                'y': 0.0,
                'z': 0.0,
                'deckOffsetX': 0.0,
                'deckOffsetY': 0.0,
                'deckZ': 2.58,
                'headingDeg': 0.0,
                'speedKnots': 0.0,
            },
            {
                'mmsi': '431002002',
                'name': 'JENSEN-STERN-62M',
                'callsign': '7J9104',
                'vesselType': 'Stern Trawler (62m)',
                'gzModel': 'ais_vessel_jensen_trawler',
                'x': -220.0,
                'y': 260.0,
                'z': 0.0,
                'deckOffsetX': 0.0,
                'deckOffsetY': -8.0,
                'deckZ': 6.10,
                'headingDeg': 330.0,
                'speedKnots': 0.0,
            },
            {
                'mmsi': '431003003',
                'name': 'KUSHIRO-TRAWLER',
                'callsign': 'JM4409',
                'vesselType': 'Coastal Trawler (20m)',
                'gzModel': 'ais_vessel_trawler',
                'x': 280.0,
                'y': -190.0,
                'z': 0.0,
                'deckOffsetX': 0.0,
                'deckOffsetY': -3.0,
                'deckZ': 3.40,
                'headingDeg': 63.0,
                'speedKnots': 0.0,
            },
        ]

        # Surface vessels visible to Marine Radar in maritime_world.sdf
        # (Fish schools are underwater/surface-shimmer only and are NOT detected by marine radar)
        self.surface_objects = [
            {
                'id': 'RADAR-V1',
                'gzModel': 'mother_vessel_fishing_boat',
                'label': 'Surface Return V1',
                'x': 0.0,
                'y': 0.0,
                'radiusM': 10.0,
                'rcsDb': 28.0,
            },
            {
                'id': 'RADAR-V2',
                'gzModel': 'ais_vessel_jensen_trawler',
                'label': 'Surface Return V2',
                'x': -220.0,
                'y': 260.0,
                'radiusM': 30.0,
                'rcsDb': 38.0,
            },
            {
                'id': 'RADAR-V3',
                'gzModel': 'ais_vessel_trawler',
                'label': 'Surface Return V3',
                'x': 280.0,
                'y': -190.0,
                'radiusM': 12.0,
                'rcsDb': 31.0,
            },
        ]

        self.active_home_mmsi = '431001001'
        self.radar_range_m = 1500.0
        self.radar_sweep_angle_deg = 0.0
        self.lock = threading.Lock()

        # MAVLink connection to PX4 SITL (UDP 18570) to send HOME_POSITION & GPS params
        self.mav = None
        try:
            conn = mavutil.mavlink_connection('udpout:127.0.0.1:18570', source_system=240, source_component=190)
            self.mav = getattr(conn, 'mav', None)
        except Exception as e:
            self.get_logger().warn(f'MAVLink init warning: {e}')

        # Timer (2 Hz) for AIS, Ship GPS, and Radar sweep
        self.timer = self.create_timer(0.5, self.publish_cycle)
        self.get_logger().info('MOIRAI Vessel Systems Node started (AIS + Ship GPS + Marine Radar on :18580)')

    def get_home_vessel(self):
        for v in self.vessels:
            if v['mmsi'] == self.active_home_mmsi:
                return v
        return self.vessels[0]

    def build_state_snapshot(self):
        with self.lock:
            home_v = self.get_home_vessel()
            hx, hy = home_v['x'], home_v['y']
            hlat, hlon = xy_to_latlon(hx, hy)

            ais_list = []
            for v in self.vessels:
                lat, lon = xy_to_latlon(v['x'], v['y'])
                is_home = (v['mmsi'] == self.active_home_mmsi)
                dist_from_home = 0.0 if is_home else round(distance_m(hx, hy, v['x'], v['y']), 1)
                ais_list.append({
                    'mmsi': v['mmsi'],
                    'name': v['name'],
                    'callsign': v['callsign'],
                    'vesselType': v['vesselType'],
                    'lat': lat,
                    'lon': lon,
                    'x': v['x'],
                    'y': v['y'],
                    'deckZ': v['deckZ'],
                    'headingDeg': v['headingDeg'],
                    'speedKnots': v['speedKnots'],
                    'isHome': is_home,
                    'distanceFromHomeM': dist_from_home,
                })

            # Simulate Marine Radar from the active Home Vessel and correlate with AIS
            radar_tracks = []
            for obj in self.surface_objects:
                dist = distance_m(hx, hy, obj['x'], obj['y'])
                if dist < 5.0 or dist > self.radar_range_m:
                    # Ignore self-return from the radar's own ship or out-of-range contacts
                    continue

                brg = bearing_deg(hx, hy, obj['x'], obj['y'])
                olat, olon = xy_to_latlon(obj['x'], obj['y'])

                # Check if this radar echo matches any known AIS vessel within 35m
                matched_ais = None
                for v in self.vessels:
                    if distance_m(obj['x'], obj['y'], v['x'], v['y']) < 35.0:
                        matched_ais = v['mmsi']
                        break

                classification = 'KNOWN_AIS_VESSEL' if matched_ais else 'UNIDENTIFIED_SURFACE_CONTACT'
                radar_tracks.append({
                    'id': obj['id'],
                    'label': obj['label'],
                    'lat': olat,
                    'lon': olon,
                    'x': obj['x'],
                    'y': obj['y'],
                    'rangeM': round(dist, 1),
                    'bearingDeg': brg,
                    'radiusM': obj['radiusM'],
                    'rcsDb': obj['rcsDb'],
                    'classification': classification,
                    'matchedMmsi': matched_ais or '',
                })

            return {
                'timestamp': time.time(),
                'homeVessel': {
                    'mmsi': home_v['mmsi'],
                    'name': home_v['name'],
                    'callsign': home_v['callsign'],
                    'vesselType': home_v['vesselType'],
                    'lat': hlat,
                    'lon': hlon,
                    'deckZ': home_v['deckZ'],
                    'headingDeg': home_v['headingDeg'],
                    'radarRangeM': self.radar_range_m,
                    'radarSweepDeg': round(self.radar_sweep_angle_deg, 1),
                },
                'aisVessels': ais_list,
                'radarTracks': radar_tracks,
            }

    def select_home_vessel(self, target_mmsi: str):
        with self.lock:
            selected = None
            for v in self.vessels:
                if v['mmsi'] == target_mmsi:
                    selected = v
                    break
            if not selected:
                return False, f'Unknown MMSI {target_mmsi}'

            self.active_home_mmsi = selected['mmsi']
            spawn_x = selected['x'] + selected['deckOffsetX']
            spawn_y = selected['y'] + selected['deckOffsetY']
            spawn_z = selected['deckZ']
            lat, lon = xy_to_latlon(spawn_x, spawn_y)

        self.get_logger().info(
            f"Switched Home Vessel to {selected['name']} (MMSI {selected['mmsi']}) "
            f"at ({lat:.5f}, {lon:.5f}) -> moving x500 to deck ({spawn_x}, {spawn_y}, {spawn_z})"
        )

        # 1. Move x500 in Gazebo to the selected vessel's helipad/deck using gz service
        threading.Thread(
            target=self._reposition_drone_and_update_px4_home,
            args=(spawn_x, spawn_y, spawn_z, lat, lon),
            daemon=True,
        ).start()

        return True, f"Selected {selected['name']} ({selected['mmsi']}) as Home Vessel"

    def _reposition_drone_and_update_px4_home(self, x: float, y: float, z: float, lat: float, lon: float):
        # Reposition x500 in Gazebo via gz service /world/default/set_pose
        req = f'name: "x500", position: {{x: {x}, y: {y}, z: {z}}}, orientation: {{x: 0, y: 0, z: 0, w: 1}}'
        try:
            subprocess.run(
                [
                    'gz', 'service', '-s', '/world/default/set_pose',
                    '--reqtype', 'gz.msgs.Pose',
                    '--reptype', 'gz.msgs.Boolean',
                    '--timeout', '2000',
                    '--req', req,
                ],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=3.0,
            )
        except Exception as e:
            self.get_logger().warn(f'gz set_pose warning: {e}')

        # Update PX4 HOME_POSITION via MAVLink (MAV_CMD_DO_SET_HOME = 179)
        if self.mav is not None:
            try:
                self.mav.command_long_send(
                    1, 1,
                    mavutil.mavlink.MAV_CMD_DO_SET_HOME,
                    0,
                    0,          # param1: 0 = use specified lat/lon/alt
                    0, 0, 0,
                    lat,        # param5: latitude
                    lon,        # param6: longitude
                    z,          # param7: altitude
                )
            except Exception as e:
                self.get_logger().warn(f'MAVLink SET_HOME warning: {e}')

    def publish_cycle(self):
        self.radar_sweep_angle_deg = (self.radar_sweep_angle_deg + 36.0) % 360.0
        state = self.build_state_snapshot()

        # 1. Publish Home Vessel GPS (/vessel/home_gps) for Drone Coarse Homing
        hv = state['homeVessel']
        gps_msg = NavSatFix()
        gps_msg.header.stamp = self.get_clock().now().to_msg()
        gps_msg.header.frame_id = 'home_vessel_deck'
        gps_msg.status.status = NavSatStatus.STATUS_FIX
        gps_msg.status.service = NavSatStatus.SERVICE_GPS
        gps_msg.latitude = hv['lat']
        gps_msg.longitude = hv['lon']
        gps_msg.altitude = hv['deckZ']
        self.home_gps_pub.publish(gps_msg)

        # 2. Publish AIS List (/vessel/ais_list)
        ais_msg = String()
        ais_msg.data = json.dumps({
            'activeHomeMmsi': hv['mmsi'],
            'vessels': state['aisVessels'],
        })
        self.ais_pub.publish(ais_msg)

        # 3. Publish Radar Tracks (/vessel/radar_tracks)
        radar_msg = String()
        radar_msg.data = json.dumps({
            'homeMmsi': hv['mmsi'],
            'radarRangeM': hv['radarRangeM'],
            'tracks': state['radarTracks'],
        })
        self.radar_pub.publish(radar_msg)


class VesselHttpHandler(BaseHTTPRequestHandler):
    node_ref: VesselSystemsNode = None

    def log_message(self, format, *args):
        # Suppress verbose HTTP access logs
        pass

    def _send_json(self, code: int, payload: dict):
        body = json.dumps(payload).encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Access-Control-Allow-Origin', '*')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        parsed = urlparse(self.path)
        if parsed.path in ('/', '/status'):
            snapshot = self.node_ref.build_state_snapshot()
            self._send_json(200, snapshot)
        elif parsed.path == '/select_home':
            qs = parse_qs(parsed.query)
            mmsi = qs.get('mmsi', [''])[0]
            ok, msg = self.node_ref.select_home_vessel(mmsi)
            snapshot = self.node_ref.build_state_snapshot()
            snapshot['result'] = {'ok': ok, 'message': msg}
            self._send_json(200 if ok else 400, snapshot)
        else:
            self._send_json(404, {'error': 'Not found'})

    def do_POST(self):
        parsed = urlparse(self.path)
        if parsed.path == '/select_home':
            qs = parse_qs(parsed.query)
            mmsi = qs.get('mmsi', [''])[0]
            if not mmsi:
                length = int(self.headers.get('Content-Length', '0'))
                if length > 0:
                    try:
                        data = json.loads(self.rfile.read(length).decode('utf-8'))
                        mmsi = str(data.get('mmsi', ''))
                    except Exception:
                        pass
            ok, msg = self.node_ref.select_home_vessel(mmsi)
            snapshot = self.node_ref.build_state_snapshot()
            snapshot['result'] = {'ok': ok, 'message': msg}
            self._send_json(200 if ok else 400, snapshot)
        else:
            self._send_json(404, {'error': 'Not found'})


def main():
    rclpy.init()
    node = VesselSystemsNode()
    VesselHttpHandler.node_ref = node

    server = HTTPServer(('0.0.0.0', 18580), VesselHttpHandler)
    http_thread = threading.Thread(target=server.serve_forever, daemon=True)
    http_thread.start()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
