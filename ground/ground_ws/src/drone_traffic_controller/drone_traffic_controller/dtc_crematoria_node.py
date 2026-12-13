import os, json, math, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String, ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray
from ground_system_msgs.msg import SwarmObs
from cslam_common_interfaces.msg import PoseGraph
from drone_traffic_controller.dtc_controller_node import gps_to_enu

# Swarm-SLAM demo for WORLD=crematoria with 3 quads flying at the same time, each mapping part of the cave: Swarm-SLAM merges their maps into Drone 1's
# A drone flies to a waypoint only when no other drone is at it or flying to it (it takes off only when its first waypoint is free),
# and the entrance (takeoff area, cave mouth, junction) is used in one direction at a time, coming back one drone at a time
# Waypoints are East, North (m) from Drone 1's home and altitude (m) above the takeoff point, at least 1 m from the cave walls (as in crematoria.yaml)
TO_SOUTH = [(20.5, -0.5, 3.6), (22.5, -2.5, 4.3), (24.5, -4.5, 4.9)] # Cave mouth, around the junction's pillar
SOUTH = [(25.5, -11.5, 5.1), (25.5, -14.0, 4.2), (25.5, -19.5, 1.3), (25.5, -24.0, -0.8), (25.5, -31.5, -2.5), (25.5, -34.0, -4.1), (26.5, -41.5, -5.7)] # Down the first ramp (not the second: a copy of the first, Swarm-SLAM would take them for the same place)
TO_NORTH = [(20.5, -0.5, 3.6)] # Cave mouth
NORTH = [(24.0, 10.0, 4.5), (22.5, 18.0, 6.0), (22.5, 25.0, 6.0), (23.5, 36.0, 4.5)] # West of and above the boulder
NORTH_FAR = [(23.5, 40.5, 6.0), (22.0, 45.0, 8.0), (22.0, 49.0, 8.5), (25.0, 62.0, 5.5), (25.0, 87.0, 5.0), (23.0, 97.0, 5.0)] # Over the rock in the middle of the tunnel
ROUTES = { # Drone ID: (description, waypoints in the entrance, waypoints in the drone's branch), flown out and back
    1: ('down the south branch', TO_SOUTH, SOUTH),
    2: ('up the north branch', TO_NORTH, NORTH + NORTH_FAR),
    3: ('up the north branch behind Drone 2, turning back first so they never meet head-on', TO_NORTH, NORTH),
}
TAKEOFF_ALT = 2.5 # m, also the altitude to fly home and land
SPEED = 2.0 # m/s
REACH_XY, REACH_Z = 1.0, 0.4 # m, tolerances to reach a waypoint
MAX_TRACK_AGE_SEC = 2.0 # A drone's next step waits for a fresher track

class DTCCrematoria(Node):
    def __init__(self):
        super().__init__('dtc_crematoria')
        self.pub = self.create_publisher(String, '/dtc_commands', 10)
        self.labels_pub = self.create_publisher(MarkerArray, '/dtc_labels', 10) # Drone names at their tracked positions, for the Ground's Swarm-SLAM RViz
        self.sub = self.create_subscription(SwarmObs, '/tracks', self.track_cb, qos_profile_sensor_data)
        self.pose_graph_sub = self.create_subscription(PoseGraph, '/cslam/viz/pose_graph', self.pose_graph_cb, 10)
        self.markers_sub = self.create_subscription(MarkerArray, '/cslam/viz/pose_graph_markers', self.markers_cb, 10)
        self.timer = self.create_timer(1.0, self.loop)
        quad_ids = [int(i) for i in os.environ.get('QUAD_IDS', '1').split(',') if i]
        self.drones = {did: {'home': None, 'curr': None, 'alt': 0.0, 'track_age': math.inf, 'seen': None, 'steps': [], 'i': 0, 'sent': None, 'holds': set(), 'waiting': None}
                       for did in quad_ids if did in ROUTES}
        self.ref = None # Drone 1's home (latitude, longitude)
        self.maps = {} # Drone ID -> ID of the drone whose map it is merged into (Swarm-SLAM's origin_robot_id)
        self.colors = {} # Drone ID -> color of its keyframes in the Swarm-SLAM RViz (cslam_visualization picks them at random)
        self.get_logger().info(f"DTC crematoria active. Waiting for tracks from drones: {list(self.drones)}")

    def track_cb(self, msg):
        for t in msg.tracks:
            if t.id in self.drones:
                self.drones[t.id]['curr'] = (t.latitude_deg, t.longitude_deg)
                self.drones[t.id]['alt'] = t.altitude_m
                self.drones[t.id]['track_age'] = t.time_since_last_update_s
                self.drones[t.id]['seen'] = self.get_clock().now()

    def pose_graph_cb(self, msg): # Each drone's Swarm-SLAM pose graph, every 5 s
        if self.maps.get(msg.robot_id, msg.robot_id) != msg.origin_robot_id:
            self.get_logger().info(f"Swarm-SLAM: Drone {msg.robot_id}'s map merged into Drone {msg.origin_robot_id}'s ({len(msg.values)} keyframes)")
        self.maps[msg.robot_id] = msg.origin_robot_id

    def markers_cb(self, msg): # cslam_visualization's markers, the keyframes of drone N are in namespace 'poses' with ID N
        for m in msg.markers:
            if m.ns == 'poses':
                self.colors[m.id] = m.color

    def send_cmd(self, drone_id, action, **kwargs):
        payload = {"drone_id": drone_id, "action": action}
        payload.update(kwargs)
        self.pub.publish(String(data=json.dumps(payload)))

    def enu(self, d): # East, North (m) from Drone 1's home, altitude (m) above the drone's home
        e, n = gps_to_enu(d['curr'][0], d['curr'][1], *self.ref)
        return e, n, d['alt'] - d['home'][2]

    def fresh(self, d): # Track age, including the time since it was received
        return d['seen'] is not None and d['track_age'] + (self.get_clock().now() - d['seen']).nanoseconds * 1e-9 < MAX_TRACK_AGE_SEC

    def finished(self, did): # Flown its route and landed
        return self.drones[did]['i'] == len(self.drones[did]['steps'])

    def phase(self, did): # Phase of the drone's last started step ('out', 'branch', 'back'), None on the ground
        d = self.drones[did]
        started = d['i'] if d['sent'] is not None else d['i'] - 1
        return d['steps'][started][2] if started >= 0 and not self.finished(did) else None

    def plan(self, did): # Steps: (action, waypoint, phase), phases 'out' and 'back' are through the entrance
        _, entrance, branch = ROUTES[did]
        home_e, home_n = gps_to_enu(self.drones[did]['home'][0], self.drones[did]['home'][1], *self.ref)
        home = (round(home_e, 1), round(home_n, 1), TAKEOFF_ALT)
        return ([('takeoff', entrance[0], 'out'), ('set_speed', entrance[0], 'out')] + [('reposition', p, 'out') for p in entrance + branch[:1]]
                + [('reposition', p, 'branch') for p in branch[1:] + branch[-2::-1]]
                + [('reposition', p, 'back') for p in entrance[::-1]] + [('home', home, 'back'), ('land', home, 'back')])

    def blocker(self, did, action, waypoint, phase): # Why this step has to wait for another drone, if it does
        for oid in self.drones:
            if oid == did:
                continue
            if waypoint in self.drones[oid]['holds']:
                return f"Drone {oid} to clear {waypoint}"
            if action == 'takeoff' and self.phase(oid) == 'back':
                return f"Drone {oid} to land"
            if phase == 'back' and self.phase(did) != 'back' and self.phase(oid) in ('out', 'back'):
                return f"Drone {oid} to leave the entrance"
        return None

    def command(self, did, action, waypoint):
        d = self.drones[did]
        if action in ('reposition', 'home'):
            home_e, home_n = gps_to_enu(d['home'][0], d['home'][1], *self.ref)
            self.send_cmd(did, 'reposition', east=waypoint[0] - home_e, north=waypoint[1] - home_n, alt=waypoint[2])
        elif action == 'set_speed':
            self.send_cmd(did, action, speed=SPEED)
        else: # 'takeoff' or 'land' (dtc_client's default altitude is 40 m)
            self.send_cmd(did, action, alt=TAKEOFF_ALT)
        d['sent'] = self.get_clock().now()

    def done(self, d, action, waypoint):
        e, n, z = self.enu(d)
        if action == 'takeoff':
            return z > TAKEOFF_ALT - REACH_Z
        if action == 'set_speed': # dtc_client runs only the latest command: give it 3 s before the next one
            return (self.get_clock().now() - d['sent']).nanoseconds * 1e-9 > 3.0
        if action in ('reposition', 'home'):
            return math.hypot(e - waypoint[0], n - waypoint[1]) < REACH_XY and abs(z - waypoint[2]) < REACH_Z
        return z < 0.3 # 'land'

    def loop(self):
        if self.ref is None: # Lock the homes once every drone is tracked
            if all(self.fresh(d) for d in self.drones.values()):
                for d in self.drones.values():
                    d['home'] = (d['curr'][0], d['curr'][1], d['alt'])
                self.ref = self.drones[min(self.drones)]['home'][:2]
                for did, d in self.drones.items():
                    d['steps'] = self.plan(did)
                    self.get_logger().info(f"Drone {did} will fly {ROUTES[did][0]}")
            return
        for did, d in self.drones.items(): # In QUAD_IDS order: Drone 1 takes off first
            if not self.finished(did) and self.fresh(d):
                self.step(did, d)
        self.publish_labels()

    def step(self, did, d):
        action, waypoint, phase = d['steps'][d['i']]
        progress = f"step {d['i'] + 1}/{len(d['steps'])}, {action}" + (f" to {waypoint}" if action == 'reposition' else "")
        if d['sent'] is None: # Start the step, unless it has to wait for another drone
            reason = self.blocker(did, action, waypoint, phase)
            if reason:
                if reason != d['waiting']:
                    self.get_logger().info(f"Drone {did}: waiting for {reason} ({progress})")
                d['waiting'] = reason
                return
            self.get_logger().info(f"Drone {did}: {progress}")
            d['waiting'] = None
            d['holds'].add(waypoint)
            if action == 'takeoff': # PX4Interface saves its home when the takeoff starts: use the same
                d['home'] = (d['curr'][0], d['curr'][1], d['alt'])
            self.command(did, action, waypoint)
        elif self.done(d, action, waypoint):
            if action in ('reposition', 'home'):
                d['holds'] = {waypoint} # Frees the waypoint it came from
            d['i'], d['sent'] = d['i'] + 1, None
            if self.finished(did):
                d['holds'] = set()
                self.get_logger().info(f"Drone {did}: landed")
        elif (self.get_clock().now() - d['sent']).nanoseconds * 1e-9 > 10.0: # Re-send the command every 10 s until done
            self.get_logger().info(f"Drone {did}: re-sending {progress}")
            self.command(did, action, waypoint)

    def publish_labels(self):
        labels = MarkerArray()
        for did, d in self.drones.items():
            e, n, z = self.enu(d)
            m = Marker(type=Marker.TEXT_VIEW_FACING, id=did, text=f"Drone {did}")
            m.header.frame_id = 'robot1_map' # Swarm-SLAM's map, from Drone 1's first keyframe (its home)
            m.pose.position.x, m.pose.position.y, m.pose.position.z = e, n, z + 10.0 # Above the cave's ceiling
            m.scale.z = 5.0 # Text height (m)
            m.color = self.colors.get(did, ColorRGBA(a=1.0)) # Black until the drone's keyframes are drawn
            labels.markers.append(m)
        self.labels_pub.publish(labels)

def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(DTCCrematoria())
    rclpy.shutdown()

if __name__ == '__main__':
    main()
