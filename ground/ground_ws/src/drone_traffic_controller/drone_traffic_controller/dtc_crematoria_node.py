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
# Waypoints are East, North (m) from Drone 1's home and altitude (m) above the drone's takeoff point, at least 1 m from the cave walls (as in crematoria.yaml)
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
TAKEOFF_ALT, SPEED = 2.5, 2.0 # m (also the altitude to fly home and land), m/s
REACH = 1.0 # m, distance at which a waypoint is reached
MAX_TRACK_AGE_SEC, RESEND_SEC = 2.0, 10.0 # A drone's next step waits for a fresher track, a command is re-sent until its step is done

class Drone:
    def __init__(self):
        self.pos, self.stamp, self.home = None, -math.inf, None # East, North (m) from Drone 1's home, altitude (m), and time of the latest track
        self.steps, self.i, self.sent = [], 0, None # Steps (action, waypoint, phase), current step, time its command was sent (None until started)
        self.phase, self.holds, self.waiting = None, set(), None # Phase of the last started step (None on the ground), waypoints held, why it waits

class DTCCrematoria(Node):
    def __init__(self):
        super().__init__('dtc_crematoria')
        self.pub = self.create_publisher(String, '/dtc_commands', 10)
        self.labels_pub = self.create_publisher(MarkerArray, '/dtc_labels', 10) # Drone names for the Ground's Swarm-SLAM RViz
        self.create_subscription(SwarmObs, '/tracks', self.track_cb, qos_profile_sensor_data)
        self.create_subscription(PoseGraph, '/cslam/viz/pose_graph', self.pose_graph_cb, 10)
        self.create_subscription(MarkerArray, '/cslam/viz/pose_graph_markers', self.markers_cb, 10)
        self.create_timer(1.0, self.loop)
        quad_ids = [int(i) for i in os.environ.get('QUAD_IDS', '1').split(',') if i]
        self.drones = {did: Drone() for did in quad_ids if did in ROUTES}
        self.ref, self.planned = None, False # Drone 1's home (latitude, longitude), routes planned
        self.maps, self.colors = {}, {} # Drone ID -> ID of the drone whose map it is merged into, color of its keyframes in the Swarm-SLAM RViz
        self.get_logger().info(f"DTC crematoria active. Waiting for tracks from drones: {list(self.drones)}")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def track_cb(self, msg):
        for t in msg.tracks:
            if self.ref is None and t.id == min(self.drones): # Drone 1's first track, on the ground
                self.ref = (t.latitude_deg, t.longitude_deg)
            if self.ref is not None and t.id in self.drones:
                d = self.drones[t.id]
                d.pos, d.stamp = (*gps_to_enu(t.latitude_deg, t.longitude_deg, *self.ref), t.altitude_m), self.now() - t.time_since_last_update_s

    def pose_graph_cb(self, msg): # Each drone's Swarm-SLAM pose graph (publishing_period_ms)
        if self.maps.get(msg.robot_id, msg.robot_id) != msg.origin_robot_id:
            self.get_logger().info(f"Swarm-SLAM: Drone {msg.robot_id}'s map merged into Drone {msg.origin_robot_id}'s ({len(msg.values)} keyframes)")
        self.maps[msg.robot_id] = msg.origin_robot_id

    def markers_cb(self, msg): # cslam_visualization's markers, the keyframes of drone N are in namespace 'poses' with ID N
        self.colors.update({m.id: m.color for m in msg.markers if m.ns == 'poses'})

    def fresh(self, d):
        return self.now() - d.stamp < MAX_TRACK_AGE_SEC

    def plan(self, did, home): # Steps (action, waypoint, phase), phases 'out' and 'back' are through the entrance
        _, entrance, branch = ROUTES[did]
        home = (round(home[0], 1), round(home[1], 1), TAKEOFF_ALT)
        return ([('takeoff', entrance[0], 'out'), ('set_speed', entrance[0], 'out')] + [('reposition', p, 'out') for p in entrance + branch[:1]]
                + [('reposition', p, 'branch') for p in branch[1:] + branch[-2::-1]]
                + [('reposition', p, 'back') for p in entrance[::-1] + [home]] + [('land', home, 'back')])

    def blocker(self, d, action, waypoint, phase): # Why this step has to wait for another drone, if it does
        for oid, o in self.drones.items():
            if o is d:
                continue
            if waypoint in o.holds:
                return f"Drone {oid} to clear {waypoint}"
            if action == 'takeoff' and o.phase == 'back':
                return f"Drone {oid} to land"
            if phase == 'back' and d.phase != 'back' and o.phase in ('out', 'back'):
                return f"Drone {oid} to leave the entrance"
        return None

    def command(self, did, d, action, waypoint):
        cmd = {"drone_id": did, "action": action}
        if action == 'reposition': # East, North from the drone's home
            cmd.update(east=waypoint[0] - d.home[0], north=waypoint[1] - d.home[1], alt=waypoint[2])
        elif action == 'set_speed':
            cmd.update(speed=SPEED)
        else: # 'takeoff' or 'land' (dtc_client's default altitude is 40 m)
            cmd.update(alt=TAKEOFF_ALT)
        self.pub.publish(String(data=json.dumps(cmd)))
        d.sent = self.now()

    def done(self, d, action, waypoint):
        e, n, z = d.pos[0], d.pos[1], d.pos[2] - d.home[2]
        if action == 'takeoff': # As px4_interface's mc_takeoff_completed_ratio: from there it accepts set_speed
            return z > 0.9 * TAKEOFF_ALT
        if action == 'set_speed': # dtc_client runs only the latest command: give it 3 s before the next one
            return self.now() - d.sent > 3.0
        if action == 'reposition':
            return math.dist((e, n, z), waypoint) < REACH
        return z < 0.3 # 'land'

    def loop(self):
        if not self.planned: # Plan the routes from the homes once every drone is tracked
            if not all(self.fresh(d) for d in self.drones.values()):
                return
            for did, d in self.drones.items():
                d.home, d.steps = d.pos, self.plan(did, d.pos)
                self.get_logger().info(f"Drone {did} will fly {ROUTES[did][0]}")
            self.planned = True
        for did, d in self.drones.items(): # In QUAD_IDS order: Drone 1 takes off first
            if d.i < len(d.steps) and self.fresh(d):
                self.step(did, d)
        self.publish_labels()

    def step(self, did, d):
        action, waypoint, phase = d.steps[d.i]
        progress = f"step {d.i + 1}/{len(d.steps)}, {action}" + (f" to {waypoint}" if action == 'reposition' else "")
        if d.sent is None: # Start the step, unless it has to wait for another drone
            reason = self.blocker(d, action, waypoint, phase)
            if reason:
                if reason != d.waiting:
                    self.get_logger().info(f"Drone {did}: waiting for {reason} ({progress})")
                d.waiting = reason
                return
            self.get_logger().info(f"Drone {did}: {progress}")
            d.waiting, d.phase = None, phase
            d.holds.add(waypoint)
            if action == 'takeoff': # PX4Interface saves its home when the takeoff starts: use the same
                d.home = d.pos
            self.command(did, d, action, waypoint)
        elif self.done(d, action, waypoint):
            d.i, d.sent = d.i + 1, None
            d.holds = {waypoint} # Frees the waypoint it came from
            if d.i == len(d.steps):
                d.phase, d.holds = None, set()
                self.get_logger().info(f"Drone {did}: landed")
        elif self.now() - d.sent > RESEND_SEC:
            self.get_logger().info(f"Drone {did}: re-sending {progress}")
            self.command(did, d, action, waypoint)

    def publish_labels(self): # Drone names above their tracked positions, in the color of their keyframes (black until drawn)
        labels = MarkerArray()
        for did, d in self.drones.items():
            m = Marker(type=Marker.TEXT_VIEW_FACING, id=did, text=f"Drone {did}", color=self.colors.get(did, ColorRGBA(a=1.0)))
            m.header.frame_id = 'robot1_map' # Swarm-SLAM's map, from Drone 1's first keyframe (its home)
            m.pose.position.x, m.pose.position.y, m.pose.position.z = d.pos[0], d.pos[1], d.pos[2] - d.home[2] + 10.0 # Above the cave's ceiling
            m.scale.z = 5.0 # Text height (m)
            labels.markers.append(m)
        self.labels_pub.publish(labels)

def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(DTCCrematoria())
    rclpy.shutdown()

if __name__ == '__main__':
    main()
