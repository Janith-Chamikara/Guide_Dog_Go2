"""RViz overlay for lidar_tracker's Kalman filter: gates, velocity, innovation, labels.

Runs on the laptop. Subscribes /lidar_tracker/tracks (PointCloud2, which a Foxy
robot and a Jazzy laptop share fine) and publishes /lidar_tracker_viz/markers
(MarkerArray) locally, shown by the "Kalman overlay" display in
rviz/tracking_kalman.rviz.
  Live, with the robot: source ~/go2_laptop/setup.bash; python3 kf_viz.py
  Replaying a bag: replay_rviz.sh starts it.
The covariance is rebuilt per track as in tracker.cpp (it only depends on the
time steps and on which scans paired the track), so the gate drawn is the one
the tracker used. The constants below must match lidar_tracker.yaml
(track_position_noise, track_accel_noise, track_velocity_decay_time,
track_initial_speed_std, track_gate, track_max_distance, track_still_*).
Still mode is not published, so it is worked out here as tracker.cpp does;
it can start a few scans late, as tracks are only published once confirmed.
By default only candidate tracks (person-shaped: what the LiDAR proposes for
the camera to confirm) are drawn: a standing figure in the ID colour, label,
gate, velocity and innovation. With
candidates_only:=false, moving tracks get them too and every other track is
labelled. All tracks are followed either way, so a track that becomes a
candidate gets the right gate at once.
Parameters: tracks_topic, markers_topic, banner, candidates_only.
"""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

R0, Q0, TAU, V0, GATE = 0.12 ** 2, 1.5 ** 2, 1.5, 1.0, 9.21
# track_max_distance: the gate never reaches further (m), even while coasting
MAX_DIST = 1.5
# Still mode: tracks that are not candidates, slower than STILL_SPEED (m/s)
# for STILL_TIME (s), use these position and acceleration noises instead
STILL_SPEED, STILL_TIME, R_STILL, Q_STILL = 0.2, 2.0, 0.06 ** 2, 0.05 ** 2
# The tracker's own colours (kPalette in lidar_tracker.cpp, by id % 12), so labels match the spheres
PALETTE = [tuple(((h >> sh) & 255) / 255.0 for sh in (16, 8, 0)) for h in (
    0xe6194b, 0x3cb44b, 0xffe119, 0x4363d8, 0xf58231, 0x911eb4,
    0x46f0f0, 0xf032e6, 0xbcf60c, 0xfabebe, 0x008080, 0xe6beff)]


def predict(P, dt, still=False):
    # tracker.cpp fades the velocity on every step, coasting or not
    a = math.exp(-dt / TAU)
    q = Q_STILL if still else Q0
    return [P[0] + 2 * dt * P[1] + dt * dt * P[2] + q * dt ** 3 / 3,
            a * (P[1] + dt * P[2]) + q * dt * dt / 2, a * a * P[2] + q * dt]


def update(P, still=False):
    s = P[0] + (R_STILL if still else R0)
    k0, k1 = P[0] / s, P[1] / s
    return [(1 - k0) * P[0], (1 - k0) * P[1], P[2] - k1 * P[1]], k0


def confirmed():
    # A track is published from its third detection at the earliest: its
    # start covariance after two more scans with a detection
    P = [R0, 0.0, V0 * V0]
    for _ in range(2):
        P, _ = update(predict(P, 0.1))
    return P


class KfViz(Node):
    def __init__(self):
        super().__init__('lidar_tracker_viz')
        # Topics and a banner text, so one overlay can run per tracker version
        tracks = self.declare_parameter('tracks_topic', '/lidar_tracker/tracks').value
        markers = self.declare_parameter('markers_topic', '/lidar_tracker_viz/markers').value
        self.banner = self.declare_parameter('banner', '').value
        # Draw only the person-shaped tracks the LiDAR proposes; false: all tracks
        self.candidates_only = self.declare_parameter('candidates_only', True).value
        self.pub = self.create_publisher(MarkerArray, markers, 10)
        self.create_subscription(PointCloud2, tracks, self.on_tracks, 10)
        self.state = {}  # id -> dict(P, t, x, y, vx, vy)
        self.last_t = None

    def color(self, tid, a=1.0):
        r, g, b = PALETTE[tid % len(PALETTE)]
        return ColorRGBA(r=r, g=g, b=b, a=a)

    def on_tracks(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_t is not None and (t < self.last_t or t - self.last_t > 2.0):
            self.state.clear()  # the bag looped
        self.last_t = t
        # The tracker renamed "person" to "candidate"; older builds still publish "person"
        flag = 'candidate' if any(f.name == 'candidate' for f in msg.fields) else 'person'
        names = ['x', 'y', 'z', 'id', 'vx', 'vy', 'state', flag, 'moving']
        tracks = point_cloud2.read_points(msg, field_names=tuple(names), skip_nans=True)
        out = MarkerArray()
        clear = Marker(); clear.action = Marker.DELETEALL; clear.header = msg.header
        out.markers.append(clear)
        if self.banner:
            # Banner next to the robot (the view follows base_link)
            b = Marker(); b.header.stamp = msg.header.stamp; b.header.frame_id = 'base_link'
            b.ns = 'banner'; b.id = 0; b.type = Marker.TEXT_VIEW_FACING; b.action = Marker.ADD
            b.pose.orientation.w = 1.0
            b.pose.position = Point(x=0.0, y=1.8, z=2.5)
            b.scale.z = 0.6
            b.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            b.text = self.banner
            out.markers.append(b)
        seen = set()
        mid = 0

        def marker(kind, ns):
            nonlocal mid
            m = Marker(); m.header = msg.header; m.ns = ns; m.id = mid; m.type = kind; m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            mid += 1
            return m

        for x, y, z, fid, vx, vy, st, candidate, moving in tracks:
            tid = int(fid); seen.add(tid)
            prev = self.state.get(tid)
            pred = None
            meas = None
            if prev is None:
                # Published from a detection on, so this scan's update is in already
                P, still, slow_since = confirmed(), False, None
            else:
                dt = t - prev['t']
                still, slow_since = prev['still'], prev['slow_since']
                P = predict(prev['P'], dt, still)
                pred = (prev['x'] + prev['vx'] * dt, prev['y'] + prev['vy'] * dt)
                if int(st) == 1:
                    P, k0 = update(P, still)
                    meas = (pred[0] + (x - pred[0]) / k0, pred[1] + (y - pred[1]) / k0)
            speed = math.hypot(vx, vy)
            if int(st) == 1:
                # As at the end of tracker.cpp's correct(), so only on a detection
                if speed < STILL_SPEED:
                    slow_since = t if slow_since is None else slow_since
                else:
                    slow_since = None
                still = candidate <= 0.5 and slow_since is not None and t - slow_since >= STILL_TIME
            self.state[tid] = dict(P=P, t=t, x=x, y=y, vx=vx, vy=vy, still=still, slow_since=slow_since)
            # The state above is kept for every track; only the drawing is filtered
            if self.candidates_only and candidate <= 0.5:
                continue
            active = candidate > 0.5 or moving > 0.5
            # 99 % gate for the next scan (dt 0.1 s), around the predicted position
            Pg = predict(P, 0.1, still)
            rg = min(math.sqrt(GATE * (Pg[0] + (R_STILL if still else R0))), MAX_DIST)
            col = self.color(tid)
            txt = marker(Marker.TEXT_VIEW_FACING, 'labels')
            txt.pose.position = Point(x=float(x), y=float(y), z=2.1 if active else 1.6)
            txt.scale.z = 0.22 if active else 0.14
            if active:
                # "Human-shaped candidate", not "person": only the camera can confirm a person
                flags = ', '.join(f for f, on in (('human-shaped candidate', candidate > 0.5),
                                                  ('moving', moving > 0.5), ('still', still),
                                                  ('coasting', int(st) == 2)) if on)
                txt.text = f'#{tid} {flags}\n{speed:.2f} m/s, gate {rg:.2f} m'
                txt.color = col
            else:
                txt.text = f'#{tid} still' if still else f'#{tid}'
                txt.color = ColorRGBA(r=0.6, g=0.6, b=0.6, a=0.8)
            out.markers.append(txt)
            if not active:
                continue
            # The track itself, in its ID colour like the tracker's own spheres
            # (that display shows every track, so tracking_kalman.rviz has it off)
            if candidate > 0.5:
                # A standing figure, a symbol and not to scale: body and head from
                # the floor (odom z = 0). See-through, so the dots below show.
                body = marker(Marker.CYLINDER, 'figure')
                body.pose.position = Point(x=float(x), y=float(y), z=0.65)
                body.scale.x = body.scale.y = 0.35
                body.scale.z = 1.3
                body.color = self.color(tid, 0.35)
                head = marker(Marker.SPHERE, 'figure')
                head.pose.position = Point(x=float(x), y=float(y), z=1.5)
                head.scale.x = head.scale.y = head.scale.z = 0.28
                head.color = self.color(tid, 0.6)
                out.markers += [body, head]
            else:
                sph = marker(Marker.SPHERE, 'track')
                sph.pose.position = Point(x=float(x), y=float(y), z=float(z))
                sph.scale.x = sph.scale.y = sph.scale.z = 0.3
                sph.color = col
                out.markers.append(sph)
            cx, cy = x + vx * 0.1, y + vy * 0.1
            ring = marker(Marker.LINE_STRIP, 'gate')
            ring.scale.x = 0.025 if int(st) == 1 else 0.05
            ring.color = self.color(tid, 0.9)
            ring.points = [Point(x=cx + rg * math.cos(a), y=cy + rg * math.sin(a), z=0.05)
                           for a in [i * 2 * math.pi / 48 for i in range(49)]]
            out.markers.append(ring)
            # Velocity: where the track will be in 1 s
            if speed > 0.05:
                arr = marker(Marker.ARROW, 'velocity')
                arr.points = [Point(x=float(x), y=float(y), z=0.1), Point(x=float(x + vx), y=float(y + vy), z=0.1)]
                arr.scale.x, arr.scale.y, arr.scale.z = 0.05, 0.12, 0.15
                arr.color = col
                out.markers.append(arr)
            # Innovation: prediction -> measurement (grey dot); the update lands on this line
            if meas is not None:
                ln = marker(Marker.LINE_LIST, 'innovation')
                ln.scale.x = 0.03
                ln.color = ColorRGBA(r=1.0, g=0.45, b=0.0, a=1.0)
                ln.points = [Point(x=float(pred[0]), y=float(pred[1]), z=0.15), Point(x=float(meas[0]), y=float(meas[1]), z=0.15)]
                out.markers.append(ln)
                dot = marker(Marker.SPHERE, 'measurement')
                dot.pose.position = Point(x=float(meas[0]), y=float(meas[1]), z=0.15)
                dot.scale.x = dot.scale.y = dot.scale.z = 0.1
                dot.color = ColorRGBA(r=0.5, g=0.5, b=0.5, a=1.0)
                out.markers.append(dot)
            if pred is not None:
                pd = marker(Marker.SPHERE, 'prediction')
                pd.pose.position = Point(x=float(pred[0]), y=float(pred[1]), z=0.15)
                pd.scale.x = pd.scale.y = pd.scale.z = 0.08
                pd.color = ColorRGBA(r=1.0, g=0.45, b=0.0, a=1.0)
                out.markers.append(pd)
        for gone in set(self.state) - seen:
            del self.state[gone]
        self.pub.publish(out)


def main():
    rclpy.init()
    node = KfViz()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
