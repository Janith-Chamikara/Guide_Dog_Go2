"""Maps a world with the simulated LiDAR, as a robot maps a floor.

The rig (no people) is put at viewpoints over the floor; at each, the points
0.5-1.0 m above the floor (the tracker's map-match band) mark occupied
cells and the rays to them free cells. Viewpoints come from known free
space (`visit`) or from frontier exploration starting at a seed point inside
a region (`explore`), for buildings that come without a map. Gazebo is
driven over gz-transport directly: the rig is moved with pose commands to
the TrajectoryMover plugin, and the clouds are read from /lidar/points.
"""

import math
import os
import queue
import signal
import subprocess
import time

import numpy as np
from scipy import ndimage

from . import sdf
from .geometry import Grid

BAND = (0.5, 1.0)
POSE_TOPIC = '/sim_eval/set_pose'


class Accumulator:
    def __init__(self, bounds, res=0.05):
        xmin, ymin, xmax, ymax = bounds
        self.grid = Grid(xmin, ymin, xmax, ymax, res)
        self.hits = np.zeros(self.grid.shape, np.int32)
        self.seen = np.zeros(self.grid.shape, np.int32)
        self.clouds = 0

    def add(self, xyz, pose):
        """xyz: points in the LiDAR frame; pose: rig (x, y, yaw), level."""
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        lx = x + c * sdf.LIDAR_XYZ[0]
        ly = y + s * sdf.LIDAR_XYZ[0]
        lz = sdf.BASE_HEIGHT + sdf.LIDAR_XYZ[2]
        wz = xyz[:, 2] + lz
        band = (wz > BAND[0]) & (wz < BAND[1])
        px = lx + c * xyz[band, 0] - s * xyz[band, 1]
        py = ly + s * xyz[band, 0] + c * xyz[band, 1]
        g = self.grid
        r = ((py - g.y0) / g.res).astype(int)
        cc = ((px - g.x0) / g.res).astype(int)
        ok = (r >= 0) & (r < g.ny) & (cc >= 0) & (cc < g.nx)
        np.add.at(self.hits, (r[ok], cc[ok]), 1)
        # Free along each ray, up to a cell before the hit
        d = np.hypot(px - lx, py - ly)
        if len(d):
            n = max(2, int(d.max() / (g.res * 0.5)) + 1)
            f = np.linspace(0.0, 1.0, n)[None, :]
            keep = f * d[:, None] < d[:, None] - g.res
            rx = lx + f * (px[:, None] - lx)
            ry = ly + f * (py[:, None] - ly)
            rr = ((ry[keep] - g.y0) / g.res).astype(int)
            rc = ((rx[keep] - g.x0) / g.res).astype(int)
            ok = (rr >= 0) & (rr < g.ny) & (rc >= 0) & (rc < g.nx)
            self.seen[rr[ok], rc[ok]] += 1
        self.clouds += 1

    def occupied(self):
        return self.hits >= 2

    def free(self):
        return (self.seen > 0) & ~self.occupied()

    def image(self):
        """Trinary map image (row 0 = top), as map_server reads it."""
        img = np.full(self.grid.shape, 205, np.uint8)
        img[self.free()] = 254
        img[self.occupied()] = 0
        return img[::-1]


class GzMapper:
    """A headless Gazebo running a mapping world: building + rig only."""

    def __init__(self, work_dir, body, resource_paths=(), name='mapping', timeout=60.0):
        os.makedirs(work_dir, exist_ok=True)
        self.work = work_dir
        with open(os.path.join(work_dir, 'paths.csv'), 'w') as f:
            f.write('name,t,x,y,z,roll,pitch,yaw\n')
        world = sdf.world(name, body + '\n' + sdf.rig_model(), 'paths.csv')
        world = world.replace('<paths>paths.csv</paths>',
                              f'<paths>paths.csv</paths><pose_topic>{POSE_TOPIC}</pose_topic>')
        with open(os.path.join(work_dir, 'world.sdf'), 'w') as f:
            f.write(world)
        self.partition = f'gdse_map_{os.getpid()}_{int(time.time()) % 100000}'
        env = dict(os.environ, GZ_PARTITION=self.partition, GZ_IP='127.0.0.1')
        env['GZ_SIM_RESOURCE_PATH'] = os.pathsep.join(
            [work_dir] + list(resource_paths) + [env.get('GZ_SIM_RESOURCE_PATH', '')])
        # This process talks to the same partition
        os.environ['GZ_PARTITION'] = self.partition
        os.environ['GZ_IP'] = '127.0.0.1'
        self.log = open(os.path.join(work_dir, 'gz.log'), 'w')
        self.proc = subprocess.Popen(['gz', 'sim', '-s', '-r', '--headless-rendering', '-v', '2', 'world.sdf'],
                                     cwd=work_dir, env=env, stdout=self.log, stderr=subprocess.STDOUT,
                                     start_new_session=True)
        from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked
        from gz.msgs10.pose_pb2 import Pose
        from gz.transport13 import Node
        self._Pose = Pose
        self.node = Node()
        self.pub = self.node.advertise(POSE_TOPIC, Pose)
        self.clouds = queue.Queue()
        self.node.subscribe(PointCloudPacked, '/lidar/points', self._on_cloud)
        self.latest = -1.0
        # Wait for the first cloud
        t0 = time.monotonic()
        while self.clouds.empty():
            if self.proc.poll() is not None:
                raise RuntimeError(f'gz sim exited: see {work_dir}/gz.log')
            if time.monotonic() - t0 > timeout:
                self.close()
                raise RuntimeError(f'no LiDAR clouds after {timeout:.0f} s: see {work_dir}/gz.log')
            time.sleep(0.05)

    def _on_cloud(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        buf = np.frombuffer(msg.data, np.uint8).reshape(-1, msg.point_step)
        xyz = buf[:, :12].copy().view(np.float32).reshape(-1, 3).astype(float)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        self.latest = max(self.latest, t)
        self.clouds.put((t, xyz))

    def scan_at(self, x, y, yaw, n=2, timeout=20.0):
        """Moves the rig and returns n clouds taken there (LiDAR frame)."""
        m = self._Pose()
        m.name = 'go2_rig'
        m.position.x, m.position.y, m.position.z = x, y, sdf.BASE_HEIGHT
        m.orientation.w, m.orientation.z = math.cos(yaw / 2), math.sin(yaw / 2)
        t_ref = self.latest
        self.pub.publish(m)
        out = []
        t0 = time.monotonic()
        while len(out) < n:
            if time.monotonic() - t0 > timeout:
                raise RuntimeError('no clouds after moving the rig (is the simulation running?)')
            try:
                t, xyz = self.clouds.get(timeout=0.5)
            except queue.Empty:
                self.pub.publish(m)  # in case the first command was missed
                continue
            if t >= t_ref + 0.25:  # rendered after the move
                out.append(xyz)
        return out

    def close(self):
        for sig in (signal.SIGINT, signal.SIGKILL):
            try:
                os.killpg(self.proc.pid, sig)
            except ProcessLookupError:
                break
            try:
                self.proc.wait(timeout=5)
                break
            except subprocess.TimeoutExpired:
                pass
        self.log.close()


def visit(mapper, acc, viewpoints, log=print):
    for i, (x, y) in enumerate(viewpoints):
        yaw = (i % 4) * math.pi / 2  # the rig's own body hides a sector
        for xyz in mapper.scan_at(x, y, yaw):
            acc.add(xyz, (x, y, yaw))
        if log and (i + 1) % 25 == 0:
            log(f'  {i + 1}/{len(viewpoints)} viewpoints')


def explore(mapper, acc, seed, region, clearance=0.45, spacing=1.2, max_viewpoints=300, coverage=3.0, log=print):
    """Frontier exploration from seed within region (xmin, ymin, xmax, ymax),
    then a coverage pass over the explored floor on a `coverage` m grid
    (frontiers alone left walls with too few hits). Returns the viewpoints."""
    g = acc.grid
    rmask = g.zeros()
    r0, c0 = g.cell(region[0], region[1])
    r1, c1 = g.cell(region[2], region[3])
    rmask[max(r0, 0):r1 + 1, max(c0, 0):c1 + 1] = True
    visited = []
    pos = tuple(seed)
    k = 0
    while len(visited) < max_viewpoints:
        yaw = (k % 4) * math.pi / 2
        k += 1
        for xyz in mapper.scan_at(pos[0], pos[1], yaw):
            acc.add(xyz, (pos[0], pos[1], yaw))
        visited.append(pos)
        occ = acc.occupied()
        free = acc.free() & rmask
        clr = ndimage.distance_transform_edt(~occ) * g.res
        nav = free & (clr >= clearance)
        labels, _ = ndimage.label(nav, structure=np.ones((3, 3)))
        sr, sc = g.cell(*seed)
        lab = labels[sr, sc] if g.inside(sr, sc) else 0
        if lab == 0:  # the seed cell itself is narrow: take the component nearest it
            rows, cols = np.nonzero(labels)
            if len(rows) == 0:
                break
            j = np.argmin((rows - sr) ** 2 + (cols - sc) ** 2)
            lab = labels[rows[j], cols[j]]
        reach = labels == lab
        unknown = (acc.seen == 0) & (acc.hits == 0) & rmask
        front = reach & ndimage.binary_dilation(unknown, structure=np.ones((3, 3)))
        rows, cols = np.nonzero(front)
        if len(rows) == 0:
            break
        xs = g.x0 + (cols + 0.5) * g.res
        ys = g.y0 + (rows + 0.5) * g.res
        v = np.array(visited)
        dmin = np.min(np.hypot(xs[:, None] - v[None, :, 0], ys[:, None] - v[None, :, 1]), axis=1)
        cand = dmin >= spacing
        if not cand.any():
            break
        d = np.hypot(xs - pos[0], ys - pos[1])
        d[~cand] = np.inf
        j = int(np.argmin(d))
        pos = (float(xs[j]), float(ys[j]))
        if log and len(visited) % 25 == 0:
            log(f'  {len(visited)} viewpoints, {int(front.sum())} frontier cells left')
    if coverage and len(visited) < max_viewpoints:
        reach = _reachable(acc, seed, rmask, clearance + 0.15)
        extra = []
        for y in np.arange(region[1] + coverage / 2, region[3], coverage):
            for x in np.arange(region[0] + coverage / 2, region[2], coverage):
                if g.value_at(reach, x, y) and min(math.hypot(x - vx, y - vy) for vx, vy in visited) > coverage / 2:
                    extra.append((float(x), float(y)))
        extra = extra[:max_viewpoints - len(visited)]
        if log:
            log(f'  frontiers done after {len(visited)} viewpoints; coverage pass: {len(extra)} more')
        visit(mapper, acc, extra, log=None)
        visited += extra
    return visited


def _reachable(acc, seed, rmask, clearance):
    g = acc.grid
    clr = ndimage.distance_transform_edt(~acc.occupied()) * g.res
    nav = acc.free() & rmask & (clr >= clearance)
    labels, _ = ndimage.label(nav, structure=np.ones((3, 3)))
    sr, sc = g.cell(*seed)
    rows, cols = np.nonzero(labels)
    if len(rows) == 0:
        return nav
    lab = labels[sr, sc] if g.inside(sr, sc) and labels[sr, sc] else \
        labels[rows[np.argmin((rows - sr) ** 2 + (cols - sc) ** 2)], cols[np.argmin((rows - sr) ** 2 + (cols - sc) ** 2)]]
    return labels == lab
