#!/usr/bin/env python3
"""Goal following with obstacle avoidance for a differential-thrust USV.

Pipeline
  3D LiDAR cloud --TF--> odom frame --> rolling evidence grid (decays, so moving traffic clears)
  evidence grid --> inflated cost map --> A* global path (re-planned at 2 Hz)
  path --> line-of-sight lookahead --> reactive heading-window check (dynamic obstacles)
  desired heading / speed --> PD heading + speed control --> left/right thrust commands

Goals
  /goal_pose        geometry_msgs/PoseStamped  (RViz "2D Goal Pose")  -> replaces mission
  /clicked_point    geometry_msgs/PointStamped (RViz "Publish Point") -> appended waypoint
  /usv/gps_goal     sensor_msgs/NavSatFix       (latitude / longitude) -> replaces mission
  /usv/cmd_vel      geometry_msgs/Twist         manual override (e.g. teleop_twist_keyboard)
"""
import heapq
import math
import threading

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PointStamped, PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import NavSatFix, PointCloud2
from std_msgs.msg import Float64, String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

EARTH_A = 6378137.0
EARTH_E2 = 6.69437999014e-3

_DTYPES = {1: np.int8, 2: np.uint8, 3: np.int16, 4: np.uint16, 5: np.int32, 6: np.uint32,
           7: np.float32, 8: np.float64}


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def quat_to_rot(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def cloud_xyz(msg):
    """PointCloud2 -> (N,3) float array, without depending on sensor_msgs_py helpers."""
    fields = {f.name: f for f in msg.fields}
    if not all(k in fields for k in ('x', 'y', 'z')):
        return np.zeros((0, 3))
    dtype = np.dtype({
        'names': ['x', 'y', 'z'],
        'formats': [_DTYPES[fields[k].datatype] for k in ('x', 'y', 'z')],
        'offsets': [fields[k].offset for k in ('x', 'y', 'z')],
        'itemsize': msg.point_step})
    n = msg.width * msg.height
    arr = np.frombuffer(bytes(msg.data), dtype=dtype, count=n)
    pts = np.stack([arr['x'], arr['y'], arr['z']], axis=1).astype(np.float64)
    return pts[np.isfinite(pts).all(axis=1)]


def disk_offsets(radius_cells):
    r = int(math.ceil(radius_cells))
    return [(dy, dx) for dy in range(-r, r + 1) for dx in range(-r, r + 1)
            if dx * dx + dy * dy <= radius_cells * radius_cells]


def dilate(mask, offsets):
    out = np.zeros_like(mask)
    h, w = mask.shape
    for dy, dx in offsets:
        ys0, ys1 = max(0, -dy), min(h, h - dy)
        xs0, xs1 = max(0, -dx), min(w, w - dx)
        out[ys0 + dy:ys1 + dy, xs0 + dx:xs1 + dx] |= mask[ys0:ys1, xs0:xs1]
    return out


class RollingGrid:
    """Square evidence grid in the odom frame that follows the vehicle."""

    def __init__(self, size_m, res):
        self.res = res
        self.n = int(round(size_m / res))
        self.ev = np.zeros((self.n, self.n), np.float32)
        self.ox = -size_m / 2.0
        self.oy = -size_m / 2.0

    def recenter(self, x, y):
        half = self.n * self.res / 2.0
        cx, cy = self.ox + half, self.oy + half
        if abs(x - cx) < half / 3.0 and abs(y - cy) < half / 3.0:
            return
        sx = int(round((x - cx) / self.res))
        sy = int(round((y - cy) / self.res))
        new = np.zeros_like(self.ev)
        n = self.n
        src_x0, src_x1 = max(0, sx), min(n, n + sx)
        src_y0, src_y1 = max(0, sy), min(n, n + sy)
        if src_x1 > src_x0 and src_y1 > src_y0:
            new[src_y0 - sy:src_y1 - sy, src_x0 - sx:src_x1 - sx] = self.ev[src_y0:src_y1, src_x0:src_x1]
        self.ev = new
        self.ox += sx * self.res
        self.oy += sy * self.res

    def to_idx(self, x, y):
        return (np.floor((y - self.oy) / self.res).astype(int),
                np.floor((x - self.ox) / self.res).astype(int))


class UsvNavigator(Node):

    def __init__(self):
        super().__init__('usv_navigator')
        p = self.declare_parameter
        self.odom_frame = p('odom_frame', 'odom').value
        self.base_frame = p('base_frame', 'base_link').value
        self.grid_size = p('grid_size', 300.0).value
        self.grid_res = p('grid_resolution', 0.5).value
        self.plan_res = p('plan_resolution', 1.0).value
        self.robot_radius = p('robot_radius', 3.2).value
        self.soft_radius = p('soft_radius', 8.0).value
        self.cruise_speed = p('cruise_speed', 2.0).value
        self.max_speed = p('max_speed', 2.5).value
        self.goal_tolerance = p('goal_tolerance', 3.0).value
        self.lookahead = p('lookahead', 10.0).value
        self.safety_distance = p('safety_distance', 22.0).value
        self.decay = p('evidence_decay', 0.96).value
        self.hit_gain = p('evidence_hit', 0.45).value
        self.occ_threshold = p('evidence_threshold', 0.6).value
        self.min_z = p('min_obstacle_z', -1.5).value
        self.max_z = p('max_obstacle_z', 6.0).value
        self.max_range = p('max_range', 120.0).value
        self.kp_heading = p('kp_heading', 1.4).value
        self.kd_heading = p('kd_heading', 0.9).value

        self.grid = RollingGrid(self.grid_size, self.grid_res)
        self.lock = threading.Lock()
        self.pose = None          # x, y, yaw
        self.vel = (0.0, 0.0)     # surge u, yaw rate r
        self.waypoints = []       # list of (x, y)
        self.path = []
        self.hard = None          # inflated occupancy on the plan grid
        self.soft = None
        self.plan_origin = (0.0, 0.0)
        self.manual_until = None
        self.manual_cmd = (0.0, 0.0)
        self.datum = None
        self._datum_acc = []
        self.status = 'idle'
        self.chosen_heading = None
        self.self_box = (3.0, 1.8)  # half extents of the hull footprint, for self-filtering

        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        cb_sensor = MutuallyExclusiveCallbackGroup()
        cb_ctrl = MutuallyExclusiveCallbackGroup()
        cb_plan = MutuallyExclusiveCallbackGroup()

        self.create_subscription(Odometry, p('odom_topic', '/odometry/filtered').value,
                                 self.on_odom, 20, callback_group=cb_ctrl)
        self.create_subscription(PointCloud2, p('cloud_topic', '/usv/lidar/points').value,
                                 self.on_cloud, qos_profile_sensor_data, callback_group=cb_sensor)
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal_pose, 10)
        self.create_subscription(PointStamped, '/clicked_point', self.on_clicked, 10)
        self.create_subscription(NavSatFix, '/usv/gps_goal', self.on_gps_goal, 10)
        self.create_subscription(NavSatFix, '/usv/gps/fix', self.on_fix, qos_profile_sensor_data)
        self.create_subscription(Twist, '/usv/cmd_vel', self.on_cmd_vel, 10)

        self.pub_left = self.create_publisher(Float64, '/usv/thrusters/left/cmd', 10)
        self.pub_right = self.create_publisher(Float64, '/usv/thrusters/right/cmd', 10)
        self.pub_map = self.create_publisher(OccupancyGrid, '/usv/nav/costmap', 1)
        self.pub_path = self.create_publisher(Path, '/usv/nav/path', 1)
        self.pub_markers = self.create_publisher(MarkerArray, '/usv/nav/markers', 1)
        self.pub_status = self.create_publisher(String, '/usv/nav/status', 1)

        self.create_timer(0.1, self.control_step, callback_group=cb_ctrl)
        self.create_timer(0.5, self.plan_step, callback_group=cb_plan)
        self.create_timer(1.0, self.publish_map, callback_group=cb_plan)
        self.get_logger().info('USV navigator ready: send a goal with RViz "2D Goal Pose", '
                               '"Publish Point" (waypoints) or /usv/gps_goal (lat/lon).')

    # ------------------------------------------------------------------ inputs
    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw_of(q))
        u = msg.twist.twist.linear.x
        r = msg.twist.twist.angular.z
        self.vel = (0.8 * self.vel[0] + 0.2 * u, 0.6 * self.vel[1] + 0.4 * r)

    def _to_odom(self, header, x, y):
        if header.frame_id in ('', self.odom_frame):
            return x, y
        try:
            tf = self.tf_buffer.lookup_transform(self.odom_frame, header.frame_id, Time())
        except TransformException as e:
            self.get_logger().warn(f'cannot transform goal from {header.frame_id}: {e}')
            return None
        R = quat_to_rot(tf.transform.rotation)
        t = tf.transform.translation
        v = R @ np.array([x, y, 0.0]) + np.array([t.x, t.y, t.z])
        return float(v[0]), float(v[1])

    def on_goal_pose(self, msg):
        g = self._to_odom(msg.header, msg.pose.position.x, msg.pose.position.y)
        if g:
            with self.lock:
                self.waypoints = [g]
                self.path = []
            self.get_logger().info(f'New goal: x={g[0]:.1f} y={g[1]:.1f}')

    def on_clicked(self, msg):
        g = self._to_odom(msg.header, msg.point.x, msg.point.y)
        if g:
            with self.lock:
                self.waypoints.append(g)
            self.get_logger().info(f'Waypoint {len(self.waypoints)} added: x={g[0]:.1f} y={g[1]:.1f}')

    def on_fix(self, msg):
        """Build a local tangent-plane datum: average GPS fixes against the filtered position."""
        if self.datum is not None or self.pose is None or msg.status.status < 0:
            return
        self._datum_acc.append((msg.latitude, msg.longitude, self.pose[0], self.pose[1]))
        if len(self._datum_acc) >= 20:
            a = np.array(self._datum_acc)
            self.datum = tuple(a.mean(axis=0))
            self.get_logger().info(
                f'GPS datum: lat={self.datum[0]:.7f} lon={self.datum[1]:.7f} '
                f'at odom ({self.datum[2]:.1f}, {self.datum[3]:.1f})')

    def latlon_to_odom(self, lat, lon):
        lat0, lon0, x0, y0 = self.datum
        phi = math.radians(lat0)
        s = math.sin(phi)
        rn = EARTH_A / math.sqrt(1 - EARTH_E2 * s * s)
        rm = rn * (1 - EARTH_E2) / (1 - EARTH_E2 * s * s)
        east = math.radians(lon - lon0) * rn * math.cos(phi)
        north = math.radians(lat - lat0) * rm
        return x0 + east, y0 + north

    def on_gps_goal(self, msg):
        if self.datum is None:
            self.get_logger().warn('GPS datum not ready yet, try again in a few seconds')
            return
        g = self.latlon_to_odom(msg.latitude, msg.longitude)
        with self.lock:
            self.waypoints = [g]
            self.path = []
        self.get_logger().info(
            f'GPS goal {msg.latitude:.6f},{msg.longitude:.6f} -> x={g[0]:.1f} y={g[1]:.1f}')

    def on_cmd_vel(self, msg):
        self.manual_until = self.get_clock().now() + Duration(seconds=0.6)
        self.manual_cmd = (msg.linear.x, msg.angular.z)

    def on_cloud(self, msg):
        if self.pose is None:
            return
        try:
            tf = self.tf_buffer.lookup_transform(self.odom_frame, msg.header.frame_id,
                                                 Time.from_msg(msg.header.stamp),
                                                 timeout=Duration(seconds=0.05))
        except TransformException:
            try:
                tf = self.tf_buffer.lookup_transform(self.odom_frame, msg.header.frame_id, Time())
            except TransformException:
                return
        pts = cloud_xyz(msg)
        if pts.shape[0]:
            rng = np.linalg.norm(pts, axis=1)
            pts = pts[(rng > 0.7) & (rng < self.max_range - 0.5)]
        R = quat_to_rot(tf.transform.rotation)
        t = tf.transform.translation
        w = pts @ R.T + np.array([t.x, t.y, t.z])
        # Remove our own hull (points within the footprint, in the vehicle frame).
        x, y, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = w[:, 0] - x, w[:, 1] - y
        bx, by = c * dx + s * dy, -s * dx + c * dy
        keep = ~((np.abs(bx) < self.self_box[0]) & (np.abs(by) < self.self_box[1]))
        keep &= (w[:, 2] > self.min_z) & (w[:, 2] < self.max_z)
        w = w[keep]
        with self.lock:
            g = self.grid
            g.recenter(x, y)
            g.ev *= self.decay
            if w.shape[0]:
                iy, ix = g.to_idx(w[:, 0], w[:, 1])
                ok = (iy >= 0) & (iy < g.n) & (ix >= 0) & (ix < g.n)
                cells = np.unique(iy[ok] * g.n + ix[ok])
                flat = g.ev.reshape(-1)
                flat[cells] = np.minimum(flat[cells] + self.hit_gain, 1.0)

    # ------------------------------------------------------------------ planning
    def build_costmap(self):
        with self.lock:
            occ = self.grid.ev > self.occ_threshold
            ox, oy = self.grid.ox, self.grid.oy
        f = int(round(self.plan_res / self.grid_res))
        n = occ.shape[0] // f
        occ = occ[:n * f, :n * f].reshape(n, f, n, f).any(axis=(1, 3))
        hard = dilate(occ, disk_offsets(self.robot_radius / self.plan_res))
        soft = dilate(occ, disk_offsets(self.soft_radius / self.plan_res))
        return occ, hard, soft, (ox, oy)

    def plan_step(self):
        if self.pose is None:
            return
        occ, hard, soft, origin = self.build_costmap()
        self.hard, self.soft, self.plan_origin = hard, soft, origin
        with self.lock:
            wps = list(self.waypoints)
        if not wps:
            return
        path = self.astar(self.pose[:2], wps[0], hard, soft, origin)
        with self.lock:
            self.path = path
        self.publish_path(path)

    def astar(self, start, goal, hard, soft, origin):
        n = hard.shape[0]
        res = self.plan_res
        ox, oy = origin

        def cell(x, y):
            return int((y - oy) // res), int((x - ox) // res)

        sy, sx = cell(*start)
        if not (0 <= sy < n and 0 <= sx < n):
            return []
        gy, gx = cell(*goal)
        if not (0 <= gy < n and 0 <= gx < n):
            # Goal outside the local map: aim at the map border along the bearing to the goal.
            ang = math.atan2(goal[1] - start[1], goal[0] - start[0])
            d = (n / 2 - 3) * res
            gy, gx = cell(start[0] + d * math.cos(ang), start[1] + d * math.sin(ang))
            gy, gx = min(max(gy, 1), n - 2), min(max(gx, 1), n - 2)
        hard = hard.copy()
        # We may already be inside the inflation zone; let the planner leave it.
        r = int(math.ceil(self.robot_radius / res)) + 1
        hard[max(0, sy - r):sy + r + 1, max(0, sx - r):sx + r + 1] = False
        if hard[gy, gx]:
            # Goal inside an obstacle's safety zone: pick the nearest free cell.
            free = np.argwhere(~hard[max(0, gy - 15):gy + 16, max(0, gx - 15):gx + 16])
            if free.size == 0:
                return []
            k = np.argmin(np.sum((free - [min(gy, 15), min(gx, 15)]) ** 2, axis=1))
            gy, gx = free[k][0] + max(0, gy - 15), free[k][1] + max(0, gx - 15)

        moves = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                 (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
        hard_l = hard.tolist()
        soft_l = soft.tolist()
        gscore = {(sy, sx): 0.0}
        parent = {}
        openq = [(math.hypot(gy - sy, gx - sx), 0.0, (sy, sx))]
        closed = set()
        found = False
        expansions = 0
        while openq and expansions < 80000:
            _, gc, cur = heapq.heappop(openq)
            if cur in closed:
                continue
            closed.add(cur)
            expansions += 1
            if cur == (gy, gx):
                found = True
                break
            cy, cx = cur
            for dy, dx, cost in moves:
                ny, nx = cy + dy, cx + dx
                if ny < 0 or nx < 0 or ny >= n or nx >= n or hard_l[ny][nx]:
                    continue
                ng = gc + cost * (4.0 if soft_l[ny][nx] else 1.0)
                if ng < gscore.get((ny, nx), 1e18):
                    gscore[(ny, nx)] = ng
                    parent[(ny, nx)] = cur
                    heapq.heappush(openq, (ng + math.hypot(gy - ny, gx - nx), ng, (ny, nx)))
        if not found:
            return []
        cells = [(gy, gx)]
        while cells[-1] != (sy, sx):
            cells.append(parent[cells[-1]])
        cells.reverse()
        cells = self.shortcut(cells, hard, soft)
        return [(ox + (c[1] + 0.5) * res, oy + (c[0] + 0.5) * res) for c in cells]

    @staticmethod
    def line_free(a, b, hard, soft):
        steps = int(max(abs(b[0] - a[0]), abs(b[1] - a[1]))) + 1
        for i in range(steps + 1):
            t = i / steps
            y = int(round(a[0] + (b[0] - a[0]) * t))
            x = int(round(a[1] + (b[1] - a[1]) * t))
            if hard[y, x] or soft[y, x]:
                return False
        return True

    def shortcut(self, cells, hard, soft):
        """String-pulling: keep only the corners needed for a collision-free polyline."""
        if len(cells) < 3:
            return cells
        out = [cells[0]]
        i = 0
        while i < len(cells) - 1:
            j = len(cells) - 1
            while j > i + 1 and not self.line_free(cells[i], cells[j], hard, soft):
                j -= 1
            out.append(cells[j])
            i = j
        return out

    # ------------------------------------------------------------------ control
    def ray_clearance(self, x, y, ang, max_d):
        hard = self.hard
        if hard is None:
            return max_d
        n = hard.shape[0]
        ox, oy = self.plan_origin
        c, s = math.cos(ang), math.sin(ang)
        d = self.robot_radius * 0.5
        while d < max_d:
            iy = int((y + s * d - oy) // self.plan_res)
            ix = int((x + c * d - ox) // self.plan_res)
            if 0 <= iy < n and 0 <= ix < n and hard[iy, ix]:
                return d
            d += 0.5
        return max_d

    def lookahead_target(self, x, y, path, goal):
        if len(path) < 2:
            return goal
        # Nearest segment, then walk forward `lookahead` metres.
        best, bi = 1e18, 0
        for i in range(len(path) - 1):
            ax, ay = path[i]
            bx, by = path[i + 1]
            vx, vy = bx - ax, by - ay
            L2 = vx * vx + vy * vy or 1e-9
            t = max(0.0, min(1.0, ((x - ax) * vx + (y - ay) * vy) / L2))
            d = math.hypot(ax + t * vx - x, ay + t * vy - y)
            if d < best:
                best, bi = d, i
        remaining = self.lookahead
        for i in range(bi + 1, len(path)):
            px, py = path[i]
            dd = math.hypot(px - x, py - y)
            if dd >= remaining or i == len(path) - 1:
                return path[i]
        return path[-1]

    def control_step(self):
        now = self.get_clock().now()
        if self.manual_until is not None and now < self.manual_until:
            v, w = self.manual_cmd
            self.send_thrust(max(-1.0, min(1.0, v)), max(-1.0, min(1.0, w)))
            self.set_status('manual')
            return
        if self.pose is None:
            self.set_status('waiting for localization')
            return
        with self.lock:
            wps = list(self.waypoints)
            path = list(self.path)
        if not wps:
            self.send_thrust(0.0, 0.0)
            self.set_status('idle')
            self.publish_markers(None, wps)
            return

        x, y, yaw = self.pose
        goal = wps[0]
        dist = math.hypot(goal[0] - x, goal[1] - y)
        if dist < self.goal_tolerance:
            with self.lock:
                if self.waypoints:
                    self.waypoints.pop(0)
                self.path = []
            self.get_logger().info(f'Reached waypoint ({goal[0]:.1f}, {goal[1]:.1f})')
            self.send_thrust(0.0, 0.0)
            return

        tx, ty = self.lookahead_target(x, y, path, goal)
        target_ang = math.atan2(ty - y, tx - x)
        needed = min(self.safety_distance, dist + 2.0)

        # Reactive heading window: prefer the path direction, deviate only if it is blocked.
        best = None
        for k in range(-20, 21):
            ang = wrap(target_ang + math.radians(6.0 * k))
            clear = self.ray_clearance(x, y, ang, needed)
            score = abs(k) * 0.08 + 0.25 * abs(wrap(ang - yaw))
            if clear < needed:
                score += 3.0 + 10.0 * (needed - clear) / needed
            if best is None or score < best[0]:
                best = (score, ang, clear)
        _, heading, clear = best
        self.chosen_heading = heading
        ahead_clear = self.ray_clearance(x, y, yaw, needed)

        err = wrap(heading - yaw)
        turn = self.kp_heading * err - self.kd_heading * self.vel[1]
        speed = self.cruise_speed * min(1.0, dist / 15.0 + 0.25)
        speed *= max(0.0, math.cos(err)) ** 2
        speed *= min(1.0, max(0.25, ahead_clear / self.safety_distance))
        state = 'tracking path' if path else 'heading to goal'
        if clear < needed:
            state = 'avoiding obstacle'
        if ahead_clear < self.robot_radius * 1.3 and abs(err) > 0.3:
            speed = -0.6  # too close: back away while turning
            state = 'backing off'
        if abs(err) > math.radians(70) and speed >= 0:
            speed = 0.15  # pivot on the spot with differential thrust

        u = self.vel[0]
        fwd = speed / self.max_speed + 0.35 * (speed - u)
        self.send_thrust(max(-1.0, min(1.0, fwd)), max(-1.0, min(1.0, turn)))
        self.set_status(f'{state} | goal {dist:.1f} m | wp left {len(wps)}')
        self.publish_markers((tx, ty), wps)

    def send_thrust(self, fwd, turn):
        left, right = fwd - turn, fwd + turn
        m = max(1.0, abs(left), abs(right))
        self.pub_left.publish(Float64(data=left / m))
        self.pub_right.publish(Float64(data=right / m))

    def set_status(self, s):
        if s != self.status:
            self.status = s
        self.pub_status.publish(String(data=s))

    # ------------------------------------------------------------------ visualisation
    def publish_map(self):
        if self.hard is None:
            return
        hard, soft = self.hard, self.soft
        with self.lock:
            occ = (self.grid.ev > self.occ_threshold)
        f = int(round(self.plan_res / self.grid_res))
        n = hard.shape[0]
        occ = occ[:n * f, :n * f].reshape(n, f, n, f).any(axis=(1, 3))
        data = np.zeros(hard.shape, np.int8)
        data[soft] = 30
        data[hard] = 70
        data[occ] = 100
        m = OccupancyGrid()
        m.header.frame_id = self.odom_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.info.resolution = float(self.plan_res)
        m.info.width = n
        m.info.height = n
        m.info.origin.position.x = float(self.plan_origin[0])
        m.info.origin.position.y = float(self.plan_origin[1])
        m.info.origin.position.z = 0.05
        m.info.origin.orientation.w = 1.0
        m.data = data.reshape(-1).tolist()
        self.pub_map.publish(m)

    def publish_path(self, path):
        msg = Path()
        msg.header.frame_id = self.odom_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        for px, py in path:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = px, py, 0.3
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.pub_path.publish(msg)

    def publish_markers(self, target, wps):
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        for i, (wx, wy) in enumerate(wps):
            m = Marker()
            m.header.frame_id = self.odom_frame
            m.header.stamp = stamp
            m.ns, m.id, m.type = 'waypoints', i, Marker.CYLINDER
            m.pose.position.x, m.pose.position.y, m.pose.position.z = wx, wy, 0.5
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 2 * self.goal_tolerance
            m.scale.z = 1.0
            m.color.r, m.color.g, m.color.b, m.color.a = (0.1, 0.9, 0.2, 0.6) if i == 0 else (0.9, 0.8, 0.1, 0.5)
            arr.markers.append(m)
            t = Marker()
            t.header = m.header
            t.ns, t.id, t.type = 'labels', i, Marker.TEXT_VIEW_FACING
            t.pose.position.x, t.pose.position.y, t.pose.position.z = wx, wy, 3.0
            t.pose.orientation.w = 1.0
            t.scale.z = 2.0
            t.color.r = t.color.g = t.color.b = t.color.a = 1.0
            t.text = 'GOAL' if i == 0 else f'WP{i}'
            arr.markers.append(t)
        if target is not None and self.pose is not None and self.chosen_heading is not None:
            x, y, _ = self.pose
            a = Marker()
            a.header.frame_id = self.odom_frame
            a.header.stamp = stamp
            a.ns, a.id, a.type = 'heading', 0, Marker.ARROW
            a.scale.x, a.scale.y, a.scale.z = 0.4, 0.8, 0.8
            a.color.r, a.color.g, a.color.b, a.color.a = 1.0, 0.3, 0.0, 1.0
            a.points = [Point(x=x, y=y, z=1.5),
                        Point(x=x + 8 * math.cos(self.chosen_heading),
                              y=y + 8 * math.sin(self.chosen_heading), z=1.5)]
            arr.markers.append(a)
            s = Marker()
            s.header = a.header
            s.ns, s.id, s.type = 'lookahead', 0, Marker.SPHERE
            s.pose.position.x, s.pose.position.y, s.pose.position.z = target[0], target[1], 0.8
            s.pose.orientation.w = 1.0
            s.scale.x = s.scale.y = s.scale.z = 1.2
            s.color.r, s.color.g, s.color.b, s.color.a = 0.2, 0.6, 1.0, 0.9
            arr.markers.append(s)
        self.pub_markers.publish(arr)


def main():
    rclpy.init()
    node = UsvNavigator()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        # Idle the thrusters on the way out, but only while there is still a
        # context to publish on: Ctrl-C tears the context down before this
        # runs, and the publish then raises RCLError and turns an ordinary
        # shutdown into a traceback and a non-zero exit code.
        if rclpy.ok():
            try:
                node.send_thrust(0.0, 0.0)
            except Exception as exc:                  # noqa: BLE001
                node.get_logger().warning(f'could not idle thrusters: {exc}')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
