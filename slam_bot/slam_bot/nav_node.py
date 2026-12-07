"""
Navigate the robot through a list of goals with one grid planner, and log what happens.

The robot's pose comes from slam_toolbox (TF map -> base_footprint). For each goal the node
plans on the current /map with the chosen algorithm, then follows the path with pure pursuit.
Results go to <out_dir>/nav_<algorithm>.csv and the driven track to track_<algorithm>.csv.

    ros2 run slam_bot nav --ros-args -p algorithm:=astar -p goals:="[3.9, 0.5, 2.0, 2.4]"
"""
import csv
import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from slam_bot.planners import PLANNERS, inflate, path_length, turns


class Navigator(Node):
    def __init__(self):
        super().__init__('nav')
        p = self.declare_parameter
        self.algo = p('algorithm', 'astar').value
        g = list(p('goals', [3.9, 0.5]).value)
        self.goals = [(g[i], g[i + 1]) for i in range(0, len(g), 2)]
        self.inflation = p('inflation_m', 0.2).value
        self.lookahead = p('lookahead_m', 0.25).value
        self.speed = p('speed', 0.15).value
        self.tol = p('goal_tolerance_m', 0.12).value
        self.timeout = p('timeout_s', 120.0).value
        self.out_dir = p('out_dir', '/out').value
        # like Nav2's allow_unknown: cells not yet seen count as free, walls still block
        self.allow_unknown = p('allow_unknown', True).value

        self.map = None
        self.min_scan = float('inf')
        self.tf = Buffer()
        TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, latched)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.cmd = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.path_pub = self.create_publisher(Path, 'plan', 1)

        self.goal_i = 0
        self.path = None
        self.rows, self.track = [], []
        self.done = False
        self.create_timer(0.1, self.step)

    def on_map(self, msg):
        self.map = msg

    def on_scan(self, scan):
        valid = [r for r in scan.ranges if scan.range_min < r < scan.range_max]
        if valid and self.path is not None:
            self.min_scan = min(self.min_scan, min(valid))

    def pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except Exception:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def grid(self):
        m = self.map
        data = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        res = m.info.resolution
        blocked = inflate(data >= 65, int(round(self.inflation / res)))
        free = ~blocked if self.allow_unknown else ~(blocked | (data < 0))
        return free, res, m.info.origin.position.x, m.info.origin.position.y

    def plan(self, pose):
        free, res, ox, oy = self.grid()
        cell = lambda x, y: (int(round((y - oy) / res)), int(round((x - ox) / res)))
        start, goal = cell(*pose[:2]), cell(*self.goals[self.goal_i])
        if not free[start]:  # robot centre inside the inflated zone: use the nearest free cell
            rr, cc = np.nonzero(free)
            k = np.argmin((rr - start[0]) ** 2 + (cc - start[1]) ** 2)
            start = (int(rr[k]), int(cc[k]))
        t0 = time.perf_counter()
        cells, expanded = PLANNERS[self.algo](free, start, goal)
        ms = (time.perf_counter() - t0) * 1000
        self.plan_info = dict(plan_ms=ms, expanded=expanded,
                              length_m=path_length(cells, res) if cells else float('nan'),
                              turns=turns(cells) if cells else -1)
        if cells is None:
            return None
        pts = np.array([(ox + c * res, oy + r * res) for r, c in cells])
        msg = Path()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in pts:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            msg.poses.append(ps)
        self.path_pub.publish(msg)
        return pts

    def drive(self, v, w):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        self.cmd.publish(msg)

    def finish_goal(self, reached, pose):
        gx, gy = self.goals[self.goal_i]
        self.rows.append(dict(algorithm=self.algo, goal=self.goal_i, reached=int(reached),
                              time_s=round(self.now() - self.t_start, 2),
                              driven_m=round(self.driven, 3),
                              final_error_m=round(math.hypot(gx - pose[0], gy - pose[1]), 3),
                              min_scan_m=round(self.min_scan, 3),
                              **{k: round(v, 3) for k, v in self.plan_info.items()}))
        self.get_logger().info(f'goal {self.goal_i}: {self.rows[-1]}')
        self.path = None
        self.goal_i += 1

    def step(self):
        if self.done:
            return
        pose = self.pose()
        if self.map is None or pose is None:
            return
        if self.goal_i >= len(self.goals):
            self.drive(0, 0)
            self.save()
            self.done = True
            return
        if self.path is None:
            self.path = self.plan(pose)
            self.t_start, self.driven, self.last, self.min_scan, self.idx = self.now(), 0.0, pose, float('inf'), 0
            if self.path is None:
                self.finish_goal(False, pose)
            return

        self.track.append((self.algo, self.goal_i, round(self.now(), 2), round(pose[0], 3), round(pose[1], 3)))
        self.driven += math.hypot(pose[0] - self.last[0], pose[1] - self.last[1])
        self.last = pose
        gx, gy = self.goals[self.goal_i]
        if math.hypot(gx - pose[0], gy - pose[1]) < self.tol:
            self.drive(0, 0)
            self.finish_goal(True, pose)
            return
        if self.now() - self.t_start > self.timeout:
            self.drive(0, 0)
            self.finish_goal(False, pose)
            return

        # pure pursuit: aim at the first path point at least one lookahead ahead
        d = np.hypot(self.path[:, 0] - pose[0], self.path[:, 1] - pose[1])
        self.idx = max(self.idx, int(np.argmin(d[self.idx:self.idx + 40])) + self.idx)
        ahead = np.nonzero(d[self.idx:] >= self.lookahead)[0]
        tx, ty = self.path[self.idx + ahead[0]] if len(ahead) else self.path[-1]
        alpha = math.atan2(ty - pose[1], tx - pose[0]) - pose[2]
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))
        if abs(alpha) > 0.8:
            self.drive(0.0, math.copysign(0.8, alpha))
        else:
            self.drive(self.speed, max(-1.2, min(1.2, 2 * self.speed * math.sin(alpha) / self.lookahead)))

    def save(self):
        os.makedirs(self.out_dir, exist_ok=True)
        with open(os.path.join(self.out_dir, f'nav_{self.algo}.csv'), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(self.rows[0]))
            w.writeheader()
            w.writerows(self.rows)
        with open(os.path.join(self.out_dir, f'track_{self.algo}.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['algorithm', 'goal', 't_s', 'x', 'y'])
            w.writerows(self.track)
        self.get_logger().info('saved results')


def main():
    rclpy.init()
    node = Navigator()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.drive(0, 0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
