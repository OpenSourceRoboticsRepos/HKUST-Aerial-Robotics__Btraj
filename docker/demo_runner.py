#!/usr/bin/env python
"""Headless goal sender + evaluator for the Btraj random-forest simulation.

Replaces the RViz '3D Nav Goal' clicks: publishes geometry_msgs/PoseStamped on
/goal (consumed by waypoint_generator, as in the upstream demo), lets the
closed-loop simulation (b_traj_node -> b_traj_server -> odom_generator) fly the
drone, and evaluates every trajectory b_traj_node publishes:
  * duration (sum of segment times) and length of the Bezier trajectory,
  * velocity / acceleration limits, both on the Bernstein control points
    (the hard constraints of the QP) and on dense samples,
  * corridor containment of the position control points (safety by convex hull),
  * the executed flight (odometry) against the ground-truth global obstacle map.
Writes a JSON summary to $OUT/runner.json.
"""
import json
import math
import os
import time

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PolynomialTrajectory
from scipy.misc import comb
from scipy.spatial import cKDTree
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import MarkerArray

RES = 0.2  # map resolution (obstacle voxels are RES cubes centred at the points)


class Runner(object):
    def __init__(self):
        self.max_vel = rospy.get_param('~max_vel', 2.0)
        self.max_acc = rospy.get_param('~max_acc', 2.0)
        self.start = np.array([rospy.get_param('~init_x', -20.0), rospy.get_param('~init_y', -20.0)])
        self.obs = None
        self.odom = None
        self.corridor = None
        self.trajs = []      # (wall_time, msg, corridor) received for the current goal
        self.impossible = 0
        self.path = []
        self.recording = False
        rospy.Subscriber('/random_forest_sensing/all_map', PointCloud2, self.cb_map, queue_size=1)
        rospy.Subscriber('/odom/fake_odom', Odometry, self.cb_odom, queue_size=10)
        rospy.Subscriber('/b_traj_node/trajectory', PolynomialTrajectory, self.cb_traj, queue_size=10)
        rospy.Subscriber('/b_traj_node/corridor_vis', MarkerArray, self.cb_corr, queue_size=10)
        self.goal_pub = rospy.Publisher('/goal', PoseStamped, queue_size=1, latch=True)

    # ------------------------------------------------------------------ callbacks
    def cb_map(self, msg):
        if self.obs is not None:
            return
        pts = np.array(list(pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)))
        if len(pts) == 0:
            return
        self.obs = pts
        self.tree = cKDTree(pts)
        self.tree2d = cKDTree(pts[:, :2])
        rospy.loginfo('[demo] global map: %d occupied voxels', len(pts))

    def cb_odom(self, msg):
        p = msg.pose.pose.position
        v = msg.twist.twist.linear
        self.odom = (np.array([p.x, p.y, p.z]), np.array([v.x, v.y, v.z]))
        if self.recording:
            self.path.append(self.odom[0])

    def cb_corr(self, msg):
        cubes = [m for m in msg.markers if m.action == m.ADD]
        if cubes:
            cubes.sort(key=lambda m: m.id)
            self.corridor = [(np.array([m.pose.position.x, m.pose.position.y, m.pose.position.z]),
                              np.array([m.scale.x, m.scale.y, m.scale.z])) for m in cubes]

    def cb_traj(self, msg):
        if not self.recording:
            return
        if msg.action == PolynomialTrajectory.ACTION_ADD:
            self.trajs.append((time.time(), msg, self.corridor))
        elif msg.action == PolynomialTrajectory.ACTION_WARN_IMPOSSIBLE:
            self.impossible += 1

    # ------------------------------------------------------------------ helpers
    def in_obstacle(self, pts):
        """True for points inside an occupied RES voxel of the ground-truth map."""
        d, _ = self.tree.query(pts, p=np.inf)
        return d < RES / 2.0

    def clearance(self, pts):
        """Distance from points to the nearest occupied voxel surface (approx.)."""
        d, _ = self.tree.query(pts)
        return np.maximum(d - RES / 2.0, 0.0)

    def free_goal(self, g, need=1.0):
        """Nearest point to g (same z) with at least `need` m of clearance."""
        g = np.array(g, dtype=float)
        if self.clearance(g[None])[0] >= need:
            return g
        for r in np.arange(0.2, 6.0, 0.2):
            for a in np.linspace(0, 2 * math.pi, 36, endpoint=False):
                c = g + np.array([r * math.cos(a), r * math.sin(a), 0.0])
                if abs(c[0]) < 24 and abs(c[1]) < 24 and self.clearance(c[None])[0] >= need:
                    return c
        return g

    def eval_traj(self, msg, corridor):
        n = msg.order[0]
        B = np.array([comb(n, i) for i in range(n + 1)])
        res = {'segments': msg.num_segment, 'order': n, 'id': msg.trajectory_id}
        T = np.array(msg.time)
        cx = np.array(msg.coef_x).reshape(-1, n + 1)
        cy = np.array(msg.coef_y).reshape(-1, n + 1)
        cz = np.array(msg.coef_z).reshape(-1, n + 1)
        C = np.stack([cx, cy, cz], axis=2)  # seg x (n+1) x 3, scaled control points
        res['duration'] = float(T.sum())
        # control-point (convex hull) bounds
        vcp = n * (C[:, 1:, :] - C[:, :-1, :])
        acp = n * (n - 1) * (C[:, 2:, :] - 2 * C[:, 1:-1, :] + C[:, :-2, :]) / T[:, None, None]
        res['max_abs_vel_ctrlpt'] = float(np.abs(vcp).max())
        res['max_abs_acc_ctrlpt'] = float(np.abs(acp).max())
        # dense sampling
        pos, vel, acc = [], [], []
        s = np.linspace(0, 1, 101)
        Bn = np.array([B[i] * s ** i * (1 - s) ** (n - i) for i in range(n + 1)])  # (n+1) x S
        Bv = np.array([comb(n - 1, i) * s ** i * (1 - s) ** (n - 1 - i) for i in range(n)])
        Ba = np.array([comb(n - 2, i) * s ** i * (1 - s) ** (n - 2 - i) for i in range(n - 1)])
        for k in range(len(T)):
            pos.append((T[k] * C[k]).T.dot(Bn).T)
            vel.append(vcp[k].T.dot(Bv).T)
            acc.append(acp[k].T.dot(Ba).T)
        pos, vel, acc = np.vstack(pos), np.vstack(vel), np.vstack(acc)
        res['length'] = float(np.linalg.norm(np.diff(pos, axis=0), axis=1).sum())
        res['max_abs_vel_axis'] = float(np.abs(vel).max())
        res['max_speed'] = float(np.linalg.norm(vel, axis=1).max())
        res['max_abs_acc_axis'] = float(np.abs(acc).max())
        res['vel_ok'] = res['max_abs_vel_ctrlpt'] <= self.max_vel + 1e-3
        res['start'] = pos[0].tolist()
        res['end'] = pos[-1].tolist()
        # corridor containment of position control points
        if corridor is not None and len(corridor) == len(T):
            viol = 0.0
            for k, (c, sc) in enumerate(corridor):
                P = T[k] * C[k]
                lo, hi = c - sc / 2.0, c + sc / 2.0
                viol = max(viol, float(np.max(np.maximum(lo - P, 0.0))), float(np.max(np.maximum(P - hi, 0.0))))
            res['corridor_max_violation'] = viol
            res['corridor_ok'] = viol <= 1e-3
        else:
            res['corridor_max_violation'] = None
            res['corridor_ok'] = None
        if self.obs is not None:
            inobs = self.in_obstacle(pos)
            # b_traj_node only builds its collision map / corridor inside a local box
            # around the start (map/x_local_size = 20 m default, y_local_size = 16 m);
            # beyond it space is unknown (treated as free), so only samples inside the
            # local box count as unsafe.
            d = np.abs(pos[:, :2] - pos[0, :2])
            sensed = (d[:, 0] <= 10.0) & (d[:, 1] <= 8.0)
            res['samples_in_obstacle'] = int(inobs.sum())
            res['samples_in_obstacle_sensed'] = int((inobs & sensed).sum())
            res['min_clearance_sensed'] = float(self.clearance(pos[sensed]).min())
        return res

    # ------------------------------------------------------------------ main
    def run(self):
        t0 = time.time()
        while not rospy.is_shutdown() and (self.obs is None or self.odom is None):
            if time.time() - t0 > 60:
                rospy.logerr('[demo] no map/odom after 60 s')
                return {'error': 'no map/odom'}
            rospy.sleep(0.2)
        rospy.sleep(2.0)  # let the planner receive a few local maps
        default = '15,15,2.0;-15,15,1.5;15,-15,2.5;0,0,1.0;-18,-18,1.5'
        goals = [tuple(float(v) for v in g.split(',')) for g in os.environ.get('GOALS', default).split(';')]
        timeout = float(os.environ.get('GOAL_TIMEOUT', '120'))
        results = []
        for gi, graw in enumerate(goals):
            goal = self.free_goal(graw)
            start = self.odom[0].copy()
            self.trajs, self.impossible, self.path = [], 0, []
            self.recording = True
            msg = PoseStamped()
            msg.header.frame_id = 'world'
            msg.header.stamp = rospy.Time.now()
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = goal
            msg.pose.orientation.w = 1.0
            rospy.loginfo('[demo] goal %d: (%.2f, %.2f, %.2f) [requested %s], start (%.2f, %.2f, %.2f)',
                          gi + 1, goal[0], goal[1], goal[2], graw, start[0], start[1], start[2])
            ts = time.time()
            self.goal_pub.publish(msg)
            reached = False
            while not rospy.is_shutdown() and time.time() - ts < timeout:
                p, v = self.odom
                if np.linalg.norm(p - goal) < 0.3 and np.linalg.norm(v) < 0.05 and self.trajs:
                    reached = True
                    break
                rospy.sleep(0.05)
            flight = time.time() - (self.trajs[0][0] if self.trajs else ts)
            self.recording = False
            path = np.array(self.path) if self.path else start[None]
            r = {'goal': goal.tolist(), 'requested': list(graw), 'start': start.tolist(), 'reached': reached,
                 'final_error': float(np.linalg.norm(self.odom[0] - goal)),
                 'n_trajectories': len(self.trajs), 'n_impossible': self.impossible,
                 'flight_time_wall': flight,
                 'executed_length': float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum()) if len(path) > 1 else 0.0,
                 'executed_in_obstacle': int(self.in_obstacle(path).sum()),
                 'executed_min_clearance': float(self.clearance(path).min()),
                 'straight_line': float(np.linalg.norm(goal - start)),
                 'trajectories': [self.eval_traj(m, c) for (_, m, c) in self.trajs]}
            r['success'] = bool(reached and r['executed_in_obstacle'] == 0)
            results.append(r)
            first = r['trajectories'][0] if r['trajectories'] else {}
            rospy.loginfo('[demo] goal %d %s: reached=%s collisions=%d replans=%d first traj: T=%.2fs L=%.2fm '
                          'max|v|axis=%.3f max|a|axis=%.3f corridor_ok=%s; executed L=%.2fm min clearance=%.2fm',
                          gi + 1, 'SUCCESS' if r['success'] else 'FAIL', reached, r['executed_in_obstacle'],
                          len(self.trajs) - 1, first.get('duration', float('nan')), first.get('length', float('nan')),
                          first.get('max_abs_vel_axis', float('nan')), first.get('max_abs_acc_axis', float('nan')),
                          first.get('corridor_ok'), r['executed_length'], r['executed_min_clearance'])
        return {'goals': results, 'n_obstacle_voxels': int(len(self.obs)), 'max_vel': self.max_vel}


if __name__ == '__main__':
    rospy.init_node('demo_runner')
    out = os.environ.get('OUT', '/out')
    res = Runner().run()
    try:
        os.makedirs(out)
    except OSError:
        pass
    with open(os.path.join(out, 'runner.json'), 'w') as f:
        json.dump(res, f, indent=1)
    rospy.loginfo('[demo] runner finished, results in %s/runner.json', out)
