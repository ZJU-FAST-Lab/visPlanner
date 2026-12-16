#!/usr/bin/env python3
"""Headless visPlanner tracking demo monitor.

Sends a goal to the target drone (drone_1, replaces the RViz "3D Nav Goal"),
then follows both simulated drones and the global obstacle map, and reports:
tracker-target distance, field-of-view visibility (90 deg / 0.5-7 m, the
simulator settings of the tracker's predictor), line-of-sight occlusion by
obstacles, and tracker clearance to obstacles. Prints "[demo] RESULT: PASS|FAIL".
"""
import math
import os
import sys

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2

RES = 0.1  # map resolution of random_forest


class Monitor:
    def __init__(self):
        self.goal = [float(v) for v in os.environ.get("DEMO_GOAL", "10.0 -3.5 1.0").split()]
        self.timeout = float(os.environ.get("DEMO_TIMEOUT", "90"))
        self.tracker = None
        self.target = None
        self.tracker_yaw = 0.0
        self.tracker_start = None
        self.tracker_path = 0.0
        self.target_path = 0.0
        self.last_tracker = None
        self.last_target = None
        self.occ = None
        self.occ_pts = None
        rospy.Subscriber("/drone_0_visual_slam/odom", Odometry, self.cb_tracker, queue_size=10)
        rospy.Subscriber("/drone_1_visual_slam/odom", Odometry, self.cb_target, queue_size=10)
        rospy.Subscriber("/global_map", PointCloud2, self.cb_map, queue_size=1)
        self.goal_pub = rospy.Publisher("/goal", PoseStamped, queue_size=1, latch=True)

    @staticmethod
    def pos(msg):
        p = msg.pose.pose.position
        return np.array([p.x, p.y, p.z])

    def cb_tracker(self, msg):
        p = self.pos(msg)
        q = msg.pose.pose.orientation
        self.tracker_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if self.last_tracker is not None:
            self.tracker_path += float(np.linalg.norm(p - self.last_tracker))
        if self.tracker_start is None:
            self.tracker_start = p
        self.last_tracker = p
        self.tracker = p

    def cb_target(self, msg):
        p = self.pos(msg)
        if self.last_target is not None:
            self.target_path += float(np.linalg.norm(p - self.last_target))
        self.last_target = p
        self.target = p

    def cb_map(self, msg):
        if self.occ is not None:
            return
        pts = np.array(list(pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)))
        if pts.size == 0:
            return
        self.occ_pts = pts
        self.occ = set(map(tuple, np.floor(pts / RES).astype(int)))
        rospy.loginfo("[demo] global map received: %d obstacle points", len(pts))

    def occupied(self, p, inflate=0):
        c = np.floor(p / RES).astype(int)
        r = range(-inflate, inflate + 1)
        return any((c[0] + i, c[1] + j, c[2] + k) in self.occ for i in r for j in r for k in r)

    def line_of_sight(self, a, b):
        n = max(2, int(np.linalg.norm(b - a) / (RES / 2)))
        for t in np.linspace(0.0, 1.0, n)[1:-1]:
            if self.occupied(a + t * (b - a)):
                return False
        return True

    def clearance(self, p):
        return float(np.min(np.linalg.norm(self.occ_pts - p, axis=1)))

    def in_fov(self, a, b):
        d = b - a
        dist = float(np.linalg.norm(d))
        if not 0.5 <= dist <= 7.0:
            return False
        ang = math.atan2(d[1], d[0]) - self.tracker_yaw
        ang = math.atan2(math.sin(ang), math.cos(ang))
        return abs(ang) <= math.radians(45.0)

    def run(self):
        wait_until = rospy.Time.now() + rospy.Duration(60.0)
        rate = rospy.Rate(10)
        while not rospy.is_shutdown() and (self.tracker is None or self.target is None or self.occ is None):
            if rospy.Time.now() > wait_until:
                print("[demo] no odometry/map after 60 s", flush=True)
                print("[demo] RESULT: FAIL", flush=True)
                return 1
            rate.sleep()
        rospy.sleep(3.0)  # let both planners finish initialisation
        g = PoseStamped()
        g.header.frame_id = "world"
        g.header.stamp = rospy.Time.now()
        g.pose.position.x, g.pose.position.y, g.pose.position.z = self.goal
        g.pose.orientation.w = 1.0
        self.goal_pub.publish(g)
        print("[demo] goal sent to target drone: %s" % self.goal, flush=True)
        goal = np.array(self.goal)

        t0 = rospy.Time.now()
        samples, fov_ok, los_ok, vis_ok = 0, 0, 0, 0
        dists, clear = [], []
        reached_at = None
        last_print = -1
        while not rospy.is_shutdown():
            el = (rospy.Time.now() - t0).to_sec()
            if el > self.timeout:
                break
            a, b = self.tracker.copy(), self.target.copy()
            d = float(np.linalg.norm(b - a))
            f = self.in_fov(a, b)
            s = self.line_of_sight(a, b)
            samples += 1
            fov_ok += f
            los_ok += s
            vis_ok += f and s
            dists.append(d)
            clear.append(self.clearance(a))
            if int(el) != last_print:
                last_print = int(el)
                print("[demo] t=%5.1fs tracker=(%6.2f,%6.2f,%5.2f) target=(%6.2f,%6.2f,%5.2f) "
                      "dist=%5.2f in_fov=%d los=%d clearance=%4.2f"
                      % (el, a[0], a[1], a[2], b[0], b[1], b[2], d, f, s, clear[-1]), flush=True)
            if reached_at is None and np.linalg.norm(b[:2] - goal[:2]) < 0.5:
                reached_at = el
                print("[demo] target reached goal at t=%.1fs" % el, flush=True)
            if reached_at is not None and el - reached_at > 5.0:
                break
            rate.sleep()

        if samples == 0:
            print("[demo] RESULT: FAIL", flush=True)
            return 1
        dists = np.array(dists)
        min_clear = min(clear)
        tracker_moved = float(np.linalg.norm(self.tracker - self.tracker_start))
        print("[demo] ---- summary ----", flush=True)
        print("[demo] target path %.1f m, reached goal: %s" % (self.target_path, reached_at is not None), flush=True)
        print("[demo] tracker path %.1f m (net displacement %.1f m)" % (self.tracker_path, tracker_moved), flush=True)
        print("[demo] tracker-target distance: mean %.2f  min %.2f  max %.2f m (desired 2.5-3.5 m)"
              % (dists.mean(), dists.min(), dists.max()), flush=True)
        print("[demo] target in tracker FOV (90 deg, 0.5-7 m): %.1f%%" % (100.0 * fov_ok / samples), flush=True)
        print("[demo] line of sight free of obstacles: %.1f%%" % (100.0 * los_ok / samples), flush=True)
        print("[demo] visible (FOV and line of sight): %.1f%%" % (100.0 * vis_ok / samples), flush=True)
        print("[demo] tracker minimum clearance to obstacles: %.2f m (collision: %s)"
              % (min_clear, min_clear < 0.1), flush=True)
        ok = (reached_at is not None and tracker_moved > 10.0 and min_clear >= 0.1
              and dists.max() < 7.0 and vis_ok / samples >= 0.8)
        print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"), flush=True)
        return 0 if ok else 1


def main():
    rospy.init_node("visplanner_demo_monitor", disable_signals=True)
    return Monitor().run()


if __name__ == "__main__":
    sys.exit(main())
