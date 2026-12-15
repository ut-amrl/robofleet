#!/usr/bin/env python
"""Robot-to-robot exchange check for the Robofleet replication demo.

Plays the role of robotA's own software (publishes odometry, localization and
status on its local topics) and of robotB's software (listens to what the
Robofleet client of robotB republishes, and sends a goal to robotA). Every
message travels robot client -> robofleet_server (WebSocket, Flatbuffers) ->
robot client. Prints per-topic counts, field checks and latency, then
"[demo] RESULT: PASS|FAIL".
"""
from __future__ import print_function

import math
import os
import sys

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from roslib.message import get_message_class

N_MSGS = int(os.environ.get("DEMO_MSGS", "100"))
RATE_HZ = float(os.environ.get("DEMO_RATE_HZ", "8"))
MIN_RATIO = float(os.environ.get("DEMO_MIN_RATIO", "0.8"))

Localization2DMsg = get_message_class("amrl_msgs/Localization2DMsg")
RobofleetStatus = get_message_class("amrl_msgs/RobofleetStatus")
if Localization2DMsg is None or RobofleetStatus is None:
    sys.exit("amrl_msgs not found on ROS_PACKAGE_PATH")


class Check(object):
    def __init__(self):
        self.sent = {}       # seq -> (send time, odom)
        self.odom_rx = {}    # seq -> latency [s]
        self.odom_bad = 0
        self.stamp_bad = 0
        self.stamp_err = []
        self.loc_rx = 0
        self.loc_bad = 0
        self.status_rx = 0
        self.goals = []

    def on_odom(self, msg):
        seq = int(round(msg.pose.pose.position.z))
        if seq not in self.sent:
            self.odom_bad += 1
            return
        t_sent, ref = self.sent[seq]
        p, q = msg.pose.pose.position, ref.pose.pose.position
        same = (abs(p.x - q.x) < 1e-9 and abs(p.y - q.y) < 1e-9
                and msg.twist.twist.linear.y == ref.twist.twist.linear.y
                and msg.child_frame_id == ref.child_frame_id
                and msg.header.frame_id == ref.header.frame_id)
        if not same:
            self.odom_bad += 1
        # Upstream encode_ros.hpp stores header.stamp as
        # RosTime(stamp.toSec(), stamp.toNSec()), i.e. total nanoseconds in the
        # uint32 nsecs field, so received stamps are shifted; report, not fail.
        if msg.header.stamp != ref.header.stamp:
            self.stamp_bad += 1
            self.stamp_err.append(abs((msg.header.stamp - ref.header.stamp).to_sec()))
        self.odom_rx[seq] = (rospy.get_rostime() - t_sent).to_sec()

    def on_loc(self, msg):
        self.loc_rx += 1
        if msg.map != "UT_Campus" or abs(msg.pose.theta - msg.pose.x / 10.0) > 1e-4:
            self.loc_bad += 1

    def on_status(self, msg):
        if msg.location == "cyberspace" and msg.is_ok:
            self.status_rx += 1

    def on_goal(self, msg):
        self.goals.append(msg)


def main():
    rospy.init_node("fleet_check")
    c = Check()
    pub_odom = rospy.Publisher("/odometry/raw", Odometry, queue_size=10)
    pub_loc = rospy.Publisher("/localization", Localization2DMsg, queue_size=10)
    pub_status = rospy.Publisher("/status", RobofleetStatus, queue_size=10)
    pub_goal = rospy.Publisher("/goal_cmd", PoseStamped, queue_size=10)
    rospy.Subscriber("/robotB/rx/odometry", Odometry, c.on_odom)
    rospy.Subscriber("/robotB/rx/localization", Localization2DMsg, c.on_loc)
    rospy.Subscriber("/robotB/rx/status", RobofleetStatus, c.on_status)
    rospy.Subscriber("/move_base_simple/goal", PoseStamped, c.on_goal)
    rospy.sleep(2.0)

    rate = rospy.Rate(RATE_HZ)
    for i in range(1, N_MSGS + 1):
        now = rospy.get_rostime()
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = 5.0 * math.sin(i / 10.0)
        odom.pose.pose.position.y = 5.0 * math.cos(i / 10.0)
        odom.pose.pose.position.z = float(i)  # sequence tag
        odom.twist.twist.linear.y = 0.01 * i
        c.sent[i] = (now, odom)
        pub_odom.publish(odom)

        loc = Localization2DMsg()
        loc.header.stamp = now
        loc.map = "UT_Campus"
        loc.pose.x = float(i)
        loc.pose.theta = i / 10.0
        pub_loc.publish(loc)

        st = RobofleetStatus()
        st.status = "replication demo"
        st.is_ok = True
        st.battery_level = 0.5
        st.location = "cyberspace"
        pub_status.publish(st)

        if i % 25 == 0:
            goal = PoseStamped()
            goal.header.stamp = now
            goal.header.frame_id = "map"
            goal.pose.position.x = float(i)
            goal.pose.orientation.w = 1.0
            pub_goal.publish(goal)
        rate.sleep()
    rospy.sleep(2.0)

    lat = sorted(c.odom_rx.values())
    n_odom = len(lat)
    print("[demo] sent %d odometry + %d localization + %d status msgs at %.0f Hz (robotA)"
          % (N_MSGS, N_MSGS, N_MSGS, RATE_HZ))
    print("[demo] robotB odometry: received %d/%d unique, %d with pose/twist/frame mismatch"
          % (n_odom, N_MSGS, c.odom_bad))
    if lat:
        print("[demo] robotA->server->robotB latency: median %.1f ms, p95 %.1f ms, max %.1f ms"
              % (1e3 * lat[len(lat) // 2], 1e3 * lat[int(0.95 * (len(lat) - 1))], 1e3 * lat[-1]))
    if c.stamp_err:
        print("[demo] robotB odometry header.stamp differs in %d/%d msgs (max %.3f s): "
              "upstream encoder writes toNSec() into the uint32 nsecs field"
              % (c.stamp_bad, n_odom, max(c.stamp_err)))
    print("[demo] robotB localization: received %d/%d, %d mismatched" % (c.loc_rx, N_MSGS, c.loc_bad))
    print("[demo] robotB status (rate-limited to 1 Hz by robotA config): received %d" % c.status_rx)
    goals_x = [g.pose.position.x for g in c.goals]
    print("[demo] robotA goals from robotB: received %d/%d %s" % (len(goals_x), N_MSGS // 25, goals_x))

    ok = (n_odom >= MIN_RATIO * N_MSGS and c.odom_bad == 0
          and c.loc_rx >= MIN_RATIO * N_MSGS and c.loc_bad == 0
          and c.status_rx >= 1 and len(goals_x) == N_MSGS // 25)
    print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
