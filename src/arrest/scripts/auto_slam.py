#!/usr/bin/env python
# -*- coding: UTF-8 -*-
"""按 waypoints.xml 依次导航到各个航点。在0.1m圆内视为到达。

订阅 /auto_slam，收到任意消息后读取航点文件，逐个发送 move_base 目标；
全部到达后向 /get_pos 发布一次 "1"。
"""
import os
from xml.dom.minidom import parse

import actionlib
import rospy
import tf
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from std_msgs.msg import String
from tf_conversions import transformations

from math import pi
from math import hypot


def default_waypoints_file():
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.normpath(os.path.join(here, '..', 'data', 'waypoints.xml'))


class navigation_demo:
    def __init__(self):
        self.set_pose_pub = rospy.Publisher('/initialpose',
                                            PoseWithCovarianceStamped, queue_size=5)

        self.move_base = actionlib.SimpleActionClient("move_base",
                                                      MoveBaseAction)
        self.move_base.wait_for_server(rospy.Duration(60))

        self.tf_listener = tf.TransformListener()
        self.base_frame = rospy.get_param('~base_frame', 'base_link')
        self.waypoint_tolerance = float(
            rospy.get_param('~waypoint_tolerance', 0.1))
        self.get_point = rospy.Publisher('get_pos', String, queue_size=5)

        self.plist = []
        self.success_count = 0

    def set_plist(self, plist):
        self.plist = plist

    def set_pose(self, p):
        if self.move_base is None:
            return False

        x, y, th = p

        pose = PoseWithCovarianceStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = 'map'
        pose.pose.pose.position.x = x
        pose.pose.pose.position.y = y
        q = transformations.quaternion_from_euler(0.0, 0.0, th / 180.0 * pi)
        pose.pose.pose.orientation.x = q[0]
        pose.pose.pose.orientation.y = q[1]
        pose.pose.pose.orientation.z = q[2]
        pose.pose.pose.orientation.w = q[3]

        self.set_pose_pub.publish(pose)
        return True

    def _done_cb(self, status, result):
        rospy.loginfo("navigation done! status:%d result:%s" % (status, result))

    def _active_cb(self):
        rospy.loginfo("[Navi] navigation has be actived")

    def _feedback_cb(self, feedback):
        rospy.loginfo("[Navi] navigation feedback\r\n%s" % feedback)

    def goto(self, p):
        goal = MoveBaseGoal()

        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = p[0]
        goal.target_pose.pose.position.y = p[1]
        goal.target_pose.pose.position.z = p[2]
        goal.target_pose.pose.orientation.x = p[3]
        goal.target_pose.pose.orientation.y = p[4]
        goal.target_pose.pose.orientation.z = p[5]
        goal.target_pose.pose.orientation.w = p[6]

        self.move_base.send_goal(goal, self._done_cb, self._active_cb,
                                 self._feedback_cb)

        reached_radius = False
        deadline = rospy.Time.now() + rospy.Duration(60)
        while not rospy.is_shutdown() and rospy.Time.now() < deadline:
            # Treat entering the waypoint's 2D radius as arrival, regardless
            # of the goal orientation or move_base's own position tolerance.
            try:
                position, _ = self.tf_listener.lookupTransform(
                    'map', self.base_frame, rospy.Time(0))
                distance = hypot(position[0] - p[0], position[1] - p[1])
                if distance <= self.waypoint_tolerance:
                    reached_radius = True
                    rospy.loginfo(
                        "[Navi] arrived within %.2f m of waypoint (%.3f m)",
                        self.waypoint_tolerance, distance)
                    self.move_base.cancel_goal()
                    break
            except (tf.LookupException, tf.ConnectivityException,
                    tf.ExtrapolationException):
                pass

            if self.move_base.wait_for_result(rospy.Duration(0.1)):
                state = self.move_base.get_state()
                break

        state = self.move_base.get_state()
        if reached_radius or state == GoalStatus.SUCCEEDED:
            self.success_count += 1
            if len(self.plist) == self.success_count:
                rospy.loginfo("arrived goal point")
                self.get_point.publish("1")
        return True

    def cancel(self):
        self.move_base.cancel_all_goals()
        return True


def load_waypoints(path):
    doc = parse(path)
    root_element = doc.documentElement
    points = root_element.getElementsByTagName("Waypoint")

    plist = []
    for p in points:
        point = [0] * 7
        point[0] = float(p.getElementsByTagName("Pos_x")[0].childNodes[0].data)
        point[1] = float(p.getElementsByTagName("Pos_y")[0].childNodes[0].data)
        point[2] = float(p.getElementsByTagName("Pos_z")[0].childNodes[0].data)
        point[3] = float(p.getElementsByTagName("Ori_x")[0].childNodes[0].data)
        point[4] = float(p.getElementsByTagName("Ori_y")[0].childNodes[0].data)
        point[5] = float(p.getElementsByTagName("Ori_z")[0].childNodes[0].data)
        point[6] = float(p.getElementsByTagName("Ori_w")[0].childNodes[0].data)
        plist.append(point)
    return plist


def callback(msg):
    waypoints_file = rospy.get_param('~waypoints_file', default_waypoints_file())

    rospy.loginfo("set pose...")
    plist = load_waypoints(waypoints_file)
    print(plist)

    navi = navigation_demo()

    rospy.loginfo("goto goal...")
    navi.set_plist(plist)

    for waypoint in plist:
        navi.goto(waypoint)


if __name__ == "__main__":
    rospy.init_node('auto_slam_node', anonymous=True)
    rospy.Subscriber("auto_slam", String, callback)

    rospy.spin()
