#!/usr/bin/env python3
"""Publishes the preset goal to /move_base_simple/goal at startup and after failures."""
import rospy
from geometry_msgs.msg import PoseStamped
import math

def publish_goal(pub, x, y, yaw):
    msg = PoseStamped()
    msg.header.stamp = rospy.Time.now()
    msg.header.frame_id = "map"
    msg.pose.position.x = x
    msg.pose.position.y = y
    msg.pose.position.z = 0.0
    # Convert yaw to quaternion (z, w components only for planar rotation)
    msg.pose.orientation.z = math.sin(yaw / 2.0)
    msg.pose.orientation.w = math.cos(yaw / 2.0)
    pub.publish(msg)
    rospy.loginfo("goal_publisher: sent goal (%.1f, %.1f, yaw=%.2f)", x, y, yaw)

def main():
    rospy.init_node('goal_publisher', anonymous=True)
    target_x = rospy.get_param('~target_x', 15.0)
    target_y = rospy.get_param('~target_y', 0.0)
    target_yaw = rospy.get_param('~target_yaw', 0.0)
    retry_interval = rospy.get_param('~retry_interval', 8.0)  # seconds between retries

    pub = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=1)

    # Wait for map and terrain analyzer to initialize before sending first goal
    rospy.sleep(12.0)

    # Send initial goal once; keep retrying until FSM acknowledges (ParkingCallback fires)
    # but stop after first successful send to avoid overriding manual RViz goals
    rate = rospy.Rate(1.0 / retry_interval)
    sent_count = 0
    while not rospy.is_shutdown():
        publish_goal(pub, target_x, target_y, target_yaw)
        sent_count += 1
        if sent_count >= 1:
            rospy.loginfo("goal_publisher: initial goal sent once, exiting (use RViz 2D Nav Goal to set new goals)")
            break
        rate.sleep()

if __name__ == '__main__':
    main()
