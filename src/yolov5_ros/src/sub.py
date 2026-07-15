#!/usr/bin/env python3

import rospy
from sensor_msgs.msg import Image


def image_callback(_msg):
    rospy.loginfo("received image frame")


def main():
    rospy.init_node("simple_image_subscriber")
    rospy.Subscriber(
        "/camera0/camera_node/image_raw",
        Image,
        image_callback,
        queue_size=1,
    )
    rospy.spin()


if __name__ == "__main__":
    main()
