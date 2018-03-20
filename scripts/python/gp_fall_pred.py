#!/usr/bin/env python
import rospy
import numpy as np
from fall_detection.msg import fallState

def falldata_callback(fall_data):
    posSize = np.size(fall_data.position)
    print(fall_data)


def listener():
    rospy.init_node('listener', anonymous=True)
    rospy.Subscriber("bigman/fall_data", fallState, falldata_callback)
    rospy.spin()

if __name__ == '__main__':
    listener()