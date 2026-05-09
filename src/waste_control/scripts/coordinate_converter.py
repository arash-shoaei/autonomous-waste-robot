#!/usr/bin/env python3

import rospy
import math
from geometry_msgs.msg import Point


# ---- camera mounting position on the robot ----
# measure all four values with a ruler on the real robot before running
# the ai team gives us where the object is in camera space
# we convert that to where it is in robot space so the arm can reach it

# how far forward the camera lens is from the center of the robot base (meters)
CAMERA_FORWARD  = 0.10   # measure on real robot

# how far left (+) or right (-) the camera is from the robot centerline (meters)
CAMERA_SIDEWAYS = 0.00   # measure on real robot

# how high the camera is above the ground (meters)
CAMERA_HEIGHT   = 0.25   # measure on real robot

# how many degrees the camera is tilted downward
# 0 = pointing straight ahead, 30 = tilted 30 degrees toward the ground
CAMERA_TILT_DEG = 30.0   # measure on real robot


class CoordinateConverter:

    def __init__(self):
        rospy.init_node('coordinate_converter', anonymous=True)

        self.tilt = math.radians(CAMERA_TILT_DEG)

        rospy.loginfo(
            f"Camera is {CAMERA_FORWARD}m forward, {CAMERA_SIDEWAYS}m sideways, "
            f"{CAMERA_HEIGHT}m high, tilted {CAMERA_TILT_DEG}deg down"
        )

        # receive raw detections from the ai team (in camera frame)
        rospy.Subscriber('/ai/raw_detection', Point, self.convert)

        # publish converted positions to the state machine (in robot frame)
        self.pub = rospy.Publisher('/ai/detected_waste_3d', Point, queue_size=10)

        rospy.loginfo("Coordinate converter ready.")

    def convert(self, msg):
        # the ai team gives us coordinates in camera frame where:
        #   x = how far right of center in the image
        #   y = how far down in the image
        #   z = how far forward from the camera lens
        #
        # we need to convert this to robot frame where:
        #   x = how far forward from the robot center
        #   y = how far left from the robot centerline
        #   z = height above the ground

        cam_right   =  msg.x
        cam_down    =  msg.y
        cam_forward =  msg.z

        # step 1: rotate the camera coordinates to account for the downward tilt
        # this is basically rotating the coordinate system by CAMERA_TILT_DEG degrees
        level_forward = cam_forward * math.cos(self.tilt) - cam_down * math.sin(self.tilt)
        level_up      = cam_forward * math.sin(self.tilt) + cam_down * math.cos(self.tilt)
        level_left    = -cam_right  # camera right = robot left (flip sign)

        # step 2: add the camera mounting offset to get position in robot frame
        robot_x = level_forward + CAMERA_FORWARD
        robot_y = level_left    + CAMERA_SIDEWAYS
        robot_z = level_up      + CAMERA_HEIGHT

        result = Point(x=robot_x, y=robot_y, z=robot_z)

        rospy.loginfo(
            f"Camera sees ({msg.x:.2f}, {msg.y:.2f}, {msg.z:.2f}) → "
            f"Robot frame ({robot_x:.2f}, {robot_y:.2f}, {robot_z:.2f})"
        )

        self.pub.publish(result)


if __name__ == '__main__':
    try:
        CoordinateConverter()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
