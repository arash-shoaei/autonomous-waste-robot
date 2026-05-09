#!/usr/bin/env python3

import rospy
import math
from geometry_msgs.msg import Point
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import String


# ---- joint angle limits in degrees ----
# move each joint by hand to its physical stop and measure the angle
# replace the None values when mechatronics team confirms the real limits
JOINT_LIMITS = {
    'base':     (-180.0, 180.0),  # rotates full circle, assumed safe
    'shoulder': (None, None),     # measure on real robot
    'elbow':    (None, None),     # measure on real robot
    'wrist':    (None, None),     # measure on real robot
}

# ---- torque limits in newton meters ----
# ask mechatronics team for: nema23 rated torque, gearbox efficiency,
# and the weight of each arm segment
# leave as None until they provide the values — torque check will be skipped
MAX_TORQUE_SHOULDER  = None   # waiting for mechatronics team
MAX_TORQUE_ELBOW     = None   # waiting for mechatronics team
MAX_TORQUE_WRIST     = None   # waiting for mechatronics team
WEIGHT_SEGMENT_1     = None   # kg — weigh on real robot
WEIGHT_SEGMENT_2     = None   # kg
WEIGHT_SEGMENT_3     = None   # kg
WEIGHT_GRIPPER       = None   # kg
MAX_OBJECT_WEIGHT    = None   # kg — heaviest piece of waste we expect to pick

# ---- safety buffers around the arm reach limits ----
# we stay 2cm inside the absolute limits to avoid dangerous edge positions
# and we refuse targets closer than 5cm to the vertical axis (singularity zone)
REACH_BUFFER    = 0.02   # meters
SINGULARITY_GAP = 0.05   # meters


class ArmController:

    def __init__(self):
        rospy.init_node('ik_arm_controller', anonymous=True)

        # confirmed measurements from the team (millimeters converted to meters)
        self.L1 = 0.102   # shoulder to elbow
        self.L2 = 0.116   # elbow to wrist
        self.L3 = 0.064   # wrist to gripper tip (always hangs straight down)

        # the 2-link reach is L1+L2 with a small safety buffer on each end
        self.max_reach = (self.L1 + self.L2) - REACH_BUFFER
        self.min_reach = abs(self.L1 - self.L2) + REACH_BUFFER

        rospy.loginfo(
            f"Arm ready — L1={self.L1}m L2={self.L2}m L3={self.L3}m  "
            f"reach window: {self.min_reach:.3f}m to {self.max_reach:.3f}m"
        )

        rospy.Subscriber('/control/arm_target', Point, self.handle_target)

        self.pub_joints = rospy.Publisher(
            '/arm_controller/command', JointTrajectory, queue_size=10
        )
        # we only publish OUT_OF_RANGE here
        # SUCCESS comes from stepper_bridge after the stm32 confirms DONE
        self.pub_status = rospy.Publisher(
            '/control/arm_status', String, queue_size=10
        )

        rospy.loginfo("Arm controller ready.")

    def joints_within_limits(self, base, shoulder, elbow, wrist):
        angles = {
            'base':     math.degrees(base),
            'shoulder': math.degrees(shoulder),
            'elbow':    math.degrees(elbow),
            'wrist':    math.degrees(wrist),
        }

        for joint_name, angle in angles.items():
            low, high = JOINT_LIMITS[joint_name]

            if low is None or high is None:
                # limits not set yet — warn every 30 seconds and skip the check
                rospy.logwarn_throttle(
                    30,
                    f"Joint limits for {joint_name} not set yet "
                    f"— skipping limit check (ask mechatronics team)"
                )
                continue

            if not (low <= angle <= high):
                rospy.logwarn(
                    f"{joint_name} angle {angle:.1f}deg is outside "
                    f"physical limits [{low}, {high}] — refusing this target"
                )
                return False

        return True

    def torque_is_safe(self, shoulder_angle, elbow_angle):
        # skip the check if mechatronics team hasnt given us the values yet
        needed = [
            MAX_TORQUE_SHOULDER, MAX_TORQUE_ELBOW, MAX_TORQUE_WRIST,
            WEIGHT_SEGMENT_1, WEIGHT_SEGMENT_2, WEIGHT_SEGMENT_3,
            WEIGHT_GRIPPER, MAX_OBJECT_WEIGHT
        ]
        if any(v is None for v in needed):
            rospy.logwarn_throttle(
                10,
                "Torque check is disabled — waiting for motor specs "
                "from mechatronics team"
            )
            return True  # let the arm move until we have real data

        # ---- fill in the calculation below once values are available ----
        # g = 9.81
        # elbow_torque = (WEIGHT_SEGMENT_3 + WEIGHT_GRIPPER + MAX_OBJECT_WEIGHT) \
        #                * g * self.L3 * math.cos(elbow_angle)
        # shoulder_torque = WEIGHT_SEGMENT_2 * g * (self.L2/2) * math.cos(shoulder_angle) \
        #                   + (WEIGHT_SEGMENT_3 + WEIGHT_GRIPPER + MAX_OBJECT_WEIGHT) \
        #                   * g * self.L2 * math.cos(shoulder_angle) + elbow_torque
        # if shoulder_torque > MAX_TORQUE_SHOULDER:
        #     rospy.logwarn(f"Shoulder torque too high ({shoulder_torque:.2f}Nm)")
        #     return False
        # if elbow_torque > MAX_TORQUE_ELBOW:
        #     rospy.logwarn(f"Elbow torque too high ({elbow_torque:.2f}Nm)")
        #     return False

        return True

    def solve_ik(self, x, y, z):
        # the arm has 3 segments but segment 3 always hangs straight down
        # so the problem simplifies to a 2-link arm reaching for the wrist point
        # which sits directly above the gripper target by L3

        try:
            # check we are not in the singularity zone directly above the base
            horizontal_distance = math.sqrt(x**2 + y**2)
            if horizontal_distance < SINGULARITY_GAP:
                rospy.logwarn(
                    f"Target is too close to directly above the arm base "
                    f"(horizontal distance only {horizontal_distance:.3f}m) — refusing"
                )
                return None

            # the wrist needs to be L3 higher than the actual target
            # because segment 3 hangs straight down from the wrist
            wrist_x = x
            wrist_y = y
            wrist_z = z + self.L3

            # base rotates to point toward the target horizontally
            base_angle = math.atan2(wrist_y, wrist_x)

            # flat distance from the arm base to the wrist point
            flat_dist = math.sqrt(wrist_x**2 + wrist_y**2)

            # straight line distance from the shoulder joint to the wrist
            shoulder_to_wrist = math.sqrt(flat_dist**2 + wrist_z**2)

            # check if the wrist point is within what the two links can reach
            if shoulder_to_wrist > self.max_reach:
                rospy.logwarn(
                    f"Target is too far — shoulder needs to reach "
                    f"{shoulder_to_wrist:.3f}m but max is {self.max_reach:.3f}m"
                )
                return None

            if shoulder_to_wrist < self.min_reach:
                rospy.logwarn(
                    f"Target is too close — shoulder needs only "
                    f"{shoulder_to_wrist:.3f}m but min is {self.min_reach:.3f}m"
                )
                return None

            # elbow angle using law of cosines
            cos_elbow = (
                (self.L1**2 + self.L2**2 - shoulder_to_wrist**2) /
                (2 * self.L1 * self.L2)
            )
            cos_elbow   = max(-1.0, min(1.0, cos_elbow))  # clamp for float safety
            elbow_angle = math.pi - math.acos(cos_elbow)

            # shoulder angle using law of cosines
            elevation      = math.atan2(wrist_z, flat_dist)
            cos_shoulder   = (
                (self.L1**2 + shoulder_to_wrist**2 - self.L2**2) /
                (2 * self.L1 * shoulder_to_wrist)
            )
            cos_shoulder   = max(-1.0, min(1.0, cos_shoulder))
            shoulder_angle = elevation + math.acos(cos_shoulder)

            # wrist angle: keeps segment 3 hanging straight down
            # regardless of how the shoulder and elbow are positioned
            wrist_angle = -(shoulder_angle + elbow_angle)

            return [base_angle, shoulder_angle, elbow_angle, wrist_angle]

        except ValueError as e:
            rospy.logerr(f"IK math error: {e}")
            return None

    def handle_target(self, msg):
        rospy.loginfo(
            f"Arm got target: x={msg.x:.3f} y={msg.y:.3f} z={msg.z:.3f}"
        )

        angles = self.solve_ik(msg.x, msg.y, msg.z)

        if angles is None:
            self.pub_status.publish("OUT_OF_RANGE")
            return

        # check the calculated angles are within the physical joint limits
        if not self.joints_within_limits(*angles):
            self.pub_status.publish("OUT_OF_RANGE")
            return

        # check the motors can handle the torque at this position
        if not self.torque_is_safe(angles[1], angles[2]):
            self.pub_status.publish("OUT_OF_RANGE")
            return

        # build the joint trajectory message and send it to the stepper bridge
        traj = JointTrajectory()
        traj.joint_names = ['base_joint', 'shoulder_joint', 'elbow_joint', 'wrist_joint']

        point = JointTrajectoryPoint()
        point.positions      = angles
        point.time_from_start = rospy.Duration(2.0)
        traj.points.append(point)

        self.pub_joints.publish(traj)

        rospy.loginfo(
            f"Arm moving — "
            f"base: {math.degrees(angles[0]):.1f}deg  "
            f"shoulder: {math.degrees(angles[1]):.1f}deg  "
            f"elbow: {math.degrees(angles[2]):.1f}deg  "
            f"wrist: {math.degrees(angles[3]):.1f}deg"
        )
        # SUCCESS will come from stepper_bridge once stm32 sends DONE


if __name__ == '__main__':
    try:
        ArmController()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
