#!/usr/bin/env python3

import rospy
import math
from std_msgs.msg import String, Float32
from geometry_msgs.msg import Point, Twist

# ---- how close the robot stops from the object before picking (meters) ----
# we confirmed 25cm is safe because the arm reaches up to 28.2cm
STOP_DISTANCE_FROM_OBJECT = 0.25

# ---- when the robot is within 35cm it starts slowing down ----
START_SLOWING_DISTANCE = 0.35

# ---- anything beyond 1.8m the vl53l0x sensor is unreliable ----
TOF_MAX_RANGE = 1.80

# ---- if tof reads more than 50cm during picking, object probably rolled away ----
OBJECT_GONE_DISTANCE = 0.50

# ---- how close to the wall behind the bin means we are home ----
# place your bin against a wall and measure the distance from robot front to wall
BIN_WALL_DISTANCE = 0.20

# ---- how many tof readings we average together to smooth out noise ----
TOF_SAMPLES = 5

# ---- where the arm should drop waste into the bin ----
# measure these three values on the real robot with a ruler
# x = how far forward the bin opening is from the arm base
# y = left/right (0 means centered)
# z = height of the bin opening from the ground
BIN_DROP_X = 0.15   # measure on real robot
BIN_DROP_Y = 0.00   # measure on real robot
BIN_DROP_Z = 0.10   # measure on real robot

# ---- speed limits so the robot doesnt drive too aggressively ----
TOP_DRIVE_SPEED = 0.25  # meters per second
TOP_TURN_SPEED  = 0.80  # radians per second

# ---- if a state takes longer than this we assume something went wrong ----
STATE_TIMEOUT_SECONDS = 25.0


class WasteRobotFSM:

    def __init__(self):
        rospy.init_node('decision_layer_fsm', anonymous=True)

        # read the driving gains from the launch file so we can tune
        # them without touching the code (just edit software_stack.launch)
        self.drive_gain = rospy.get_param('~linear_kp',  0.6)
        self.turn_gain  = rospy.get_param('~angular_kp', 1.2)
        rospy.loginfo(f"Drive gain: {self.drive_gain}  Turn gain: {self.turn_gain}")

        # current robot state
        self.state           = 'IDLE'
        self.state_start     = rospy.Time.now()

        # the waste object position the AI team detected
        self.target          = None

        # feedback from the arm (SUCCESS or OUT_OF_RANGE)
        self.arm_feedback    = None

        # latest tof reading after averaging
        self.tof_distance    = -1.0
        self.tof_samples     = []

        # where to drop waste (set from constants above)
        self.bin_drop_point  = Point(x=BIN_DROP_X, y=BIN_DROP_Y, z=BIN_DROP_Z)

        # we record how long approaching took so returning can drive
        # back for the same amount of time (option c navigation)
        self.approach_duration   = 0.0
        self.approach_clock      = None

        # sub-steps inside PICKING and PLACING states
        self.pick_step       = 'OPEN_GRIPPER'
        self.pick_step_start = rospy.Time.now()
        self.place_step      = 'MOVE_TO_BIN'
        self.place_step_start = rospy.Time.now()

        # listen for incoming messages
        rospy.Subscriber('/ai/detected_waste_3d', Point,   self.got_detection)
        rospy.Subscriber('/control/arm_status',   String,  self.got_arm_status)
        rospy.Subscriber('/sensor/tof_distance',  Float32, self.got_tof)
        rospy.Subscriber('/emergency_stop',       String,  self.emergency_stop)

        # channels we publish commands on
        self.pub_arm     = rospy.Publisher('/control/arm_target',   Point,  queue_size=10)
        self.pub_state   = rospy.Publisher('/system/current_state', String, queue_size=10)
        self.pub_gripper = rospy.Publisher('/gripper/command',      String, queue_size=10)
        self.pub_wheels  = rospy.Publisher('/cmd_vel',              Twist,  queue_size=10)

        rospy.loginfo("Robot brain started and ready.")

    # ------------------------------------------------------------------
    # incoming message handlers
    # ------------------------------------------------------------------

    def got_detection(self, msg):
        # only accept a new detection when we are actually looking for work
        if self.state not in ['IDLE', 'DETECTING']:
            return

        # sanity check the coordinates the software team sent us
        # reject anything that doesnt make sense in the real world
        if msg.x <= 0:
            rospy.logwarn(f"AI: object is behind the robot (x={msg.x:.2f}) — ignoring")
            return
        if msg.x > 2.0:
            rospy.logwarn(f"AI: object is too far away (x={msg.x:.2f}m) — ignoring")
            return
        if msg.z < 0 or msg.z > 0.5:
            rospy.logwarn(f"AI: height doesnt make sense (z={msg.z:.2f}m) — ignoring")
            return
        if abs(msg.y) > 0.3:
            rospy.logwarn(f"AI: object too far to the side (y={msg.y:.2f}m) — ignoring")
            return

        self.target       = msg
        self.arm_feedback = None
        self.go_to('APPROACHING')
        rospy.loginfo(f"New target: x={msg.x:.2f} y={msg.y:.2f} z={msg.z:.2f}")

    def got_arm_status(self, msg):
        self.arm_feedback = msg.data
        rospy.loginfo(f"Arm says: {msg.data}")

    def got_tof(self, msg):
        # keep a rolling average of the last few readings to smooth out noise
        if 0 < msg.data <= TOF_MAX_RANGE:
            self.tof_samples.append(msg.data)
            if len(self.tof_samples) > TOF_SAMPLES:
                self.tof_samples.pop(0)
            self.tof_distance = sum(self.tof_samples) / len(self.tof_samples)
        else:
            self.tof_distance = -1.0

    def emergency_stop(self, msg):
        # someone hit the emergency stop — freeze everything immediately
        rospy.logwarn("EMERGENCY STOP — freezing robot")
        self.stop_wheels()
        self.pub_gripper.publish("OPEN")
        self.pick_step  = 'OPEN_GRIPPER'
        self.place_step = 'MOVE_TO_BIN'
        self.go_to('IDLE')

    # ------------------------------------------------------------------
    # helper functions
    # ------------------------------------------------------------------

    def go_to(self, new_state):
        rospy.loginfo(f"State change: {self.state} --> {new_state}")
        self.state            = new_state
        self.state_start      = rospy.Time.now()
        # bug fix: reset step timers every time we enter a new state
        # so PICKING and PLACING never start with a stale elapsed time
        self.pick_step_start  = rospy.Time.now()
        self.place_step_start = rospy.Time.now()

    def stop_wheels(self):
        self.pub_wheels.publish(Twist())

    def tof_ok(self):
        return 0 < self.tof_distance <= TOF_MAX_RANGE

    def timed_out(self):
        elapsed = (rospy.Time.now() - self.state_start).to_sec()
        if elapsed > STATE_TIMEOUT_SECONDS:
            rospy.logwarn(f"Timed out in {self.state} after {elapsed:.1f}s — resetting")
            return True
        return False

    def drive_forward(self, speed):
        cmd = Twist()
        cmd.linear.x = speed
        self.pub_wheels.publish(cmd)

    def drive_backward(self, speed):
        cmd = Twist()
        cmd.linear.x = -speed
        self.pub_wheels.publish(cmd)

    def drive_toward_object(self):
        # returns True when the robot is close enough to start picking

        if not self.tof_ok():
            # sensor out of range — just creep forward and hope for the best
            self.drive_forward(0.15)
            return False

        # close enough — stop and pick
        if self.tof_distance <= STOP_DISTANCE_FROM_OBJECT:
            self.stop_wheels()
            return True

        # getting close — slow way down to avoid overshooting
        if self.tof_distance <= START_SLOWING_DISTANCE:
            self.drive_forward(0.08)
            return False

        # still far — drive at normal speed and steer toward the object
        cmd = Twist()
        cmd.linear.x = min(self.drive_gain * self.tof_distance, TOP_DRIVE_SPEED)
        if self.target:
            # if object is to the right (negative y in robot frame) turn right
            cmd.angular.z = max(
                min(-self.turn_gain * self.target.y, TOP_TURN_SPEED),
                -TOP_TURN_SPEED
            )
        self.pub_wheels.publish(cmd)
        return False

    # ------------------------------------------------------------------
    # main loop
    # ------------------------------------------------------------------

    def run(self):
        rate = rospy.Rate(10)  # runs 10 times per second

        while not rospy.is_shutdown():

            # always broadcast what state we are in for debugging
            self.pub_state.publish(self.state)

            # -------------------------------------------------------
            # IDLE — clean up everything then go look for work
            # -------------------------------------------------------
            if self.state == 'IDLE':
                self.target           = None
                self.arm_feedback     = None
                self.approach_duration = 0.0
                self.approach_clock   = None
                self.pick_step        = 'OPEN_GRIPPER'
                self.place_step       = 'MOVE_TO_BIN'
                self.tof_samples      = []
                self.go_to('DETECTING')

            # -------------------------------------------------------
            # DETECTING — sit here and wait for the AI to find something
            # -------------------------------------------------------
            elif self.state == 'DETECTING':
                rospy.loginfo_throttle(5, "Looking for waste objects...")

            # -------------------------------------------------------
            # APPROACHING — drive toward the detected object
            # stop when tof confirms we are 25cm away
            # also record how long this takes for the return trip
            # -------------------------------------------------------
            elif self.state == 'APPROACHING':
                if self.timed_out():
                    self.stop_wheels()
                    self.go_to('IDLE')
                    continue

                if self.target is None:
                    self.go_to('IDLE')
                    continue

                # start the clock when we first enter this state
                if self.approach_clock is None:
                    self.approach_clock = rospy.Time.now()
                    rospy.loginfo("Heading toward object, timing the trip...")

                # cross-check tof against what the ai told us
                # if tof reads much closer than the ai expected,
                # something probably walked in front of the sensor
                if self.tof_ok():
                    ai_distance = math.sqrt(self.target.x**2 + self.target.y**2)
                    if self.tof_distance < (ai_distance - 0.30):
                        rospy.logwarn_throttle(
                            2,
                            f"Tof reads {self.tof_distance:.2f}m but ai "
                            f"expected {ai_distance:.2f}m — possible obstacle, ignoring"
                        )
                        self.drive_forward(0.08)
                        continue

                arrived = self.drive_toward_object()
                if arrived:
                    self.approach_duration = (
                        rospy.Time.now() - self.approach_clock
                    ).to_sec()
                    self.approach_clock = None
                    rospy.loginfo(
                        f"Reached object in {self.approach_duration:.1f}s — starting pick"
                    )
                    self.go_to('PICKING')

            # -------------------------------------------------------
            # PICKING — open gripper, move arm to object, close gripper
            # the arm will tell us SUCCESS or OUT_OF_RANGE
            # -------------------------------------------------------
            elif self.state == 'PICKING':
                if self.timed_out():
                    self.pub_gripper.publish("OPEN")
                    self.pick_step = 'OPEN_GRIPPER'
                    self.go_to('IDLE')
                    continue

                time_in_step = (rospy.Time.now() - self.pick_step_start).to_sec()

                if self.pick_step == 'OPEN_GRIPPER':
                    # before doing anything, make sure the object is still there
                    if self.tof_ok() and self.tof_distance > OBJECT_GONE_DISTANCE:
                        rospy.logwarn(
                            f"Object seems to have moved (tof={self.tof_distance:.2f}m) "
                            f"— going back to search"
                        )
                        self.approach_clock = None
                        self.go_to('DETECTING')
                        continue

                    self.pub_gripper.publish("OPEN")
                    rospy.loginfo("Opening gripper...")
                    self.pick_step        = 'MOVE_ARM'
                    self.pick_step_start  = rospy.Time.now()
                    self.arm_feedback     = None

                elif self.pick_step == 'MOVE_ARM':
                    # wait a moment for the gripper to fully open
                    if time_in_step >= 1.0:
                        rospy.loginfo("Sending arm to object...")
                        self.pub_arm.publish(self.target)
                        self.pick_step       = 'WAIT_FOR_ARM'
                        self.pick_step_start = rospy.Time.now()

                elif self.pick_step == 'WAIT_FOR_ARM':
                    if self.arm_feedback == 'SUCCESS':
                        rospy.loginfo("Arm reached object — closing gripper")
                        self.pub_gripper.publish("CLOSE")
                        self.pick_step       = 'CLOSE_GRIPPER'
                        self.pick_step_start = rospy.Time.now()

                    elif self.arm_feedback == 'OUT_OF_RANGE':
                        # still too far even after approaching — get closer
                        rospy.logwarn("Arm cant reach — moving closer")
                        self.pick_step      = 'OPEN_GRIPPER'
                        self.approach_clock = None
                        self.go_to('APPROACHING')

                    elif time_in_step > 10.0:
                        # arm never responded — something is wrong
                        rospy.logwarn("Arm didnt respond in time — giving up")
                        self.pub_gripper.publish("OPEN")
                        self.pick_step = 'OPEN_GRIPPER'
                        self.go_to('IDLE')

                elif self.pick_step == 'CLOSE_GRIPPER':
                    # wait for gripper to close around the object
                    # note: we have no sensor so we just wait 1 second
                    if time_in_step >= 1.0:
                        rospy.logwarn(
                            "No gripper sensor fitted — assuming we grabbed something"
                        )
                        rospy.loginfo("Object grabbed — heading back to bin")
                        self.pick_step = 'OPEN_GRIPPER'
                        self.go_to('RETURNING')

            # -------------------------------------------------------
            # RETURNING — drive backward for the same time we spent
            # approaching, then look for the wall behind the bin
            # -------------------------------------------------------
            elif self.state == 'RETURNING':
                if self.timed_out():
                    self.pub_gripper.publish("OPEN")
                    self.go_to('IDLE')
                    continue

                time_returning = (rospy.Time.now() - self.state_start).to_sec()

                if time_returning < self.approach_duration:
                    # still driving back — show progress every 2 seconds
                    self.drive_backward(0.20)
                    rospy.loginfo_throttle(
                        2,
                        f"Driving back... {time_returning:.1f}s "
                        f"of {self.approach_duration:.1f}s"
                    )
                else:
                    # timer done — check if tof can see the bin wall
                    self.stop_wheels()

                    if self.tof_ok() and self.tof_distance <= BIN_WALL_DISTANCE:
                        rospy.loginfo(
                            f"Back at bin (wall at {self.tof_distance:.2f}m) — dropping waste"
                        )
                        self.go_to('PLACING')

                    elif not self.tof_ok():
                        # cant see the wall but timer says we are home
                        rospy.logwarn(
                            "Cant see bin wall with tof — trusting the timer and dropping"
                        )
                        self.go_to('PLACING')

                    else:
                        # a little further back needed
                        self.drive_backward(0.05)

            # -------------------------------------------------------
            # PLACING — move arm over bin, open gripper, drop waste
            # -------------------------------------------------------
            elif self.state == 'PLACING':
                if self.timed_out():
                    self.pub_gripper.publish("OPEN")
                    self.place_step = 'MOVE_TO_BIN'
                    self.go_to('IDLE')
                    continue

                time_in_step = (rospy.Time.now() - self.place_step_start).to_sec()

                if self.place_step == 'MOVE_TO_BIN':
                    rospy.loginfo(
                        f"Moving arm over bin at "
                        f"({self.bin_drop_point.x:.2f}, "
                        f"{self.bin_drop_point.y:.2f}, "
                        f"{self.bin_drop_point.z:.2f})"
                    )
                    self.pub_arm.publish(self.bin_drop_point)
                    self.arm_feedback      = None
                    self.place_step        = 'WAIT_FOR_ARM'
                    self.place_step_start  = rospy.Time.now()

                elif self.place_step == 'WAIT_FOR_ARM':
                    # either arm confirmed it got there, or we waited 5 seconds
                    if self.arm_feedback == 'SUCCESS' or time_in_step > 5.0:
                        rospy.loginfo("Arm over bin — dropping waste now")
                        self.pub_gripper.publish("OPEN")
                        self.place_step       = 'DROP'
                        self.place_step_start = rospy.Time.now()

                elif self.place_step == 'DROP':
                    # give the waste a moment to fall into the bin
                    if time_in_step >= 1.0:
                        rospy.loginfo("Waste dropped successfully — back to work")
                        self.place_step = 'MOVE_TO_BIN'
                        self.go_to('IDLE')

            rate.sleep()


if __name__ == '__main__':
    try:
        robot = WasteRobotFSM()
        robot.run()
    except rospy.ROSInterruptException:
        pass
