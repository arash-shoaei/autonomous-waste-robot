#!/usr/bin/env python3

import rospy
import serial
import serial.serialutil
import serial.tools.list_ports
import math
from trajectory_msgs.msg import JointTrajectory
from std_msgs.msg import String


# ---- gear ratios for each joint ----
# check each joint on the real robot for a gearbox label like "5:1" or "3:1"
# if there is no gearbox it is direct drive and the ratio is 1.0
# ask the mechatronics team to confirm all four values
GEAR_RATIOS = [
    1.0,   # base     — assumed direct drive, verify with mechatronics team
    1.0,   # shoulder — assumed direct drive, verify with mechatronics team
    5.0,   # elbow    — from original code, still unconfirmed
    1.0,   # wrist    — assumed direct drive, verify with mechatronics team
]


def find_arm_port():
    # try to find the stm32 automatically instead of guessing /dev/ttyUSB0
    # looks for any usb serial device that looks like an stm32 or common converter
    try:
        all_ports = serial.tools.list_ports.comports()
        for p in all_ports:
            description  = (p.description  or '').upper()
            manufacturer = (p.manufacturer or '').upper()
            keywords = ['STM32', 'STM', 'USB SERIAL', 'UART', 'CH340', 'CP210']
            if any(kw in description or kw in manufacturer for kw in keywords):
                rospy.loginfo(f"Found arm STM32 on {p.device} ({p.description})")
                return p.device
    except Exception as e:
        rospy.logwarn(f"Port auto detection failed: {e}")

    rospy.logwarn("Arm STM32 not found automatically — trying /dev/ttyUSB0")
    return '/dev/ttyUSB0'


class StepperBridge:

    def __init__(self):
        rospy.init_node('stepper_serial_bridge', anonymous=True)

        port = find_arm_port()
        try:
            self.serial = serial.Serial(port, 115200, timeout=5)
            rospy.loginfo(f"Arm serial port open: {port}")
        except serial.serialutil.SerialException as e:
            rospy.logerr(f"Could not open arm serial port {port}: {e}")
            self.serial = None

        self.steps_per_rev = 200 * 16   # 200 step motor with 16x microstepping
        self.gear_ratios   = GEAR_RATIOS

        # we publish arm status back to the state machine
        # SUCCESS only goes out after the stm32 physically confirms DONE
        self.pub_status = rospy.Publisher(
            '/control/arm_status', String, queue_size=10
        )

        rospy.Subscriber('/arm_controller/command', JointTrajectory, self.move_arm)
        rospy.Subscriber('/gripper/command',        String,          self.move_gripper)

        # wait here until the stm32 finishes homing all 4 joints at boot
        # this prevents us sending movement commands before the arm knows where it is
        self.wait_for_homing()

        rospy.loginfo("Stepper bridge ready.")

    def wait_for_homing(self):
        if not self.serial:
            return

        rospy.loginfo("Waiting for arm to finish homing all 4 joints...")
        deadline = rospy.Time.now() + rospy.Duration(30.0)

        while rospy.Time.now() < deadline:
            try:
                line = self.serial.readline().decode('utf-8', errors='ignore').strip()
                if line == 'HOMED':
                    rospy.loginfo("All joints homed and zeroed")
                    return
                elif line:
                    rospy.loginfo(f"STM32 boot: {line}")
            except serial.serialutil.SerialException as e:
                rospy.logerr(f"Serial error during homing wait: {e}")
                return

        rospy.logwarn("Homing wait timed out — continuing anyway")

    def wait_for_done(self, timeout=15.0):
        # sit here and read serial until stm32 says DONE
        # this is how we know the arm physically reached the target
        # before we tell the state machine to close the gripper
        if not self.serial:
            return False

        deadline = rospy.Time.now() + rospy.Duration(timeout)
        while rospy.Time.now() < deadline and not rospy.is_shutdown():
            try:
                line = self.serial.readline().decode('utf-8', errors='ignore').strip()
                if line == 'DONE':
                    return True
                elif line == 'ERR':
                    rospy.logerr("STM32 reported an error")
                    return False
                elif line:
                    rospy.logdebug(f"STM32: {line}")
            except serial.serialutil.SerialException as e:
                rospy.logerr(f"Serial read error: {e}")
                return False

        rospy.logwarn(f"Timed out waiting for DONE after {timeout}s")
        return False

    def move_arm(self, msg):
        if not self.serial:
            rospy.logwarn("No serial connection — cannot move arm")
            return

        if not msg.points:
            rospy.logwarn("Empty trajectory message — ignoring")
            return

        angles = msg.points[-1].positions
        if not angles:
            rospy.logwarn("Trajectory has no joint positions — ignoring")
            return

        # convert each joint angle from radians into motor steps
        steps = []
        for i, angle in enumerate(angles):
            ratio = self.gear_ratios[i] if i < len(self.gear_ratios) else 1.0
            step_count = int((angle / (2 * math.pi)) * self.steps_per_rev * ratio)
            steps.append(str(step_count))

        command = f"S,{','.join(steps)},E\n"

        try:
            self.serial.write(command.encode('utf-8'))
            rospy.loginfo(f"Sent to arm: {command.strip()}")
        except serial.serialutil.SerialException as e:
            rospy.logerr(f"Failed to send arm command: {e}")
            return

        # wait for the stm32 to confirm the arm physically stopped at target
        rospy.loginfo("Waiting for arm to physically reach position...")
        if self.wait_for_done():
            rospy.loginfo("Arm reached position — telling state machine SUCCESS")
            self.pub_status.publish("SUCCESS")
        else:
            rospy.logwarn("Arm did not confirm arrival — telling state machine OUT_OF_RANGE")
            self.pub_status.publish("OUT_OF_RANGE")

    def move_gripper(self, msg):
        if not self.serial:
            rospy.logwarn("No serial connection — cannot move gripper")
            return

        command = f"G,{msg.data},E\n"
        try:
            self.serial.write(command.encode('utf-8'))
            rospy.loginfo(f"Gripper: {msg.data}")
        except serial.serialutil.SerialException as e:
            rospy.logerr(f"Failed to send gripper command: {e}")


if __name__ == '__main__':
    try:
        StepperBridge()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
