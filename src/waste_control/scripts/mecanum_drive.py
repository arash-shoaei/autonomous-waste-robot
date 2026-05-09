#!/usr/bin/env python3

import rospy
import serial
import serial.serialutil
import serial.tools.list_ports
import math
from geometry_msgs.msg import Twist


def find_wheel_port():
    # look for two stm32 boards — the second one should be the wheel controller
    # the first one is assumed to be the arm (handled by stepper_bridge.py)
    try:
        all_ports = serial.tools.list_ports.comports()
        stm32_ports = []
        for p in all_ports:
            description  = (p.description  or '').upper()
            manufacturer = (p.manufacturer or '').upper()
            keywords = ['STM32', 'STM', 'USB SERIAL', 'UART', 'CH340', 'CP210']
            if any(kw in description or kw in manufacturer for kw in keywords):
                stm32_ports.append(p.device)

        if len(stm32_ports) >= 2:
            rospy.loginfo(f"Found wheel STM32 on {stm32_ports[1]}")
            return stm32_ports[1]
        elif len(stm32_ports) == 1:
            rospy.logwarn(
                f"Only one STM32 found ({stm32_ports[0]}) — "
                f"this might conflict with the arm bridge"
            )
            return stm32_ports[0]
    except Exception as e:
        rospy.logwarn(f"Port auto detection failed: {e}")

    rospy.logwarn("Wheel STM32 not found automatically — trying /dev/ttyUSB1")
    return '/dev/ttyUSB1'


class WheelController:

    def __init__(self):
        rospy.init_node('mecanum_drive_controller', anonymous=True)

        port = find_wheel_port()
        try:
            self.serial = serial.Serial(port, 115200, timeout=1)
            rospy.loginfo(f"Wheel serial port open: {port}")
        except serial.serialutil.SerialException as e:
            rospy.logerr(f"Could not open wheel serial port {port}: {e}")
            self.serial = None

        # robot dimensions — verify with mechatronics team
        self.half_width  = 0.20   # half the distance between left and right wheels
        self.half_length = 0.15   # half the distance between front and rear wheels
        self.wheel_radius = 0.04  # 80mm wheels

        # max rpm the wheel firmware will accept
        self.max_rpm = 100

        rospy.Subscriber('/cmd_vel', Twist, self.drive)

        rospy.loginfo("Wheel controller ready.")

    def drive(self, msg):
        vx = msg.linear.x    # forward / backward
        vy = msg.linear.y    # strafe left / right
        wz = msg.angular.z   # spin left / right

        # mecanum wheel inverse kinematics
        # each wheel gets a different speed combination to produce the desired motion
        track = self.half_width + self.half_length
        w_front_left  = (vx - vy - wz * track) / self.wheel_radius
        w_front_right = (vx + vy + wz * track) / self.wheel_radius
        w_rear_left   = (vx + vy - wz * track) / self.wheel_radius
        w_rear_right  = (vx - vy + wz * track) / self.wheel_radius

        def to_rpm(angular_speed):
            rpm = int((angular_speed * 60.0) / (2 * math.pi))
            return max(-self.max_rpm, min(self.max_rpm, rpm))

        command = (
            f"M,{to_rpm(w_front_left)},{to_rpm(w_front_right)},"
            f"{to_rpm(w_rear_left)},{to_rpm(w_rear_right)},E\n"
        )

        if self.serial:
            try:
                self.serial.write(command.encode('utf-8'))
            except serial.serialutil.SerialException as e:
                rospy.logerr(f"Failed to send wheel command: {e}")


if __name__ == '__main__':
    try:
        WheelController()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
