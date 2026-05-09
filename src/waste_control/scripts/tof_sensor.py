#!/usr/bin/env python3

import rospy
from std_msgs.msg import Float32

# install the sensor library with: pip3 install VL53L0X
try:
    import VL53L0X
    sensor_lib_found = True
except ImportError:
    sensor_lib_found = False


class TOFSensor:

    def __init__(self):
        rospy.init_node('tof_sensor', anonymous=True)

        # these can be set from the launch file if needed
        self.publish_rate = rospy.get_param('~rate',        10)     # readings per second
        self.i2c_address  = rospy.get_param('~i2c_address', 0x29)   # default vl53l0x address
        self.max_range    = 2.0   # vl53l0x reliable range in meters

        self.pub = rospy.Publisher('/sensor/tof_distance', Float32, queue_size=10)

        self.sensor = None
        if sensor_lib_found:
            self.start_sensor()
        else:
            rospy.logerr(
                "VL53L0X library not installed — run: pip3 install VL53L0X"
            )

    def start_sensor(self):
        try:
            self.sensor = VL53L0X.VL53L0X(i2c_address=self.i2c_address)
            self.sensor.open()
            # long range mode works best for distances up to 2 meters
            self.sensor.start_ranging(VL53L0X.VL53L0X_LONG_RANGE_MODE)
            rospy.loginfo("VL53L0X sensor started successfully")
        except Exception as e:
            rospy.logerr(f"Failed to start VL53L0X sensor: {e}")
            self.sensor = None

    def read_distance(self):
        if not self.sensor:
            return -1.0
        try:
            # sensor returns millimeters, we convert to meters
            mm = self.sensor.get_distance()
            if mm <= 0:
                return -1.0
            meters = mm / 1000.0
            # return -1 if reading is beyond reliable range
            return meters if meters <= self.max_range else -1.0
        except Exception as e:
            rospy.logwarn_throttle(5, f"TOF read error: {e}")
            return -1.0

    def run(self):
        rate = rospy.Rate(self.publish_rate)
        while not rospy.is_shutdown():
            distance = self.read_distance()
            self.pub.publish(Float32(data=distance))
            rate.sleep()

        # clean shutdown
        if self.sensor:
            try:
                self.sensor.stop_ranging()
                self.sensor.close()
            except Exception:
                pass


if __name__ == '__main__':
    try:
        TOFSensor().run()
    except rospy.ROSInterruptException:
        pass
