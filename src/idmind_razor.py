#!/usr/bin/env python

import rospy
from math import atan2, sin, cos, pi
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from idmind_loop.msg import Log
from std_srvs.srv import Trigger, TriggerResponse
from idmind_serial2.idmind_serialport import IDMindSerial
from razor_filter import RazorFilter

VERBOSE = 3
LOGS = 3
G = 9.80665


class IDMindIMU:
    """
    This class extracts data from the Sparkfun Razor M0 9DoF IMU, running idmind_imu_stream.ino.
    It publishes the heading (yaw only), angular velocity (rad/s) and linear acceleration (m/s^2) in /imu.
    Each message is stamped with the time of the measurement, up to 0.7 s ago (see razor_filter.py).
    In case the connection is lost, it will try to reconnect and carry on from the heading in /odom.
    """
    def __init__(self):

        # Logging
        self.logging = rospy.Publisher("/idmind_logging", Log, queue_size=10)

        self.filter = RazorFilter()
        self.odom_yaw = 0.
        self.moving_time = rospy.Time.now()
        self.wheel_time = None

        self.imu_pub = rospy.Publisher("/imu", Imu, queue_size=10)
        rospy.Subscriber("/odom", Odometry, self.update_odom)
        rospy.Subscriber("/wheel_odom", Odometry, self.update_wheels)
        rospy.Service("/idmind_razor/calibration", Trigger, self.request_calibration)

        # Connect to IMU
        self.ser = None
        self.connection()

    def update_odom(self, msg):
        q = msg.pose.pose.orientation
        self.odom_yaw = 2 * atan2(q.z, q.w)

    def update_wheels(self, msg):
        self.wheel_time = rospy.Time.now()
        if abs(msg.twist.twist.linear.x) > 0.001 or abs(msg.twist.twist.angular.z) > 0.005:
            self.moving_time = self.wheel_time

    def still_time(self):
        """ For how long the wheels have been stopped (s). 0 if they are not reporting """
        now = rospy.Time.now()
        if self.wheel_time is None or (now - self.wheel_time).to_sec() > 0.5:
            self.moving_time = now
        return (now - self.moving_time).to_sec()

    def connection(self):
        """
        Connects to /dev/idmind-imu (created by udev rules). Repeats until found.
        Other ttyACM ports are not tried: one of them is the back laser.
        """
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception as err:
                self.log("Unable to close IMU port: {}".format(err), 2)
        while not rospy.is_shutdown():
            try:
                self.ser = IDMindSerial("/dev/idmind-imu", baudrate=115200, timeout=1)
                # The sensor may have restarted from zero
                self.filter.lost()
                self.filter.align(self.odom_yaw)
                self.log("Connected to IMU", 2)
                return
            except Exception as serial_exc:
                self.log("Unable to connect to IMU, trying again: {}".format(serial_exc), 2)
                rospy.sleep(1)

    def log(self, msg, msg_level, log_level=-1):
        """
        Logging method for both verbose and logging topic
        :param msg: Message to be logged/displayed
        :param msg_level: if this value is lower than VERBOSE, display message on screen
        :param log_level: (optional) if this value is lower than LOGS, publish message
        :return:
        """

        if VERBOSE >= msg_level:
            rospy.loginfo("{}: {}".format(rospy.get_name(), msg))
        if LOGS >= (log_level if log_level != -1 else msg_level):
            self.logging.publish(rospy.Time.now().to_sec(), rospy.get_name(), msg)

    def request_calibration(self, _req):
        """ The current orientation becomes zero """
        self.filter.align(0.)
        return TriggerResponse(True, "Requesting calibration")

    def update_imu(self):
        """
        Reads one line, "Q: w x y z | A: x y z | G: x y z", and publishes it if it can be used.
        Nothing is published otherwise: old values must not look like new ones.
        """
        line = self.ser.readline()
        if len(line) == 0:
            self.log("IMU is not answering", 2)
            return
        res = self.filter.feed(rospy.Time.now().to_sec(), line, self.still_time())
        if res is None:
            return
        stamp, yaw, values = res

        msg = Imu()
        msg.header.frame_id = "base_link_imu"
        msg.header.stamp = rospy.Time.from_sec(stamp)
        msg.orientation.z = sin(yaw / 2)
        msg.orientation.w = cos(yaw / 2)
        msg.orientation_covariance = [0.0003, 0, 0, 0, 0.0003, 0, 0, 0, 0.0003]
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = [v * G for v in values[4:7]]
        msg.linear_acceleration_covariance = [0.04, 0, 0, 0, 0.04, 0, 0, 0, 0.04]
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = [v * pi / 180 for v in values[7:]]
        msg.angular_velocity_covariance = [0.02, 0, 0, 0, 0.02, 0, 0, 0, 0.02]
        self.imu_pub.publish(msg)

    def start(self):
        # No Rate: readline() waits for the device
        while not rospy.is_shutdown():
            try:
                self.update_imu()
            except KeyboardInterrupt:
                self.log("Shutting down by user", 2)
                break
            except Exception as err:
                self.log("Lost connection to IMU: {}".format(err), 2)
                self.connection()


if __name__ == "__main__":
    rospy.init_node("idmind_razor")
    imu = IDMindIMU()
    imu.start()
    rospy.loginfo("{}: Node stopped".format(rospy.get_name()))
