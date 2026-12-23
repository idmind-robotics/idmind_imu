#ROS package idmind_imu

## Description
This package contains the nodes responsible for communication with IMU devices and publishing the information under ROS topics.

## Usage
1. Clone the repository into `<catkin_ws>/src`
2. Clone the `idmind_serial2` package
3. Run `catkin_make`
4. Test the device running `rosrun idmind_imu idmind_<imu_code>.py` or `roslaunch idmind_imu idmind_imu.launch imu:=<imu_code`
5. Use it in your launch files adding


    <include file="$(find idmind_imu)/launch/idmind_imu.launch">
        <arg name="imu" value="<imu_code>" />
    </include>
    
### Supported devices:
##### SparkFun 9DoF Razor IMU M0 - razor
Website: https://www.sparkfun.com/products/14001

Usage: Upload idmind_imu_stream.ino to device

| | Name | Type | Notes |
|---|---|---|---|
| Publishes | `/imu` (`idmind_imu.launch` remaps it to `/idmind_navigation/imu`) | `sensor_msgs/Imu` | Yaw only, rad/s, m/s^2. Stamped with the time of the measurement, up to 0.7 s ago. About 10 Hz |
| Subscribes | `/wheel_odom` | `nav_msgs/Odometry` | The heading is held while the wheels are stopped, because it slides after turns |
| Subscribes | `/odom` | `nav_msgs/Odometry` | Heading to carry on from after a reconnection |
| Service | `/idmind_razor/calibration` | `std_srvs/Trigger` | The current heading becomes zero |

The firmware reads the sensor too slowly (its FIFO overflows). `src/razor_filter.py` explains how that is worked around.

##### SparkFun MPU6050 on IDMindBoard - mpu6050
Website: https://www.sparkfun.com/products/11028

### Contacts
- Carlos Neves - cneves@idmind.pt
- Henrique Póvoa - hpovoa@idmind.pt