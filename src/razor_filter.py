"""
Turns the lines of the Razor firmware (idmind_imu_stream.ino) into a usable heading. No ROS in here.

The firmware takes one packet out of the sensor FIFO about every 83 ms, but the DMP adds one every 20 ms. The FIFO
overflows and is emptied about once a second. Consequences, checked against the laser on 2026-12-23:
- when the FIFO is emptied, the previous line is sent again: an exact repeat marks the reset
- the n-th line after a reset was measured n * 20 ms after it, so lines get up to 0.7 s old
- the line just before a reset is sometimes corrupted (gyro of 1900 deg/s, wrong heading)
"""
from math import atan2, sin, cos, sqrt

PACKET_PERIOD = 0.02  # s, DMP rate in the firmware (50 Hz)
MAX_PACKETS = 13  # normally 11 between resets
MAX_GAP = 0.3  # s without lines: the count is no longer valid
STILL_TIME = 1.0  # s; longer than the oldest line, so all of the movement has been received


def wrap(ang):
    return atan2(sin(ang), cos(ang))


class RazorFilter:
    def __init__(self):
        self.offset = None  # added to the sensor heading. None: align with align_to on the next line
        self.align_to = 0.
        self.raw_yaw = None
        self.yaw = 0.
        self.lost()

    def lost(self):
        """ Lines were lost: wait for the next FIFO reset """
        self.last_values = None
        self.last_time = None
        self.reset_time = None
        self.count = 0

    def align(self, yaw):
        """ Makes the next heading equal to yaw. Needed after a reconnection, when the sensor restarts from zero """
        self.align_to = yaw
        self.offset = None

    @staticmethod
    def parse(line):
        """ "Q: w x y z | A: x y z | G: x y z" to 10 floats, or None """
        try:
            q, a, g = [part.split() for part in line.strip().split(" | ")]
            if (q[0], a[0], g[0]) != ("Q:", "A:", "G:"):
                return None
            values = [float(v) for v in q[1:] + a[1:] + g[1:]]
            return values if len(values) == 10 else None
        except (ValueError, IndexError):
            return None

    @staticmethod
    def plausible(v):
        """ Loop is flat on the floor: about 1 g, no fast roll or pitch, turns well under 150 deg/s """
        acc = sqrt(v[4] ** 2 + v[5] ** 2 + v[6] ** 2)
        return abs(acc - 1.) < 0.3 and abs(v[7]) < 40 and abs(v[8]) < 40 and abs(v[9]) < 150

    def feed(self, now, line, still_time=0.):
        """
        :param now: time at which the line was received (s)
        :param line: text from the firmware
        :param still_time: for how long the wheels have been stopped (s)
        :return: (stamp, yaw, values) or None if the line can't be used
        """
        values = self.parse(line)
        if values is None:
            return None
        if self.last_time is not None and now - self.last_time > MAX_GAP:
            self.lost()
        repeated = values == self.last_values
        self.last_values, self.last_time = values, now
        if repeated:
            self.reset_time, self.count = now, 0
            return None
        self.count += 1
        if self.reset_time is None or not self.plausible(values):
            return None
        if self.count > MAX_PACKETS:
            self.reset_time = None
            return None

        raw = atan2(2 * (values[0] * values[3] + values[1] * values[2]), 1 - 2 * (values[2] ** 2 + values[3] ** 2))
        if self.offset is None:
            self.offset = self.align_to - raw
        elif still_time > STILL_TIME:
            # The heading slides about 0.2 deg/s for a while after a turn. With the wheels stopped, Loop isn't turning
            self.offset -= wrap(raw - self.raw_yaw)
        self.raw_yaw = raw
        self.yaw = wrap(raw + self.offset)
        return self.reset_time + self.count * PACKET_PERIOD, self.yaw, values
