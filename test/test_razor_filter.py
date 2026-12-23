#!/usr/bin/env python
""" Emulates the firmware's overflowing FIFO while the robot turns. Runs without ROS or hardware """
import os, sys
from math import sin, cos, degrees, radians
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
from razor_filter import RazorFilter, wrap


def true_yaw(t):  # still for 3 s, 35 deg/s for 4 s (through +-180), still
    return radians(100 + 35 * min(max(t - 3., 0.), 4.))


def line(t, bad=False):
    y = true_yaw(t) / 2
    return "Q: %.4f 0.0000 0.0000 %.4f | A: %.4f 0.0100 1.0100 | G: %.4f 0.0 %.4f\r\n" % (cos(y), sin(y), .01 + t % .007, 1900 if bad else 0, t % .3)


def stream(until):
    t = 0.; last = line(0)
    while t < until:
        t += .083; yield t, last          # FIFO emptied: the last line is repeated
        t0 = t
        for n in range(1, 12):
            t += .083; last = line(t0 + n * .02, bad=(n == 11)); yield t, last


f = RazorFilter(); err = []; ages = []
for t, l in stream(12.):
    res = f.feed(t, l)
    if res:
        err.append(abs(degrees(wrap(res[1] - (true_yaw(res[0]) - true_yaw(0)))))); ages.append(t - res[0])
assert len(err) > 100 and max(err) < .3, max(err)
assert .5 < max(ages) < .75 and min(ages) < .1, (min(ages), max(ages))
print("turn: worst error %.2f deg, readings %.2f to %.2f s old" % (max(err), min(ages), max(ages)))

# After a gap nothing is used until the next reset
f.feed(20., line(1.)); assert f.feed(20.083, line(1.02)) is None

# Reconnection: carries on from the heading it is given
f.lost(); f.align(1.); out = [r for r in (f.feed(t + 30, l) for t, l in stream(2.)) if r]
assert abs(out[0][1] - 1.) < .01

# Still wheels: a sliding heading is held; moving wheels: it is not
for still, moved in ((5., 0.), (0., 1.)):
    f = RazorFilter(); f.feed(0, "Q: 1 0 0 0 | A: 0 0 1 | G: 0 0 0"); f.feed(.08, "Q: 1 0 0 0 | A: 0 0 1 | G: 0 0 0")
    for i in range(1, 11):
        r = f.feed(.08 + .083 * i, "Q: %.6f 0 0 %.6f | A: 0 0 1 | G: 0 0 .%d" % (cos(.005 * i), sin(.005 * i), i), still)
    assert abs(r[1] - moved * .09) < .011, r[1]
for l in ("", "garbage", "Q: 1 0 0 | A: 0 0 1 | G: 0 0 0", "Unable to communicate with MPU-9250"):
    assert f.feed(50., l) is None
print("OK")
