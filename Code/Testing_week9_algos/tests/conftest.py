"""The tests use fixed reference settings, not whatever room/lab values are in config.py right now.
This runs before the test modules import dsp/fusion, whose default arguments read config."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import config  # noqa: E402

config.NODES = {
    "A": dict(pos=(0.0, 0.0), heading_deg=0.0,
              mics=[(0.00, 0.00), (0.14, 0.00), (0.14, -0.054)], cal=[0.0, 0.0, 0.0]),
    "B": dict(pos=(-1.80, 3.0), heading_deg=0.0,
              mics=[(0.00, 0.00), (0.1545, 0.00), (0.1545, -0.063)], cal=[0.0, 0.0, 0.0]),
    "C": dict(pos=(1.2, 3.00), heading_deg=0.0,
              mics=[(0.00, 0.00), (0.1545, 0.00), (0.1545, -0.063)], cal=[0.0, 0.0, 0.0]),
}
config.ROOM = dict(xmin=-3.0, xmax=3.0, ymin=-1.0, ymax=4.5)
config.WINDOW_S = 0.30
config.UPDATE_S = 0.085
config.SIGMA_FLOOR_DEG = 1.5
config.ACCEL_STD = 0.8
config.BAUD = 921600
