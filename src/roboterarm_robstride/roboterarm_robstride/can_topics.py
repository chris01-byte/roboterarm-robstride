"""Conversion between protocol frames and can_msgs/Frame. Needs ROS."""
from can_msgs.msg import Frame as CanFrame

from .protocol import Frame


def to_msg(frame, stamp=None):
    msg = CanFrame()
    if stamp is not None:
        msg.header.stamp = stamp
    msg.id = frame.can_id
    msg.is_extended = True
    msg.is_rtr = False
    msg.is_error = False
    msg.dlc = 8
    msg.data = list(frame.data)
    return msg


def from_msg(msg):
    """Protocol frame of a bus message, or None for anything that is not an 8-byte extended data frame."""
    if not msg.is_extended or msg.is_rtr or msg.is_error or msg.dlc != 8:
        return None
    return Frame(int(msg.id) & 0x1FFFFFFF, bytes(msg.data[:8]))
