"""Serial format of RobStride's CAN-to-USB board (CH340 chip). No ROS, no hardware access.

One CAN frame per message, the same in both directions:

    41 54      "AT"
    4 bytes    CAN id shifted left by 3 bits, high byte first; bit 2: extended frame, bit 1: remote frame
    1 byte     number of data bytes
    n bytes    data
    0D 0A

Sources: RS00 and RS02 user manuals, chapter on the CAN-to-USB module; the tests use the manual's example.
The baud rate is the one of the open driver `robstride` 0.3.6 (crates.io, MIT).
"""
from .protocol import Frame

BAUD = 921600
HEAD, TAIL = b'AT', b'\r\n'
EXTENDED, REMOTE = 0x4, 0x2
FRAME_S = 17 * 10 / BAUD        # one frame with 8 data bytes occupies the serial line for this long: 17 bytes, 10 bits each


def pack(frame):
    return HEAD + (frame.can_id << 3 | EXTENDED).to_bytes(4, 'big') + bytes([len(frame.data)]) + frame.data + TAIL


class Unpacker:
    """Collects bytes from the board and returns complete frames. Skips everything that is not one."""

    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer += data
        frames = []
        while len(self.buffer) >= 7:
            size = self.buffer[6]
            end = 7 + size
            if self.buffer[:2] != HEAD or size > 8 or \
                    (len(self.buffer) >= end + 2 and self.buffer[end:end + 2] != TAIL):
                del self.buffer[0]                          # no frame starts here
                continue
            if len(self.buffer) < end + 2:
                break
            raw = int.from_bytes(self.buffer[2:6], 'big')
            if raw & EXTENDED and not raw & REMOTE and size == 8:
                frames.append(Frame(raw >> 3, bytes(self.buffer[7:end])))
            del self.buffer[:end + 2]
        return frames
