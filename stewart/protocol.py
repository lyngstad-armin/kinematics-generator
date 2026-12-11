from collections import namedtuple

PROTOCOL_VERSION = 2

# Commands
ON, OFF, MOTOR, READ, DIAG = 0x10, 0x11, 0x12, 0x14, 0x15
PACKET_LEN = 19
ON_REPLY, OFF_REPLY = 0x01,0x02
SPEED_MAX = 2 ** 19 -1
SPEED_MIN = 11

# Frames
FRAME_ID, FRAME_LEN = 0x20, 24
DIAG_ID, DIAG_LEN = 0x21, 28
VALUE_OFFSET = 1 << 20

Frame = namedtuple("Frame", "counts session status")
Diag = namedtuple("Diag", "stat agc errors found")



# To Pico

def packet(command, words=(0,0,0,0,0,0)):
    out = bytearray([command])
    for word in words:
        out += bytes([0x80 | (word >> 14) & 0x7F, 0x80 | (word >> 7) & 0x7F, 0x80 | word & 0x7F])
    return bytes(out)

def motor_packet(speeds):
    words = []
    for speed in speeds:
        rate = min(abs(int(round(speed))), SPEED_MAX)
        if rate  < SPEED_MIN:
            words.append(0)
        else:
            words.append((1 << 20 | ((1 if speed > 0 else 0) << 19) | rate))
    return packet(MOTOR,words)

# From Pico

def _put(out,value):
    value = min(max(value + VALUE_OFFSET, 0), (1 << 21) -1)
    out += bytes([0x80 | (value >> 14) & 0x7F, 0x80 | (value >> 7) & 0x7F, 0x80 | value & 0x7F])

def _with_checksum(out):
    out.append(0x80 | sum(out) & 0x7F)
    return bytes(out)

def encode_frame(counts, session, status):
    out = bytearray([FRAME_ID])
    for value in list(counts) + [session]:
        _put(out,value)
    out.append(0x80 | (status & 0x7F))
    return _with_checksum(out)

def encode_diag(stat,agc,errors,found):
    out = bytearray([DIAG_ID])
    for leg in range(6):
        out += bytes([0x80 | stat[leg] & 0x7F, 0x80 | (agc[leg] >> 7) & 0x7F,
                      0x80 | agc[leg] & 0x7F, 0x80 | min(errors[leg], 127)])
    out += bytes([0x80 | found & 0x7F, 0x80 | (found >> 7) & 0x01])
    return _with_checksum(out)

def version_in(reply):
    start = reply.find(bytes([ON_REPLY]))
    if start < 0:
        return None
    if start + 1 < len(reply) and reply[start + 1] < 0x20:
        return reply[start +1]
    return 1

def _checksum_ok(frame):
    return frame[-1] == 0x80 | (sum(frame[:-1]) & 0x7F)

def _value(three):
    return ((three[0] & 0x7F) << 14 | (three[1] & 0x7F) << 7 | three[2] & 0x7F) - VALUE_OFFSET

def decode_frame(frame):
    if len(frame) != FRAME_LEN or frame[0] != FRAME_ID or not _checksum_ok(frame):
        return None
    if any(not byte & 0x80 for byte in frame[1:]):
        return None
    values = [_value(frame[1 + 3* k: 4 + 3 * k]) for k in range(7)]
    return Frame(values[:6], values[6], frame[22] & 0x7F)

def decode_diag(frame):
    if len(frame) != DIAG_LEN or frame[0] != DIAG_ID or not _checksum_ok(frame):
        return None
    if any(not byte & 0x80 for byte in frame[1:]):
        return None
    stat, agc, errors = [],[],[]
    for leg in range(6):
        part = frame[1 + 4 * leg: 5 + 4 *leg]
        stat.append(part[0] & 0x7F)
        agc.append((part[1] & 0x7F) << 7 | part[2 & 0x7F])
        errors.append(part[3] & 0x7F)
    found = (frame[25] & 0x7F) | (frame[26] & 0x01) << 7
    return Diag(stat,agc,errors,found)

class FrameReader:
    def __init__(self):
        self.buffer = bytearray()
        self.other = bytearray()

    def feed(self,data):
        self.buffer += data
        found = []
        while self.buffer:
            first = self.buffer[0]
            if first not in (FRAME_ID, DIAG_ID):
                self.other.append(self.buffer.pop(0))
                continue
            length, decode = (FRAME_LEN, decode_frame) if first == FRAME_ID else (DIAG_LEN, decode_diag)
            if len(self.buffer) < length:
                break
            message = decode(bytes(self.buffer[:length]))
            if message is None:
                self.other.append(self.buffer.pop(0))
                continue
            del self.buffer[:length]
            found.append(message)
        return found


