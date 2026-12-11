import random
import time
from stewart.protocol import (ON, OFF, MOTOR, READ, DIAG, PACKET_LEN, ON_REPLY, OFF_REPLY,
                              PROTOCOL_VERSION, SPEED_MAX, SPEED_MIN, encode_frame, encode_diag)

COUNTS = 4096
COMMAND_TIMEOUT = 0.25
UNKNOWN_REPLY = 0xFE

class PicoSim:
    def __init__(self,steps_per_rev=400, seed=0, clock=time.perf_counter):
        rng = random.Random(seed)
        self.clock = clock
        self.counts_per_step = COUNTS / steps_per_rev
        self.direction = [rng.choice((1,-1)) for _ in range(6)]
        self.phase = [rng.uniform(0,COUNTS) for _ in range(6)]
        self.steps = [0.0]*6
        self.rate = [0]*6
        self.stall = [False]*6
        self.slip = [0.0]*6
        self.status = 0
        self.enabled = False
        self.inbox = bytearray()
        self.outbox = bytearray()
        self.is_open = True
        self.t = clock()
        self.last_motor = self.t
        self._boot(rng)

    @property
    def in_waiting(self):
        return len(self.outbox)

    def read(self,n=1):
        data = bytes(self.outbox[:n])
        del self.outbox[:n]
        return data

    def write(self,data):
        if not self.is_open:
            raise OSError("Simulated port is closed")
        self.inbox += data
        self._handle_packets()
        return len(data)

    def reset_input_buffer(self):
        self.outbox.clear()

    def close(self):
        self.is_open = False

    # Pico Side
    def _boot(self,rng=random):
        self.session = rng.randrange(1<<20)
        self.rate = [0] * 6
        self.enabled = False
        self.base = [COUNTS * (self._angle(leg) // COUNTS) for leg in range(6)]

    def reboot(self):
        self.advance()
        self._boot()

    def _angle(self,leg):
        return self.phase[leg] + self.direction[leg] * self.steps[leg] * self.counts_per_step

    def counts(self):
        return [int(round(self._angle(leg) - self.base[leg])) for leg in range(6)]

    def advance(self):
        now = self.clock()
        moving_until = min(now, self.last_motor + COMMAND_TIMEOUT)
        dt = max(0.0, moving_until - self.t)
        if self.enabled:
            for leg in range(6):
                if not self.stall[leg]:
                    self.steps[leg] += self.rate[leg] * dt * (1-self.slip[leg])
        if now > self.last_motor + COMMAND_TIMEOUT:
            self.rate = [0] * 6
        self.t = now

    def _handle_packets(self):
        while True:
            while self.inbox and self.inbox[0] & 0x80:
                self.inbox.pop(0)
            if len(self.inbox) < PACKET_LEN:
                return
            bad = next((k for k in range(1,PACKET_LEN) if not self.inbox[k] & 0x80), None)
            if bad is not None:
                del self.inbox[:bad]
                continue
            command = self.inbox[0]
            words = []
            for motor in range(6):
                b0, b1, b2 = self.inbox[1 + 3 * motor: 4 + 3 * motor]
                words.append((b0 & 0x7F) << 14 | (b1 & 0x7F) << 7 | b2 & 0x7F)
            del self.inbox[:PACKET_LEN]
            self._handle(command,words)

    def _handle(self,command,words):
        self.advance()
        if command == ON:
            self.enabled = True
            self.rate = [0]*6
            self.outbox += bytes([ON_REPLY, PROTOCOL_VERSION])
        elif command == OFF:
            self.enabled = False
            self.rate = [0]*6
            self.outbox += bytes([OFF_REPLY])
        elif command == MOTOR:
            self.last_motor = self.t
            for motor, word in enumerate(words):
                on, positive, rate = word >> 20 & 1, word >> 19 & 1, word & 0x7FFFF
                self.rate[motor] = (rate if positive else -rate) if on and rate >= SPEED_MIN else 0
        elif command == READ:
            self.outbox += encode_frame(self.counts(), self.session, self.status)
        elif command == DIAG:
            self.outbox += encode_diag([0x20]*6, [64]*6, [0]*6, 0x3F)
        else:
            self.outbox += bytes([UNKNOWN_REPLY])


