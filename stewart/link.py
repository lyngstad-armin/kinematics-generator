import threading
import time
from stewart.protocol import (FrameReader, Frame, Diag, packet, motor_packet, version_in,
                              ON, OFF, READ, DIAG, PROTOCOL_VERSION)

BAUD = 115200
FIRMWARE_ERROR = 0xFF

class LinkError(RuntimeError):
    pass

def open_serial(port):
    import serial
    return serial.Serial(port, BAUD, timeout=0)

class Link:
    def __init__(self,port,threaded = True, clock=time.perf_counter):
        self.port = port
        self.clock = clock
        self.reader = FrameReader()
        self.write_lock = threading.Lock()
        self.latest = None
        self.frames = 0
        self.diag = None
        self.new_frame = threading.Event()
        self.new_diag = threading.Event()
        self.stopping = threading.Event()
        self.thread = None
        if threaded:
            self.thread = threading.Thread(target=self._read_forever, daemon = True)
            self.thread.start()

    def send(self, data):
        with self.write_lock:
            self.port.write(data)

    def connect(self,timeout=0.5):
        self.port.reset_input_buffer()
        self.reader.other.clear()
        self.send(packet(ON))
        version = None
        deadline = time.perf_counter() + timeout
        while version is None and time.perf_counter() < deadline:
            self._wait(None, 0.01)
            version = version_in(bytes(self.reader.other))
        if version != PROTOCOL_VERSION:
            self.send(packet(OFF))
            if version is None:
                raise LinkError("No answer from controller")
            raise LinkError(F"The firmware speaks protocol {version}, this app needs {PROTOCOL_VERSION}: copy stewart/firmware to the controller")
    def off(self):
        self.send(packet(OFF))
        
    def motor(self,speeds):
        self.send(motor_packet(speeds))
        self.send(packet(READ))

    def read_frame(self,timeout=0.3):
        self.new_frame.clear()
        self.send(packet(READ))
        if not self._wait(self.new_frame,timeout):
            raise LinkError("No encoder frame from controller")
        return self.latest[0]

    def read_diag(self,timeout=0.3):
        self.new_diag.clear()
        self.send(packet(DIAG))
        if not self._wait(self.new_diag,timeout):
            raise LinkError("No diagnostics from the controller")
        return self.diag

    def firmware_error(self):
        other = bytes(self.reader.other) + bytes(self.reader.buffer)
        start = other.find(bytes([FIRMWARE_ERROR]))
        if start < 0:
            return None
        return other[start + 1:].split(b"\n")[0].decode(errors="replace")

    def close(self):
        try:
            self.off()
        except Exception:
            pass
        self.stopping.set()
        if self.thread is not None:
            self.thread.join(timeout = 0.5)
        self.port.close()

    def poll(self):
        waiting = self.port.in_waiting
        if not waiting:
            return False
        for message in self.reader.feed(self.port.read(waiting)):
            if isinstance(message,Frame):
                self.latest = (message, self.clock())
                self.frames += 1
                self.new_frame.set()
            elif isinstance(message, Diag):
                self.diag = message
                self.new_diag.set()
        return True

    def _read_forever(self):
        while not self.stopping.is_set():
            try:
                got = self.poll()
            except Exception:
                return
            if not got:
                time.sleep(0.001)

    def _wait(self,event,timeout):
        if self.thread is None:
            self.poll()
            return event is None or event.is_set()
        if event is None:
            time.sleep(timeout)
            return True
        return event.wait(timeout)
