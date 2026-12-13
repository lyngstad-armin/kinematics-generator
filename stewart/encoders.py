import json
import numpy as np
from stewart.protocol import Frame

COUNTS = 4096
SNAP_LIMIT = 0.3
FLAG_TIME = 0.5

class EncoderFault(RuntimeError):
    pass

class Calibration:
    def __init__(self,sign,mm_per_rev,home_raw,enc_index=(0,1,2,3,4,5)):
        self.sign = np.array(sign,float)
        self.mm_per_rev = np.array(mm_per_rev, float)
        self.home_raw = np.array(home_raw, float)
        self.enc_index = list(enc_index)

    @classmethod
    def load(cls,path):
        with open(path) as f:
            data = json.load(f)
        return cls(data["sign"],data["mm_per_rev"], data["home_raw"],
                   data.get("enc_index", range(6)))

    def save(self,path):
        data = {
            "sign" : [int(s) for s in self.sign],
            "mm_per_rev": [round(float(m), 5) for m in self.mm_per_rev],
            "home_raw": [int(h) for h in self.home_raw],
            "enc_index": self.enc_index}
        with open(path, "w") as f:
            json.dump(data,f,indent=2)

    def in_leg_order(self,frame):
        counts=[frame.counts[k] for k in self.enc_index]
        status = sum(((frame.status >> k) & 1) << leg for leg, k in enumerate(self.enc_index))
        return Frame(counts, frame.session, status)

class LegEncoders:
    def __init__(self,calibration,home_legs):
        self.cal = calibration
        self.home_legs = np.asarray(home_legs,float)
        self.offset = None
        self.session = None
        self.flagged = {}

    def referenced(self, session):
        return self.offset is not None and session == self.session

    def set_home(self, counts, session):
        self.offset = np.array(counts, float)
        self.session = session

    def legs(self, counts):
        c = self.cal
        return self.home_legs + c.sign * (np.asarray(counts,float) - self.offset) * c.mm_per_rev / COUNTS

    def snap(self, counts, session, legs_expected):
        c = self.cal
        counts = np.asarray(counts, float)
        extension = np.asarray(legs_expected, float) - self.home_legs
        expected_counts = c.home_raw + c.sign * extension * COUNTS / c.mm_per_rev
        turns = np.round((counts - expected_counts) / COUNTS)
        offset = c.home_raw + turns * COUNTS
        measured = c.sign * (counts - offset) * c.mm_per_rev / COUNTS
        difference = measured - extension
        ok = bool(np.all(np.abs(difference) <= SNAP_LIMIT * c.mm_per_rev))
        if ok:
            self.offset = offset
            self.session = session
        return difference, ok

    def check(self,frame,now):
        if self.session is not None and frame.session != self.session:
            raise EncoderFault("The controller rebooted during the run, so the turn counts are lost")
        for leg in range(len(frame.counts)):
            if frame.status >> leg & 1:
                self.flagged.setdefault(leg,now)
                if now - self.flagged[leg] > FLAG_TIME:
                    raise EncoderFault(f"The encoder on leg {leg + 1} is unreliable (read errors, or the magnet)")
            else:
                self.flagged.pop(leg,None)
    