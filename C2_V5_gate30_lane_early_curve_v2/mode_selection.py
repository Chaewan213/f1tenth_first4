"""Select the active v4/camera controller using distinct perception updates."""
from relay_core import fresh


class ModeSelection:
    def __init__(self, requested, timeout, lane_high, lane_low, confirm_frames):
        if not (requested in ('AUTO', 'LANE', 'GAP')
                and 0 < lane_low < lane_high <= 1
                and type(confirm_frames) is int and confirm_frames > 0):
            raise ValueError('Invalid C-2 mode settings')
        self.requested = requested
        self.timeout = timeout
        self.lane_high, self.lane_low = lane_high, lane_low
        self.confirm_frames = confirm_frames
        self.mode = 'GAP' if requested == 'AUTO' else requested
        self.pending = None
        self.last_pair = None
        self.frames = 0

    def select(self, now, lane, gap, lane_ready, v4_ready, gap_started):
        if self.requested != 'AUTO':
            return self.mode

        lane_fresh = lane is not None and lane.valid and fresh(now, lane.received, self.timeout)
        gap_fresh = gap is not None and gap.valid and fresh(now, gap.received, self.timeout)
        candidate = None
        if self.mode == 'GAP':
            if (gap_started and lane_ready and lane_fresh and lane.confidence >= self.lane_high
                    and gap_fresh and gap.confidence == 0.0):
                # The team corridor score adds 0.5 for each side with nearby returns.
                # A single remaining side is enough to keep GAP through its course.
                candidate = 'LANE'
        elif (v4_ready and gap_fresh and gap.confidence >= 0.5
              and (not lane_fresh or lane.confidence < self.lane_low)):
            candidate = 'GAP'

        if candidate is None or candidate != self.pending:
            self.pending, self.last_pair, self.frames = candidate, None, 0
        if candidate is None:
            return self.mode

        pair = (lane.received if lane_fresh else None, gap.received)
        if (self.last_pair is None or
                (pair[1] != self.last_pair[1]
                 and (not lane_fresh or pair[0] != self.last_pair[0]))):
            self.last_pair = pair
            self.frames += 1
        if self.frames >= self.confirm_frames:
            self.mode = candidate
            self.pending, self.last_pair, self.frames = None, None, 0
        return self.mode

