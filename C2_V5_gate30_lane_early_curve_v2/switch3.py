"""C2 AUTO entry only. Inherit fixed modes and LANE to GAP from original."""
from mode_selection import ModeSelection as Original
from relay_core import fresh

class ModeSelection(Original):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.first=None
        self.diagnostic={}
        self.dip=None
        self.entry_floor=.30

    def select(self,now,lane,gap,lane_ready,v4_ready,gap_started):
        d=self.diagnostic=dict(entry_state='inactive',entry_pairs=0,entry_ms=0,
                               lane_ready=bool(lane_ready),gap_ready=bool(v4_ready))
        d['entry_floor']=self.entry_floor
        if self.requested!='AUTO' or self.mode!='GAP':
            self.first=None
            return super().select(now,lane,gap,lane_ready,v4_ready,gap_started)
        def valid(plan):
            return plan is not None and plan.valid and fresh(now,plan.received,self.timeout)
        checks=[(gap_started,'waiting_for_gap_start'),
                (valid(lane),'lane_plan_stale_or_invalid'),
                (valid(lane) and lane.confidence>=self.entry_floor,'low_lane_confidence'),
                (valid(gap),'gap_plan_stale_or_invalid'),
                (valid(gap) and gap.confidence==0.,'wall_detected'),
                (lane_ready,'camera_command_not_ready')]
        failed=[label for ok,label in checks if not ok]
        if (failed==['low_lane_confidence'] and self.frames and lane.confidence>=.20):
            if self.dip is None: self.dip=now
            if now-self.dip<=.12:
                d.update(entry_state='hold_low',entry_pairs=self.frames,
                         entry_ms=round(1000*(now-self.first),1))
                return self.mode
        if self.dip is not None and now-self.dip>.12:
            self.first=self.pending=self.last_pair=None
            self.frames=0
        self.dip=None
        if failed:
            d['entry_state']='|'.join(failed)
            self.first=self.pending=self.last_pair=None
            self.frames=0
            return self.mode
        self.pending='LANE'
        pair=(lane.received,gap.received)
        if self.first is None:
            self.first=now
        updated=self.last_pair is None or all(a>b for a,b in zip(pair,self.last_pair))
        if updated:
            self.last_pair=pair
            self.frames+=1
        elapsed=now-self.first
        d.update(entry_pairs=self.frames,entry_ms=round(elapsed*1000,1),
                 entry_state='waiting_for_pair' if self.frames<3 else 'waiting_for_time')
        if self.frames>=3 and elapsed>=.150-1e-9 and updated:
            self.mode='LANE'
            self.first=self.pending=self.last_pair=None
            self.frames=0
            d['entry_state']='entered_lane'
        return self.mode
