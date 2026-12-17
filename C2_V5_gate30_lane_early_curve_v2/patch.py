from pathlib import Path
def update(name,old,new):
    p=Path(name)
    s=p.read_text()
    assert s.count(old)==1,(name,old)
    s=s.replace(old,new)
    compile(s,name,'exec')
    p.write_text(s)
update('switch3.py','        self.diagnostic={}', '''        self.diagnostic={}
        self.dip=None
        self.entry_floor=.30''')
update('switch3.py','        if self.requested', '''        d['entry_floor']=self.entry_floor
        if self.requested''')
update('switch3.py','lane.confidence>=self.lane_high','lane.confidence>=self.entry_floor')
update('switch3.py','        if failed:', '''        if (failed==['low_lane_confidence'] and self.frames and lane.confidence>=.20):
            if self.dip is None: self.dip=now
            if now-self.dip<=.12:
                d.update(entry_state='hold_low',entry_pairs=self.frames,
                         entry_ms=round(1000*(now-self.first),1))
                return self.mode
        if self.dip is not None and now-self.dip>.12:
            self.first=self.pending=self.last_pair=None
            self.frames=0
        self.dip=None
        if failed:''')
update('switch3.py','        if self.frames>=3 and elapsed>=.150-1e-9:', '''        if self.frames>=3 and elapsed>=.150-1e-9 and updated:''')
update('c2_shadow.py','return (\'single\',float(l),float(width/2*np.hypot(1,a)))',"""return ('single',float(l),float(width/2*np.hypot(1,a)),float(a))""")
update('c2_shadow.py','        kind,x,w=h','        kind,x,w=h[:3]\n        self.slope=h[3] if len(h)>3 else None')
update('trial_camera.py','        self.corrector = CameraPreview()', '''        from gate_tools import Evidence,Recorder
        self.evidence=Evidence()
        self.recorder=Recorder(self)
        self.corrector = CameraPreview()''')
update('trial_camera.py','        for x, y in pts:', '''        for x, y in pts:''') if False else None
update('trial_camera.py','                    if side in (\'left\',\'right\'):', '''                    before=float(conf)
                    conf=self.evidence.score(before,side,center,getattr(self.corrector,'slope',None),time.monotonic())
                    self.recorder.buf.append((time.monotonic(),msg,bev,dict(raw=before,adjusted=conf,side=side,center=center,original=u,proposal=proposal)))
                    if side in ('left','right'):''')
update('trial_camera.py','                    self.corrector.__init__()', '''                    self.corrector.__init__()
                    self.evidence.prev=None
                    self.recorder.buf.append((__import__('time').monotonic(),msg,bev,dict(raw=float(conf),side='skip')))''')
update('test_switch3.py','dict(l=.54)','dict(l=.19)')
