from pathlib import Path
p=Path('command_router.py')
s=p.read_text()
for old,new in [
 ('from mode_selection import ModeSelection','from switch3 import ModeSelection'),
 ("        status = {\n", """        status = {
            **getattr(self.selection, 'diagnostic', {}),
            'lane_issue': lane_issue,
            'camera_filtered_speed': filtered.drive.speed if filtered is not None else None,
            'lane_age_ms': round(1000*(now-self.plans['LANE'].received),1) if self.plans['LANE'] else None,
            'gap_age_ms': round(1000*(now-self.plans['GAP'].received),1) if self.plans['GAP'] else None,
""")]:
    assert s.count(old)==1,old
    s=s.replace(old,new)
compile(s,str(p),'exec')
p.write_text(s)
