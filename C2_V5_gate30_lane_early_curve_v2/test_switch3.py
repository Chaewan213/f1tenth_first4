from types import SimpleNamespace as P
from switch3 import ModeSelection
def controller():
    return ModeSelection('AUTO',.2,.55,.30,5)
def tick(m,t,ready=True,g=0.,l=.8,rx=None):
    return m.select(t,P(valid=True,received=t,confidence=l),
                    P(valid=True,received=t if rx is None else rx,confidence=g),ready,True,True)
def test_entry_and_return():
    m=controller()
    assert [tick(m,t) for t in (0,.1,.2)]==['GAP','GAP','LANE']
    assert [tick(m,t,g=1,l=.1) for t in (.3,.4,.5,.6,.7)]==['LANE']*4+['GAP']
def test_min_time():
    m=controller()
    assert [tick(m,t) for t in (0,.04,.08,.12,.15)]==['GAP']*4+['LANE']
def test_duplicate():
    m=controller()
    for t in (0,.05,.1,.15,.19):
        assert tick(m,t,rx=0)=='GAP'
    assert m.frames==1
def test_reset():
    for bad in [dict(ready=False),dict(g=.5),dict(l=.19),dict(rx=-1)]:
        m=controller()
        tick(m,0);tick(m,.1)
        assert tick(m,.2,**bad)=='GAP' and m.frames==0
        assert tick(m,.3)=='GAP'
def test_fixed():
    for mode in ('GAP','LANE'):
        m=ModeSelection(mode,.2,.55,.3,5)
        assert tick(m,1)==mode
