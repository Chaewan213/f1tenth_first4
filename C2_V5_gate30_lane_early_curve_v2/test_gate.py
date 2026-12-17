from test_switch3 import controller,tick
from gate_tools import Evidence
def test_hold_and_recover():
    m=controller()
    assert [tick(m,t,l=l) for t,l in [(0,.3),(.08,.3),(.12,.25),(.20,.3)]]==['GAP','GAP','GAP','LANE']
def test_dip_expiry():
    m=controller()
    for t,l in [(0,.3),(.1,.3),(.15,.21),(.28,.22),(.31,.4)]:
        assert tick(m,t,l=l)=='GAP'
    assert m.frames==1
def test_aeb_reset():
    m=controller()
    tick(m,0);tick(m,.1)
    assert tick(m,.16,False,l=.25)=='GAP' and m.frames==0
def test_no_low_entry():
    m=controller()
    for i in range(20):assert tick(m,i*.04,l=.29)=='GAP'
def test_evidence():
    e=Evidence()
    for n in range(3):c=e.score(.35,'left',150,0,n*.08)
    assert c>.35
    assert e.score(.28,'left',150,0,.24)==.28
    assert e.score(.35,'left',150,1,.32)==.35
