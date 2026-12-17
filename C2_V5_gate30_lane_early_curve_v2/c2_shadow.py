"""Offline shadow estimate for the 300x380, 1 cm/px C2 BEV. No ROS output."""
import numpy as np
def shadow(bgr,u,v,width=118):
    if bgr.shape!=(380,300,3) or not 110<=width<=120: return None
    b,g,r=bgr.astype(np.int16).transpose(2,0,1)
    mask=(r>165)&(g>145)&(np.minimum(r,g)-b>32)&(g>.68*r)
    rows=[]
    for y in range(max(100,int(v)-95),min(344,int(v)+23),2):
        edges=np.flatnonzero(np.diff(np.r_[False,mask[y],False]))
        for i,j in edges.reshape(-1,2):
            if 2<=j-i<=10: rows.append(((i+j-1)/2,y-v))
    if len(rows)<15:return None
    x,y=np.array(rows).T
    lines=[]
    for a in np.arange(-.7,.71,.025):
        z=x-a*y
        k=np.bincount(np.clip(np.rint(z/5).astype(int)+100,0,300))
        for idx in np.argsort(k)[-2:]:
            hit=np.abs(z-(idx-100)*5)<4
            if hit.sum()<15 or np.ptp(y[hit])<36 or y[hit].max() < -25:continue
            slope,base=np.polyfit(y[hit],x[hit],1)
            good=abs(x-slope*y-base)<2.4
            if good.sum()<18 or y[good].max() < -25:continue
            lines.append((int(good.sum()),base,slope))
    if not lines:return None
    lines.sort(reverse=True)
    _,l,a=lines[0]
    for _,r,b in lines:
        gap=abs(r-l)/np.hypot(1,(a+b)/2)
        if abs(a-b)<.12 and abs(gap-width)<10:
            return ('pair',float((l+r)/2),round(gap,1))
    # Single-edge side is ambiguous when the AI sits on the tape.
    # Report both hypotheses; only use an independently verified side.
    return ('single',float(l),float(width/2*np.hypot(1,a)),float(a))

class CameraPreview:
    """Stateful comparison only. Input: unmarked BGR BEV and original waypoint in pixels."""
    def __init__(self):
        self.last=self.anchor=-np.inf
        self.width=118.
        self.center=None
        self.bias=0.

    def update(self,image,u,v,t):
        if not np.isfinite([u,v,t]).all() or not(0<=u<300 and 0<=v<380):
            self.__init__()
            return 'skip',None,u
        dt=t-self.last
        if dt>.45 or dt<=0:
            self.__init__()
        h=shadow(image,u,v,self.width)
        if not h:
            self.__init__()
            return 'skip',None,u
        kind,x,w=h[:3]
        self.slope=h[3] if len(h)>3 else None
        if kind=='pair':
            self.anchor=t
            self.width=float(np.clip(.8*self.width+.2*w,110,120))
            target=x
        else:
            if self.center is None or t-self.anchor>2.25:
                self.__init__()
                return 'skip',None,u
            opts=sorted((abs(c-self.center),c,side) for c,side in [(x+w,'left'),(x-w,'right')])
            dist,target,kind=opts[0]
            if dist>55 or opts[1][0]-dist<18 or abs(target-u)>68 or not 0<target<300:
                self.__init__()
                return 'skip',None,u
        self.center=target
        self.last=t
        # Guard against a single frame moving the full model point to an inferred location.
        wish=np.clip((target-u)*(.65 if kind=='pair' else .50),-24.,24.)
        self.bias+=np.clip(wish-self.bias,-min(12.,55*dt),min(12.,55*dt))
        return kind,target,float(np.clip(u+self.bias,0,299))


