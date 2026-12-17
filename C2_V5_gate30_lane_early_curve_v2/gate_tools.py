import time, json, shutil, queue, threading
from collections import deque
from pathlib import Path
import numpy as np

class Evidence:
    def __init__(self):
        self.prev=None
        self.hits=0

    def score(self,raw,side,center,slope,stamp):
        last=self.prev
        self.prev=None
        if side not in ('left','right') or center is None or slope is None:
            self.hits=0
            return raw
        self.prev=(side,center,slope,stamp)
        stable=(last and last[0]==side and 0<stamp-last[3]<=.20 and
                abs(center-last[1])<=12 and abs(slope-last[2])<=.10)
        self.hits=self.hits+1 if stable else 1
        # Never raise weak evidence across the entry or return threshold.
        if self.hits>=3 and .30<=raw<.60:
            return min(.60,raw+.05)
        return raw

class Recorder:
    def __init__(self,node):
        from std_msgs.msg import String
        self.log=node.get_logger()
        self.buf=deque(maxlen=12)
        self.waiting=False
        self.next=0
        self.q=queue.Queue(maxsize=1)
        self.root=Path.home()/'c2_gate30_events'/time.strftime('%Y%m%d_%H%M%S')
        self.sub=node.create_subscription(String,'/c2_transition/status',self.status,10)
        threading.Thread(target=self.worker,daemon=True).start()

    def status(self,msg):
        d=json.loads(msg.data)
        wait=d.get('entry_state') in ('waiting_for_pair','waiting_for_time','hold_low')
        now=time.monotonic()
        if self.waiting and not wait and d.get('mode')=='GAP' and now>=self.next:
            frames=[x for x in self.buf if 0<=now-x[0]<1.2]
            if frames:
                try:
                    self.q.put_nowait((time.time_ns(),frames,d))
                    self.next=now+2
                except queue.Full: self.log.warn('Camera capture busy')
        self.waiting=wait

    def worker(self):
        import cv2
        while True:
            ns,frames,status=self.q.get()
            try:
                if shutil.disk_usage(Path.home()).free<1024**3:
                    self.log.warn('Insufficient free space for event capture')
                    continue
                path=self.root/str(ns)
                path.mkdir(parents=True)
                (path/'status.json').write_text(json.dumps(status,indent=2))
                for i,(_,msg,bev,meta) in enumerate(frames):
                    base=path/f'{i:02d}'
                    base.with_suffix('.raw').write_bytes(bytes(msg.data))
                    meta.update(width=msg.width,height=msg.height,encoding=msg.encoding,
                                step=msg.step,sec=msg.header.stamp.sec,nsec=msg.header.stamp.nanosec)
                    base.with_suffix('.json').write_text(json.dumps(meta,default=float))
                    if not cv2.imwrite(str(base)+'_bev.png',bev): raise IOError('BEV write')
                    if msg.encoding.lower()=='bayer_rggb8':
                        a=np.ndarray((msg.height,msg.width),np.uint8,buffer=msg.data,strides=(msg.step,1))
                        cv2.imwrite(str(base)+'_camera.jpg',cv2.cvtColor(a,cv2.COLOR_BayerRGGB2BGR))
                self.log.info('Event saved '+str(path))
            except Exception as exc:
                self.log.error('Capture: '+str(exc))
            finally:self.q.task_done()
