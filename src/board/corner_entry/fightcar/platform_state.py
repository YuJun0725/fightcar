"""仅用后方两路数字光电判断平台状态，不读取灰度。"""
import time
import math


class RearPlatformFilter:
    """两路独立确认；未知先保持停车，不把短跳变直接判为离台。"""
    def __init__(self,on_level=0,confirm_ms=50):
        if type(confirm_ms) not in (int,float) or not math.isfinite(confirm_ms) or not 1<=confirm_ms<=200:
            raise ValueError('rear_confirm_ms须为1～200毫秒')
        self.on_level,self.delay=on_level,confirm_ms/1000
        self.last=None
        self.values=[None,None];self.pending=[None,None];self.since=[0.,0.];self.count=[0,0]

    def update(self,levels,now):
        if self.last is None or not 0<=now-self.last<=.25:
            self.values=[None,None];self.pending=[None,None];self.count=[0,0]
        self.last=now
        for i,value in enumerate(levels):
            if value!=self.pending[i]:
                self.pending[i],self.since[i],self.count[i]=value,now,1
            else:self.count[i]+=1
            if self.count[i]>=2 and now-self.since[i]>=self.delay:
                self.values[i]=value
        if any(v is not None and v!=self.on_level for v in self.values):return False
        return True if all(v==self.on_level for v in self.values) else None


def checked_levels(read, clock=time.monotonic):
    start=clock()
    levels=tuple(read())
    if len(levels)!=2 or any(type(v) is not int or v not in (0,1) for v in levels):
        raise RuntimeError(f'后光电数据无效：{levels}')
    if clock()-start>.2:raise RuntimeError('后光电读取超时')
    return levels


def classify(levels,on_level=0):
    if levels==(on_level,on_level):return 'on'
    if levels==(1-on_level,1-on_level):return 'below'
    return 'mixed'


def wait_state(read, *, on_level=0, confirm_s=.25, timeout_s=1.5,
               clock=time.monotonic,sleep=time.sleep):
    deadline=clock()+timeout_s
    previous=None;since=clock();count=0
    while clock()<deadline:
        state=classify(checked_levels(read,clock),on_level)
        if state!=previous:previous,since,count=state,clock(),0
        count+=1
        if count>=2 and clock()-since>=confirm_s:return state
        sleep(.02)
    return 'unknown'


def guard_on_platform(apply,read,on_level=0,*,confirm_ms=50,clock=time.monotonic):
    confirmation=RearPlatformFilter(on_level,confirm_ms)
    def guarded(wheels):
        if wheels.left or wheels.right:
            levels=checked_levels(read,clock)
            safe=confirmation.update(levels,clock())
            if safe is False:
                raise RuntimeError(f'后光电持续不满足台内状态（确认{confirm_ms:g}ms）：{levels}，停止运动')
            if safe is None:
                apply(type(wheels)())
                return False
        return apply(wheels)
    return guarded
