"""从亮背景下的黑色围栏上沿提取二维线角；不估计真实偏航角。"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class WallLine:
    angle_deg: object = None
    confidence: float = 0.
    line: object = None
    reason: str = "未检测到可靠围栏边线"


def detect_wall(frame, cfg):
    import cv2
    import numpy as np
    width = cfg['work_width']
    image = cv2.resize(frame, (width, round(frame.shape[0] * width / frame.shape[1])))
    height = image.shape[0]
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    x0,y0,x1,y1 = [round(v*s) for v,s in zip(cfg['roi'],(width,height,width,height))]
    roi = gray[y0:y1,x0:x1]
    edges = cv2.Canny(cv2.GaussianBlur(roi,(5,5),0),50,120)
    lines = cv2.HoughLinesP(edges,1,np.pi/180,45,minLineLength=max(40,round(width*.15)),maxLineGap=round(width*.05))
    candidates = []
    offset = max(3,round(width*.0125))
    for ax,ay,bx,by in ([] if lines is None else lines.reshape(-1,4)):
        ax,bx,ay,by = int(ax+x0),int(bx+x0),int(ay+y0),int(by+y0)
        if ax>bx: ax,bx,ay,by = bx,ax,by,ay
        angle = math.degrees(math.atan2(by-ay,bx-ax))
        if bx-ax<width*.15 or abs(angle)>cfg['max_angle_deg']:continue
        xs = np.linspace(ax,bx,40).astype(int)
        ys = np.linspace(ay,by,40).astype(int)
        above=gray[np.clip(ys-offset,0,height-1),xs].astype(float)
        below=gray[np.clip(ys+offset,0,height-1),xs].astype(float)
        support=float(np.mean((below<cfg['dark_max']) & (above-below>cfg['contrast_min'])))
        contrast=float(np.median(above-below))
        if support<cfg['min_support']:continue
        slope=(by-ay)/(bx-ax)
        mid_y=ay+slope*(width/2-ax)
        score=(bx-ax)*support*min(max(contrast,0)/60,1)
        candidates.append((score,angle,mid_y,(ax,ay,bx,by),support))
    if not candidates:return WallLine(),image
    candidates.sort(reverse=True)
    best=candidates[0]
    # 方向不同但证据强度相近时，拒绝凭一条最长线直接控制。
    if any(c[0]>=best[0]*.85 and abs(c[1]-best[1])>6 for c in candidates[1:]):
        return WallLine(reason='多条候选边线方向冲突'),image
    group=[c for c in candidates if abs(c[1]-best[1])<=3 and abs(c[2]-best[2])<=height*.04]
    points=np.asarray([(c[3][0],c[3][1]) for c in group]+[(c[3][2],c[3][3]) for c in group],dtype=np.float32)
    low,high=float(points[:,0].min()),float(points[:,0].max())
    if high-low<width*cfg['min_span_fraction']:
        return WallLine(reason='边线可见长度不足'),image
    vx,vy,cx,cy=map(float,cv2.fitLine(points,cv2.DIST_HUBER,0,.01,.01).ravel())
    if vx<0:vx,vy=-vx,-vy
    if abs(vx)<1e-6:return WallLine(),image
    angle=math.degrees(math.atan2(vy,vx))
    if abs(angle)>cfg['max_angle_deg']:return WallLine(),image
    line=(round(low),round(cy+(low-cx)*vy/vx),round(high),round(cy+(high-cx)*vy/vx))
    confidence=min(1.,(high-low)/(width*.65))*sum(c[4] for c in group)/len(group)
    return WallLine(angle,confidence,line,'检测到黑色围栏上沿'),image


def annotate(image, result, cfg, target=0.):
    import cv2
    output=image.copy()
    h,w=image.shape[:2]
    x0,y0,x1,y1=[round(v*s) for v,s in zip(cfg['roi'],(w,h,w,h))]
    cv2.rectangle(output,(x0,y0),(x1,y1),(180,160,0),1)
    if result.line is not None:
        ax,ay,bx,by=result.line
        cv2.line(output,(ax,ay),(bx,by),(0,220,0),3)
        text=f'Image angle {result.angle_deg:+.2f} deg | error {result.angle_deg-target:+.2f} | confidence {result.confidence:.2f}'
    else:text='NO RELIABLE WALL LINE'
    cv2.rectangle(output,(0,0),(w,31),(250,250,250),-1)
    cv2.putText(output,text,(8,21),cv2.FONT_HERSHEY_SIMPLEX,.43,(20,20,20),1,cv2.LINE_AA)
    return output
