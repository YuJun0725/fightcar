"""Unique Tag ID + YOLO block bbox short bridging. No camera or motor access."""
import math


def area(b):
    return (b[2]-b[0])*(b[3]-b[1])


def overlap(a, b):
    return max(0., min(a[2], b[2])-max(a[0], b[0]))*max(0., min(a[3], b[3])-max(a[1], b[1]))


def contains_tag(box, tag, coverage):
    x, y = tag['center']
    return (box[0] <= x <= box[2] and box[1] <= y <= box[3]
            and overlap(box, tag['bbox'])/area(tag['bbox']) >= coverage)


def matches(a, b, cfg):
    ratio = area(a)/area(b)
    shift = math.hypot((a[0]+a[2]-b[0]-b[2])/2, (a[1]+a[3]-b[1]-b[3])/2)
    iou = overlap(a,b)/(area(a)+area(b)-overlap(a,b))
    return (iou >= cfg['min_iou'] and shift <= cfg['max_center_shift']
            and 1/cfg['max_area_ratio'] <= ratio <= cfg['max_area_ratio'])


def validate_options(c):
    for key, low, high in [('hold_s',.01,1), ('max_frame_age_s',.01,2), ('max_step_gap_s',.01,1),
                           ('tag_coverage',.5,1), ('min_iou',.1,1), ('max_center_shift',.001,.5),
                           ('max_area_ratio',1,4)]:
        v=c[key]
        if type(v) not in (int,float) or not math.isfinite(v) or not low<=v<=high:
            raise ValueError('融合参数无效：'+key)
    if type(c['target_tag_id']) is not int or c['target_tag_id'] < 0:
        raise ValueError('Tag ID须为非负整数')
    if type(c['confirm_frames']) is not int or not 2<=c['confirm_frames']<=20:
        raise ValueError('confirm_frames须为2～20')


class BlockTagFusion:
    def __init__(self, options):
        validate_options(options)
        self.cfg = dict(options)
        self.key = None
        self.output = None
        self.last_frame_at = None
        self.reset()

    def reset(self):
        self.box = self.last_tag_at = None
        self.hits = 0
        self.confirmed = False

    def result(self, state, stamp, now, box=None, fresh=False, reason=''):
        self.output = {'state':state, 'target_tag_id':self.cfg['target_tag_id'],
                       'tracking_valid': state in ('tag','yolo_bridge'), 'tag_fresh':fresh,
                       'timestamp_s':stamp, 'frame_age_s':max(0,now-stamp),
                       'last_tag_timestamp_s':self.last_tag_at,
                       'tag_age_s':None if self.last_tag_at is None else now-self.last_tag_at,
                       'bbox_normalized':box, 'center_normalized':None if box is None else
                       [(box[0]+box[2])/2,(box[1]+box[3])/2],
                       'distance_m':None, 'reason':reason}
        return dict(self.output)

    def update(self, key, stamp, now, tags, boxes):
        c = self.cfg
        if not math.isfinite(stamp) or not math.isfinite(now) or not 0<=now-stamp<=c['max_frame_age_s']:
            self.reset()
            return self.result('stale',stamp,now,reason='画面过期或时间无效')
        if key == self.key:
            result = dict(self.output)
            result['frame_age_s'] = now-stamp
            result['tag_age_s'] = None if self.last_tag_at is None else now-self.last_tag_at
            if result['state']=='yolo_bridge' and now-self.last_tag_at>c['hold_s']:
                self.reset()
                return self.result('expired',stamp,now,reason='距离最后一次真实Tag超过续跟时间')
            return result
        self.key = key
        gap = None if self.last_frame_at is None else stamp-self.last_frame_at
        self.last_frame_at = stamp
        if gap is not None and not 0<gap<=c['max_step_gap_s']:
            self.reset()
        # All coordinates are normalized in the same corrected image.
        for b in boxes:
            if len(b)!=4 or not all(math.isfinite(v) for v in b) or not 0<=b[0]<b[2]<=1 or not 0<=b[1]<b[3]<=1:
                self.reset()
                raise ValueError('YOLO方块框无效')
        for tag in tags:
            b,center=tag['bbox'],tag['center']
            if (type(tag['id']) is not int or len(b)!=4 or len(center)!=2
                    or not all(math.isfinite(v) for v in list(b)+list(center))
                    or not 0<=b[0]<b[2]<=1 or not 0<=b[1]<b[3]<=1
                    or not b[0]<=center[0]<=b[2] or not b[1]<=center[1]<=b[3]):
                self.reset()
                raise ValueError('Tag框无效')
        wanted = [t for t in tags if t['id']==c['target_tag_id']]
        if wanted:
            bindings = [[i for i,b in enumerate(boxes) if contains_tag(b,t,c['tag_coverage'])] for t in wanted]
            owners = {i for candidates in bindings for i in candidates}
            if not owners:
                self.reset()
                self.last_tag_at = stamp
                return self.result('tag_only',stamp,now,fresh=True,reason='Tag可见，但没有可靠YOLO方块绑定')
            if any(len(v)!=1 for v in bindings) or len(owners)!=1:
                self.reset()
                return self.result('conflict',stamp,now,reason='同ID多面无法唯一对应一个方块框')
            box = boxes[next(iter(owners))]
            if any(t['id']!=c['target_tag_id'] and contains_tag(box,t,c['tag_coverage']) for t in tags):
                self.reset()
                return self.result('conflict',stamp,now,reason='一个方块框包含不同ID，可能框合并')
            self.hits = self.hits+1 if self.box is not None and matches(box,self.box,c) else 1
            self.box, self.last_tag_at = box, stamp
            self.confirmed = self.hits>=c['confirm_frames']
            return self.result('tag' if self.confirmed else 'confirming',stamp,now,box,True,
                               '真实Tag与YOLO同帧绑定')
        if not self.confirmed or self.box is None:
            self.reset()
            return self.result('unbound',stamp,now,reason='未确认过目标ID，不给新方块猜ID')
        if now-self.last_tag_at>c['hold_s']:
            self.reset()
            return self.result('expired',stamp,now,reason='距离最后一次真实Tag超过续跟时间')
        candidates = [i for i,b in enumerate(boxes) if matches(b,self.box,c)]
        if len(candidates)!=1:
            self.reset()
            return self.result('lost' if not candidates else 'conflict',stamp,now,reason='YOLO关联丢失或存在多个候选')
        box = boxes[candidates[0]]
        # A different readable ID inside this box invalidates inherited identity.
        if any(t['id']!=c['target_tag_id'] and overlap(box,t['bbox'])/area(t['bbox'])>=c['tag_coverage'] for t in tags):
            self.reset()
            return self.result('conflict',stamp,now,reason='候选出现其他ID，禁止继承原ID')
        self.box = box
        return self.result('yolo_bridge',stamp,now,box,False,'YOLO短时续跟，身份依据仍是上次真实Tag')
