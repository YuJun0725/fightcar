"""按方块中心分组同ID面，并关联相邻帧的临时方块编号。"""
import math
from uuid import uuid4


def group_faces(detections, spread, separation, fuse):
    valid, warnings = [], []
    for d in detections:
        try:
            point = tuple(float(x) for x in d.pose.block_position_m)
            if len(point) != 3 or not all(math.isfinite(x) for x in point) or point[2] <= 0:
                raise ValueError()
            valid.append((d, point))
        except (AttributeError, TypeError, ValueError):
            warnings.append("同ID面缺少有效中心，跳过此面")
    # 先求近邻连通组，再要求组内两两相近，拒绝链式错误合并。
    remaining = set(range(len(valid)))
    candidates = []
    while remaining:
        group = {remaining.pop()}
        while True:
            near = {i for i in remaining if any(math.dist(valid[i][1], valid[j][1]) <= spread for j in group)}
            if not near:
                break
            group.update(near)
            remaining.difference_update(near)
        rows = [valid[i] for i in sorted(group)]
        try:
            center = rows[0][1] if len(rows) == 1 else fuse([d for d, _ in rows], spread)
        except (ValueError, TypeError, OverflowError):
            center = None
        if center is None:
            warnings.append("邻近同ID面的中心或朝向冲突，本组不输出")
            continue
        candidates.append((center, tuple(d.tag_id for d, _ in rows),
                           "single_tag" if len(rows) == 1 else "same_id_fusion"))
    # 两组虽然不能合并，但又小于实体块的合理中心间隔时，不将它们当成两块。
    rejected = {i for i, a in enumerate(candidates) for j, b in enumerate(candidates)
                if i != j and math.dist(a[0], b[0]) < separation}
    if rejected:
        warnings.append("同ID中心过近，无法区分多个方块，本帧跳过冲突组")
    return [c for i, c in enumerate(candidates) if i not in rejected], warnings


class InstanceTracker:
    def __init__(self, match_m, max_gap_s):
        self.match_m, self.max_gap_s = match_m, max_gap_s
        self.session = uuid4().hex[:12]
        self.counter = 0
        self.tracks = {}

    def update(self, candidates, stamp):
        # candidates: (family/id key, center, contributing tag IDs, source)
        self.tracks = {k:v for k,v in self.tracks.items() if 0 <= stamp-v[2] <= self.max_gap_s}
        old = dict(self.tracks)
        distances = {(i, key):math.dist(row[1], value[1])
                     for i, row in enumerate(candidates) for key,value in old.items()
                     if row[0] == value[0] and math.dist(row[1], value[1]) <= self.match_m}
        assigned = {}
        if len(candidates) <= 8 and len(old) <= 32:
            # 最大匹配数量优先，再选总位移最小者，避免整幅画面平移时互抢编号。
            states = {0: [(0., ())]}
            for key in old:
                updated = {mask:list(rows) for mask,rows in states.items()}
                for mask, rows in states.items():
                    for i in range(len(candidates)):
                        if mask & (1 << i) or (i,key) not in distances:
                            continue
                        next_mask = mask | (1 << i)
                        options = updated.setdefault(next_mask, [])
                        options.extend((cost+distances[i,key], pairs+((i,key),)) for cost,pairs in rows)
                        updated[next_mask] = sorted(set(options))[:2]
                states = updated
            count = max(bin(mask).count('1') for mask in states)
            solutions = sorted(row for mask,rows in states.items() if bin(mask).count('1') == count for row in rows)
            best = solutions[0]
            plausible = [set(pairs) for cost,pairs in solutions if cost-best[0] < .03]
            assigned = {i:key for i,key in best[1] if all((i,key) in pairs for pairs in plausible)}
        result = []
        for i, (identity, point, ids, source) in enumerate(candidates):
            key = assigned.get(i)
            if key is None:
                # 模糊关联不复用旧ID；已锁定的控制器因此停车，不会跟随替代物。
                self.counter += 1
                key = "instance:{}:{}".format(self.session, self.counter)
            self.tracks[key] = (identity, point, stamp)
            result.append((key, point, ids, source))
        return result
