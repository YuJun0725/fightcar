"""从视觉API的临时方块编号中选一个并锁定；丢失后不自动换块。"""
import math
import time
import threading
from dataclasses import replace
from fightcar.models import WheelCommand


class LockedTargetSelector:
    def __init__(self, confirm_frames=3, clock=time.monotonic, log=print, *, exclude_ids=(),
                 not_before=float('-inf'), max_age_s=.30):
        if type(confirm_frames) is not int or not 1 <= confirm_frames <= 10:
            raise ValueError("target_select_frames 须为1～10")
        self.confirm_frames, self.clock, self.log = confirm_frames, clock, log
        self.max_age_s = max_age_s
        self.locked_id = self.pending_id = None
        self.count = 0
        self.last_stamp = None
        self.exclude_ids, self.not_before = set(exclude_ids), not_before
        self.guard = threading.Lock()
        self.search_paused = False
        self.search_after = float('-inf')
        self.search_on_unresolved = False

    def enable_research(self):
        with self.guard:
            self.search_on_unresolved = True

    def require_fresh_frame(self, after):
        """保留锁定实例，清掉触边前未完成的确认。"""
        with self.guard:
            self._require_fresh_frame(after)

    def restart(self, after, excluded):
        with self.guard:
            self.locked_id = None
            self.exclude_ids = set(excluded)
            self._require_fresh_frame(after)

    def _require_fresh_frame(self, after):
        self.not_before = after
        self.pending_id, self.count, self.last_stamp = None, 0, None
        self.search_paused = False
        self.search_after = after

    def suspend_search(self):
        with self.guard:
            if self.locked_id is not None:
                return False
            self.search_paused = True
            self.pending_id, self.count = None, 0
            return True

    def resume_search(self, after):
        with self.guard:
            if self.search_paused:
                self.search_paused = False
                self.search_after = after

    def search_frame_allowed(self, stamp):
        with self.guard:
            return self.locked_id is not None or (not self.search_paused and stamp >= self.search_after)

    def select(self, record, tag_id, *, neutral_tag_id=None):
        with self.guard:
            return self._select(record, tag_id, neutral_tag_id)

    def _select(self, record, tag_id, neutral_tag_id):
        stamp = record.get("timestamp_s")
        if (record.get("state") != "live" or record.get("pose_status") != "ready"
                or not record.get("center_geometry") or type(stamp) not in (int,float)
                or not math.isfinite(stamp) or stamp < self.not_before or not 0 <= self.clock()-stamp <= self.max_age_s):
            self.count = 0
            self.pending_id = None
            return dict(record, state="waiting")
        if self.search_paused or stamp < self.search_after:
            self.count, self.pending_id = 0, None
            return dict(record, blocks=[], tags=[])
        allowed_tags = {tag_id} if neutral_tag_id is None else {tag_id, neutral_tag_id}
        candidates = []
        for target in record.get("blocks", []):
            try:
                point = target["xyz_m"]
                identity = target["id"]
                raw = target["raw_distance_m"]
                if (len(allowed_tags.intersection(target["tag_ids"])) != 1 or not isinstance(identity,str)
                        or not identity.startswith("instance:") or len(point)!=3
                        or not all(type(v) in (int,float) and math.isfinite(v) for v in (*point,raw))
                        or point[2]<=0 or raw<=0):
                    continue
                candidates.append(target)
            except (KeyError, TypeError):
                continue
        ids = [c["id"] for c in candidates]
        candidates = [c for c in candidates if ids.count(c["id"]) == 1]
        excluded = [c for c in candidates if c["id"] in self.exclude_ids]
        candidates = [c for c in candidates if c["id"] not in self.exclude_ids]
        chosen = None
        if self.locked_id is None:
            if candidates:
                best = min(candidates, key=lambda c: (
                    tag_id not in c["tag_ids"], math.hypot(*c["xyz_m"]), abs(c["xyz_m"][0]), c["id"]
                ))
                if best["id"] != self.pending_id:
                    self.pending_id, self.count = best["id"], 0
                if stamp != self.last_stamp:
                    self.count += 1
                if self.count >= self.confirm_frames:
                    self.locked_id = best["id"]
                    selected_tag_id = tag_id if tag_id in best["tag_ids"] else neutral_tag_id
                    self.log(f"锁定方块 B{self.locked_id.rsplit(':',1)[-1]}（Tag ID {selected_tag_id}，"
                             f"中心距离{math.hypot(*best['xyz_m'])*100:.1f}cm）")
            else:
                self.pending_id, self.count = None, 0
        if self.locked_id is not None:
            chosen = next((c for c in candidates if c["id"] == self.locked_id), None)
        self.last_stamp = stamp
        tags = list(record.get("tags", []))
        if self.locked_id is None and not candidates:
            visible_count = sum(t.get("id") in allowed_tags for t in tags)
            excluded_count = sum(number in allowed_tags for c in excluded for number in c["tag_ids"])
            if self.search_on_unresolved or (excluded and not record.get("warnings")
                                             and visible_count == excluded_count):
                tags = [t for t in tags if t.get("id") not in allowed_tags]
        # 待确认或已锁定目标丢失时继续停车等待。
        if chosen is None and (candidates or self.locked_id is not None):
            tags.append({"id":tag_id})
        return dict(record, blocks=[] if chosen is None else [chosen], tags=tags)


class StationaryReader:
    """未锁定时只采纳停车后的画面；锁定后的实时跟踪保持原样。"""
    def __init__(self, reader, *, settle_s=.12, max_age_s=.30, clock=time.monotonic, enabled=True):
        self.reader, self.selector = reader, reader.selector
        self.settle_s, self.max_age_s, self.clock = settle_s, max_age_s, clock
        self.target_observed = False
        self.enabled = enabled

    def __enter__(self):
        self.reader.__enter__()
        return self

    def __exit__(self, *exc):
        return self.reader.__exit__(*exc)

    @property
    def view(self):
        view = self.reader.view
        if self.enabled and view is not None and not self.target_observed:
            if not self.selector.search_frame_allowed(view.timestamp):
                return replace(view, seen=False, distance_m=None, angle_deg=0.)
            if view.distance_m is not None and 0 <= self.clock()-view.timestamp <= self.max_age_s:
                self.target_observed = True
        return view

    def wrap_apply(self, apply, *, clock=None):
        if not self.enabled:
            return apply
        if clock is not None:
            self.clock = clock
        stop = WheelCommand()
        def controlled(wheels):
            if not self.target_observed and wheels != stop:
                # 若后台刚锁定而主循环尚未看到，就先停，不发送过时的搜索指令。
                if not self.selector.suspend_search() and wheels.left * wheels.right < 0:
                    return apply(stop)
            ready = apply(wheels)
            if not self.target_observed and wheels == stop and ready:
                self.selector.resume_search(self.clock() + self.settle_s)
            return ready
        return controlled
