import copy
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from fightcar.vision.config import load_config
from fightcar.vision.postprocess import PositionProcessor
from fightcar.vision.instances import InstanceTracker
from fightcar.target_selection import LockedTargetSelector
from test_vision_postprocess import detection

ROOT=Path(__file__).resolve().parents[2]
SIDE=((0,0,1),(0,1,0),(-1,0,0))

class MultipleTargetsTests(unittest.TestCase):
    def processor(self):
        c=load_config(ROOT/'config/vision.json')
        c['multi_tag_fusion']['same_id_instances']=True
        c['multi_tag_fusion']['same_id_max_spread_m']=.05
        c['position_filter']['enabled']=False
        return PositionProcessor(c)

    def test_two_blocks_with_two_faces_merge_per_block_and_keep_ids(self):
        p=self.processor()
        rows=[detection(0,0,block=(0,0,1)),detection(0,.01,block=(.01,0,1),rotation=SIDE),
              detection(0,.3,block=(.3,0,1)),detection(0,.31,block=(.31,0,1),rotation=SIDE)]
        first=p.process(rows,1).positions
        self.assertEqual(len(first),2)
        self.assertEqual([a.tag_ids for a in first],[(0,0),(0,0)])
        second=p.process([rows[2],rows[0]],1.1).positions
        self.assertEqual({a.target_id for a in first},{a.target_id for a in second})

    def test_close_incompatible_centers_are_not_two_objects(self):
        p=self.processor()
        r=p.process([detection(0,0,block=(0,0,1)),detection(0,.08,block=(.08,0,1),rotation=SIDE)],1)
        self.assertEqual(r.positions,[])
        self.assertTrue(r.warnings)

    def test_common_camera_motion_uses_global_one_to_one_matching(self):
        t=InstanceTracker(.15,.4)
        def candidates(a,b):return [(('family',0),(x,0,1),(0,),'single_tag') for x in (a,b)]
        first=t.update(candidates(0,.15),1)
        second=t.update(candidates(.10,.25),1.1)
        self.assertEqual([r[0] for r in first],[r[0] for r in second])

    def test_ambiguous_match_and_expired_tracks_get_new_ids(self):
        t=InstanceTracker(.15,.4)
        original=t.update([('a',(0,0,1),(0,),'single')],1)[0][0]
        result=t.update([('a',(-.05,0,1),(0,),'single'),('a',(.05,0,1),(0,),'single')],1.1)
        self.assertNotIn(original,[r[0] for r in result])
        expired=t.update([('a',(0,0,1),(0,),'single')],2)[0][0]
        self.assertNotEqual(original,expired)

    def record(self,stamp,blocks):
        return dict(state='live',pose_status='ready',center_geometry=True,timestamp_s=stamp,
                    tags=[{'id':0}],blocks=[dict(id=k,tag_ids=[0],xyz_m=[x,0,z],raw_distance_m=z) for k,x,z in blocks])

    def test_select_nearest_after_distinct_frames_then_never_switch(self):
        now=[1.];s=LockedTargetSelector(3,clock=lambda:now[0],log=lambda msg:None)
        blocks=[('instance:test:1',0,.8),('instance:test:2',.3,1.2)]
        for stamp in (1.,1.,1.1,1.2):
            now[0]=stamp;r=s.select(self.record(stamp,blocks),0)
        self.assertEqual(s.locked_id,'instance:test:1')
        self.assertEqual(len(r['blocks']),1)
        now[0]=1.3
        r=s.select(self.record(1.3,[('instance:test:2',.3,.3),blocks[0]]),0)
        self.assertEqual(r['blocks'][0]['id'],'instance:test:1')
        now[0]=1.4
        r=s.select(self.record(1.4,[blocks[1]]),0)
        self.assertEqual(r['blocks'],[])
        self.assertTrue(r['tags'])
        self.assertEqual(s.locked_id,'instance:test:1')

    def test_stale_or_repeated_frames_cannot_lock_and_restart_is_not_reacquired(self):
        now=[1.];s=LockedTargetSelector(2,clock=lambda:now[0],log=lambda msg:None)
        b=[('instance:session:1',0,.8)]
        for _ in range(5):s.select(self.record(1.,b),0)
        self.assertIsNone(s.locked_id)
        now[0]=1.1;s.select(self.record(1.1,b),0)
        self.assertEqual(s.locked_id,b[0][0])
        now[0]=1.2;r=s.select(self.record(1.2,[('instance:new:1',0,.8)]),0)
        self.assertEqual(r['blocks'],[])
        r=s.select(self.record(0.,b),0)
        self.assertEqual(r['state'],'waiting')

    def test_selected_block_drives_complete_push_even_when_other_becomes_nearer(self):
        from fightcar import push_test as push
        from fightcar.vision.web_preview import block_targets
        processor=self.processor()
        now=[0.];cache=[None];push_at=[None];back_at=[None];commands=[];selected=[]
        selector=LockedTargetSelector(3,clock=lambda:now[0],log=lambda msg:None)
        cfg=push.load_config(ROOT/'config/push_test.json')
        motion=push.approach.load_config(ROOT/'config/approach_test.json')
        edge=push.load_edge_config(ROOT/'config/edge_stop.json')
        def latest():
            stamp=round(int(now[0]*10)/10,1)
            if cache[0] is None or cache[0]['timestamp_s']!=stamp:
                z=max(.25,.7-.2*stamp)
                rows=[detection(0,0,block=(0,0,z)),detection(0,.4,block=(.4,0,.9 if stamp<.5 else .2))]
                positions=processor.process(rows,stamp).positions
                cache[0]=dict(state='live',pose_status='ready',center_geometry=True,
                              timestamp_s=stamp,tags=[{'id':0},{'id':0}],blocks=block_targets(positions))
            record=selector.select(cache[0],0)
            if record['blocks']:
                selected.append(record['blocks'][0]['xyz_m'][0])
            return push.approach.parse_view(record,0)
        def apply(w):
            commands.append(w)
            if w==push.WheelCommand(300,300) and push_at[0] is None:push_at[0]=now[0]
            if w.left<0 and w.left==w.right and back_at[0] is None:back_at[0]=now[0]
            return True
        def sleep(dt):now[0]+=dt
        done,reason=push.run(cfg,motion,edge,latest,
                            lambda:(int(push_at[0] is not None and now[0]-push_at[0]>.4 and back_at[0] is None),0),apply,
                            read_rear=lambda:(0,0),clock=lambda:now[0],sleep=sleep,log=lambda msg:None)
        self.assertTrue(done,reason)
        self.assertTrue(selected)
        self.assertEqual(set(selected),{0})
        self.assertEqual(commands[-1],push.STOP)

    def test_new_round_rejects_old_frames_and_excludes_completed_instance(self):
        now=[2.]
        s=LockedTargetSelector(1,clock=lambda:now[0],log=lambda msg:None,
                               exclude_ids=['instance:old:1'],not_before=2.)
        old=('instance:old:1',0,.2);new=('instance:old:2',.2,.8)
        self.assertEqual(s.select(self.record(1.9,[old,new]),0)['state'],'waiting')
        r=s.select(self.record(2.,[old,new]),0)
        self.assertEqual(r['blocks'][0]['id'],new[0])
        s=LockedTargetSelector(1,clock=lambda:now[0],log=lambda msg:None,exclude_ids=[old[0]])
        r=s.select(self.record(2.,[old]),0)
        self.assertEqual(r['blocks'],[])
        self.assertEqual(r['tags'],[])  # 只剩已处理目标时允许继续搜索。

    def test_research_allows_search_without_center_but_waits_on_valid_candidate(self):
        now=[1.]
        s=LockedTargetSelector(3,clock=lambda:now[0],log=lambda msg:None)
        s.enable_research()
        r=s.select(self.record(1.,[]),0)
        self.assertEqual(r['tags'],[])
        self.assertEqual(r['blocks'],[])
        now[0]=1.1;r=s.select(self.record(1.1,[('instance:test:1',0,.8)]),0)
        self.assertTrue(r['tags'])
        self.assertEqual(r['blocks'],[])
        self.assertIsNone(s.locked_id)
        now[0]=2.
        self.assertEqual(s.select(self.record(1.1,[]),0)['state'],'waiting')
