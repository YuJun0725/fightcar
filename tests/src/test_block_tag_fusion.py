"""Short bridging identity and time-limit checks; no models or hardware."""
import json
from pathlib import Path
import sys
import unittest

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src'))
from fightcar.vision.block_tag_fusion import BlockTagFusion


class FusionTests(unittest.TestCase):
    def setUp(self):
        self.cfg=json.loads((ROOT/'config/block_bridge.json').read_text('utf-8'))
        self.f=BlockTagFusion(self.cfg)
        self.box=[.2,.2,.6,.7]
        self.tag={'id':0,'center':[.4,.4],'bbox':[.35,.35,.45,.45]}

    def bind(self):
        a=self.f.update(1,0,0,[self.tag],[self.box])
        self.assertEqual(a['state'],'confirming')
        b=self.f.update(2,.05,.05,[self.tag],[self.box])
        self.assertEqual(b['state'],'tag')

    def test_no_id_from_yolo_only(self):
        self.assertEqual(self.f.update(1,0,0,[],[self.box])['state'],'unbound')

    def test_same_frame_cannot_confirm_twice(self):
        self.f.update(1,0,0,[self.tag],[self.box])
        self.assertEqual(self.f.update(1,0,.01,[self.tag],[self.box])['state'],'confirming')

    def test_bridge_never_refreshes_real_tag_time_or_distance(self):
        self.bind()
        for n,t in enumerate([.15,.25,.35,.45,.55],3):
            result=self.f.update(n,t,t,[],[self.box])
            self.assertEqual(result['state'],'yolo_bridge')
            self.assertEqual(result['last_tag_timestamp_s'],.05)
            self.assertFalse(result['tag_fresh'])
            self.assertIsNone(result['distance_m'])
        self.assertEqual(self.f.update(8,.66,.66,[],[self.box])['state'],'expired')

    def test_expiry_checked_even_without_new_frame(self):
        self.bind()
        self.f.update(3,.25,.25,[],[self.box])
        self.assertEqual(self.f.update(3,.25,.66,[],[self.box])['state'],'expired')

    def test_after_expiry_yolo_cannot_relock(self):
        self.bind();self.f.update(3,.2,.2,[],[self.box]);self.f.update(4,.4,.4,[],[self.box])
        self.assertEqual(self.f.update(5,.67,.67,[],[self.box])['state'],'expired')
        self.assertEqual(self.f.update(6,.75,.75,[],[self.box])['state'],'unbound')

    def test_different_id_cancels_inherited_identity(self):
        self.bind();other=dict(self.tag,id=1)
        self.assertEqual(self.f.update(3,.15,.15,[other],[self.box])['state'],'conflict')

    def test_merged_box_with_multiple_ids_rejected(self):
        self.bind();other={'id':1,'center':[.5,.5],'bbox':[.46,.46,.54,.54]}
        self.assertEqual(self.f.update(3,.15,.15,[self.tag,other],[self.box])['state'],'conflict')

    def test_same_id_two_faces_one_box_allowed(self):
        face={'id':0,'center':[.5,.4],'bbox':[.46,.36,.54,.44]}
        self.f.update(1,0,0,[self.tag,face],[self.box])
        self.assertEqual(self.f.update(2,.05,.05,[self.tag,face],[self.box])['state'],'tag')

    def test_multiple_block_candidates_fail_closed(self):
        self.bind()
        self.assertEqual(self.f.update(3,.15,.15,[],[self.box,[.21,.2,.61,.7]])['state'],'conflict')

    def test_two_yolo_boxes_containing_same_tag_rejected(self):
        self.assertEqual(self.f.update(1,0,0,[self.tag],[self.box,[.21,.2,.61,.7]])['state'],'conflict')

    def test_tag_without_yolo_does_not_enable_later_bridge(self):
        result=self.f.update(1,0,0,[self.tag],[])
        self.assertTrue(result['tag_fresh']);self.assertFalse(result['tracking_valid'])
        self.assertEqual(self.f.update(2,.1,.1,[],[self.box])['state'],'unbound')

    def test_short_blip_before_confirm_is_not_enough(self):
        self.f.update(1,0,0,[self.tag],[self.box])
        self.assertEqual(self.f.update(2,.1,.1,[],[self.box])['state'],'unbound')

    def test_gap_or_frozen_camera_cancels_bridge(self):
        self.bind()
        self.assertEqual(self.f.update(3,.4,.4,[],[self.box])['state'],'unbound')
        self.assertEqual(self.f.update(4,.4,1.,[],[self.box])['state'],'stale')

    def test_yolo_disappears_requires_tag_again(self):
        self.bind()
        self.assertEqual(self.f.update(3,.15,.15,[],[])['state'],'lost')
        self.assertEqual(self.f.update(4,.2,.2,[],[self.box])['state'],'unbound')

    def test_tag_return_refreshes_real_timestamp(self):
        self.bind();self.f.update(3,.15,.15,[],[self.box])
        result=self.f.update(4,.2,.2,[self.tag],[self.box])
        self.assertEqual(result['state'],'tag');self.assertEqual(result['last_tag_timestamp_s'],.2)

    def test_invalid_box_rejected(self):
        with self.assertRaises(ValueError):self.f.update(1,0,0,[],[[.8,.2,.4,.6]])


if __name__=='__main__':unittest.main()
