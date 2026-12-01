import sys
from pathlib import Path
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from fightcar.photo_confirmation import EdgeConfirmation,read_batch
from fightcar.edge_stop import SensorReadError

class ConfirmationTests(unittest.TestCase):
    def make(self):
        self.logs=[]
        return EdgeConfirmation((2,1),log=self.logs.append)

    def test_single_sample_spike_is_ignored(self):
        f=self.make()
        self.assertFalse(f.update((0,0),0))
        self.assertFalse(f.update((1,0),.01))
        self.assertFalse(f.update((0,0),.02))
        self.assertEqual(f.rejected,1)

    def test_either_side_can_confirm_and_sides_cannot_share_time(self):
        f=self.make()
        self.assertFalse(f.update((1,0),0))
        self.assertFalse(f.update((0,1),.01))
        self.assertFalse(f.update((0,1),.02))
        self.assertTrue(f.update((0,1),.031))
        f=self.make()
        self.assertFalse(f.update((1,0),0))
        self.assertTrue(f.update((1,0),.021))

    def test_gap_and_repeated_calls_do_not_confirm(self):
        f=self.make()
        self.assertFalse(f.update((1,0),0))
        self.assertFalse(f.update((1,0),0))
        self.assertTrue(f.update((1,0),.2))
        self.assertFalse(f.update((0,0),.21))
        self.assertFalse(f.update((1,0),.22))
        self.assertTrue(f.update((1,0),.241))

    def test_batch_uses_correct_channel_order_and_rejects_invalid_selected_value(self):
        class Board:
            values=[0,0,1,9,9,9,9,9]
            def ADC_IO_GetAllInputLevel(self):return self.values
            def ADC_IO_GetInputLevel(self,ch):raise AssertionError('No single-channel reads')
        up=Board()
        self.assertEqual(read_batch(up,(2,1)),(1,0))
        up.values[1]=2
        with self.assertRaises(SensorReadError):read_batch(up,(2,1))
