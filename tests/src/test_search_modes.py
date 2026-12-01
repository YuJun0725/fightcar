"""搜索模式的配置覆盖、入口传递与运动检查；不打开相机或电机。"""
import io
import json
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src'))
from fightcar import approach_test as approach, match_run as match, push_test as push


class SearchModeTests(unittest.TestCase):
    def test_config_default_override_and_no_writeback(self):
        source = ROOT / 'config/approach_test.json'
        before = source.read_bytes()
        self.assertEqual(approach.load_config(source)['search_mode'], 'step')
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / 'motion.json'
            cfg = json.loads(before)
            cfg['search_mode'] = 'continuous'
            path.write_text(json.dumps(cfg), encoding='utf-8')
            saved = path.read_bytes()
            self.assertEqual(approach.load_config(path)['search_mode'], 'continuous')
            self.assertEqual(approach.load_config(path, search_mode='step')['search_mode'], 'step')
            self.assertEqual(path.read_bytes(), saved)
            with self.assertRaises(ValueError):
                approach.load_config(path, search_mode='invalid')
        self.assertEqual(approach.load_config(source, search_mode='continuous')['search_mode'], 'continuous')
        self.assertEqual(source.read_bytes(), before)

    def test_push_cli_selects_mode_in_single_and_loop_runs(self):
        for mode in ('step', 'continuous'):
            for loop in (False, True):
                with self.subTest(mode=mode, loop=loop):
                    argv = ['push', '--search-mode', mode]
                    if loop:
                        argv += ['--loop']
                    method = 'simulate_cycles' if loop else 'simulate'
                    with patch.object(sys, 'argv', argv), patch('sys.stdout', new_callable=io.StringIO), \
                            patch.object(push, method, return_value=(True, '完成')) as simulate:
                        self.assertEqual(push.main(), 0)
                    self.assertEqual(simulate.call_args.args[1]['search_mode'], mode)

    def test_approach_cli_uses_same_switch(self):
        with patch.object(sys, 'argv', ['approach', '--search-mode', 'continuous']), \
                patch('sys.stdout', new_callable=io.StringIO), \
                patch.object(approach, 'simulate', return_value=(True, '完成')) as simulate:
            self.assertEqual(approach.main(), 0)
        self.assertEqual(simulate.call_args.args[0]['search_mode'], 'continuous')

    def test_match_forwards_selected_mode_to_push_child_only(self):
        cfg = push.load_config(ROOT / 'config/push_test.json')
        for mode in (None, 'step', 'continuous'):
            argv = ['match', '--hardware', '--speed', '400', '--push-speed', '350']
            if mode is not None:
                argv += ['--search-mode', mode]
            response = io.StringIO(json.dumps(dict(state='live', pose_status='ready',
                                                 center_geometry=True, timestamp_s=time.monotonic())))
            with self.subTest(mode=mode), patch.object(sys, 'argv', argv), \
                    patch('sys.stdout', new_callable=io.StringIO), \
                    patch.dict(sys.modules, {'uptech': SimpleNamespace(UpTech=Mock())}), \
                    patch.object(push, 'load_config', return_value=cfg), \
                    patch.object(match, 'signal', SimpleNamespace(SIGTERM=15, SIGHUP=1, signal=Mock())), \
                    patch.object(match.urllib.request, 'urlopen', return_value=response), \
                    patch.object(match, 'run_flow', side_effect=lambda read, enter, push, **kw: (push() == 0, '完成')), \
                    patch.object(match, 'run_process', return_value=0) as run:
                self.assertEqual(match.main(), 0)
            command = run.call_args.args[0]
            self.assertIn('fightcar.push_test', command)
            self.assertIn('--loop', command)
            if mode is None:
                self.assertNotIn('--search-mode', command)
            else:
                self.assertEqual(command[command.index('--search-mode') + 1], mode)

    def test_continuous_has_no_scheduled_search_stops(self):
        cfg = approach.load_config(ROOT / 'config/approach_test.json', search_mode='continuous')
        now = [0.]
        sent = []
        def sleep(dt):
            now[0] += dt
        reached, reason = approach.run_trial(
            cfg, {}, lambda: approach.View(now[0], True, .4) if now[0] >= 1 else approach.View(now[0], False),
            None, None, lambda wheels: sent.append(wheels) or True,
            clock=lambda: now[0], sleep=sleep, log=lambda line: None)
        self.assertTrue(reached, reason)
        self.assertTrue(all(wheels != approach.STOP for wheels in sent[:-1]))
        self.assertEqual(sent[-1], approach.STOP)


if __name__ == '__main__':
    unittest.main()
