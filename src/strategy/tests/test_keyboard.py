"""Terminal axis mixing and idle-stop checks."""
import runpy
from pathlib import Path
import unittest
KeyboardState=runpy.run_path(str(Path(__file__).resolve().parents[1]/'scripts/keyboard'))['KeyboardState']

class KeyboardTests(unittest.TestCase):
    def setUp(self):
        self.now=0.;self.state=KeyboardState(lambda:self.now)
    def velocity(self):
        m=self.state.command();return m.linear.x,m.angular.z
    def test_mix_both_orders(self):
        for keys,expected in [('wd',(.15,-.8)),('dw',(.15,-.8)),('wa',(.15,.8)),('sd',(-.15,-.8))]:
            self.state.clear()
            for k in keys:self.state.press(k)
            self.assertEqual(self.velocity(),expected)
    def test_repeat_preserves_other_axis(self):
        self.state.press('w');self.state.press('d')
        for _ in range(10):
            self.now+=.1;self.state.press('d')
            self.assertEqual(self.velocity(),(.15,-.8))
    def test_idle_does_not_revive_stale_axis(self):
        self.state.press('w');self.state.press('d');self.state.press('d');self.now+=.31
        self.assertEqual(self.velocity(),(0.,0.))
        self.state.press('w');self.assertEqual(self.velocity(),(.15,0.))
    def test_short_stop_deadline(self):
        self.state.press('w');self.state.press('w');self.now=.29
        self.assertEqual(self.velocity(),(.15,0.))
        self.now=.301
        self.assertEqual(self.velocity(),(0.,0.))
    def test_hold_bridges_initial_desktop_repeat_delay(self):
        self.state.press('w')
        for instant in [.15,.30,.45,.499]:
            self.now=instant
            self.assertEqual(self.velocity(),(.15,0.))
        self.now=.5;self.state.press('w')
        for _ in range(20):
            self.now+=.03;self.state.press('w')
            self.assertEqual(self.velocity(),(.15,0.))
        self.now+=.31
        self.assertEqual(self.velocity(),(0.,0.))
    def test_repeat_tolerates_jitter(self):
        self.state.press('w')
        self.now=.7;self.state.press('w')
        for gap in [.03,.03,.20,.04,.24,.03,.10,.22]:
            for _ in range(5):
                self.now+=gap/5
                self.assertEqual(self.velocity(),(.15,0.))
            self.state.press('w')
        self.now+=.61
        self.assertEqual(self.velocity(),(0.,0.))
    def test_first_tap_has_bounded_wait(self):
        self.state.press('w');self.now=.901
        self.assertEqual(self.velocity(),(0.,0.))
    def test_straighten_and_stop(self):
        self.state.press('w');self.state.press('d');self.state.press('x')
        self.assertEqual(self.velocity(),(.15,0.))
        self.state.press(' ');self.assertEqual(self.velocity(),(0.,0.))

if __name__=='__main__':unittest.main()
