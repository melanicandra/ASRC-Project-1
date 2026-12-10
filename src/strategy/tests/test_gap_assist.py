"""Local anchor geometry and differential-drive convergence, without world pose."""
import math,sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from gap_assist import GapAssist
class GapAssistTests(unittest.TestCase):
 def test_anchor_removes_arbitrary_odom_origin_and_rotation(self):
  n=GapAssist((100.,-20.,1.2),-.4,(.3,.1),.7)
  self.assertEqual(n.local_position((100.,-20.,1.2),-.4),(0.,0.))
  angle=-.4-1.2;dx,dy=.12,-.03
  x,y=n.local_position((100.+dx,-20.+dy,1.2),-.4)
  self.assertAlmostEqual(x,math.cos(angle)*dx-math.sin(angle)*dy);self.assertAlmostEqual(y,math.sin(angle)*dx+math.cos(angle)*dy)
 def test_axle_rotation_preserves_cad_origin_offset(self):
  n=GapAssist((0.,0.,math.pi/2),math.pi/2,(.3,.0),.7)
  x,y=n.local_position((0.,0.,0.),0.)
  self.assertAlmostEqual(x,.051);self.assertAlmostEqual(y,-.051)
 def test_only_three_local_points_with_entry_exit_through_observed_gap(self):
  n=GapAssist((0.,0.,0.),0.,(.3,-.03),.7);self.assertEqual(len(n.points),3)
  self.assertTrue(n.points[0][2]);self.assertFalse(n.points[1][2]);self.assertFalse(n.points[2][2])
  a,b=n.points[1],n.points[2]
  self.assertAlmostEqual((.3-a[0])*math.sin(.7)-(-.03-a[1])*math.cos(.7),0.)
  self.assertAlmostEqual((b[0]-.3)*math.sin(.7)-(b[1]+.03)*math.cos(.7),0.)
 def test_wheel_odom_and_imu_reach_local_points_in_order(self):
  yaw=-.4;ax=-.051*math.cos(yaw);ay=-.051*math.sin(yaw)
  # Gap center relative to anchor, converted to the actual observed body ray.
  cx,cy=.3,-.03;body=(math.cos(yaw)*cx+math.sin(yaw)*cy,-math.sin(yaw)*cx+math.cos(yaw)*cy)
  n=GapAssist((ax,ay,yaw),yaw,body,.7);seen=[];gyro=0.
  for i in range(4000):
   v,w,done=n.step((ax,ay,yaw),yaw,gyro,i*.02)
   if not seen or seen[-1]!=n.index:seen.append(n.index)
   if done:break
   mid=yaw+w*.01;ax+=v*math.cos(mid)*.02;ay+=v*math.sin(mid)*.02;yaw+=w*.02;gyro=w
  self.assertTrue(done);self.assertEqual(seen,[0,1,2,3]);self.assertLess(math.dist(n.position,n.points[-1][:2]),.025)
 def test_no_progress_is_reported_instead_of_pushing_forever(self):
  n=GapAssist((0.,0.,0.),0.,(.3,0.),.7);n.step((0.,0.,0.),0.,0.,0.)
  with self.assertRaises(RuntimeError):n.step((0.,0.,0.),0.,0.,19.)
 def test_aligned_turn_brakes_while_gyro_settles_instead_of_pulsing_left(self):
  n=GapAssist((0.,0.,0.),0.,(.3,0.),.7)
  # Aim at a waypoint with a small remaining left error. Angular momentum
  # still exceeds the settle threshold, so the controller must brake.
  n.points=[(.4*math.cos(.04),.4*math.sin(.04),False)]
  for time,gyro in [(0.,.16),(.05,.12),(.1,.09)]:
   v,w,done=n.step((0.,0.,0.),0.,gyro,time)
   self.assertEqual((v,w,done),(0.,0.,False));self.assertTrue(n.turning)
  self.assertEqual(n.step((0.,0.,0.),0.,.04,.15),(0.,0.,False));self.assertFalse(n.turning)
  v,w,done=n.step((0.,0.,0.),0.,.02,.20);self.assertGreater(v,0.);self.assertFalse(done)
 def test_aligned_right_turn_also_brakes_without_a_counter_pulse(self):
  n=GapAssist((0.,0.,0.),0.,(.3,0.),.7);n.points=[(.4,-.012,False)]
  self.assertEqual(n.step((0.,0.,0.),0.,-.15,0.),(0.,0.,False));self.assertTrue(n.turning)
 def test_wheel_yaw_drift_does_not_rotate_waypoint_translation(self):
  n=GapAssist((0.,0.,0.),0.,(.3,0.),.7)
  n.local_position((0.,0.,.3),.2)
  x,y=n.local_position((math.cos(.3),math.sin(.3),.3),.2)
  self.assertAlmostEqual(x,math.cos(.2)+.051*(math.cos(.2)-1.))
  self.assertAlmostEqual(y,math.sin(.2)+.051*math.sin(.2))
 def test_b_gap_points_and_turns_mirror_a(self):
  yaw=-.4;mirror=math.atan2(math.sin(math.pi-yaw),math.cos(math.pi-yaw))
  a=GapAssist((0.,0.,yaw),yaw,(.4,-.1),.7)
  b=GapAssist((0.,0.,mirror),mirror,(.4,.1),math.pi-.7)
  for pa,pb in zip(a.points,b.points):
   self.assertAlmostEqual(pb[0],-pa[0]);self.assertAlmostEqual(pb[1],pa[1])
  a.index=b.index=1
  va,wa,_=a.step((0.,0.,yaw),yaw,0.,0.)
  vb,wb,_=b.step((0.,0.,mirror),mirror,0.,0.)
  self.assertAlmostEqual(va,vb);self.assertAlmostEqual(wa,-wb)
if __name__=='__main__':unittest.main()
