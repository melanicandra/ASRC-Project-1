"""Controller input failures and startup settling, without Gazebo ground truth."""
import json,math,runpy,sys,time,unittest
from pathlib import Path
from unittest.mock import patch
import rclpy
from sensor_msgs.msg import Imu
from std_msgs.msg import String
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
Follower=runpy.run_path(str(Path(__file__).resolve().parents[1]/'scripts/vision_follow'))['VisionFollower']

class VisionSafetyTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):rclpy.init()
 @classmethod
 def tearDownClass(cls):rclpy.shutdown()
 def setUp(self):self.n=Follower()
 def tearDown(self):self.n.destroy_node()
 def imu(self,seconds=1.):
  m=Imu();m.header.frame_id='imu';m.orientation.w=1.;m.header.stamp.sec=int(seconds);m.header.stamp.nanosec=int(round((seconds-int(seconds))*1e9));return m
 def detection(self,seconds):
  return String(data=json.dumps({'stamp':{'sec':int(seconds),'nanosec':int(round((seconds-int(seconds))*1e9))},'frame_id':'camera_optical_frame','camera':{'fx':381.,'fy':381.,'cx':320.,'cy':240.},'objects':[]}))
 def ready(self):self.n.imu(self.imu());self.n.detect(self.detection(2.));self.n.state='RUNNING';self.n.started=time.monotonic()
 def test_spawn_frames_are_ignored(self):
  self.n.imu(self.imu());self.n.detect(self.detection(1.5));self.assertIsNone(self.n.stamp)
  self.n.detect(self.detection(2.));self.assertIsNotNone(self.n.stamp)
 def test_out_of_order_camera_frame_does_not_refresh_input(self):
  self.ready();received=self.n.camera_received;self.n.detect(self.detection(1.9));self.assertEqual(self.n.camera_received,received)
 def test_out_of_order_imu_does_not_refresh_input(self):
  self.ready();received=self.n.imu_received;self.n.imu(self.imu(.9));self.assertEqual(self.n.imu_received,received)
 def test_missing_inputs_never_move(self):
  self.n.update();self.assertEqual(self.n.command.linear.x,0.);self.assertEqual(self.n.command.angular.z,0.)
 def test_brief_camera_delay_stops_motion(self):
  self.ready();self.n.camera_received=time.monotonic()-.8;self.n.update();self.assertEqual(self.n.state,'RUNNING');self.assertEqual(self.n.command.linear.x,0.);self.assertEqual(self.n.command.angular.z,0.)
 def test_lost_imu_latches_fault_and_stops(self):
  self.ready();self.n.imu_received=time.monotonic()-1.2;self.n.update();self.assertEqual(self.n.state,'FAULT');self.assertEqual(self.n.command.linear.x,0.)
  self.n.imu(self.imu(2.));self.n.update();self.assertEqual(self.n.state,'FAULT')
 def test_invalid_quaternion_stops(self):
  m=self.imu();m.orientation.w=math.nan;self.n.imu(m);self.assertEqual(self.n.state,'FAULT');self.assertEqual(self.n.command.angular.z,0.)
 def test_capture_ack_from_other_mission_is_ignored(self):
  self.ready();self.n.phase='BLUE_CAPTURE';self.n.capture_allowed='blue';self.n.capture_stage='blue'
  self.n.captured(String(data=json.dumps({'event':'box_captured','mission_id':'old','color':'blue'})));self.assertEqual(self.n.phase,'BLUE_CAPTURE')
 def test_forward_between_detected_balls(self):
  self.ready();self.n.gate={'ids':(1,2)};self.n.objects=[{'label':'red_ball'},{'label':'green_ball'},{'label':'green_box'}];self.n.command.linear.x=.08
  a=self.n.action_status();self.assertEqual(a['robot_action'],'forward');self.assertIn('tengah gerbang',a['robot_action_text']);self.assertEqual((a['visible_red_balls'],a['visible_green_balls']),(1,1))
 def test_forward_right_matches_negative_angular_command(self):
  self.ready();self.n.command.linear.x=.08;self.n.command.angular.z=-.3;self.assertEqual(self.n.action_status()['robot_action'],'forward_right')
 def test_pure_left_turn_has_no_forward_label(self):
  self.ready();self.n.command.angular.z=.3;self.assertEqual(self.n.action_status()['robot_action'],'turn_left')
 def test_stale_camera_never_shows_old_ball_counts_or_motion(self):
  self.ready();self.n.objects=[{'label':'red_ball'}];self.n.command.linear.x=.08;self.n.camera_received=time.monotonic()-1.
  a=self.n.action_status();self.assertEqual(a['robot_action'],'sensor_wait');self.assertFalse(a['camera_fresh']);self.assertEqual(a['visible_red_balls'],0)
 def test_completed_status_never_reports_old_motion(self):
  self.ready();self.n.state='COMPLETED';self.n.command.linear.x=.08;self.assertEqual(self.n.action_status()['robot_action'],'completed')
 def test_capture_label_only_when_stopped_and_authorized(self):
  self.ready();self.n.capture_allowed='green';self.assertIn('kotak hijau',self.n.action_status()['robot_action_text'])
 def test_commanded_turn_without_measured_gyro_latches_fault(self):
  self.ready();self.n.command.angular.z=.5;self.n.gyro=0.;self.n.turn_stall_started=time.monotonic()-4.;self.n.update()
  self.assertEqual(self.n.state,'FAULT');self.assertEqual(self.n.command.linear.x,0.);self.assertEqual(self.n.command.angular.z,0.)
 def test_docking_a_finishes_visual_approach_with_only_two_blue_balls(self):
  self.ready();self.n.phase='DOCK';self.n.initial_yaw=math.pi/2;self.n.yaw=0.
  self.n.images.visible={i:{'id':i,'label':'blue_ball','forward':.5,'lateral':lat} for i,lat in enumerate((-.075,0.,.075))}
  self.n.dock();self.assertEqual(self.n.dock_stage,'APPROACH')
  self.n.images.visible={0:{'id':0,'label':'blue_ball','forward':.20,'lateral':-.075},1:{'id':1,'label':'blue_ball','forward':.20,'lateral':0.}}
  self.n.dock();self.assertEqual(self.n.dock_stage,'CLOSE');self.assertAlmostEqual(self.n.advance,.03);self.assertEqual(self.n.command.linear.x,0.)
  self.n.advance=0.;self.n.dock();self.assertEqual(self.n.dock_stage,'SETTLE')
 def test_docking_b_uses_opposite_visible_end(self):
  self.ready();self.n.course='b';self.n.phase='DOCK';self.n.side=-1;self.n.initial_yaw=math.pi/2;self.n.yaw=math.pi
  self.n.images.visible={i:{'id':i,'label':'blue_ball','forward':.5,'lateral':lat} for i,lat in enumerate((-.075,0.,.075))}
  self.n.dock()
  self.n.images.visible={1:{'id':1,'label':'blue_ball','forward':.20,'lateral':0.},2:{'id':2,'label':'blue_ball','forward':.20,'lateral':.075}}
  self.n.dock();self.assertEqual(self.n.dock_stage,'CLOSE')
 def test_backing_up_is_not_reported_as_stopped(self):
  self.ready();self.n.command.linear.x=-.025;self.assertEqual(self.n.action_status()['robot_action'],'backward')
 def test_gap_reacquires_from_one_current_box_and_one_recent_box(self):
  self.ready();self.n.phase='GAP_PASS';self.n.yaw=0.;self.n.last_frame=2.
  self.n.images.tracks=[{'id':0,'label':'blue_box','angle':math.atan2(.2,.5),'distance':math.hypot(.5,.2),'time':1.9}]
  self.n.images.visible={1:{'id':1,'label':'green_box','forward':.5,'lateral':-.2}}
  self.n.gap();self.assertIsNotNone(self.n.gap_heading);self.assertTrue(math.isfinite(self.n.command.angular.z))
 def test_gap_orientation_finishes_without_restarting_position_servo(self):
  self.ready();self.n.phase='GAP_PASS';self.n.gap_facing='NORMAL';self.n.gap_heading=.4;self.n.yaw=0.;self.n.gyro=0.
  self.n.gap();self.assertEqual(self.n.gap_facing,'NORMAL');self.assertEqual(self.n.command.linear.x,0.);self.assertGreater(self.n.command.angular.z,0.)
 def test_dock_orientation_finishes_without_losing_its_phase(self):
  self.ready();self.n.phase='DOCK';self.n.dock_stage='FACE';self.n.dock_heading=.4;self.n.yaw=0.;self.n.gyro=0.
  self.n.dock();self.assertEqual(self.n.dock_stage,'FACE');self.assertEqual(self.n.command.linear.x,0.);self.assertGreater(self.n.command.angular.z,0.)
 def test_camera_armed_crossing_can_complete_under_imu_when_pair_leaves_fov(self):
  self.ready();self.n.gate={'ids':(10,11),'heading':0.};self.n.cross_remaining=-.01;self.n.cross_heading=0.;self.n.cross_observed=True;self.n.yaw=0.;self.n.gyro=0.
  self.n.gates();self.assertEqual(self.n.count,1);self.assertTrue({10,11}<=self.n.used)
 def test_crossing_with_wrong_heading_is_not_silently_accepted(self):
  self.ready();self.n.gate={'ids':(10,11),'heading':0.};self.n.cross_remaining=-.16;self.n.cross_heading=0.;self.n.cross_observed=True;self.n.yaw=.5;self.n.gyro=0.
  self.n.gates();self.assertEqual(self.n.state,'FAULT');self.assertEqual(self.n.count,0)
 def test_prediction_without_observation_cannot_confirm_crossing(self):
  self.ready();self.n.gate={'ids':(10,11),'heading':0.};self.n.cross_remaining=-.16;self.n.cross_heading=0.;self.n.cross_observed=False;self.n.yaw=0.;self.n.gyro=0.
  self.n.gates();self.assertEqual(self.n.state,'FAULT');self.assertEqual(self.n.count,0)
 def test_corner_face_alignment_never_advances_blindly(self):
  self.ready();self.n.gate_stage='FACE';self.n.gate_heading=math.pi/2;self.n.yaw=0.;self.n.gyro=0.
  self.assertTrue(self.n.gate_entry(None));self.assertEqual(self.n.command.linear.x,0.);self.assertGreater(self.n.command.angular.z,0.)
  self.n.yaw=math.pi/2;self.n.command.angular.z=0.;self.n.gate_entry(None);self.assertEqual(self.n.gate_stage,'CROSS')
 def test_recent_aligned_camera_observation_preserves_next_close_gate(self):
  self.ready();self.n.gate={'ids':(10,11),'heading':0.,'crossing_observation':{'remaining':.13,'heading':0.,'time':1.5}}
  self.n.gates();self.assertTrue(self.n.cross_observed);self.assertAlmostEqual(self.n.cross_remaining,.13)
  self.assertGreater(self.n.command.linear.x,0.);self.assertAlmostEqual(self.n.command.angular.z,0.)
 def test_expired_camera_observation_cannot_start_blind_crossing(self):
  self.ready();self.n.last_frame=10.;self.n.gate={'ids':(10,11),'heading':0.,'crossing_observation':{'remaining':.13,'heading':0.,'time':1.5}}
  self.n.gates();self.assertFalse(self.n.cross_observed);self.assertIsNone(self.n.cross_remaining);self.assertEqual(self.n.command.linear.x,0.)
 def test_a_green_capture_prepares_reverse_along_observed_gap_not_photo_heading(self):
  self.ready();self.n.gap_assist_enabled=False;self.n.capture_stage='green';self.n.capture_allowed='green';self.n.gap_heading=.74;self.n.gap_width=.42;self.n.yaw=-.4
  self.n.captured(String(data=json.dumps({'event':'box_captured','color':'green','mission_id':self.n.mission_id})))
  self.assertEqual(self.n.phase,'GAP_REFRAME');self.assertEqual(self.n.gap_prepare,'BACKOFF');self.assertAlmostEqual(self.n.advance,.05);self.assertAlmostEqual(self.n.advance_heading,-.4);self.assertTrue(self.n.gap_geometry_locked)
 def test_a_reframe_aligns_before_reverse_and_stops_at_safe_corridor(self):
  self.ready();self.n.phase='GAP_REFRAME';self.n.gap_heading=.74;self.n.gap_width=.42;self.n.gap_prepare='FACE';self.n.yaw=0.;self.n.advance=.28
  self.n.reframe_gap();self.assertEqual(self.n.command.linear.x,0.);self.assertGreater(self.n.command.angular.z,0.)
  self.n.yaw=.74;self.n.gyro=0.;self.n.reframe_gap();self.assertEqual(self.n.gap_prepare,'RETREAT')
  self.n.reframe_gap();self.assertLess(self.n.command.linear.x,0.)
  with patch.object(self.n,'gap_pair',return_value=(.5-.107,0.)):
   self.n.reframe_gap()
  self.assertEqual(self.n.phase,'GAP_PASS');self.assertEqual(self.n.gap_facing,'RAY');self.assertEqual(self.n.command.linear.x,0.)
 def test_a_box_turn_requires_backoff_clearance_first(self):
  self.ready();self.n.gap_prepare='BACKOFF';self.n.advance=.05;self.n.advance_heading=-.4;self.n.yaw=-.4;self.n.gap_heading=.74;self.n.gap_width=.42
  self.n.reframe_gap();self.assertLess(self.n.command.linear.x,0.);self.assertAlmostEqual(self.n.command.angular.z,0.);self.assertEqual(self.n.gap_prepare,'BACKOFF')
  self.n.advance=0.;self.n.command.linear.x=0.;self.n.reframe_gap();self.assertEqual(self.n.gap_prepare,'FACE');self.assertEqual(self.n.command.linear.x,0.);self.assertGreater(self.n.command.angular.z,0.)
 def test_a_oblique_slot_is_not_accepted_as_clear(self):
  self.ready();self.n.gap_heading=.74;self.n.gap_width=.42;self.n.yaw=0.
  self.assertFalse(self.n.gap_corridor(.5-.107,0.))
  self.assertTrue(self.n.gap_corridor(.5*math.cos(.74)-.107,.5*math.sin(.74)))
 def test_a_acquires_gate_direction_before_forward_motion(self):
  self.ready();self.n.gate_stage='ACQUIRE';self.n.gate={'angle':.4};self.n.yaw=0.;self.n.gyro=0.
  self.n.gate_entry({'bearing':.4,'predicted':False});self.assertEqual(self.n.command.linear.x,0.);self.assertGreater(self.n.command.angular.z,0.);self.assertEqual(self.n.gate_stage,'ACQUIRE')
  self.n.gate_entry({'bearing':.01,'predicted':False});self.assertEqual(self.n.gate_stage,'CROSS')
 def test_a_missing_gate_is_reacquired_in_last_seen_direction(self):
  self.ready();self.n.gate_stage='ACQUIRE';self.n.gate={'angle':-.4};self.n.yaw=0.
  self.n.gate_entry(None);self.assertEqual(self.n.command.linear.x,0.);self.assertLess(self.n.command.angular.z,0.)
 def test_a_dock_settles_facing_blue_without_eighty_degree_turn(self):
  self.ready();self.n.phase='DOCK';self.n.dock_stage='SETTLE';self.n.dock_heading=0.;self.n.initial_yaw=math.pi/2;self.n.yaw=0.;self.n.gyro=0.;self.n.dock_settle=time.monotonic()-1.
  self.n.dock();self.assertEqual(self.n.state,'COMPLETED');self.assertEqual(self.n.command.angular.z,0.)
 def test_a_assisted_gap_stops_on_stale_wheel_odometry(self):
  self.ready();self.n.phase='GAP_ASSIST';self.n.odom_received=time.monotonic()-.6
  self.n.update();self.assertEqual(self.n.command.linear.x,0.);self.assertEqual(self.n.state,'RUNNING')
  self.n.odom_received=time.monotonic()-1.1;self.n.update();self.assertEqual(self.n.state,'FAULT')
 def test_a_green_photo_starts_hidden_assist_after_capture(self):
  self.ready();self.n.capture_stage='green';self.n.capture_allowed='green'
  self.n.captured(String(data=json.dumps({'event':'box_captured','color':'green','mission_id':self.n.mission_id})))
  self.assertEqual(self.n.phase,'GAP_ASSIST');self.assertTrue(self.n.capture_done)
 def test_a_centered_blue_ball_reacquires_close_dock_after_track_id_change(self):
  self.ready();self.n.phase='DOCK';self.n.yaw=0.;self.n.initial_yaw=math.pi/2;self.n.dock_heading=0.;self.n.dock_ids=[1,2,3]
  self.n.images.visible={9:{'id':9,'label':'blue_ball','forward':.21,'lateral':0.}}
  self.n.dock();self.assertEqual(self.n.dock_stage,'CLOSE');self.assertAlmostEqual(self.n.advance,.04)
 def test_a_two_visible_balls_keep_centered_middle_after_id_change(self):
  self.ready();self.n.phase='DOCK';self.n.yaw=0.;self.n.initial_yaw=math.pi/2;self.n.dock_heading=0.;self.n.dock_ids=[1,2,3]
  self.n.images.visible={8:{'id':8,'label':'blue_ball','forward':.21,'lateral':0.},9:{'id':9,'label':'blue_ball','forward':.21,'lateral':.075}}
  self.n.dock();self.assertEqual(self.n.dock_stage,'CLOSE');self.assertAlmostEqual(self.n.advance,.04)
 def test_a_pair_geometry_overrides_stale_middle_id(self):
  self.ready();self.n.phase='DOCK';self.n.yaw=0.;self.n.initial_yaw=math.pi/2;self.n.dock_heading=0.;self.n.dock_ids=[1,2,3]
  self.n.images.visible={8:{'id':8,'label':'blue_ball','forward':.21,'lateral':0.},2:{'id':2,'label':'blue_ball','forward':.21,'lateral':.075}}
  self.n.dock();self.assertEqual(self.n.dock_stage,'CLOSE');self.assertAlmostEqual(self.n.advance,.04)
 def test_a_single_center_geometry_overrides_stale_outer_id(self):
  self.ready();self.n.phase='DOCK';self.n.yaw=0.;self.n.initial_yaw=math.pi/2;self.n.dock_heading=0.;self.n.dock_ids=[1,2,3]
  self.n.images.visible={1:{'id':1,'label':'blue_ball','forward':.21,'lateral':0.}}
  self.n.dock();self.assertEqual(self.n.dock_stage,'CLOSE');self.assertAlmostEqual(self.n.advance,.04)
 def test_blue_photo_a_starts_forward_transfer_instead_of_box_reacquisition(self):
  self.ready();self.n.capture_stage='blue';self.n.capture_allowed='blue';self.n.phase='BLUE_CAPTURE'
  self.n.captured(String(data=json.dumps({'event':'box_captured','color':'blue','mission_id':self.n.mission_id})))
  self.assertEqual(self.n.phase,'PHOTO_TRANSFER');self.assertEqual(self.n.capture_stage,'green');self.assertIsNone(self.n.capture_allowed)
 def test_blue_lookback_is_not_restarted_during_planned_photo_transfer(self):
  self.ready();self.n.phase='PHOTO_TRANSFER';self.n.yaw=-1.1;self.n.initial_yaw=math.pi/2;self.n.odom_pose=(0.,0.,-1.1);self.n.odom_received=time.monotonic()
  boxes={'blue':{'forward':.3,'lateral':0.},'green':{'forward':.7,'lateral':.05}}
  with patch.object(self.n,'box_visual',side_effect=lambda color,*_:boxes[color]):self.n.transfer_to_green()
  self.assertIsNotNone(self.n.photo_transfer)
  with patch.object(self.n,'box_visual',return_value=None),patch.object(self.n,'search',side_effect=AssertionError('blue look-back repeated')):
   self.n.transfer_to_green()
  self.assertGreaterEqual(self.n.command.linear.x,0.);self.assertEqual(self.n.phase,'PHOTO_TRANSFER')
 def test_photo_transfer_stops_for_stale_odometry(self):
  self.ready();self.n.phase='PHOTO_TRANSFER';self.n.odom_received=time.monotonic()-.6
  self.n.update();self.assertEqual(self.n.state,'RUNNING');self.assertEqual(self.n.command.linear.x,0.)
  self.n.odom_received=time.monotonic()-1.1;self.n.update();self.assertEqual(self.n.state,'FAULT')
 def test_missing_box_geometry_waits_without_search_rotation(self):
  self.ready();self.n.phase='PHOTO_TRANSFER';self.n.odom_received=time.monotonic();self.n.odom_pose=(0.,0.,0.)
  self.n.transfer_to_green();self.assertEqual(self.n.command.linear.x,0.);self.assertEqual(self.n.command.angular.z,0.)
if __name__=='__main__':unittest.main()
