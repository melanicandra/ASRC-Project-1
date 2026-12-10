"""Pixel classification and stable snapshot behavior without Gazebo or ROS graph."""
import json
from pathlib import Path
import runpy
import tempfile
import time
from types import SimpleNamespace,MethodType
import unittest
from unittest.mock import patch
import cv2
import numpy as np
from cv_bridge import CvBridge

module=runpy.run_path(str(Path(__file__).resolve().parents[1]/'scripts/vision'))
Vision=module['CameraPerception'];detect=module['detect_objects']


def frame(boxes=True):
    image=np.full((480,640,3),80,np.uint8)
    cv2.circle(image,(90,100),30,(0,0,255),-1)
    cv2.circle(image,(200,100),30,(0,220,0),-1)
    cv2.circle(image,(310,100),30,(255,0,0),-1)
    if boxes:
        cv2.rectangle(image,(60,220),(180,270),(255,0,0),-1)
        cv2.rectangle(image,(300,220),(420,270),(0,220,0),-1)
    return image


class Output:
    def __init__(self):self.messages=[];self.subscribers=1
    def publish(self,m):self.messages.append(m)
    def get_subscription_count(self):return self.subscribers


class VisionTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        self.node=SimpleNamespace(bridge=CvBridge(),directory=Path(self.temp.name),captured={},tracking={},failed=set(),
            image_publisher=Output(),preview_publisher=Output(),preview_width=640,detections=Output(),events=Output(),get_logger=lambda:SimpleNamespace(info=lambda x:None,error=lambda x:None))
        self.node.calibration=None
        self.node.mission={'state':'RUNNING','mission_id':'test','total_gates':10,'gates_passed':10,'capture_ready':True,
                           'capture_ready_stamp':{'sec':0,'nanosec':0},'capture_color_ready_stamp':{'sec':0,'nanosec':0},'green_capture_arrived':False,'capture_allowed_color':'blue'}
        self.node.mission_received=time.monotonic();self.node.pending_capture=None
        self.node.last_capture_status=None;self.node.capture_status=Output()
        for method in ('capture','authorized','publish_status','receive_status'):
            setattr(self.node,method,MethodType(getattr(Vision,method),self.node))
    def tearDown(self):self.temp.cleanup()
    def receive(self,image,seconds=0):
        m=self.node.bridge.cv2_to_imgmsg(image,encoding='bgr8');m.header.frame_id='camera_optical_frame';m.header.stamp.sec=seconds
        Vision.receive(self.node,m)
    def test_preview_is_small_but_detection_coordinates_and_capture_frame_are_full_size(self):
        image=cv2.resize(frame(),(1280,720));self.receive(image,seconds=42)
        full=self.node.image_publisher.messages[-1];preview=self.node.preview_publisher.messages[-1]
        self.assertEqual((full.width,full.height),(1280,720));self.assertEqual((preview.width,preview.height),(640,360))
        self.assertEqual(preview.header,full.header);self.assertEqual(preview.header.stamp.sec,42)
        objects=json.loads(self.node.detections.messages[-1].data)['objects']
        self.assertGreater(next(o['center'][0] for o in objects if o['label']=='green_box'),640)
        self.receive(image,seconds=43);self.receive(image,seconds=44)
        self.assertEqual(self.node.pending_capture['frame'].shape,(720,1280,3))
    def test_unsubscribed_image_streams_do_not_render_extra_frames(self):
        self.node.image_publisher.subscribers=0;self.node.preview_publisher.subscribers=0
        with patch.dict(Vision.receive.__globals__,annotate=lambda *_:self.fail('unused image rendered')):
            self.receive(frame())
        self.assertTrue(self.node.detections.messages);self.assertFalse(self.node.image_publisher.messages);self.assertFalse(self.node.preview_publisher.messages)
    def test_red_green_balls_and_boxes(self):
        self.assertEqual({o['label'] for o in detect(frame())},{'red_ball','green_ball','blue_ball','blue_box','green_box'})
    def test_perspective_green_box_at_waypoint14(self):
        image=cv2.imread(str(Path(__file__).parent/'fixtures/green_box_waypoint14.jpg'))
        boxes=[o for o in detect(image) if o['label']=='green_box']
        self.assertEqual(len(boxes),1)
        self.node.captured={'blue':'previous.jpg'}
        self.node.mission.update(capture_stage='green',capture_allowed_color='green',green_capture_arrived=True)
        for _ in range(3):self.receive(image)
        self.assertIsNotNone(self.node.pending_capture)
    def test_blue_and_green_balls_do_not_trigger_box_capture(self):
        for _ in range(6):self.receive(frame(boxes=False))
        self.assertEqual(self.node.captured,{})
        self.assertEqual(list(Path(self.temp.name).iterdir()),[])
    def finish_pending(self):
        self.assertIsNotNone(self.node.pending_capture)
        self.node.pending_capture['started']-=1.
        self.node.mission_received=time.monotonic();self.receive(frame())
    def test_three_frames_ordered_flat_jpg_only(self):
        self.receive(frame());self.receive(frame());self.assertIsNone(self.node.pending_capture)
        self.receive(frame());self.assertEqual(self.node.captured,{})
        self.assertEqual(json.loads(self.node.capture_status.messages[-1].data)['state'],'CAPTURING')
        self.finish_pending();self.assertEqual(set(self.node.captured),{'blue'})
        for _ in range(5):self.receive(frame())
        self.assertEqual(set(self.node.captured),{'blue'})
        self.node.mission['capture_allowed_color']='green'
        self.node.mission['green_capture_arrived']=True
        for _ in range(3):self.receive(frame())
        self.finish_pending()
        records=[json.loads(m.data) for m in self.node.events.messages if json.loads(m.data)['event']=='box_captured']
        self.assertEqual([m['color'] for m in records],['blue','green'])
        files=list(Path(self.temp.name).iterdir());self.assertEqual(len(files),2)
        for path in files:
            self.assertEqual(path.suffix,'.jpg');self.assertEqual(path.read_bytes()[:2],b'\xff\xd8')
            self.assertEqual(cv2.imread(str(path)).shape,(480,640,3))
        for record in records:
            self.assertEqual(record['gates_passed'],10);self.assertNotIn('annotated_image',record)
    def test_detection_gap_resets_confirmation(self):
        self.receive(frame());self.receive(frame());self.receive(np.zeros((480,640,3),np.uint8))
        self.receive(frame());self.receive(frame());self.assertIsNone(self.node.pending_capture)
        self.receive(frame());self.finish_pending();self.assertEqual(set(self.node.captured),{'blue'})
    def test_capture_blocked_before_final_gate_or_while_turning(self):
        cases=[{'capture_ready':False},{'gates_passed':9},{'capture_allowed_color':'green'},{'capture_allowed_color':None},{'state':'FAULT'}]
        for change in cases:
            with self.subTest(change=change):
                original=self.node.mission.copy();self.node.mission.update(change)
                for _ in range(5):self.receive(frame())
                self.assertIsNone(self.node.pending_capture);self.assertEqual(self.node.captured,{})
                self.node.mission=original
    def test_stale_or_missing_authorization_blocks_capture(self):
        self.node.mission_received=time.monotonic()-2.
        for _ in range(4):self.receive(frame())
        self.assertIsNone(self.node.pending_capture)
        self.node.mission={};self.node.mission_received=time.monotonic()
        for _ in range(4):self.receive(frame())
        self.assertIsNone(self.node.pending_capture)
    def test_old_queued_frame_cannot_trigger_capture(self):
        self.node.mission['capture_color_ready_stamp']={'sec':10,'nanosec':0}
        for _ in range(4):self.receive(frame())
        self.assertIsNone(self.node.pending_capture)
    def test_reissued_permission_rejects_old_pending_frame(self):
        for _ in range(3):self.receive(frame(),seconds=10)
        self.assertIsNotNone(self.node.pending_capture)
        self.node.pending_capture['started']-=1.
        self.node.mission['capture_color_ready_stamp']={'sec':20,'nanosec':0}
        self.receive(frame(),seconds=21)
        self.assertIsNone(self.node.pending_capture);self.assertEqual(self.node.captured,{})
        for seconds in (22,23,24):self.receive(frame(),seconds=seconds)
        self.node.pending_capture['started']-=1.
        self.receive(frame(),seconds=25)
        records=[json.loads(m.data) for m in self.node.events.messages if json.loads(m.data)['event']=='box_captured']
        self.assertEqual(len(records),1);self.assertEqual(records[0]['stamp']['sec'],24)
        self.assertEqual(records[0]['capture_color_ready_stamp']['sec'],20)
    def test_green_capture_rejected_until_robot_arrives(self):
        self.node.captured={'blue':'previous.jpg'}
        self.node.mission.update(capture_stage='green',capture_allowed_color='green',green_capture_arrived=False)
        for _ in range(5):self.receive(frame())
        self.assertIsNone(self.node.pending_capture);self.assertNotIn('green',self.node.captured)
        self.assertEqual(json.loads(self.node.capture_status.messages[-1].data)['state'],'WAITING_MOVE')
    def test_shape_classifier_ignores_grey_scene(self):
        self.assertEqual(detect(np.full((480,640,3),90,np.uint8)),[])
    def test_save_failure_does_not_advance_to_green(self):
        for _ in range(3):self.receive(frame())
        with patch.object(module['cv2'],'imwrite',return_value=False):self.finish_pending()
        self.assertEqual(self.node.captured,{})
        self.assertFalse(any(json.loads(m.data)['event']=='box_captured' for m in self.node.events.messages))
        self.assertEqual(self.node.failed,{'blue'})
        self.assertEqual(json.loads(self.node.capture_status.messages[-1].data)['state'],'ERROR')
    def test_original_image_unchanged(self):
        image=frame();before=image.copy();self.receive(image)
        np.testing.assert_array_equal(image,before)
        data=json.loads(self.node.detections.messages[-1].data)
        self.assertEqual(data['frame_id'],'camera_optical_frame')


if __name__=='__main__':unittest.main()
