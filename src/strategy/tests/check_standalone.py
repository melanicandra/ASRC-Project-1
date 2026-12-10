"""Strategy A/B starts with only its own install prefix and remapped hardware topics."""
import json, os, signal, subprocess, tempfile, time
from pathlib import Path

os.environ['ROS_DOMAIN_ID']='103'
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from rcl_interfaces.srv import GetParameters

# Deliberately exclude simulation and all old ASRC packages from discovery.
base=Path(__file__).resolve().parents[3]
child_env=dict(os.environ)
child_env['AMENT_PREFIX_PATH']=str(base/'install/strategy')+':/opt/ros/jazzy'
child_env['GZ_PARTITION']='asrc_strategy_standalone_'+str(os.getpid())
probe=subprocess.run(['python3','-c',"from ament_index_python.packages import get_package_share_directory, PackageNotFoundError\nget_package_share_directory('strategy')\ntry:\n get_package_share_directory('simulation')\nexcept PackageNotFoundError:\n print('simulation unavailable as expected')\nelse:\n raise AssertionError('simulation still available')\n"],
    env=child_env,text=True,capture_output=True,check=True)
print(probe.stdout.strip(),flush=True)

rclpy.init();node=rclpy.create_node('strategy_standalone_oracle');state={}
qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
subs=[node.create_subscription(String,'/autonomous/status',lambda m:state.update(status=json.loads(m.data)),qos),
      node.create_subscription(Twist,'/hardware/cmd_vel',lambda m:state.update(command=m),10)]
try:
 for course in ('a','b'):
  state.clear();started=time.time_ns()
  with tempfile.TemporaryFile(mode='w+') as log:
   args=['ros2','launch','strategy',course+'.launch.py',
         'image_topic:=/hardware/image','camera_info_topic:=/hardware/camera_info',
         'imu_topic:=/hardware/imu','odom_topic:=/hardware/odom','cmd_vel_topic:=/hardware/cmd_vel']
   process=subprocess.Popen(args,env=child_env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
   try:
    end=time.monotonic()+15
    while time.monotonic()<end:
     rclpy.spin_once(node,timeout_sec=.05)
     status=state.get('status',{})
     if int(status.get('mission_id','0'))>=started and 'command' in state and {'vision_follower','robot_vision'}<=set(node.get_node_names()):break
     assert process.poll() is None,'Standalone strategy exited'
    settle=time.monotonic()+.5
    while time.monotonic()<settle:rclpy.spin_once(node,timeout_sec=.02)
    assert state['status']['course']==course and state['status']['state']=='WAITING',state
    command=state['command'];assert command.linear.x==0 and command.angular.z==0
    def subscriptions(name):return {t for t,_ in node.get_subscriber_names_and_types_by_node(name,'/')}
    assert {'/hardware/imu','/hardware/odom'}<=subscriptions('vision_follower')
    assert {'/hardware/image','/hardware/camera_info'}<=subscriptions('robot_vision')
    assert '/ground_truth/odom' not in subscriptions('vision_follower')
    clients=[]
    for name in ('vision_follower','robot_vision'):
     client=node.create_client(GetParameters,'/'+name+'/get_parameters');clients.append(client)
     assert client.wait_for_service(timeout_sec=3)
     future=client.call_async(GetParameters.Request(names=['use_sim_time']))
     rclpy.spin_until_future_complete(node,future,timeout_sec=3)
     assert future.done() and not future.result().values[0].bool_value
    for client in clients:node.destroy_client(client)
    forbidden={'robot_state_publisher','navigation_visualization','parameter_bridge','robot_controller'}
    assert not forbidden.intersection(node.get_node_names()),node.get_node_names()
    print('PASS standalone '+course.upper()+': no simulation prefix/Gazebo, real clock, topic remaps and stopped while waiting for hardware',flush=True)
   finally:
    if process.poll() is None:os.killpg(process.pid,signal.SIGINT)
    try:process.wait(timeout=6)
    except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGTERM);process.wait(timeout=5)
    log.seek(0);messages=log.read()
    assert 'Traceback' not in messages,messages[-3000:]
  end=time.monotonic()+.5
  while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.02)
finally:
 node.destroy_node();rclpy.shutdown()
