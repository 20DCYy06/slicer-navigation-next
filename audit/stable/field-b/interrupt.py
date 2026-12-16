"""Interrupt a private observation leg on an isolated ROS master."""
from pathlib import Path
import os,math,time,sys
assert os.environ['ROS_MASTER_URI']=='http://127.0.0.1:12130'
assert not Path('/dev/c30d').exists() and not Path('/dev/input').exists()
sys.path.insert(0,os.environ['ST']+'/bench')
import world as w
from std_msgs.msg import Bool
from move_base_msgs.msg import MoveBaseActionGoal
from slicer_interfaces.msg import NavigateToPointResult as Result
from world import rospy, wait_for, goal, Control, UgvStatus, TwistStamped
rospy.init_node('observation_interrupt',argv=[sys.argv[0],'/scan:=/unconnected_plant_scan'])
assert rospy.get_param('/slicer_base_driver/mock') is True
plant=w.World('across')
c=w.actionlib.ActionClient('/ugv/navigate',w.NavigateToPointAction)
assert c.wait_for_server(rospy.Duration(20))
states,legs,commands=[],[],[]
subs=[rospy.Subscriber('/ugv/status',UgvStatus,states.append),
      rospy.Subscriber('/ugv/internal/move_base/goal',MoveBaseActionGoal,legs.append),
      rospy.Subscriber('/ugv/internal/body_velocity',TwistStamped,commands.append)]
manual=rospy.Publisher('/ugv/internal/manual_override',Bool,queue_size=1)
estop=rospy.Publisher('/cup_nav/emergency_stop',Bool,queue_size=1,latch=True)
wait_for(lambda: states and states[-1].pose_valid and states[-1].stopped and
         manual.get_num_connections() and estop.get_num_connections(),16)
wait_for(lambda:rospy.get_param('/ugv/internal/move_base/GlobalPlanner/lethal_cost',None) is not None,15)
time.sleep(1.3)
release=rospy.ServiceProxy('/ugv/control/release',Control)
hold=rospy.ServiceProxy('/ugv/control/hold',Control)
def active(m):
 return bool(m.twist.linear.x or m.twist.angular.z)
def done(h,code):
 wait_for(h.get_result,9)
 r=h.get_result()
 print('result',code,r.code,r.reason,r.stop_valid,r.stopped,'error',r.position_error_m,flush=True)
 assert r.code==code
def stationary():
 wait_for(lambda:states[-1].stop_valid and states[-1].stopped and
          not states[-1].goal_id and states[-1].active_velocity_source=='zero',7)
 n=len(commands);k=len(legs)
 time.sleep(1.45)
 assert len(commands)-n>=10 and not any(map(active,commands[n:])) and k==len(legs)
for op in sys.argv[1:]:
 if Path(os.environ['A'],'STOP').exists():break
 assert release().accepted
 wait_for(lambda:not (states[-1].hold or states[-1].manual_override))
 n=len(legs);i=len(commands)
 h=c.send_goal(goal(4.,.0))
 wait_for(lambda:len(legs)>n and any(map(active,commands[i:])) or h.get_result(),13)
 assert not h.get_result() and len(legs)>n
 z=legs[-1].goal.target_pose.pose.position
 print('interruption',op,round(z.x,3),round(z.y,3),flush=True)
 assert math.hypot(z.x-4,z.y)>.35
 if op in ('cancel','junction'):
  if op=='junction':
   wait_for(lambda:states[-1].phase==UgvStatus.STOPPING or len(legs)>n+1,18)
   assert len(legs)==n+1
   print('cancel during observation arrival',states[-1].navigation_reason,flush=True)
  h.cancel()
  done(h,Result.CANCELED)
 elif op=='replace':
  h2=c.send_goal(goal(plant.x,plant.y))
  done(h,Result.REPLACED)
  done(h2,Result.SUCCESS)
 elif op=='hold':
  assert hold().accepted
  done(h,Result.HELD)
 elif op=='manual':
  manual.publish(Bool(data=True))
  done(h,Result.MANUAL_OVERRIDE)
 elif op=='estop':
  estop.publish(Bool(data=True))
  done(h,Result.ESTOP)
  assert not release().accepted
 else:raise ValueError(op)
 stationary()
 print('no restart',op,len(legs),flush=True)
plant.stop()
