import time, math, csv
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from mavros_msgs.msg import State, ManualControl
from mavros_msgs.srv import SetMode, CommandBool, MessageInterval
from std_msgs.msg import String, Float64
from std_srvs.srv import Trigger
from nav_msgs.msg import Odometry
rclpy.init()
n=rclpy.create_node('submission_sitl_test')
data={}
subs=[]
for typ,topic,key in [(State,'/mavros/state','fcu'),(String,'/mission/state','phase'),(Odometry,'/sim/ground_truth/bluerov2_heavy/odometry','gt'),(Float64,'/mavros/global_position/rel_alt','depth')]:
    subs.append(n.create_subscription(typ,topic,lambda m,k=key:data.update({k:m}),qos))
pub=n.create_publisher(ManualControl,'/mavros/manual_control/send',10)
def wait(pred,seconds,neutral=False):
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        if False:
            m=ManualControl();m.z=500.0;pub.publish(m)
        rclpy.spin_once(n,timeout_sec=.05)
        if pred():return
    raise RuntimeError('timeout')
def call(typ,topic,req,neutral=False):
    c=n.create_client(typ,topic)
    wait(c.service_is_ready,20,neutral)
    f=c.call_async(req);wait(f.done,15,neutral)
    print(topic,f.result(),flush=True)
    return f.result()
try:
    wait(lambda:'fcu' in data and data['fcu'].connected and 'gt' in data and 'phase' in data,60,True)
    assert not data['fcu'].armed
    assert call(MessageInterval,'/mavros/set_message_interval',MessageInterval.Request(message_id=33,message_rate=10.),True).success
    assert call(SetMode,'/mavros/set_mode',SetMode.Request(custom_mode='ALT_HOLD'),True).mode_sent
    wait(lambda:data['fcu'].mode=='ALT_HOLD',15,True)
    wait(lambda:'depth' in data,30,True)
    assert call(CommandBool,'/mavros/cmd/arming',CommandBool.Request(value=True),True).success
    wait(lambda:data['fcu'].armed and 'depth' in data,30,True)
    c=n.create_client(Trigger,'/mission/start')
    wait(c.service_is_ready,10,True)
    f=c.call_async(Trigger.Request())
    wait(f.done,10)
    result=f.result()
    print('START',result,flush=True)
    assert result.success
    with open('logs/trajectory.csv','w') as f:
        w=csv.writer(f);w.writerow(['t','phase','x','y','z','yaw_deg','rel_alt'])
        t=time.monotonic();last=''
        while time.monotonic()-t<135:
            rclpy.spin_once(n,timeout_sec=.05)
            p=data['gt'].pose.pose; q=p.orientation; phase=data['phase'].data
            yaw=math.degrees(math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
            w.writerow([time.monotonic()-t,phase,p.position.x,p.position.y,p.position.z,yaw,data['depth'].data]);f.flush()
            if phase!=last:print('PHASE',phase,p.position,yaw,flush=True);last=phase
            if phase in ('FINISH','EMERGENCY'):break
        assert last=='FINISH',last
finally:
    if 'fcu' in data and data['fcu'].armed:
        call(Trigger,'/mission/abort',Trigger.Request())
        call(CommandBool,'/mavros/cmd/arming',CommandBool.Request(value=False))
    n.destroy_node();rclpy.shutdown()
