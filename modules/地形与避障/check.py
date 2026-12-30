import time,rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import Imu,JointState
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float64
rclpy.init()
n=rclpy.create_node('bike_probe')
data={}
def sub(cls,name):
    n.create_subscription(cls,name,lambda msg:data.update({name:msg}),qos)
sub(Imu,'/bike/imu')
sub(Clock,'/clock')
sub(JointState,'/joint_states')
a,b=[n.create_publisher(Float64,'/bike/'+k,1) for k in ('steer','torque')]
end=time.monotonic()+18
while time.monotonic()<end:
    rclpy.spin_once(n,timeout_sec=.1)
    if len(data)==3 and a.get_subscription_count() and b.get_subscription_count(): break
else: raise RuntimeError((list(data),n.get_topic_names_and_types()))
def stamp():
    t=data['/clock'].clock
    return t.sec+t.nanosec*1e-9
t=stamp()
end=time.monotonic()+8
while stamp()-t<.38 and time.monotonic()<end:
    a.publish(Float64(data=.12))
    b.publish(Float64(data=4.))
    for _ in range(5): rclpy.spin_once(n,timeout_sec=.02)
a.publish(Float64(data=0.))
b.publish(Float64(data=0.))
j=data['/joint_states']
print('dt',stamp()-t,'IMU',data['/bike/imu'].orientation,'joints',j.name,j.position,j.velocity)
assert stamp()-t>=.38 and j.position[j.name.index('steer')]>.025 and j.velocity[j.name.index('rear_axle')]>.1
n.destroy_node()
rclpy.shutdown()
