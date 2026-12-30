from math import pi
black='0.055 0.07 0.1'
orange='1 0.26 0.035'
steel='0.48 0.59 0.67'
def box(d): return f'<box><size>{d}</size></box>'
def cyl(r,l): return f'<cylinder><radius>{r}</radius><length>{l}</length></cylinder>'
def vis(name,p,g,c):
    return f'<visual name="{name}"><pose>{p}</pose><geometry>{g}</geometry><material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse></material></visual>'
def col(p,g): return f'<collision name="body"><pose>{p}</pose><geometry>{g}</geometry></collision>'
def link(n,p,m,i,j,k,body):
    return f'<link name="{n}"><pose>{p}</pose><inertial><mass>{m}</mass><inertia><ixx>{i}</ixx><iyy>{j}</iyy><izz>{k}</izz></inertia></inertial>{body}</link>'
def joint(n,a,b,axis,limit=''):
    return f'<joint name="{n}" type="revolute"><parent>{a}</parent><child>{b}</child><axis><xyz>{axis}</xyz>{limit}<dynamics><damping>0.02</damping></dynamics></axis></joint>'
zero='0 0 0 0 0 0'
print("""<sdf version="1.6"><world name="course">
<include><uri>model://sun</uri></include><include><uri>model://ground_plane</uri></include>
<gui><camera name="main"><pose>1.6 -3.4 1.45 0 0.26 1.98</pose></camera></gui>
<model name="bicycle"><pose>0 0 0.302 0 0 0</pose>""")
body=col(zero,box('.65 .14 .18'))+vis('battery',zero,box('.65 .14 .18'),black)
for n,p,d,c in [('top','0 0 .135 0 0 0','.99 .08 .07',orange),('stay','-.34 0 -.115 0 -.78 0','.57 .06 .06',orange),('post','-.21 0 .17 0 0 0','.05 .05 .36',steel),('seat','-.21 0 .36 0 0 0','.26 .16 .06',black),('down','.38 0 .05 0 -.62 0','.31 .06 .06',orange)]:
    body+=vis(n,p,box(d),c)
body+='<sensor name="imu" type="imu"><imu><angular_velocity><x><noise type="gaussian"><mean>0</mean><stddev>0.0002</stddev></noise></x><y><noise type="gaussian"><mean>0</mean><stddev>0.0002</stddev></noise></y><z><noise type="gaussian"><mean>0</mean><stddev>0.0002</stddev></noise></z></angular_velocity><linear_acceleration><x><noise type="gaussian"><mean>0</mean><stddev>0.002</stddev></noise></x><y><noise type="gaussian"><mean>0</mean><stddev>0.002</stddev></noise></y><z><noise type="gaussian"><mean>0</mean><stddev>0.002</stddev></noise></z></linear_acceleration></imu><always_on>true</always_on><update_rate>100</update_rate><plugin name="imu_ros" filename="libgazebo_ros_imu_sensor.so"><ros><remapping>~/out:=/bike/imu</remapping></ros><initial_orientation_as_reference>false</initial_orientation_as_reference></plugin></sensor>'
print(link('frame','0 0 .31 0 0 0',10,.32,1.1,1,body))
fork=vis('bar','0 0 .31 0 0 0',box('.04 .61 .04'),black)
for s in [-1,1]: fork+=vis(str(s),f'0 {s*.06} -.06 0 0 0',box('.036 .03 .73'),steel)
print(link('fork','.5 0 .42 0 0 0',1,.06,.06,.013,fork))
print(joint('steer','frame','fork','0 0 1','<limit><lower>-.55</lower><upper>.55</upper></limit>'))
for name,x,parent in [('rear',-.5,'frame'),('front',.5,'fork')]:
    p=f'0 0 0 {pi/2} 0 0'
    wheel=col(p,cyl(.3,.048))+vis('tire',p,cyl(.3,.048),black)+vis('rim',p,cyl(.253,.05),steel)
    for a in range(3): wheel+=vis(str(a),f'0 0 0 0 {a*pi/3} 0',box('.48 .053 .026'),black)
    print(link(name,f'{x} 0 0 0 0 0',1.2,.031,.06,.031,wheel))
    print(joint(name+'_axle',parent,name,'0 1 0'))
print("""<plugin name="drive" filename="libcourse_drive.so"/>
<plugin name="joints" filename="libgazebo_ros_joint_state_publisher.so"><update_rate>100</update_rate>
<joint_name>steer</joint_name><joint_name>rear_axle</joint_name><joint_name>front_axle</joint_name></plugin>
</model></world></sdf>""")
