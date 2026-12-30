import numpy as np,os,sys,subprocess
from math import *
def elevation(x):
    def ramp(start,length,h):
        return .5*h*(1-cos(pi*np.clip((x-start)/length,0,1)))
    return ramp(10,18,1)-ramp(33,18,1)+sum(ramp(i,5,h)-ramp(i+5,5,h) for i,h in [(54,.18),(64,.24),(74,.18)])+ramp(87,12,.55)-ramp(99,12,.55)
layouts={'mixed':[(24,.22),(55,-.24),(89,.18)],'shift':[(20,-.3),(50,.3),(82,-.14)],'empty':[],'extra':[(23,0),(53,.48),(86,-.41)]}
def box(name,x,y,z,pitch,l,w,h,color,solid=True):
    pose=f'{x} {y} {z} 0 {pitch} 0'
    g=f'<geometry><box><size>{l} {w} {h}</size></box></geometry>'
    if solid:print(f'<collision name="{name}"><pose>{pose}</pose>{g}</collision>')
    print(f'<visual name="{name}"><pose>{pose}</pose>{g}<material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material></visual>')
if __name__=='__main__':
    world=subprocess.check_output([sys.executable,'track.py']+sys.argv[1:],text=True)
    print(world.split('<model name="marks">')[0].replace('<include><uri>model://ground_plane</uri></include>','').replace('-1.8 -3.2 1.35','-5 -3 3'))
    print('<model name="road"><static>true</static><link name="surface">')
    for i in range(-5,148):
        low,high=elevation(i),elevation(i+1)
        a=atan(high-low)
        x=i+.5
        z=(low+high)/2
        box('deck'+str(i),x+.06*sin(a),0,z-.06*cos(a),-a,1/cos(a)+.001,6,.12,'.24 .30 .37')
        if i%2==0:box('line'+str(i),x,0,z+.004,-a,.7,.04,.003,'.85 .88 .93',False)
        for j in (-1,1):box(f'side{i}_{j}',x,j*2.87,z+.005,-a,1/cos(a),.08,.003,'.1 .8 .82',False)
    print('</link></model>')
    for x,y in layouts[os.environ['BIKE_TERRAIN']]:
        print(f'<model name="block_{x}"><static>true</static><link name="post">')
        z=elevation(x)
        box('barrier',x,y,z+1.15,0,1.2,1.1,2.5,'.97 .22 .05')
        for j in (1,2):box('band'+str(j),x,y,z+.65*j,0,1.21,1.11,.13,'.98 .91 .75',False)
        print('</link></model>')
    print('</world></sdf>')
