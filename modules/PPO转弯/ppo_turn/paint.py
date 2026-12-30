"""Paint reference path as visual geometry only, without collisions."""
import os
import numpy as np
import subprocess,sys
world=subprocess.check_output([sys.executable,'track.py','--gui'],text=True)
world=world.split('<model name="marks">')[0]
points=np.loadtxt(os.environ['BIKE_PATH'])
end={'circle':75,'s':93,'eight':135,'right':88}[sys.argv[1]]
print(world.replace('<xyz>-1.8 -3.2 1.35</xyz>','<xyz>-3.8 -4 3.2</xyz>'))
print('<model name="guide"><static>true</static><link name="line">')
def line(name,x,y,z,yaw,l,w,color):
    print(f'<visual name="{name}"><cast_shadows>false</cast_shadows><pose>{x} {y} {z} 0 0 {yaw}</pose><geometry><box><size>{l} {w} .002</size></box></geometry><material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material></visual>')
line('floor',25,0,.002,0,150,130,'.24 .30 .35')
for i in range(0,end*50,25):
    a,b=points[i],points[i+25]
    dx,dy=b[:2]-a[:2]
    heading=np.arctan2(dy,dx)
    line(f'path{i}',(a[0]+b[0])/2,(a[1]+b[1])/2,.005,heading,np.hypot(dx,dy)+.008,.065,'.13 .86 .94')
    if i%100==0:
        for side in [-1,1]:
            line(f'edge{i}_{side}',a[0]-side*np.sin(a[2]),a[1]+side*np.cos(a[2]),.006,a[2],.4,.08,'.94 .95 .94')
print('</link></model></world></sdf>')
