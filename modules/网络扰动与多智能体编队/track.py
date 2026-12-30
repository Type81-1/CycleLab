"""Generate the same track for batch experiments and interactive replay."""
import subprocess, sys
world=subprocess.check_output([sys.executable,'src/course_bike/world.py'],text=True)
# Approximate the single-track line contact separately from the visible tire.
world=world.replace('<length>0.048</length>','<length>0.0002</length>')
rate=1000 if '--gui' in sys.argv else 0
world=world.replace('<world name="course">',f'<world name="course"><physics type="ode" name="track"><max_step_size>0.001</max_step_size><real_time_update_rate>{rate}</real_time_update_rate></physics>')
world=world.replace('</camera>','<track_visual><name>bicycle</name><static>true</static><use_model_frame>false</use_model_frame><xyz>-1.8 -3.2 1.35</xyz></track_visual></camera>')
stripes=[]
for i in range(0,130,2):
    stripes.append(f'<visual name="stripe{i}"><pose>{i} 0 .001 0 0 0</pose><geometry><box><size>1 .035 .002</size></box></geometry><material><ambient>1 1 1 1</ambient></material></visual>')
for i in [-1,1]:
    stripes.append(f'<visual name="edge{i}"><pose>60 {i*1.35} .001 0 0 0</pose><geometry><box><size>140 .08 .002</size></box></geometry><material><ambient>.12 .34 .52 1</ambient></material></visual>')
print(world.replace('</world>','<model name="marks"><static>true</static><link name="paint">'+''.join(stripes)+'</link></model></world>'))
