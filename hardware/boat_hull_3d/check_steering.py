"""Nominal v3.1 steering test. Run beside STL files with trimesh, numpy and manifold3d."""
from pathlib import Path
import math as m
import numpy as np
import trimesh
import manifold3d as md
M=md.Manifold
d=Path(__file__).parent
def load(name):
    t=trimesh.load_mesh(d/(name+'.stl'))
    assert t.is_volume and t.is_watertight,name
    a=M(md.Mesh(np.array(t.vertices,dtype='f'),np.array(t.faces,dtype='uint32')))
    assert a.status()==md.Error.NoError
    return a
def cyl(x,y,z,r,h):
    return M.cylinder(h,r,quality=32).translate((x,y,z))
def clear(a,b,label):
    q=a^b
    assert q.status()==md.Error.NoError and q.volume()<1e-5,(label,q.volume(),q.bounding_box())
def kinematics(deg):
    a=m.radians(deg)
    x,y=27+10*m.sin(a),26-10*m.cos(a)
    D=m.hypot(x+32,y)
    b=m.atan2(y,x+32)-m.asin((D*D+16**2-59**2)/(32*D))
    u,v=-32-16*m.sin(b),16*m.cos(b)
    assert abs(m.hypot(x-u,y-v)-59)<1e-7
    return x,y,u,v,m.degrees(b)
h=load('test_stern_fit')
load('hull_main')
boot=load('boot_seat').rotate((0,-90,0)).translate((0,16.7,54.5))
tiller=load('rudder_tiller')
pieces=sorted(load('rudder_and_fins').decompose(),key=lambda o:o.bounding_box()[0])
blade=pieces[0].translate((-8,0,-16))
bracket=pieces[-1].translate((-130,0,34))
clear(boot,bracket,'boot')
clear(cyl(-32,0,30.5,4,3),bracket,'collar')
clear(cyl(-32,0,7,2,61),blade.translate((-32,0,0)),'rudder bore')
fixed=h+bracket+boot
prop=M.cylinder(6,15).rotate((0,90,0)).translate((-17,0,10.35))
servo=M.cube([22.8,12.1,25],True).translate((22,26,31.5))
clear(servo,h,'servo')
min_gap=100
for a in range(-34,35):
    x,y,u,v,b=kinematics(a)
    rod=M.cylinder(59,1).rotate((0,90,m.degrees(m.atan2(y-v,x-u)))).translate((u,v,54.5))
    slope=m.degrees(m.atan2(y-v,x-u))
    def inline(start,length,radius):
        return M.cylinder(length,radius,quality=32).rotate((0,90,slope)).translate((u+start*(x-u)/59,v+start*(y-v)/59,54.5))
    clear(inline(0,7,1.65),fixed,'outer fitting')
    clear(inline(52,7,1.65),fixed,'inner fitting')

    horn=M.batch_hull([cyl(27,26,49,3,2),cyl(x,y,49,2.5,2)])
    arm=tiller.rotate((0,0,b)).translate((-32,0,58))
    foil=blade.rotate((0,0,b)).translate((-32,0,0))
    clear(inline(15.5,(-6.32-u)*59/(x-u)-15.5,3.6),bracket+foil+arm,'flexible boot')
    clear(foil,prop+bracket,'rudder')
    clear(arm,fixed,'arm')
    clear(horn,fixed+servo,'horn')
    clear(rod,fixed+arm+horn+servo,'rod')
    for X,Y in [(x,y),(u,v)]:
        clear(cyl(X,Y,52,2.5,5),fixed,'joint')
    for X in [-6.3,0,5]:
        dy=v+(X-u)*(y-v)/(x-u)-16.7
        min_gap=min(min_gap,(2.8 if X<=0 else 3.2)-abs(dy)-59/(x-u))
    if a in [-34,0,34]:
        print('servo',a,'rudder',round(b,2),'travel',round(x-27,2))
assert min_gap>0
print('69 positions OK. Nominal minimum radial clearance (mm)',round(min_gap,3))
