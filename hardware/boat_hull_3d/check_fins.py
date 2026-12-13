"""v3.2 nominal fin linkage and mesh checks. Requires numpy, trimesh, manifold3d."""
import math as m
from pathlib import Path
import numpy as np
import trimesh
import manifold3d as md
M=md.Manifold
root=Path(__file__).parent
def load(name):
    t=trimesh.load_mesh(root/(name+'.stl'))
    assert t.is_volume and t.is_watertight,name
    a=M(md.Mesh(np.array(t.vertices,dtype='f'),np.array(t.faces,dtype='uint32')))
    assert a.status()==md.Error.NoError
    return a
def box(x,y,z,w,d,h):
    return M.cube((w,d,h),True).translate((x,y,z))
def clear(a,b,name):
    q=a^b
    assert q.status()==md.Error.NoError and q.volume()<1e-5,(name,q.volume(),q.bounding_box())
def cyl(r,h):return M.cylinder(h,r,quality=36)
def pose(cmd,k):
    a=m.radians(-cmd)
    top=np.array([161.5,k*8*m.cos(a),48+k*8*m.sin(a)])
    low,high=-45,45
    for _ in range(34):
        b=(low+high)/2
        tip=np.array([172-8*m.cos(m.radians(b)),10*k,22+8*m.sin(m.radians(b))])
        if np.linalg.norm(top-tip)**2>686.25:low=b
        else:high=b
    assert abs(np.linalg.norm(top-tip)-m.sqrt(686.25))<1e-6
    return b,top,tip
def check():
    h=load('hull_main')
    fit=load('test_fin_fit')
    assert len(fit.decompose())==1
    arm=load('fin_crank')
    fins=sorted(load('rudder_and_fins').decompose(),key=lambda q:q.bounding_box()[0])[1:3]
    servo=box(180,0,42.4,24,12.1,22.8)+box(176,0,42.4,2,12.1,33)
    caps=load('deck_lid_12864')+load('deck_lid_blank')
    clear(servo,h+caps,'servo and ears')
    for x in [181.25,187.75]:clear(box(x,0,27.5,3,22,2),h,'strap')
    fixed=h+caps+servo+box(105,0,51,100,80,22)+box(122,0,19.2,75,38,22)
    for k in [-1,1]:
        shaft=cyl(1.5,67).rotate((-90*k,0,0)).translate((172,3*k,22))
        clear(shaft,h+servo,'shaft')
    for cmd in range(-30,31):
        horn=box(0,0,0,2,20,4).rotate((-cmd,0,0)).translate((165,0,48))
        clear(horn,fixed,'horn')
        pair=[]
        for k,blade,offset in zip([-1,1],fins,[51,86]):
            b,u,v=pose(cmd,k)
            pair.append(b)
            fin=blade.translate((-offset,0,0)).rotate((90*k,b,0)).translate((172,k*79,22))
            crank=arm.rotate((-90*k,b,0)).translate((172,k*3,22))
            clear(fin,fixed,('fin',cmd,k))
            clear(crank,fixed,('arm',cmd,k))
            rod=M.batch_hull([M.sphere(1.6,16).translate(pt) for pt in (u,v)])
            for pt in (u,v):rod=rod+M.sphere(2.25,24).translate(pt)
            clear(rod,fixed+horn+crank,('rod',cmd,k))
        assert pair[0]*pair[1]<=1e-8
        if cmd%15==0:print('command, starboard (-Y), port (+Y)',cmd,*[round(q,3) for q in pair])
    print('61 positions passed, nominal ball spacing',round(m.sqrt(686.25),3))
if __name__=='__main__':check()
