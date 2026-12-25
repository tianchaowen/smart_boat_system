"""将 Smart Boat A6 专用船壳、无孔压板 STL 与 81 器件真实焊盘同步嵌入 assembly_demo.html。"""

from __future__ import annotations

import base64
from collections import defaultdict
import json
from pathlib import Path
import re
import zipfile

import manifold3d as md
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parent
A6_GERBER_ZIP = ROOT.parent / "esp32_carrier_pcb_a6" / "01_PCB打板" / "A6_Gerber.zip"
DEMO_HTML = ROOT / "assembly_demo.html"


def mesh_to_b64(mesh: trimesh.Trimesh) -> str:
    tris = np.ascontiguousarray(mesh.triangles, dtype=np.float32)
    return base64.b64encode(tris.tobytes()).decode("ascii")


def stl_to_b64(name: str) -> str:
    m = trimesh.load_mesh(ROOT / f"{name}.stl")
    return mesh_to_b64(m)


def installed_clamps_b64() -> str:
    """将平放打印的 pcb_a6_clamp.stl 4 件压板还原到装船坐标 (Z=41.6) 并合并编码。"""
    plate = trimesh.load_mesh(ROOT / "pcb_a6_clamp.stl")
    obj = md.Manifold(md.Mesh(np.array(plate.vertices, dtype="f"), np.array(plate.faces, dtype="uint32")))
    pieces = obj.decompose()
    assert len(pieces) == 4, f"Expected 4 clamps, got {len(pieces)}"
    by_quad = {}
    for p in pieces:
        bb = p.bounding_box()
        cx, cy = 0.5 * (bb[0] + bb[3]), 0.5 * (bb[1] + bb[4])
        by_quad[(bool(cx > 20.0), bool(cy > 10.0))] = p

    shifts = [
        ((False, False), (45.5, 39.0, 41.6)),
        ((False, True),  (45.5, -48.5 - 12.0, 41.6)),
        ((True, False),  (148.0 - 24.0, 23.5, 41.6)),
        ((True, True),   (151.0 - 24.0, -46.5 - 12.0, 41.6)),
    ]
    combined = None
    for key, shift in shifts:
        moved = by_quad[key].translate(shift)
        combined = moved if combined is None else (combined + moved)
    assert combined is not None
    m = combined.to_mesh()
    verts = np.asarray(m.vert_properties, dtype=np.float32)[:, :3]
    faces = np.asarray(m.tri_verts, dtype=np.int64)
    tris = np.ascontiguousarray(verts[faces], dtype=np.float32)
    return base64.b64encode(tris.tobytes()).decode("ascii")


def extract_a6_components() -> list:
    """从 A6_Gerber.zip/FlyingProbeTesting.json 提取 81 个器件与去重焊盘坐标 [ref, u0, v0, pads]。"""
    with zipfile.ZipFile(A6_GERBER_ZIP) as zf:
        fp = json.loads(zf.read("FlyingProbeTesting.json").decode("utf-8"))
    pk = [k for k in fp["pins"].keys() if k != "fields"][0]
    pfields, pdata = fp["pins"]["fields"], fp["pins"][pk]
    mil = 0.0254

    seen_pins: set[tuple[str, float, float]] = set()
    by_ref: dict[str, list[tuple[float, float, float, float]]] = defaultdict(list)
    for row in pdata:
        d = dict(zip(pfields, row))
        pname = d["PIN_NAME"]
        ref = pname.split("_")[0]
        u = round(float(d["PIN_X"]) * mil + 1.016, 2)
        v = round(0.508 - float(d["PIN_Y"]) * mil, 2)
        size = round(max(float(d["PAD_SIZEX"]), float(d["PAD_SIZEY"])) * mil, 2)
        drill = round(float(d["HOLE_SIZE"]) * mil, 2)
        key = (pname, u, v)
        if key in seen_pins:
            continue
        seen_pins.add(key)
        by_ref[ref].append((u, v, size, drill))

    out = []
    for ref in sorted(by_ref.keys()):
        pts = by_ref[ref]
        u0, v0 = pts[0][0], pts[0][1]
        pads = [[round(u - u0, 2), round(v - v0, 2), size, drill] for (u, v, size, drill) in pts]
        out.append([ref, u0, v0, pads])
    return out


NEW_APP_SCRIPT = r"""try{ const T=THREE,$=id=>document.getElementById(id),V=(...p)=>new T.Vector3(...p),scene=new T.Scene,cam=new T.OrthographicCamera(-1,1,1,-1,.1,2000),view=$('view'),r=new T.WebGLRenderer({antialias:true,alpha:true});
r.localClippingEnabled=true;view.prepend(r.domElement);r.setPixelRatio(Math.min(devicePixelRatio,2));
const G=(parent=scene)=>{let g=new T.Group;parent.add(g);return g},stage=Array.from({length:7},()=>G()),steel=0xa4bdcf,ink=0x162733,brass=0xf7b451,mint=0x40dcb3,ice=0xd6e7ed,blue=0x2469bf;
function mesh(g,geom,col,x,y,z){let o=new T.Mesh(geom,new T.MeshStandardMaterial({color:col,roughness:.58,metalness:col===steel||col===brass?.35:.09,side:T.DoubleSide}));o.position.set(x,y,z);g.add(o);return o}
const cube=new T.BoxGeometry(),tube=new T.CylinderGeometry(1,1,1,24);
function box(g,c,x,y,z,w,d,h){let o=mesh(g,cube,c,x,y,z);o.scale.set(w,d,h);return o}
function rod(g,c,a,b,rad){let dir=V(...b).sub(V(...a)),o=mesh(g,tube,c,...a);o.position.addScaledVector(dir,.5);o.scale.set(rad,dir.length(),rad);o.quaternion.setFromUnitVectors(V(0,1,0),dir.normalize());return o}
function pin(g,c,x,y,z,h,d){return rod(g,c,[x,y,z],[x,y,z+h],d)}
function wire(g,c,ps,d=.6){return mesh(g,new T.TubeGeometry(new T.CatmullRomCurve3(ps.map(p=>V(...p))),44,d,8,false),c,0,0,0)}
function stl(g,n,c,x=0,y=0,z=0){let bytes=Uint8Array.from(atob(raw[n]),a=>a.charCodeAt(0)),geo=new T.BufferGeometry;geo.setAttribute('position',new T.BufferAttribute(new Float32Array(bytes.buffer),3));geo.computeVertexNormals();return mesh(g,geo,c,x,y,z)}

const hullV3=stl(stage[0],'hull_main',0x7db6ca),deckV3=stl(stage[6],'deck_lid_12864',ice),blankV3=stl(stage[6],'deck_lid_blank',ice);
const hullA6=stl(stage[0],'hull_main_a6',0x6fb4cb),deckA6=stl(stage[6],'deck_lid_12864_a6',ice),blankA6=stl(stage[6],'deck_lid_blank_a6',ice);

let g=stage[1];const stern=G(g);stl(stern,'bracket',0x237189,-130,0,34);const till=G(stern);till.position.x=-32;
stl(till,'rudder',0x34cbb2,-8,0,-16);
pin(till,steel,0,0,7,61,2);pin(till,brass,0,0,30.5,3,4);
stl(till,'rudder_tiller',0x31e2b3,0,0,58);
pin(till,steel,0,16,54.5,8,1);rod(till,ink,[0,-6.8,62.5],[0,-5,62.5],1.4);
stl(stage[0],'boot_seat',0x2f5367,0,16.7,54.5).rotation.y=-Math.PI/2;
const section=stl(stage[0],'test_stern_fit',0x8eb4c6);
const link=G(),barMesh=rod(link,0xffce56,[0,0,0],[59,0,0],1);
for(let end of [0,59]){mesh(link,new T.SphereGeometry(2.5,24,16),0xfdf0cb,end,0,0);rod(link,0xe78239,[end,0,0],[end===0?7:52,0,0],1.65)}
pin(stern,brass,-32,0,34,16,3);
const rubber=G(link);
for(let j=0;j<8;j++)rod(rubber,j%2?0x344958:0x18222e,[j/8,0,0],[(j+1)/8,0,0],j%2?3.05:3.6);
const horn=G(stage[2]);horn.position.set(27,26,49);box(horn,0xff753b,0,-5,1,5,10,2);pin(horn,0xff753b,0,-10,0,2,2.5);pin(horn,steel,0,-10,2,3.5,1);
pin(horn,steel,0,0,2,1,1.3);pin(horn,0xff753b,0,0,-1,3,3);
function pose(a){
 const x=27+10*Math.sin(a),y=26-10*Math.cos(a),D=Math.hypot(x+32,y);
 const b=Math.atan2(y,x+32)-Math.asin((D*D+256-3481)/(32*D));
 const u=-32-16*Math.sin(b),v=16*Math.cos(b);
 horn.rotation.z=a;till.rotation.z=b;link.position.set(u,v,54.5);link.rotation.z=Math.atan2(y-v,x-u);
 rubber.position.x=15.5;rubber.scale.x=(-4-u)/Math.cos(link.rotation.z)-15.5;return [x,y,u,v,b]
}

const axis=x=>[x,0,14+(x-12)*Math.tan(Math.PI*8/180)];
rod(g,steel,axis(-15),axis(30),2);rod(g,brass,axis(-7),axis(13),4);rod(g,brass,axis(14),axis(29),5.5);
for(let i=0;i<3;i++){let a=i*2*Math.PI/3;let blade=box(g,brass,-14,7*Math.cos(a),10.35+7*Math.sin(a),3,14,5);blade.rotation.set(a,.25,.23)}
g=stage[2];for(let [x,y,c,d] of [[30,46,brass,12.5],[46,48,ink,12],[48,75,steel,12],[75,79,ink,11.5]])rod(g,c,axis(x),axis(y),d);
for(let [x,y,z,a] of [[22,26,40,Math.PI]]){let m=G(g);m.position.set(x,y,z);m.rotation.z=a;box(m,blue,0,0,-8,22.8,12,24);box(m,ink,0,0,1,32,12,2);pin(m,ice,-5,0,4,4,5);}
g=stage[3];box(g,0x255467,122,0,19.2,75,38,22);for(let x of [98,146])box(g,brass,x,0,19.2,4.5,39,23);
function print(g,text,x,y,z,w,h,color='#e8ffff'){let cv=document.createElement('canvas');cv.width=512;cv.height=96;let ctx=cv.getContext('2d');ctx.fillStyle=color;ctx.font='bold 62px monospace';ctx.textAlign='center';ctx.fillText(text,256,70);let tex=new T.CanvasTexture(cv);tex.colorSpace=T.SRGBColorSpace;let m=new T.Mesh(new T.PlaneGeometry(w,h),new T.MeshBasicMaterial({map:tex,transparent:true,depthWrite:false}));g.add(m);m.position.set(x,y,z);return m}
print(g,'2S  7.4V',122,0,30.3,38,8);

// ---- 载板模型：A / B (v3.0 100x80) 与 A6 (最终装配版 100x100 无孔 + 4件压板) ----
let boards={};
for(let key of ['A','B']){
 let p=G(stage[4]);boards[key]=p;let c=key==='A'?0x007961:0x116578;
 box(p,c,105,0,40.8,100,80,1.6);
 for(let x of [60,150])for(let y of [-35,35]){pin(p,steel,x,y,41.6,1.6,2.6);box(p,ink,x,y,43.21,3,.5,.1)}
 for(let [ref,u,v,pads] of raw[key]){
 let X=55+u,Y=40-v;
 for(let [dx,dy,size,drill] of pads){let x=X+dx,y=Y-dy;pin(p,brass,x,y,41.61,.16,size/2);if(drill)pin(p,ink,x,y,41.78,.05,drill/2);
 if(/^(U_S3|U_DRV|J_LCD|J_MPU)/.test(ref)){box(p,ink,x,y,46,2.5,2.5,8.6);box(p,brass,x,y,50.32,1,1,.1)}
 else if(/^JP|^SW|^J_(FIN|RUDDER|BUZZER|MENC|EC11|TEMP)/.test(ref)){box(p,ink,x,y,43,2.45,2.45,2);pin(p,brass,x,y,44,5,.34)}
 else if(/^J_(MOTOR|BAT)/.test(ref)){box(p,0x1476af,x,y,47,5,9,10);pin(p,steel,x,y,52,.4,1.6);box(p,ink,x,y-4.51,46.5,3.5,.2,4)}
 }
 let ax=X+pads.at(-1)[0]/2,ay=Y-pads.at(-1)[1]/2;
 if(['C1','C2','C8'].includes(ref)){pin(p,ink,ax,ay,42,11,4);pin(p,steel,ax,ay,53,.4,3.5)}
 else if(/^C/.test(ref))box(p,brass,ax,ay,43.3,2.8,1.5,2.8);
 else if(/^R\d/.test(ref))box(p,key==='A'?0xadd9ed:ink,ax,ay,43,key==='A'?6:2,1.6,1.6);
 else if(ref==='BZ1'){pin(p,ink,ax,ay,42,9,6);pin(p,0x030904,ax,ay,51,.1,1.5)}
 else if(ref==='U_LVL')box(p,ink,X+(key==='A'?7.62:0),Y-(key==='A'?3.81:0),45,key==='A'?18:9,key==='A'?9:4,6);
 else if(ref==='J_WATER'||ref==='RV1'){box(p,blue,X+2.54,Y-1,44.5,6.5,6,5);pin(p,ice,X+2.54,Y-1,47,1,2)}
 else if(ref==='D_OK'||ref==='D_ALM')pin(p,ref==='D_OK'?mint:0xf54e48,ax,ay,42,6,2.5);
 else if(ref==='Q1'||ref==='D1')box(p,ink,ax,ay,45,3.8,4,6);
 }
 print(p,'V3.0 / '+key,73,36,41.85,18,3)
}

// Smart Boat A6 真实 100x100 无孔载板 + 81 器件 + 4 件免支撑无孔压板
const A6_BOSSES=[[49.5,43.0],[49.5,-44.5],[160.5,27.5],[160.5,-42.5]];
{
 let p=G(stage[4]);boards.A6=p;
 box(p,0x0d6846,105,0,40.8,100,100,1.6);
 for(let [ref,u,v,pads] of raw.A6){
  let X=55+u,Y=50-v;
  let xs=pads.map(q=>X+q[0]),ys=pads.map(q=>Y-q[1]);
  let cx=(Math.min(...xs)+Math.max(...xs))/2,cy=(Math.min(...ys)+Math.max(...ys))/2;
  for(let [dx,dy,size,drill] of pads){
   let x=X+dx,y=Y-dy;
   pin(p,brass,x,y,41.61,.16,Math.max(.35,size/2));
   if(drill>0)pin(p,ink,x,y,41.78,.05,drill/2);
   if(/^(U2|U3|U4|J3|J5)$/.test(ref)){box(p,ink,x,y,46,2.45,2.45,8.5);box(p,brass,x,y,50.28,1,1,.1)}
   else if(/^(JP1|JP2|J4|J6|J7|J8)$/.test(ref)){box(p,ink,x,y,43,2.4,2.4,2);pin(p,brass,x,y,44,5,.34)}
   else if(/^(J1|J2)$/.test(ref)){box(p,0x1476af,x,y,47,5,9,10);pin(p,steel,x,y,52,.4,1.6)}
  }
  if(ref==='BZ1'){pin(p,ink,cx,cy,41.8,9.2,6);pin(p,0x030904,cx,cy,51,.12,1.6)}
  else if(ref==='L1'){box(p,0x273545,cx,cy,43.6,7.1,6.6,4.0)}
  else if(ref==='U1'){box(p,ink,cx,cy,42.3,2.9,1.8,1.2)}
  else if(ref==='U5'){box(p,ink,cx,cy,42.5,5.5,8.8,1.7)}
  else if(ref==='Q2'){box(p,ink,cx,cy,42.4,4.9,4.2,1.5)}
  else if(ref==='F1'){box(p,0xe0a54b,cx,cy,42.6,3.0,6.2,2.1)}
  else if(ref==='RV1'||ref==='RV2'){box(p,blue,cx,cy,44.5,6.8,6.2,5.0);pin(p,ice,cx,cy,47.0,1.0,2.0)}
  else if(ref==='D1'||ref==='D3'){pin(p,ref==='D1'?mint:0xf54e48,cx,cy,42,6.2,2.5)}
  else if(['C1','C2','C12'].includes(ref)){pin(p,ink,cx,cy,42,10.5,4);pin(p,steel,cx,cy,52.5,.4,3.4)}
  else if(/^C\d/.test(ref)){box(p,0xc89f65,cx,cy,42.3,2.2,1.3,1.2)}
  else if(/^R\d/.test(ref)){box(p,ref==='R12'?0xadd9ed:ink,cx,cy,42.2,2.0,1.2,1.0)}
  else if(/^Q\d|^D\d/.test(ref)){box(p,ink,cx,cy,43.0,3.2,2.2,2.5)}
 }
 print(p,'SMART BOAT A6',74,42,41.85,28,4.2,'#d4ffec');
 print(p,'100x100 · 0 HOLE',74,36,41.85,24,3.0,'#9be7cb');
 // 4 件无孔载板平打压板与 4 颗板外 M3 螺丝
 const clampGrp=G(p);
 stl(clampGrp,'pcb_a6_clamp_installed',0xf59e0b);
 for(let [bx,by] of A6_BOSSES){pin(clampGrp,steel,bx,by,45.2,2.2,2.8);box(clampGrp,ink,bx,by,47.42,3.2,.5,.1)}
}

// ---- 模块层 stage[5]：分别建立 v3.0 模块组与 A6 模块组 ----
const modulesV3=G(stage[5]);
box(modulesV3,ink,106.7,-2,51,28,64,1.6);box(modulesV3,steel,106.7,11,53,18,19,2.4);print(modulesV3,'ESP32-S3',106.7,11,54.3,15,3,'#153744');
for(let x of [100,113]){box(modulesV3,steel,x,-31,53,9,9,3);box(modulesV3,ink,x,-35.6,53,7,.4,2)}
box(modulesV3,0x202d35,106,-12,53,9,10,2);for(let x of [94,119.4])for(let i=0;i<22;i++)pin(modulesV3,brass,x,25-i*2.54,51.8,.65,.59);
box(modulesV3,0xb53439,72.62,.61,51,18,21,1.6);box(modulesV3,ink,72.62,.61,53,6,7,2);print(modulesV3,'DRV8833',72.62,-6,51.9,13,3);
box(modulesV3,ink,75.91,-18.15,46,30,16,1.6);box(modulesV3,steel,75,-18,49,8,8,5);print(modulesV3,'5V',75,-18,51.6,7,3);
box(modulesV3,blue,135,17.5,51,21,13,1.6);box(modulesV3,ink,135,17,53,5,5,2);print(modulesV3,'MPU6050',135,20,52,15,3);
let harnessV3=G(modulesV3);for(let s of [-1,1])wire(harnessV3,s<0?0xfab74e:ink,[[69+2.54*s,-38,46],[69+2.54*s,-44,41],[53,-43+s,32],[46,-24+s,31],[49,-10,24+s]]);
const fuse={};
for(let key of ['A','B']){
 let m=fuse[key]=G(harnessV3);
 let ends=raw[key].find(p=>p[0]==='F1');
 ends[3].forEach(([dx,dy],j)=>wire(m,0xe87841,[[55+ends[1]+dx,40-ends[2]-dy,42],[88+j*4,-42,46],[84+j*7,-46,42],[72+12*j,-44,35]],.8));
 box(m,brass,78,-44,35,12,4,4)
}

const modulesA6=G(stage[5]);
// U2: YD-ESP32-S3-N16R8 (u=38.2..63.6 -> X=93.2..118.6, v=3.0..56.4 -> Y=-6.4..+47.0, 中心 X=105.9, Y=20.3)
box(modulesA6,ink,105.9,20.3,51,28,64,1.6);box(modulesA6,steel,105.9,33,53,18,19,2.4);print(modulesA6,'ESP32-S3',105.9,33,54.3,15,3,'#153744');
for(let x of [99.5,112.3]){box(modulesA6,steel,x,-8.5,53,9,9,3);box(modulesA6,ink,x,-13.1,53,7,.4,2)}
box(modulesA6,0x202d35,105.9,10,53,9,10,2);
for(let x of [93.2,118.6])for(let i=0;i<22;i++)pin(modulesA6,brass,x,47.0-i*2.54,51.8,.65,.59);
// U3: DRV8833 (X=63.9..79.1, Y=-8.3..+9.5 -> 中心 71.5, +0.6)
box(modulesA6,0xb53439,71.5,.6,51,18,21,1.6);box(modulesA6,ink,71.5,.6,53,6,7,2);print(modulesA6,'DRV8833',71.5,-5.5,51.9,13,3);
// U4: TPS63070/XL63070 5V 逻辑升降压 (X=65.7..92.5, Y=-27.5..-14.8 -> 中心 79.1, -21.2)
box(modulesA6,ink,79.1,-21.2,47,30,16,1.6);box(modulesA6,steel,79.1,-21.2,50,8,8,5);print(modulesA6,'5V LOGIC',79.1,-21.2,52.6,12,2.8);
// J5: GY-521 MPU6050 朝左舷 +Y 悬伸 (排针 Y=47.3, 模块体伸至 Y=+63.5!)
box(modulesA6,blue,133.0,55.2,51,21,15.5,1.6);box(modulesA6,ink,133.0,55.2,53,5,5,2);print(modulesA6,'GY-521',133.0,57.8,52,15,3);
let harnessA6=G(modulesA6);
// J1 (2S 电池输入) -> 电池仓引线 + J8 (六线电机) -> 推进电机引线
for(let s of [-1,1])wire(harnessA6,s<0?0xf54e48:ink,[[59.5,-18+2.5*s,51],[56,-26+s,45],[62,-44,32],[84,-22+s,24],[98,-12+s,21]]);
for(let s of [-1,1])wire(harnessA6,s<0?0xfab74e:0x5cebd2,[[58.7,3*s,46],[52,4*s,40],[48,6*s,28],[55,4*s,22]]);

const usbCableV3=G(scene);
box(usbCableV3,steel,113,-36.6,53,6,4,2);box(usbCableV3,0xf2b244,113,-43,53,10,12,5);
rod(usbCableV3,ink,[113,-49,53],[113,-145,53],1.85);
const usbCableA6=G(scene);
box(usbCableA6,steel,112.3,-14.1,53,6,4,2);box(usbCableA6,0xf2b244,112.3,-20.5,53,10,12,5);
rod(usbCableA6,ink,[112.3,-26.5,53],[112.3,-125,53],1.85);

const guideV3=new T.Group(),guideA6=new T.Group();scene.add(guideV3,guideA6);
for(let x of [60,150])for(let y of [-35,35]){
 let line=new T.Line(new T.BufferGeometry().setFromPoints([V(x,y,40),V(x,y,105)]),new T.LineDashedMaterial({color:0x81fbe0,dashSize:2,gapSize:2,transparent:true,opacity:.6}));line.computeLineDistances();guideV3.add(line)
}
for(let [x,y] of A6_BOSSES){
 let line=new T.Line(new T.BufferGeometry().setFromPoints([V(x,y,41.5),V(x,y,105)]),new T.LineDashedMaterial({color:0xffc255,dashSize:2,gapSize:2,transparent:true,opacity:.7}));line.computeLineDistances();guideA6.add(line)
}

const screen=G(stage[6]);screen.position.set(98,0,97);screen.rotation.y=25*Math.PI/180;box(screen,ink,0,0,-3,70,93,6);box(screen,0x0a3942,0,0,.3,39,71,.6);
let display=print(screen,'SMART BOAT A6',0,0,.8,55,10,'#6cffe0');display.rotation.z=Math.PI/2;
const sun=new T.DirectionalLight(0xffffff,2.1);sun.position.set(-70,-120,230);scene.add(sun,new T.HemisphereLight(0xf1faff,0xacc6df,1.65));
let grid=new T.GridHelper(620,31,0x395970,0x395970);grid.rotation.x=Math.PI/2;grid.position.set(110,0,-18);grid.material.transparent=true;grid.material.opacity=.33;scene.add(grid);

// X forward, Y port. Port and starboard use independent shafts.
const bow=G(), cradle=stl(bow,'test_fin_fit',0x85b7ca), drive=G(stage[2]),beam=G(drive);
box(drive,blue,180,0,42.4,24,12.1,22.8);
box(drive,ink,176,0,42.4,2,12.1,33);
rod(drive,ice,[165,0,48],[169,0,48],3.1);
beam.position.set(165,0,48);
box(beam,0xff8039,0,0,0,2,20,4);
rod(beam,brass,[-1.5,0,0],[1.5,0,0],1.6);
for(let x of [181.25,187.75])box(drive,ink,x,0,54.2,2.6,13,1);
const sides=[-1,1].map(k=>{
 const color=k<0?0x42dec5:0x67adff;
 const pivot=G(stage[1]);pivot.position.set(172,0,22);
 const foil=stl(pivot,k<0?'left':'right',color,-(k<0?51:86),79*k,0);foil.rotation.x=k*Math.PI/2;
 stl(pivot,'fin_crank',color,0,3*k,0).rotation.x=-k*Math.PI/2;
 rod(pivot,steel,[0,3*k,0],[0,70*k,0],1.5);
 rod(pivot,brass,[0,12*k,0],[0,15*k,0],3.6);
 rod(pivot,steel,[-8,3*k,0],[-8,10*k,0],1);
 rod(beam,steel,[-3.5,8*k,0],[1,8*k,0],1);
 const bar=G(bow),len=Math.sqrt(686.25);
 rod(bar,0xffc255,[0,0,0],[0,0,len],1);
 for(let z of [0,len])mesh(bar,new T.SphereGeometry(2.25,20,12),ice,0,0,z);
 for(let z of [0,len-5])rod(bar,brass,[0,0,z],[0,0,z+5],1.58);
 return {pivot,foil,k,bar};
});
const focus=[drive,...sides.map(q=>q.pivot)];
let automatic=false,imu=true,roll=0,rate=0,cmd=0,integral=0,prevErr=0,acc=0,clock=0,wave=true;
const limit=(x,v)=>Math.max(-v,Math.min(x,v)),rad=Math.PI/180;
function solveFin(deg,k){
 const a=-deg*rad,upper=V(161.5,8*k*Math.cos(a),48+k*8*Math.sin(a));
 let lo=-45,hi=45,b,lower;
 for(let n=0;n<28;n++){
  b=(lo+hi)/2;lower=V(172-8*Math.cos(b*rad),10*k,22+8*Math.sin(b*rad));
  if(upper.distanceToSquared(lower)>686.25)lo=b;else hi=b
 }
 return {upper,lower,b:Math.abs(b)<1e-5?0:b}
}
function finPose(active,be,ex,f,p){
 cradle.visible=active;
 const requested=active?(automatic?cmd:(t-.5)*60):0;
 for(let part of focus){const parent=active?bow:(part===drive?stage[2]:stage[1]);if(part.parent!==parent)parent.add(part)}
 bow.rotation.x=(active&&automatic?roll:0)*rad;
 bow.position.set(0,22*Math.sin(bow.rotation.x),22*(1-Math.cos(bow.rotation.x)));
 beam.rotation.x=-requested*rad;
 for(let q of sides){
  let {upper,lower,b}=solveFin(requested,q.k);q.beta=b;q.pivot.rotation.y=b*rad;
  q.foil.position.y=q.k*(79+(!be&&!ex&&!active&&i===0?19*(1-p):0));
  q.bar.visible=active||(!be&&(ex?f<.01:i>=2||i===1&&p>=.999));
  q.bar.position.copy(lower);q.bar.quaternion.setFromUnitVectors(V(0,0,1),upper.sub(lower).normalize())
 }
 if(!active)return;
 const val=v=>(Math.abs(v)<.05?0:v).toFixed(1)+'°';
 if($('finLive'))$('finLive').innerHTML='<div>模拟横滚 <b>'+val(roll)+'</b>　'+(imu?'IMU 正常':'IMU 故障·自动回中保护')+'</div><div style="color:#ffad6f">舵机指令 '+val(requested)+'　'+Math.trunc(500+(90+requested)/180*2000)+' μs</div><div style="color:#80baff">左舷鳍　'+val(sides[1].beta)+'</div><div style="color:#5cebd2">右舷鳍　'+val(sides[0].beta)+'</div>';
 $('clock').textContent=val(requested);
}
function neutral(){
 roll=rate=cmd=integral=prevErr=acc=clock=phase=0;t=.5;dirty=true
}
function tickFin(dt){
 if(!automatic){phase+=dt*1.05;t=.5+.5*Math.sin(phase);return}
 acc+=dt;
 while(acc>=.05){
  acc-=.05;clock+=.05;
  const e=-roll;
  if(imu){
   integral=limit(integral+e*.05,50);
   cmd=limit(2*e+.6*integral+.35*(e-prevErr)/.05,30);
   prevErr=e;
  }else cmd=0;
  const moment=(solveFin(cmd,-1).b-solveFin(cmd,1).b)/2;
  rate+=.05*((wave?42*Math.sin(clock*1.75):0)-1.8*roll-1.45*rate+1.45*moment);
  roll=limit(roll+rate*.05,24);
  t=.5+cmd/60;
 }
}
const isA6=()=> $('pcb').value==='A6';
function finPanel(){
 $('counter').textContent=isA6()?'FIN CONTROL  /  GPIO14 (J6)':'FIN CONTROL  /  GPIO18';
 $('caption').textContent=automatic?'横滚反馈 · 仿真':'前鳍联动';
 $('kicker').textContent=isA6()?'A6 J6 (GPIO14) / MG90S':'J_FIN   /   MG90S';
 $('list').innerHTML='<div class="row"><button id="manual">手动舵角</button><button id="pid">自动 PID</button></div><div id="finLive"></div><div class="row"><button id="center">回中</button><button id="tilt">施加倾斜</button><button id="sensor">模拟 MPU 故障</button></div><p><a href="FINS.md">查看装配尺寸与控制说明 ↗</a></p>';
 $('manual').classList.toggle('on',!automatic);$('pid').classList.toggle('on',automatic);
 $('sensor').hidden=$('tilt').hidden=!automatic;
 $('sensor').textContent=imu?'模拟 MPU 故障':'恢复 IMU';
 $('manual').onclick=()=>{automatic=false;imu=true;neutral();run=false;sync()};
 $('pid').onclick=()=>{automatic=true;imu=wave=run=true;neutral();sync()};
 $('center').onclick=()=>{neutral();run=false;sync()};
 $('tilt').onclick=()=>{neutral();wave=false;roll=12;run=true;sync()};
 $('sensor').onclick=()=>{imu=!imu;cmd=0;t=.5;wave=run=true;sync()};
 $('desc').textContent=automatic?'模拟横滚角 → PID → 舵机 → 两侧鳍片。目标 0°，每 50 ms 更新。点击模拟 MPU 故障可验证减摇鳍自动回中保护。':'拖动滑块，观察橙色双臂的两端一升一降。两根金色连杆分别推动半轴，左右鳍片反向偏转。';
 $('note').textContent=automatic?'仿真使用固件默认 PID 参数，MPU6050 掉线/卡死时固件立即回中减摇鳍并锁定推进电机。':'滑块控制舵机偏角 ±30°。下方分别显示实际几何鳍角。';
}

const stepsV3=[
['轴系与外挂舵架','先试装 Ø8 轴套与联轴器，再固定艉板舵架。两侧减摇鳍装在同一根横轴上。','推进轴倾角 8°。穿舱处需密封，空壳先检漏。'],
['电机与双舵机','先穿扎带再放电机。船艉舵机输出轴朝船艏，前鳍舵机输出轴朝船艉。回中后接连杆。','电机按 Ø25 × 50 mm 示意。核对尾盖及引线，手动检查舵臂全行程。'],
['固定 2S 电池','将绑带穿过平台下方两条通道，扣头移到侧面。电池引线从侧面引出，保持断开。','按 75 × 38 × 22 mm 验算。到 PCB 下表面有 9.8 mm，需扣除焊脚和绑带。'],
['安装载板','先在船外完成焊接和台架测试。LCD 排座朝船艏，电源端子朝线束固定耳。对准四个支柱，交叉紧固。','板框 100 × 80 mm，孔距 90 × 70 mm。板底 Z = 40 mm，剪短焊脚。'],
['模块与线束','核对驱动 VM 方向，插入主控和驱动板。升降压模块仅选 5 V 档。F1 两孔接外置带线保险座，固定线束。','线束只示意走向。两线电机用 J_MOTOR，六线用 J_MENC，二选一。舵机从左到右为地、5 V、信号。'],
['装屏与合盖','屏幕从盖内装入，接好排线，确认跳帽电压和屏幕相符。理顺线束后沿围堰落盖。','先用无窗盖和等重配重做检漏。装屏盖需另密封，不能靠打印件本身保证防水。']];

const stepsA6=[
['轴系与外挂舵架','复用 v3.1 船艉 10:16 外挂舵架与 v3.2 船艏差动减摇鳍，直接装入 A6 宽体主船壳。','转向舵机硬限位 ±34°（对应舵片 +20.2°~-20.7°），推进轴倾角 8°。'],
['电机与双舵机','船艉转向舵机接 A6 J7 (GPIO13)，船艏减摇鳍舵机接 J6 (GPIO14)。先用上位机舵机独立校准回中后再接连杆。','电机与双舵机座坐标与 v3.2 完全一致，先检查拉杆全行程无干涉。'],
['固定 2S 电池','将 2S 7.4V 锂电池扎带穿过底板通道固定，电池线接向 J1 端子（先保持断开）。','严禁接 3S 12V（超过 DRV8833 10.8V 耐压，固件 ≥9.6V 报警、≥10.5V 硬锁桨）。'],
['无孔载板与压板','将 100×100 mm 无孔 A6 载板垂直落入 4 组避让承托台与限位挡墙中，再锁紧 4 件板外 M3 压板 (pcb_a6_clamp)。','4 组压板避开全板 81 器件与 421 焊盘，左侧敞口为 J5 GY-521 悬伸预留完整净空。'],
['模块插装与线束','插入 U2 (ESP32-S3)、U3 (DRV8833)、U4 (XL63070 5V) 与左舷悬伸的 J5 (GY-521)。A6 已板载 F1 2410 贴片保险，无需外置保险线。','六线电机接 J8，两线接 J2，舵机排针均遵循左→右：GND / +5V_SERVO / SIG。'],
['装屏与宽体合盖','12864 屏固定在 25° 宽体仪表盖 (deck_lid_12864_a6) 内侧并接 J3 (5V 固定供电)，理顺线束后沿宽体围堰扣合。','试水检漏先使用 deck_lid_blank_a6 无窗盖；上电默认锁定电机，须显式解锁后推进。']];

const usbV3=[['隔离外部电源','断开电池、电机和舵机，拔掉 JP_5V、JP_SLP 和屏幕电源跳帽。','台架使用独立 USB 供电，禁止与外部 5 V 并接。'],['核对模块朝向','主控天线朝净空区，双 Type-C 朝板边。驱动左排首脚为 VM，逐针核对实际模块。','保持 USB 断开再插拔模块。此处展示安装位置，电源模块不参与 USB 供电。'],['USB 单独调试','连接开发板的 USB 转串口端，打开固件配置的串口监视器，检查启动日志。','以 TP4 为地，TP3 应约 3.3 V。未给升降压模块供电时，TP2 不应由 USB 反向供电。'],['断电切换','移除 USB 后再切换供电。先用限流电源验证 TP2 为 5 V，检查 TP5 低电平，断电后再配置跳帽。','核实电机额定电压和起动电流。拆桨、空载，逐个测试执行器。']];

const usbA6=[['拔掉 JP1 / JP2 跳帽','断开 J1 电池、J8/J2 电机与 J6/J7 舵机，拔掉 A6 板上的 JP1 (+5V 逻辑) 与 JP2 (DRV_SLP)。','防止 USB 与 U4 (XL63070) 5V 并接冲突，且物理切断 DRV8833 使能。'],['核对 A6 模块与方向','核对 U2 (ESP32-S3 双 Type-C 朝右舷)、U3 (DRV8833)、U4 (XL63070) 及左舷悬伸的 J5 (GY-521)。','A6 载板无安装孔，台架测试建议直接放入 pcb_fit_jig_a6 试装框固定。'],['USB 联机与舵机校准','接 U2 Type-C 打开上位机，确认电机默认处于锁定状态；可在不解锁电机前提下测试 MPU6050 保护与保存配置。','测量 TP3 (3.3V) 与 TP4/TP9 (GND)，确认 I2C (GPIO17/18) 正常在线。'],['2S 上电与空载解锁','拔掉 USB，插上 JP1/JP2，用限流电源从 J1 给 7.4V：先验 TP2 (+5V_LOGIC) 与 TP7 (+5V_SERVO≈5.0V)，再在上位机解锁电机与校准双舵。','舵机校准确认 ±34° / ±30° 无干涉后点击“保存参数”，掉电写入 ESP32 NVS。']];

let mode='explode',i=0,t=.5,run=false,speed=1,angle=-.38,elev=.59,zoom=1,cut=false,ghost=false,labs=true,vi=0,dirty=true,last=performance.now();
function data(){
 if(mode==='fins')return [['双臂差动减摇','','']];
 if(mode==='steer')return [['转向连杆 (±34° 硬限位)','橙色舵机臂向内伸出，金色连杆穿过艉板，推拉绿色舵轴臂。两根摇臂在轴的相反侧，所以转向相反。','拖动下方滑块（±34° 全行程），对应真实舵片偏角 +20.2° ~ -20.7°。']];
 return mode==='bench'?(isA6()?usbA6:usbV3):(isA6()?stepsA6:stepsV3);
}
function sync(){
 let a=data(),ex=mode==='explode';
 let d=ex?['整船分层'+(isA6()?' · Smart Boat A6':''),'拖动下方滑块控制各层间距，切换俯视或侧剖检查 100×100 无孔 A6 载板、4 件压板与 J5 悬伸净空。','船艉在左，船艏在右。可切换 A6 最终版 / B 混装 / A 全直插对比船壳与固定方式。']:a[i];
 if(!ex&&mode==='tour'&&i===5&&$('lid').selectedIndex)d=['安装无窗盖','确认侧面线束和扎带扣未高出围堰，沿裙边垂直放下无窗盖并固定。','检漏时使用等重配重，电池与电子件留在岸上。'];
 $('kicker').textContent=ex?'EXPLODED VIEW':(mode==='bench'?'BENCH':'ASSEMBLY')+'  /  0'+(i+1)+' — 0'+a.length;
 $('counter').textContent=ex?'01 — 06   /   '+$('pcb').value:mode==='bench'?'USB   /   '+$('pcb').value:'STEP 0'+(i+1)+'   /   06';
 $('heading').textContent=d[0];$('caption').textContent=ex?(isA6()?'Smart Boat A6 宽体船壳':'智能报警船'):mode==='bench'?'USB 台架测试':d[0];
 $('desc').textContent=d[1];$('note').textContent=d[2];
 $('list').innerHTML=a.map((s,k)=>'<button class="step '+(!ex&&k===i?'on':'')+'"><i>0'+(k+1)+'</i>'+((k===5&&$('lid').selectedIndex)?'安装无窗盖':s[0])+'</button>').join('');
 Array.from($('list').children).forEach((b,k)=>b.onclick=()=>go(ex?'tour':mode,k,true));
 let steer=mode==='steer';if(mode==='fins')finPanel();$('bar').disabled=mode==='fins'&&automatic;
 if(steer){
 $('list').innerHTML='<div id="live"></div><p>舵机轴偏离中线 26 mm，给推进轴系留出空间。舵轴仍在船体中线，A6 固件已同步锁定舵机臂硬限位 ±34°。</p><button id="center">回中</button>　<a href="STEERING.md">安装说明</a>';
 $('center').onclick=()=>{run=false;t=.5;phase=0;sync()};
 $('counter').textContent='STEERING  /  ±34° LIMIT';$('caption').textContent='船艉转向 (10:16)';$('kicker').textContent=isA6()?'A6 J7 (GPIO13) / 10 : 16':'LINKAGE   /   10 : 16';
 }
 for(let el of ['pcb','lid','prev','next','repeat'])$(el).hidden=steer||mode==='fins';
 for(let m of ['fins','steer','tour','explode','bench'])$(m).classList.toggle('on',m===mode);
 $('play').textContent=run?'Ⅱ 暂停':'▶ 播放';$('labels').classList.toggle('on',labs);$('xray').classList.toggle('on',ghost);$('xray').disabled=mode==='bench';$('lid').disabled=mode==='bench';
 $('pdf').href=isA6()?'A6_HULL.md':($('pcb').value==='A'?'../archive/v3.0/esp32_carrier_pcb_v30_dip/smart_boat_esp32_pcb.pdf':'../archive/v3.0/esp32_carrier_pcb_v30_smt/smart_boat_esp32_smt_pcb.pdf');
 $('pdf').textContent=isA6()?'A6 船壳与压板说明 ↗':'PCB 安装图 ↗';
 document.querySelectorAll('[data-v]').forEach(b=>b.classList.toggle('on',+b.dataset.v===vi));dirty=true
}
function reset(v=0){vi=v;[angle,elev]=[[-.38,.59],[0,1.57],[0,.02],[-1.28,.34]][v];if(mode==='fins'&&v===0){angle=-1.04;elev=.43}zoom=1;cut=v===2;sync()}
function go(m,n=0,auto=false){mode=m;i=n;t=m==='steer'?.5:m==='explode'?.55:0;run=auto;ghost=m==='steer';phase=0;if(m==='fins'){automatic=false;imu=true;neutral();ghost=true}reset(m==='bench'?1:0)}
const ease=u=>{u=Math.max(0,Math.min(1,u));return u*u*(3-2*u)};
let phase=0;function draw(){
 const w=view.clientWidth,h=view.clientHeight,ex=mode==='explode',be=mode==='bench',p=ease(t*1.35),f=ex?t:0,open=$('lid').selectedIndex===0,a6=isA6();
 guideV3.visible=!a6&&ex&&t>.05;guideV3.scale.z=f;guideV3.position.z=40*(1-f);
 guideA6.visible=a6&&ex&&t>.05;guideA6.scale.z=f;guideA6.position.z=41.5*(1-f);
 usbCableV3.visible=!a6&&be&&i>=2;usbCableV3.position.y=-34*(i===2?1-p:p);
 usbCableA6.visible=a6&&be&&i>=2;usbCableA6.position.y=-34*(i===2?1-p:p);
 fuse.A.visible=$('pcb').value==='A';fuse.B.visible=$('pcb').value==='B';
 stern.position.x=ex?-8*f:!be&&i===0?-30*(1-p):0;
 boards.A.visible=$('pcb').value==='A';boards.B.visible=$('pcb').value==='B';boards.A6.visible=a6;
 modulesV3.visible=!a6;modulesA6.visible=a6;
 harnessV3.visible=!be&&!a6;harnessA6.visible=!be&&a6;
 deckV3.visible=!a6&&open;blankV3.visible=!a6&&!open;
 deckA6.visible=a6&&open;blankA6.visible=a6&&!open;
 screen.visible=open;
 stage.forEach((s,k)=>{s.visible=be?k===4||k===5&&i>0:ex||k<=i+1;s.position.z=be?k===5&&i===1?35*(1-p):0:ex?[0,0,32,32,65,96,138][k]*f:k===i+1?[0,0,60,65,74,50,72][k]*(1-p):0});
 const steering=mode==='steer',fin=mode==='fins';
 finPose(fin,be,ex,f,p);
 if(fin)stage.forEach(k=>k.visible=false);
 grid.visible=!fin;

 section.visible=steering;
 hullV3.visible=!steering&&!a6;
 hullA6.visible=!steering&&a6;
 if(steering){for(let k=0;k<7;k++){stage[k].visible=k<=2;stage[k].position.z=0}stern.position.x=0}
 link.visible=steering||!fin&&!be&&(ex?f<.01:i>=2||i===1&&p>=.999);
 const a=steering?(t-.5)*68*Math.PI/180:0,[sx,sy,tx,ty,b]=pose(a);
 if(steering&&$('live'))$('live').innerHTML='<small>舵机臂　'+(a*180/Math.PI).toFixed(1)+'° (限位 ±34°)</small><p>连杆纵向位移　'+(sx-27).toFixed(1)+' mm</p><b style="color:#64ebcd">舵片　'+(b*180/Math.PI).toFixed(1)+'°</b>';
 const clip=cut?[new T.Plane(V(0,1,0),0)]:[];
 for(let o of [hullV3,hullA6,deckV3,deckA6,blankV3,blankA6,section,cradle]){let m=o.material;m.clippingPlanes=clip;m.transparent=ghost;m.depthWrite=!ghost;m.opacity=ghost?.24:1}
 let span=be?Math.max(150,145*w/h):Math.max(380,(ex?240+118*f:275)*w/h);
 if(steering)span=Math.max(162,141*w/h);if(fin)span=Math.max(194,130*w/h);let size=span/zoom,ht=size*h/w;
 cam.left=-size/2;cam.right=size/2;cam.top=ht/2;cam.bottom=-ht/2;cam.updateProjectionMatrix();
 let target=fin?V(172,0,30):steering?V(-4,9,29):V(105,0,be?49:40+f*61+(!be&&!ex&&i===5?20*(1-p):0));cam.up.set(0,0,1);cam.position.copy(target).addScaledVector(V(Math.sin(angle)*Math.cos(elev),-Math.cos(angle)*Math.cos(elev),Math.sin(elev)),620);cam.lookAt(target);r.render(scene,cam);
 let anchors;
 if(be){
  anchors=a6?(i===2?[[4,112,-14,54,'USB-C (U2)'],[4,58.6,23.1,43,'TP3 · 3V3'],[4,149.7,-46.6,43,'TP4 · GND']]:[[4,90.2,-10.2,45,'JP1 (+5V)'],[4,82.8,-1.8,45,'JP2 (SLP)'],[4,133,56.5,52,'J5 GY-521 悬伸']]):(i===2?[[4,113,-40,54,'USB 串口'],[4,90.5,34.5,42,'TP3 · 3V3']]:[[4,125,-34,43,'JP_5V'],[4,59,0,44,'JP_SLP'],[4,143,34,46,'屏幕电源']]);
 }else if(ex){
  anchors=a6?[[6,110,0,open?98:67,open?'A6 12864 仪表盖':'A6 无窗盖'],[5,133,56,54,'J5 GY-521 悬伸'],[4,49.5,43,48,'A6 无孔压板 ×4'],[3,122,0,31,'2S 电池'],[2,48,0,32,'推进电机']]:[[6,110,0,open?98:67,open?'12864 仪表盖':'无窗盖'],[5,104,6,54,'ESP32-S3'],[3,122,0,31,'2S 电池'],[2,48,0,32,'推进电机']];
 }else{
  anchors=(a6?[
   [[1,-32,0,51,'外挂舵架'],[1,172,-51,22,'减摇鳍']],
   [[2,46,0,33,'JGA25-370'],[2,172,0,55,'J6 减摇鳍舵机']],
   [[3,122,0,31,'2S · 7.4 V'],[0,82,-49.5,35,'线束固定耳']],
   [[4,49.5,43,48,'C1/C2 艉压板'],[4,160.5,27.5,48,'C3/C4 艏压板'],[4,142,10,47,'J3 12864排母']],
   [[5,106,33,54,'U2 ESP32-S3'],[5,133,56.5,53,'J5 GY-521 悬伸'],[5,71.5,1,53,'U3 DRV8833']],
   [[6,98,0,open?99:68,open?'A6 25° 仪表罩':'A6 无窗盖']]
  ]:[
   [[1,-32,0,51,'外挂舵架'],[1,172,-51,22,'减摇鳍']],
   [[2,46,0,33,'JGA25-370'],[2,172,0,55,'减摇鳍舵机']],
   [[3,122,0,31,'2S · 7.4 V'],[0,82,-43,35,'线束固定耳']],
   [[4,60,35,43,'M3 支柱'],[4,145,-10,45,'LCD 排座']],
   [[5,106,11,54,'ESP32-S3'],[5,69,0,53,'DRV8833'],[5,76,-44,37,'F1']],
   [[6,98,0,open?99:68,open?'25° 仪表罩':'无窗盖']]
  ])[i];
 }
 if(fin)anchors=[[0,166,0,55,'MG90S 双臂'],[0,172,64,23,'左舷鳍'],[0,172,-64,23,'右舷鳍']];
 if(steering)anchors=[[0,27,26,52,'舵机臂 (±34°)'],[0,-32,0,65,'舵轴臂 (10:16)'],[0,-2,16,54.5,'M2 连杆'],[0,-48,0,10,'方向舵片']];
 $('tags').replaceChildren();let used=[];
 if(labs)for(let [k,x,y,z,n] of anchors){let pt=(fin?bow.localToWorld(V(x,y,z)):V(x,y,z+stage[k].position.z)).project(cam),a=(pt.x+1)*w/2,b=(1-pt.y)*h/2-22;if(a<42||a>w-42||b<45||b>h-15||(b<104&&a<190)||used.some(([u,v])=>Math.abs(u-a)<105&&Math.abs(v-b)<40))continue;used.push([a,b]);let tag=document.createElement('div');tag.className='tag';tag.style.left=a+'px';tag.style.top=b+'px';tag.textContent=n;$('tags').append(tag)}
 $('bar').value=Math.round(1000*(ex?t:(i+t)/data().length));if(!fin)$('clock').textContent=steering?(b*180/Math.PI).toFixed(1)+'°':ex?Math.round(t*100)+'%':(i+1)+' / '+data().length;dirty=false
}
function frame(now){let dt=Math.min(.1,(now-last)/1000);last=now;if(run&&mode==='fins')tickFin(dt*speed);else if(run&&mode==='steer'){phase+=dt*speed*1.05;t=.5+.5*Math.sin(phase)}else if(run){t+=dt*speed/5;if(t>=1){t=1;if(mode!=='explode'&&i<data().length-1){i++;t=0}else run=false;sync()}}if(run||dirty)draw();requestAnimationFrame(frame)}
for(let m of ['fins','steer','tour','explode','bench'])$(m).onclick=()=>go(m,0,m!=='explode');
$('play').onclick=()=>{if(mode==='steer'||mode==='fins'){phase=Math.asin(2*t-1);run=!run;sync();return}if(t>=1){t=0;if(i===data().length-1)i=0}run=!run;sync()};
$('repeat').onclick=()=>{t=0;run=true;sync()};
$('next').onclick=()=>go(mode==='explode'?'tour':mode,mode==='explode'?0:(i+1)%data().length,true);
$('prev').onclick=()=>go(mode==='explode'?'tour':mode,mode==='explode'?5:(i+data().length-1)%data().length,true);
$('bar').oninput=e=>{run=false;let v=e.target.value/1000;if(mode==='explode'||mode==='steer'||mode==='fins')t=v;else{i=Math.min(data().length-1,Math.floor(v*data().length));t=v*data().length-i}sync()};
$('speed').onclick=()=>{speed=speed===1?1.5:speed===1.5?2:speed===2?.5:1;$('speed').textContent=speed+'×'};
$('pcb').onchange=$('lid').onchange=sync;$('labels').onclick=()=>{labs=!labs;sync()};$('xray').onclick=()=>{ghost=!ghost;sync()};
document.querySelectorAll('[data-v]').forEach(b=>b.onclick=()=>reset(+b.dataset.v));
let pts=new Map,dist=()=>{let [a,b]=pts.values();return Math.hypot(a[0]-b[0],a[1]-b[1])},scale=n=>{zoom=Math.min(3,Math.max(.65,zoom*n));dirty=true};
view.onpointerdown=e=>{view.setPointerCapture(e.pointerId);pts.set(e.pointerId,[e.clientX,e.clientY])};
view.onpointermove=e=>{let a=pts.get(e.pointerId);if(!a)return;let d=pts.size===2?dist():0;pts.set(e.pointerId,[e.clientX,e.clientY]);if(d)scale(dist()/d);else{angle-=(e.clientX-a[0])*.009;elev=Math.max(-1.4,Math.min(1.57,elev+(e.clientY-a[1])*.009));dirty=true}};
view.onpointerup=view.onpointercancel=e=>pts.delete(e.pointerId);view.onwheel=e=>{e.preventDefault();scale(Math.exp(-.001*e.deltaY))};view.ondblclick=()=>reset();
new ResizeObserver(()=>{r.setSize(view.clientWidth,view.clientHeight);dirty=true}).observe(view);
go('explode',0,false);requestAnimationFrame(frame);
 }catch(err){document.getElementById('view').innerHTML='<video controls playsinline style=width:100%;height:100% src=assembly_demo.mp4></video>';console.error(err)}</script></html>
"""


def main() -> None:
    html = DEMO_HTML.read_text(encoding="utf-8")
    lines = html.splitlines()

    # 1. 更新头部标题、版本徽标、PCB 下拉框（默认 A6 最终版）与页脚说明
    lines[0] = lines[0].replace("3D 装配手册 v3.2", "3D 装配手册 A6 / v3.2")
    lines[7] = lines[7].replace("<small>V3.2</small>", "<small>A6 · V3.2</small>")
    lines[8] = re.sub(
        r'<select id="pcb"[^>]*>.*?</select>',
        '<select id="pcb" aria-label="PCB">'
        '<option value="A6" selected>A6 · 最终版 (100×100 无孔)</option>'
        '<option value="B">B · v3.0 混装 (100×80)</option>'
        '<option value="A">A · v3.0 全直插 (100×80)</option>'
        "</select>",
        lines[8],
    )
    lines[11] = re.sub(
        r'<div class="foot">.*?</div>',
        '<div class="foot">默认同步 Smart Boat A6 最终装配版（100×100 无孔载板 + 4 件免支撑压板 + 宽体船壳），同时兼容 v3.0/v3.2 船壳与转向/减摇附件。<br>'
        '<a href="assembly_v3.pdf">v3.0 装配剖面图 ↗</a>　<a id="pdf" href="A6_HULL.md">A6 船壳与压板说明 ↗</a></div>',
        lines[11],
    )

    # 2. 解析并扩展 line 42 中的 const raw={...};
    raw_line = lines[41]
    prefix, body = raw_line.split("const raw=", 1)
    raw = json.loads(body.rstrip(";"))
    raw["hull_main_a6"] = stl_to_b64("hull_main_a6")
    raw["deck_lid_12864_a6"] = stl_to_b64("deck_lid_12864_a6")
    raw["deck_lid_blank_a6"] = stl_to_b64("deck_lid_blank_a6")
    raw["pcb_a6_clamp_installed"] = installed_clamps_b64()
    raw["A6"] = extract_a6_components()

    new_raw_line = f"{prefix}const raw={json.dumps(raw, separators=(',', ':'))};"
    updated = "\n".join(lines[:41] + [new_raw_line] + [NEW_APP_SCRIPT])
    DEMO_HTML.write_text(updated, encoding="utf-8")
    print(
        f"Updated {DEMO_HTML.name}: A6 comps={len(raw['A6'])}, "
        f"hull_main_a6={len(raw['hull_main_a6'])} b64, "
        f"clamps={len(raw['pcb_a6_clamp_installed'])} b64, total={len(updated)//1024} KB"
    )


if __name__ == "__main__":
    main()
