"""Refresh only Assembly.html embedded data. Tested with gerbonara 1.6.3, openpyxl 3.1.5, pymupdf 2.3."""
import base64
import json
import math
import zipfile
from pathlib import Path

import openpyxl
import pymupdf
from gerbonara import GerberFile

ROOT = Path(__file__).resolve().parent
C = ROOT / 'Closeout_UNVERIFIED'
z = zipfile.ZipFile(C / 'Gerber_Closeout_UNVERIFIED.zip')


def nets(side):
    data = json.loads((C / f'{side}_Netlist_Closeout.enet').read_bytes())
    return {v['props']['Designator']: {int(i): p['net'] for i, p in v['pinInfoMap'].items()}
            for v in data['components'].values()}


def holes(name):
    result = {}
    tools = {}
    for line in z.read('Drill_' + name + '.DRL').decode().splitlines():
        if line.startswith('T'):
            if 'C' in line:
                tools[line[:3]] = float(line[4:])
            else:
                tool = tools[line]
        if line.startswith('X'):
            x, y = map(float, line[1:].split('Y'))
            result[x, -y] = tool
    return result


def layer(svg):
    return 'data:image/svg+xml;base64,' + base64.b64encode(svg.encode()).decode()


m = nets('PCB')
assert m == nets('Schematic') and len(m) == 52
assert len({v for a in m.values() for v in a.values()} - {''}) == 45
assert sum(not v for a in m.values() for v in a.values()) == 31
bom = {}
for row in list(openpyxl.load_workbook(next(C.glob('*.xlsx'))).active.values)[1:]:
    if row[3]:
        for key in row[3].split(','):
            bom[key] = [row[i] or '' for i in (2, 4, 6, 8)]
assert set(bom) == {k for k in m if not k.startswith('TP')}
drills = holes('PTH_Through')
vias = holes('PTH_Through_Via')
mount = holes('NPTH_Through')
assert len(drills) == 223 and len(vias) == 9 and len(mount) == 4
assert set(mount) == {(x,y) for x in (5,95) for y in (5,75)}
probe = json.loads(z.read('FlyingProbeTesting.json'))
# Check position and rotation independently against the PCB document in EPRO2.
project = zipfile.ZipFile(next(C.glob('*.epro2')))
records = project.read(next(n for n in project.namelist() if n.endswith('.epru')))
centers, refs = {}, {}
pcb = False
for line in records.decode().splitlines():
    if not line.startswith('{') or '||' not in line:
        continue
    header, value = line.split('||', 1)
    header = json.loads(header)
    if header['type'] == 'DOCHEAD':
        pcb = json.loads(value[:-1])['docType'] == 'PCB'
    if pcb and header['type'] == 'COMPONENT':
        item = json.loads(value[:-1])
        centers[header['id']] = (item['x'], item['y'], item['angle'] % 360)
    if pcb and header['type'] == 'ATTR':
        attr = json.loads(value[:-1])
        if attr['key'] == 'Designator':
            refs[attr['value']] = attr['parentId']
assert refs.keys() == m.keys()
for _, ref, side, x, y, angle in probe['components']['rows']:
    if ref in m:
        assert side == 'T' and math.dist(centers[refs[ref]], (x, y, angle % 360)) < .001
schematic = pymupdf.open(next(C.glob('Schematic*.pdf')))
assert all(ref in schematic[0].get_text() for ref in m)
aliases = {'NET_13':'DRV_SLP_MCU','NET_14':'BUZZER_CTRL','NET_18':'LCD_SCLK_3V'}
pins = {}
extra = {}
for _, name, x, y, side, kind, net, _, shape, w, h, dia, *_ in probe['pins']['rows']:
    ref, num = name.rsplit('_',1)
    xy = (x*.0254, -y*.0254)
    pt = min(drills, key=lambda p: math.dist(p,xy))
    assert math.dist(pt,xy) < .0001 and abs(drills[pt]-dia*.0254) < .001
    if ref not in m:
        assert num == '999'
        extra[pt] = drills[pt]
        continue
    n = int(num)
    label = m[ref][n]
    assert (label == aliases.get(net,net) if label else net.startswith('NET_'))
    pin = [ref,n,*pt,drills[pt],label]
    assert pins.setdefault(name,pin) == pin
assert len(pins) == 206 and len(extra) == 8
assert {tuple(p[2:4]) for p in pins.values()} == drills.keys()-vias.keys()-extra.keys()
assert all({p[1] for p in pins.values() if p[0]==k} == set(m[k]) for k in m)
pdf = pymupdf.open(next(C.glob('PCB*.pdf')))
page = pdf[0]
# Locate the board outline from both horizontal edges of the 1:1 plot.
edges = [o['rect'] for o in page.get_drawings() if abs(o['rect'].width-100*72/25.4)<.01 and not o['rect'].height]
left, top = min(r.x0 for r in edges), min(r.y0 for r in edges)
assert abs(max(r.y0 for r in edges)-top-80*72/25.4)<.01
# White circular drill marks in the assembly plot are independent of the probe export.
marks = [((r.x0+r.x1)/2, (r.y0+r.y1)/2) for obj in page.get_drawings()
         if obj['fill'] == (1.,1.,1.) for r in [obj['rect']] if 1 < r.width < 5]
for ref, num, x, y, *_ in pins.values():
    assert min(math.dist((left+x*72/25.4, top+y*72/25.4), pt) for pt in marks) < .02, (ref,num)
labels = {}
for x,y,r,b,k,*_ in page.get_text('words'):
    if k in m:
        labels[k] = [round(t*25.4/72,3) for t in (x-left,y-top,r-left,b-top)]
assert set(labels)==set(m)
page.set_cropbox(pymupdf.Rect(left,top,left+100*72/25.4,top+80*72/25.4))
silk = GerberFile.from_string(z.read('Gerber_TopSilkscreenLayer.GTO').decode())
mask = GerberFile.from_string(z.read('Gerber_TopSolderMaskLayer.GTS').decode())
assert all(any(math.dist((o.x,-o.y),p[2:4])<.002 for o in mask.objects) for p in pins.values())
data = dict(pins=list(pins.values()),bom=bom,labels=labels,
            holes=[[*k,v] for k,v in (extra|vias|mount).items()],
            pdf=layer(page.get_svg_image()),silk=layer(str(silk.to_svg(
                force_bounds=((0,-80),(100,0)),fg='#f2fff9',bg='#124d48'))),
            mask=layer(str(mask.to_svg(force_bounds=((0,-80),(100,0)),fg='#e9b95d',bg='transparent'))))
out = ROOT/'Assembly.html'
text = out.read_text(encoding='utf8')
start = text.index('/*DATA*/')+8
end = text.index('/*END*/',start)
out.write_bytes((text[:start]+json.dumps(data, ensure_ascii=False, separators=(',',':'))+text[end:]).encode())
