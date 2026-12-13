"""Check the six exported v3.0 meshes against nominal component envelopes."""
from pathlib import Path
import math
import trimesh
import numpy as np
import manifold3d as md
M = md.Manifold
p = Path(__file__).resolve().parent
parts = {}
errors = []
for name in ('deck_lid_12864', 'deck_lid_blank', 'hull_main', 'pcb_fit_jig', 'rudder_and_fins', 'test_stern_fit'):
    stl = p / (name + '.stl')
    m = trimesh.load_mesh(stl)
    obj = M(md.Mesh(np.array(m.vertices, dtype='f'), np.array(m.faces, dtype='uint32')))
    n = len(obj.decompose())
    print(stl.stem, 'watertight=', m.is_watertight, 'vol cm3', round(m.volume * 0.001, 3), 'solids', n, 'size', np.round(m.extents, 2), obj.status())
    if not (m.is_watertight and m.is_volume and (n == (4 if stl.stem == 'rudder_and_fins' else 1))):
        errors.append(stl.name)
    parts[stl.stem] = obj
h = parts['hull_main']
l = parts['deck_lid_12864']
b = parts['deck_lid_blank']

def box(x, y, z, a, d, c):
    return M.cube((a, d, c), True).translate((x, y, z))

def cyl(x, y, z, a, d, r=0):
    return M.cylinder(a, d / 2, quality=72).rotate((0, r, 0)).translate((x, y, z))

def shaft(x, a, d):
    return cyl(x, 0, 14 + (x - 12) * math.tan(math.radians(8)), a, d, 82)

def chk(label, a, b):
    o = a ^ b
    if o.status() != md.Error.NoError or o.volume() > 0.0001:
        print('FAIL', label, round(o.volume(), 4), np.round(o.bounding_box(), 3))
        errors.append(label)
    else:
        print('OK', label)

# Assembly coordinates in mm. Nominal motor body starts at X=30.
pcb = box(105, 0, 40.8, 100, 80, 1.6)
bat = box(122, 0, 19.2, 75, 38, 22)
motor = shaft(30, 50, 25)
chk('lid', h, l)
chk('blank', h, b)
chk('pcb', pcb, h)
chk('battery', bat, h)
chk('motor', motor, h + bat + pcb)
chk('coupler', shaft(14, 15, 11), h)
chk('tube', shaft(-4, 17, 8), h)
chk('PCB vertical insertion', box(105, 0, 60, 100, 80, 40), h)
chk('motor vertical insertion', M.batch_hull([motor, motor.translate((0, 0, 60))]), h)
chk('battery vertical insertion', box(122, 0, 38.2, 75, 38, 60), h)
chk('motor wire space', box(82.8, 0, 24, 3, 16, 9), h + pcb + bat + motor)
for x in (73, 91):
    chk('harness %d' % x, box(x, -43.5, 30, 4, 6, 2.5), h)
for i in (60, 150):
    for y in (-35, 35):
        chk('pilot%d %d' % (i, y), cyl(i, y, 30.2, 11, 2.7), h)

# Test the free strap passages with rectangular gauges.
for x in (98, 146):
    chk('strap %d' % x, box(x, 0, 7.35, 5, 46, 1.4), h)
for x in (50, 62):
    chk('motor tie %d' % x, box(x, 0, 4.7, 4, 36, 2.1), h + motor)
stack = box(105, 0, 52.1, 100, 80, 21)
chk('module envelope 21mm', stack, h + l + b)
chk('rudder servo', box(22, 26, 29.5, 22.8, 12.1, 21), h)
chk('fin servo', box(172, 0, 37.5, 12.1, 22.8, 21), h)
lcd = box(0, 0, -8, 70, 93, 15.8).rotate((0, 25, 0)).translate((98, 0, 97))
chk('LCD envelope', lcd, h + l + stack)
chk('frame fit', box(105, 0, 8.8, 100, 80, 1.6), parts['pcb_fit_jig'])
print('check failures:', errors)
if errors:
    raise SystemExit(1)
