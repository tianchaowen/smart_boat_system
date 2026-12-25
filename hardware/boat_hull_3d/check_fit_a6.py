"""Smart Boat A6 专用宽体船壳、无孔载板固定结构及双舵机全行程零干涉校验。

校验范围：
1. 5 件 A6 专用 STL 水密性、体积有效性、实体数量与流形状态；
2. 100x100mm 无孔 A6 载板 + J5 GY-521 悬伸包络的静止配合与垂直装入通道；
3. 4 件无孔压板 (pcb_a6_clamp.stl) 与 A6 全板 421 焊盘 / 关键器件本体封装的避让间距；
4. 4 组机内承托台与 A6 背面全直插焊盘引脚的零干涉；
5. 电池、电机、轴系、扎带槽、12864 液晶屏与 21mm 模块高度包络；
6. 复用 v3.1 船艉 10:16 转向 (-34..+34° 共 69 位) 与 v3.2 船艏差动减摇鳍 (-30..+30° 共 61 位) 全行程零干涉。
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import zipfile

import manifold3d as md
import numpy as np
import trimesh

M = md.Manifold
ROOT = Path(__file__).resolve().parent
A6_GERBER_ZIP = ROOT.parent / "esp32_carrier_pcb_a6" / "01_PCB打板" / "A6_Gerber.zip"

# 与 smart_boat_hull_a6.scad 严格一致的 4 颗板外 M3 压板螺柱坐标
A6_BOSSES = {
    "C1_SP": (49.5, 43.0),
    "C2_SS": (49.5, -44.5),
    "C3_BP": (160.5, 27.5),
    "C4_BS": (160.5, -42.5),
}


def load_stl(name: str, expected_solids: int = 1) -> md.Manifold:
    path = ROOT / f"{name}.stl"
    mesh = trimesh.load_mesh(path)
    obj = M(md.Mesh(np.array(mesh.vertices, dtype="f"), np.array(mesh.faces, dtype="uint32")))
    solids = len(obj.decompose())
    print(
        f"{name:22s} watertight={mesh.is_watertight} vol={mesh.volume * 0.001:6.2f} cm3 "
        f"solids={solids} size={np.round(mesh.extents, 2)} status={obj.status()}"
    )
    assert mesh.is_watertight and mesh.is_volume, f"{name} not watertight/volume"
    assert obj.status() == md.Error.NoError, f"{name} manifold status {obj.status()}"
    assert solids == expected_solids, f"{name} expected {expected_solids} solids, got {solids}"
    return obj


def box(x: float, y: float, z: float, dx: float, dy: float, dz: float) -> md.Manifold:
    return M.cube((dx, dy, dz), True).translate((x, y, z))


def cyl(x: float, y: float, z: float, h: float, d: float, ry: float = 0.0) -> md.Manifold:
    return M.cylinder(h, d / 2.0, quality=48).rotate((0, ry, 0)).translate((x, y, z))


def shaft(x: float, length: float, d: float) -> md.Manifold:
    return cyl(x, 0.0, 14.0 + (x - 12.0) * math.tan(math.radians(8.0)), length, d, 82.0)


def check_clear(label: str, a: md.Manifold, b: md.Manifold, errors: list[str]) -> None:
    inter = a ^ b
    if inter.status() != md.Error.NoError or inter.volume() > 1e-4:
        print(f"FAIL {label}: vol={inter.volume():.5f} bbox={np.round(inter.bounding_box(), 3)}")
        errors.append(label)
    else:
        print(f"OK   {label}")


def place_clamps_from_plate(clamp_plate: md.Manifold, z_install: float) -> tuple[md.Manifold, list[tuple[str, md.Manifold]]]:
    """将平放打印的 4 件套压板按几何顺序还原至装船坐标（z_install = PCB 顶面高度）。"""
    pieces = clamp_plate.decompose()
    # 按打印盘 (x_min, y_min) 识别 C1(0,0), C2(0,12), C3(24,0), C4(24,12)
    by_quad = {}
    for p in pieces:
        bb = p.bounding_box()
        cx, cy = 0.5 * (bb[0] + bb[3]), 0.5 * (bb[1] + bb[4])
        key = (cx > 20.0, cy > 10.0)
        by_quad[key] = p

    # 反向平移（严格对应 smart_boat_hull_a6.scad 中的 a6_clamps_print_plate）
    mapping = [
        ("C1_SP", by_quad[(False, False)], (45.5, 39.0, z_install)),
        ("C2_SS", by_quad[(False, True)],  (45.5, -48.5 - 12.0, z_install)),
        ("C3_BP", by_quad[(True, False)],  (148.0 - 24.0, 23.5, z_install)),
        ("C4_BS", by_quad[(True, True)],   (151.0 - 24.0, -46.5 - 12.0, z_install)),
    ]
    installed = []
    combined = None
    for name, piece, shift in mapping:
        moved = piece.translate(shift)
        installed.append((name, moved))
        combined = moved if combined is None else (combined + moved)
    assert combined is not None
    return combined, installed


def audit_a6_gerber_keepouts(clamps_installed: list[tuple[str, md.Manifold]], errors: list[str]) -> None:
    """使用 A6_Gerber.zip/FlyingProbeTesting.json 逐焊盘验证 4 件压板与器件本体间距。"""
    if not A6_GERBER_ZIP.exists():
        errors.append("missing A6_Gerber.zip")
        return
    with zipfile.ZipFile(A6_GERBER_ZIP) as zf:
        fp = json.loads(zf.read("FlyingProbeTesting.json").decode("utf-8"))
    pk = [k for k in fp["pins"].keys() if k != "fields"][0]
    pfields, pdata = fp["pins"]["fields"], fp["pins"][pk]
    mil = 0.0254

    pads = []
    for row in pdata:
        d = dict(zip(pfields, row))
        u = float(d["PIN_X"]) * mil + 1.016
        v = 0.508 - float(d["PIN_Y"]) * mil
        r = max(float(d["PAD_SIZEX"]), float(d["PAD_SIZEY"])) * mil / 2.0
        hole = float(d["HOLE_SIZE"]) * mil
        pads.append((d["PIN_NAME"], u - r, u + r, v - r, v + r, hole))

    extra_bodies = [
        ("BZ1_body", 85.5, 98.5, 73.2, 86.2),
        ("J3_body",  84.8, 89.0, 13.8, 66.2),
        ("J4_body",  95.0, 99.2,  0.8, 10.2),
        ("J5_body",  67.0, 89.0, -13.5, 4.8),
        ("Q2_body",   9.0, 17.4, 81.0, 87.8),
        ("F1_body",   2.2,  6.8, 74.2, 83.4),
        ("D2_body",  89.5, 95.1, 86.4, 88.6),
    ]

    # 1) 检查每个压板在 PCB 区域 (X=55..155, Y=-50..+50) 内的投影区与所有焊盘/器件本体的净距
    pcb_clip = box(105.0, 0.0, 43.4, 100.0, 100.0, 8.0)
    for cname, cm in clamps_installed:
        on_pcb = cm ^ pcb_clip
        bb = on_pcb.bounding_box()
        u0, u1 = bb[0] - 55.0, bb[3] - 55.0
        v0, v1 = 50.0 - bb[4], 50.0 - bb[1]
        best = (1e9, "")
        for pn, x0, x1, y0, y1, _ in pads:
            du = max(0.0, u0 - x1, x0 - u1)
            dv = max(0.0, v0 - y1, y0 - v1)
            dist = math.hypot(du, dv)
            if dist < best[0]:
                best = (dist, pn)
        for bn, x0, x1, y0, y1 in extra_bodies:
            du = max(0.0, u0 - x1, x0 - u1)
            dv = max(0.0, v0 - y1, y0 - v1)
            dist = math.hypot(du, dv)
            if dist < best[0]:
                best = (dist, bn)
        if best[0] < 1.2:
            print(f"FAIL clamp {cname} pad/body clearance={best[0]:.2f}mm ({best[1]})")
            errors.append(f"clamp_keepout_{cname}")
        else:
            print(f"OK   clamp {cname} on-PCB u=[{u0:.1f},{u1:.1f}] v=[{v0:.1f},{v1:.1f}] min_clear={best[0]:.2f}mm ({best[1]})")

    # 2) 检查船壳底部 4 组承托台在 PCB 区域下表面与所有直插引脚焊盘 (hole > 0) 零重叠
    ledges_uv = [
        ("L1_SP", 0.0, 11.0, 0.0, 13.0),
        ("L2_SS", 0.0, 9.0, 89.0, 100.0),
        ("L3_BP", 92.5, 100.0, 17.0, 29.0),
        ("L4_BS", 92.5, 100.0, 88.5, 100.0),
    ]
    for lname, u0, u1, v0, v1 in ledges_uv:
        best = (1e9, "")
        for pn, x0, x1, y0, y1, hole in pads:
            if hole <= 0:
                continue
            du = max(0.0, u0 - x1, x0 - u1)
            dv = max(0.0, v0 - y1, y0 - v1)
            dist = math.hypot(du, dv)
            if dist < best[0]:
                best = (dist, pn)
        if best[0] < 2.0:
            print(f"FAIL ledge {lname} TH-pin clearance={best[0]:.2f}mm ({best[1]})")
            errors.append(f"ledge_th_{lname}")
        else:
            print(f"OK   ledge {lname} TH-pin min_clear={best[0]:.2f}mm ({best[1]})")


def check_steering_on_a6(hull: md.Manifold, errors: list[str]) -> None:
    """复用 v3.1 转向件在 A6 船壳上验证 -34..+34° 共 69 个舵位零干涉。"""
    boot = load_stl("boot_seat").rotate((0, -90, 0)).translate((0, 16.7, 54.5))
    tiller = load_stl("rudder_tiller")
    pieces = sorted(load_stl("rudder_and_fins", 4).decompose(), key=lambda o: o.bounding_box()[0])
    blade = pieces[0].translate((-8, 0, -16))
    bracket = pieces[-1].translate((-130, 0, 34))
    fixed = hull + bracket + boot
    prop = M.cylinder(6, 15).rotate((0, 90, 0)).translate((-17, 0, 10.35))
    servo = box(22, 26, 31.5, 22.8, 12.1, 25)
    check_clear("A6 steering servo", servo, hull, errors)

    for a in range(-34, 35):
        rad = math.radians(a)
        x, y = 27.0 + 10.0 * math.sin(rad), 26.0 - 10.0 * math.cos(rad)
        d = math.hypot(x + 32.0, y)
        b = math.degrees(math.atan2(y, x + 32.0) - math.asin((d * d + 256.0 - 3481.0) / (32.0 * d)))
        u, v = -32.0 - 16.0 * math.sin(math.radians(b)), 16.0 * math.cos(math.radians(b))
        slope = math.degrees(math.atan2(y - v, x - u))
        rod = M.cylinder(59, 1, quality=24).rotate((0, 90, slope)).translate((u, v, 54.5))
        horn = M.batch_hull([cyl(27, 26, 49, 2, 6), cyl(x, y, 49, 2, 5)])
        arm = tiller.rotate((0, 0, b)).translate((-32, 0, 58))
        foil = blade.rotate((0, 0, b)).translate((-32, 0, 0))
        for lbl, obj, env in (
            (f"A6 steer foil {a}", foil, prop + bracket),
            (f"A6 steer arm {a}", arm, fixed),
            (f"A6 steer horn {a}", horn, fixed + servo),
            (f"A6 steer rod {a}", rod, fixed + arm + horn + servo),
        ):
            q = obj ^ env
            if q.status() != md.Error.NoError or q.volume() > 1e-4:
                print(f"FAIL {lbl}: vol={q.volume():.5f}")
                errors.append(lbl)
                return
    print("OK   A6 steering 69 positions (-34..+34 deg) zero interference")


def check_fins_on_a6(hull: md.Manifold, lids: md.Manifold, clamps: md.Manifold, errors: list[str]) -> None:
    """复用 v3.2 船艏差动减摇鳍件在 A6 船壳上验证 -30..+30° 共 61 个舵位零干涉。"""
    arm = load_stl("fin_crank")
    fins = sorted(load_stl("rudder_and_fins", 4).decompose(), key=lambda q: q.bounding_box()[0])[1:3]
    servo = box(180, 0, 42.4, 24, 12.1, 22.8) + box(176, 0, 42.4, 2, 12.1, 33)
    check_clear("A6 fin servo and ears", servo, hull + lids, errors)
    for x in (181.25, 187.75):
        check_clear(f"A6 fin strap {x}", box(x, 0, 27.5, 3, 22, 2), hull, errors)

    pcb_stack = box(105, 0, 51.0, 100, 100, 22)
    bat = box(122, 0, 19.2, 75, 38, 22)
    fixed = hull + lids + clamps + servo + pcb_stack + bat

    for k in (-1, 1):
        shaft_fin = M.cylinder(67, 1.5, quality=36).rotate((-90 * k, 0, 0)).translate((172, 3 * k, 22))
        check_clear(f"A6 fin shaft {k:+d}", shaft_fin, hull + servo, errors)

    for cmd in range(-30, 31):
        a = math.radians(-cmd)
        horn = box(0, 0, 0, 2, 20, 4).rotate((-cmd, 0, 0)).translate((165, 0, 48))
        q = horn ^ fixed
        if q.status() != md.Error.NoError or q.volume() > 1e-4:
            print(f"FAIL A6 fin horn {cmd}: vol={q.volume():.5f}")
            errors.append(f"A6_fin_horn_{cmd}")
            return
        for k, blade, offset in zip((-1, 1), fins, (51, 86)):
            top = np.array([161.5, k * 8 * math.cos(a), 48 + k * 8 * math.sin(a)])
            lo, hi = -45.0, 45.0
            for _ in range(32):
                b = 0.5 * (lo + hi)
                tip = np.array([172 - 8 * math.cos(math.radians(b)), 10 * k, 22 + 8 * math.sin(math.radians(b))])
                if float(np.linalg.norm(top - tip) ** 2) > 686.25:
                    lo = b
                else:
                    hi = b
            fin = blade.translate((-offset, 0, 0)).rotate((90 * k, b, 0)).translate((172, k * 79, 22))
            crank = arm.rotate((-90 * k, b, 0)).translate((172, k * 3, 22))
            rod = M.batch_hull([M.sphere(1.6, 16).translate(pt) for pt in (top, tip)])
            for pt in (top, tip):
                rod = rod + M.sphere(2.25, 20).translate(pt)
            for lbl, obj, env in (
                (f"A6 fin blade {cmd} {k}", fin, fixed),
                (f"A6 fin crank {cmd} {k}", crank, fixed),
                (f"A6 fin rod {cmd} {k}", rod, fixed + horn + crank),
            ):
                inter = obj ^ env
                if inter.status() != md.Error.NoError or inter.volume() > 1e-4:
                    print(f"FAIL {lbl}: vol={inter.volume():.5f} bbox={np.round(inter.bounding_box(), 2)}")
                    errors.append(lbl)
                    return
    print("OK   A6 bow fins 61 positions (-30..+30 deg) zero interference")


def main() -> None:
    errors: list[str] = []
    h = load_stl("hull_main_a6", 1)
    l = load_stl("deck_lid_12864_a6", 1)
    b = load_stl("deck_lid_blank_a6", 1)
    clamp_plate = load_stl("pcb_a6_clamp", 4)
    jig = load_stl("pcb_fit_jig_a6", 1)

    clamps_hull, clamps_list = place_clamps_from_plate(clamp_plate, z_install=41.65)
    clamps_jig, _ = place_clamps_from_plate(clamp_plate, z_install=9.65)

    # A6 100x100x1.6 PCB + J5 GY-521 悬伸包络 (X=122.5..143.5, Y=50..63.5, Z=41.8..50)
    pcb = box(105.0, 0.0, 40.8, 100.0, 100.0, 1.6)
    j5_overhang = box(133.0, 56.75, 45.9, 21.0, 13.5, 8.2)
    bat = box(122.0, 0.0, 19.2, 75.0, 38.0, 22.0)
    motor = shaft(30.0, 50.0, 25.0)

    check_clear("hull vs lid_12864_a6", h, l, errors)
    check_clear("hull vs lid_blank_a6", h, b, errors)
    check_clear("A6 100x100 PCB vs hull", pcb, h, errors)
    check_clear("A6 J5 GY-521 overhang vs hull", j5_overhang, h, errors)
    check_clear("A6 4 clamps vs hull", clamps_hull, h, errors)
    check_clear("A6 4 clamps vs lids", clamps_hull, l + b, errors)
    check_clear("A6 4 clamps vs PCB top (0.05mm gap)", clamps_hull, pcb, errors)
    check_clear("battery vs hull", bat, h, errors)
    check_clear("motor vs hull+bat+pcb", motor, h + bat + pcb, errors)
    check_clear("coupler vs hull", shaft(14.0, 15.0, 11.0), h, errors)
    check_clear("shaft tube vs hull", shaft(-4.0, 17.0, 8.0), h, errors)

    # 垂直装入通道测试（A6 100x100 + J5 GY-521 悬伸整体垂直落舱）
    check_clear("A6 PCB vertical insertion", box(105.0, 0.0, 60.0, 100.0, 100.0, 40.0), h, errors)
    check_clear("A6 J5 overhang vertical insertion", box(133.0, 56.75, 62.0, 21.0, 13.5, 40.0), h, errors)
    check_clear("motor vertical insertion", M.batch_hull([motor, motor.translate((0, 0, 60))]), h, errors)
    check_clear("battery vertical insertion", box(122.0, 0.0, 38.2, 75.0, 38.0, 60.0), h, errors)
    check_clear("motor wire space", box(82.8, 0.0, 24.0, 3.0, 16.0, 9.0), h + pcb + bat + motor, errors)

    # 板外 4 颗 M3 压板螺柱底孔验算
    for name, (bx, by) in A6_BOSSES.items():
        check_clear(f"boss pilot {name}", cyl(bx, by, 30.8, 11.0, 2.7), h, errors)

    # 扎带孔与线束锚点验算
    for x in (73.0, 91.0):
        check_clear(f"harness anchor {x}", box(x, -49.5, 30.0, 4.0, 6.0, 2.5), h, errors)
    for x in (98.0, 146.0):
        check_clear(f"battery strap {x}", box(x, 0.0, 7.35, 5.0, 46.0, 1.4), h, errors)
    for x in (50.0, 62.0):
        check_clear(f"motor tie {x}", box(x, 0.0, 4.7, 4.0, 36.0, 2.1), h + motor, errors)

    # 21mm 模块高度包络与 12864 液晶屏净空
    stack = box(105.0, 0.0, 52.1, 100.0, 100.0, 21.0)
    check_clear("A6 module envelope 21mm vs hull+lids", stack, h + l + b, errors)
    check_clear("A6 J5 overhang vs lids", j5_overhang, l + b, errors)
    lcd = box(0.0, 0.0, -8.0, 70.0, 93.0, 15.8).rotate((0, 25, 0)).translate((98.0, 0.0, 97.0))
    check_clear("12864 LCD envelope vs hull+lid+stack", lcd, h + l + stack, errors)

    # 试装框 (pcb_fit_jig_a6) 与 A6 PCB + 4 压板配合验算
    pcb_jig_box = box(105.0, 0.0, 8.8, 100.0, 100.0, 1.6)
    j5_jig_box = box(133.0, 56.75, 13.9, 21.0, 13.5, 8.2)
    check_clear("jig_a6 vs A6 PCB", pcb_jig_box, jig, errors)
    check_clear("jig_a6 vs J5 overhang", j5_jig_box, jig, errors)
    check_clear("jig_a6 vs 4 clamps", clamps_jig, jig, errors)

    # 421 焊盘与器件本体净距审计
    audit_a6_gerber_keepouts(clamps_list, errors)

    # 双舵机全行程干涉校验
    check_steering_on_a6(h, errors)
    check_fins_on_a6(h, l + b, clamps_hull, errors)

    print("\nA6 check failures:", errors)
    if errors:
        raise SystemExit(1)
    print("ALL SMART BOAT A6 HULL & CLAMP CHECKS PASSED!")


if __name__ == "__main__":
    main()
