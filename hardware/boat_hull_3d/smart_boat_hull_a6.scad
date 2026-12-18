// ============================================================================
// 智能报警船体系统 —— Smart Boat A6 专用宽体 3D 打印船壳与无孔载板固定结构
// (OpenSCAD 参数化源码 A6-v1.0)
//
// 设计基准：
//   - Smart Boat A6 最终装配版 (100x100x1.6mm, 0 颗安装孔, J5 GY-521 向左舷 +Y 悬伸 ~13.5mm)
//   - 完整复用 v3.1 船艉 10:16 外挂转向系统 (±34° 无干涉) 与 v3.2 船艏差动减摇鳍 (±30° 无干涉)
//   - 4 组避让全板 81 器件/421 焊盘的机内 L 型承托台 + 4 颗板外 M3 压板螺柱 + 4 件免支撑平打压板
//
// 导出部件选择 (通过命令行 -D 'PART="hull_a6"' 切换)：
//   "hull_a6"     : A6 专用宽体主船壳 (240x160x65mm，含无孔载板承托台与板外 M3 压板螺柱)
//   "clamp_a6"    : 无孔载板 4 件套平放免支撑压板 (C1 艉左 / C2 艉右 / C3 艏左 / C4 艏右)
//   "jig_a6"      : A6 无孔载板与 4 件压板低耗材试装框（打印主壳前先验证 100x100 配合与器件避让）
//   "lid_a6"      : A6 宽体防溅裙边盖 + 25° 倾斜 12864 液晶仪表台
//   "blank_a6"    : A6 宽体无开窗试水盖
//   "assembly_a6" : A6 整船装配预览（用于视觉核验，不直接打印）
// ============================================================================

PART = "assembly_a6";
$fn = 48;

// ---------------- 全局关键尺寸参数 (单位: mm) ----------------
HULL_LEN   = 240.0;
HULL_BEAM  = 160.0;  // 中段宽体 (half_deck=80)，容纳 100x100 A6 载板 + J5 GY-521 左舷悬伸
HULL_H     = 60.0;   // 主甲板高度（含 5mm 挡水围堰总高 65mm）
WALL       = 3.0;    // 船壳壁厚（下水前需做独立检漏）
COAMING_H  = 5.0;    // 甲板挡水围堰高度
FIT_CLEAR  = 0.35;   // 3D 打印盖板配合间隙

// A6 载板坐标基准（100x100x1.6mm, 0 孔：X = 55..155, Y = -50..+50, Z = 40.0..41.6）
PCB_CX     = 105.0;
PCB_W      = 100.0;
PCB_D      = 100.0;
PCB_T      = 1.6;
PCB_Z      = 40.0;   // PCB 下表面，舱盖内顶 Z=65（保留 23.4mm 顶部净空）
PCB_GAP    = 0.35;   // 无孔限位兜单边打印间隙
PCB_PILOT  = 2.8;    // M3 自攻底孔
CLAMP_T    = 3.6;    // 压板厚度
CLAMP_HOLE = 3.4;    // 压板 M3 过孔

// 电池、电机、12864 屏参数（与 v3.2 保持兼容）
BAT_X      = 122.0;
BAT_Z      = 8.2;
BAT_SIZE   = [75, 38, 22];
MOTOR_LEN  = 50.0;
LCD_HX     = 65.0;
LCD_HY     = 88.0;
LCD_ANG    = 25.0;
assert(PCB_Z >= BAT_Z + BAT_SIZE.z + 5);
assert(PCB_Z <= HULL_H + COAMING_H - 23);

// 轴系与舵桨参数（100% 复用 v3.1/v3.2 船艉转向与船艏减摇鳍附件！）
SHAFT_X0   = 12.0;
SHAFT_Z0   = 14.0;
SHAFT_ANG  = 8.0;
MOTOR_X    = 52.0;
MOTOR_DIA  = 25.6;
RUDDER_X   = -32.0;
RUDDER_Y   = 0.0;
BRKT_Z     = 42.0;
BRKT_MY    = 14.0;

// 4 颗板外 M3 压板螺柱坐标（严格位于 100x100 载板轮廓 X=[55,155], Y=[-50,+50] 外侧，且避开电池与双舵机连杆）
BOSS_SP = [49.5,  43.0];  // C1 艉左舷 (避开舵机座 X<=39, Y<=35)
BOSS_SS = [49.5, -44.5];  // C2 艉右舷 (避开电机与 F1/Q2)
BOSS_BP = [160.5, 27.5];  // C3 艏左舷 (避开电池 |Y|<=19 与减摇鳍连杆 |Y|<=12.5)
BOSS_BS = [160.5,-42.5];  // C4 艏右舷 (避开电池、减摇鳍轴座与 D2/TP4/TP9)

// ---------------- A6 专用 4 段宽体深 V 放样 ----------------
module station_slice(x, half_keel, half_chine, chine_z, half_deck, deck_z, z_bot = 0) {
    translate([x, 0, 0])
    rotate([90, 0, 90])
    linear_extrude(height = 0.2, center = true)
    polygon(points = [
        [-half_keel,  z_bot],
        [ half_keel,  z_bot],
        [ half_chine, chine_z],
        [ half_deck,  deck_z],
        [-half_deck,  deck_z],
        [-half_chine, chine_z]
    ]);
}

module hull_outer_solid_a6(inset = 0, z_lift = 0) {
    t = inset;
    // 段 1: 船艉 -> 宽体主电子舱段 (X = 0 .. 144，容纳 100x100 A6 + J5 GY-521 左舷悬伸至 Y=+63.5)
    hull() {
        station_slice(0.1 + t, max(2, 22 - t), max(4, 50 - t), 22, max(6, 76 - t), HULL_H, z_lift);
        station_slice(144,     max(2, 22 - t), max(4, 54 - t), 22, max(6, 80 - t), HULL_H, z_lift);
    }
    // 段 2: 收腰过渡段 (X = 144 .. 153，在船艏减摇鳍尾缘 X=153.1 前收拢至安全包络)
    hull() {
        station_slice(144,     max(2, 22 - t), max(4, 54 - t), 22, max(6, 80 - t), HULL_H, z_lift);
        station_slice(153,     max(2, 21 - t), max(4, 45 - t), 22, max(6, 72 - t), HULL_H, z_lift);
    }
    // 段 3: 船艏减摇鳍段 (X = 153 .. 205，与 v3.2 减摇鳍片 |Y|=57..79 全行程零干涉)
    hull() {
        station_slice(153,     max(2, 21 - t), max(4, 45 - t), 22, max(6, 72 - t), HULL_H, z_lift);
        station_slice(205,     max(1, 10 - t), max(3, 28 - t), 28, max(5, 38 - t), HULL_H + 2, 8 + z_lift);
    }
    // 段 4: 尖艏破浪段 (X = 205 .. 240)
    hull() {
        station_slice(205,     max(1, 10 - t), max(3, 28 - t), 28, max(5, 38 - t), HULL_H + 2, 8 + z_lift);
        station_slice(HULL_LEN - t - 0.1, 1.5, 2.5,            36, 3.5,            HULL_H + 5, 28 + z_lift);
    }
}

// A6 宽体舱口轮廓（中段开至 Y=±66mm，允许 100x100 A6 载板携 J5 GY-521 垂直直落装入）
module hatch_footprint_a6(expand = 0) {
    offset(r = expand)
    hull() {
        translate([20,  -56]) circle(r = 5);
        translate([20,   56]) circle(r = 5);
        translate([144, -61]) circle(r = 5);
        translate([144,  61]) circle(r = 5);
        translate([156, -54]) circle(r = 5);
        translate([156,  54]) circle(r = 5);
        translate([188, -26]) circle(r = 5);
        translate([188,  26]) circle(r = 5);
    }
}

// ---------------- A6 无孔载板机内承托兜 + 板外 M3 压板螺柱 ----------------
module a6_boss_positions() {
    for (p = [BOSS_SP, BOSS_SS, BOSS_BP, BOSS_BS])
        translate([p[0], p[1], 0]) children();
}

module a6_pcb_cradle_solid(z_floor = WALL - 0.5, z_pcb = PCB_Z) {
    xL = PCB_CX - PCB_W/2 - PCB_GAP;  // 54.65
    xR = PCB_CX + PCB_W/2 + PCB_GAP;  // 155.35
    yB = -PCB_D/2 - PCB_GAP;          // -50.35
    yT =  PCB_D/2 + PCB_GAP;          // +50.35
    w_rim = 2.8;
    h_rim = 4.2; // 限位挡墙高度 Z = z_pcb .. z_pcb + 4.2（包覆 1.6mm 板厚并防压板旋转）

    // 1. 四角无插件区承托台（顶面严格齐平 z_pcb = 40.0，底面避开电池与电机通道）
    // L1: 艉左舷 (u=0..11, v=0..13 -> X=54.65..66, Y=+37..+50.35)
    translate([xL, 37.0, z_floor]) cube([66.0 - xL, yT - 37.0, z_pcb - z_floor]);
    // L2: 艉右舷 (u=0..9, v=89..100 -> X=54.65..64, Y=-50.35..-39)
    translate([xL, yB, z_floor])   cube([64.0 - xL, -39.0 - yB, z_pcb - z_floor]);
    // L3: 艏左舷 (u=94..100, v=17..29 -> X=149.0..155.35, Y=+21..+33，避开 X=146 电池扎带槽)
    translate([149.0, 21.0, z_floor]) cube([xR - 149.0, 12.0, z_pcb - z_floor]);
    // L4: 艏右舷 (u=92.5..100, v=88.5..100 -> X=147.5..155.35, Y=-50.35..-38.5)
    translate([147.5, yB, z_floor])   cube([xR - 147.5, -38.5 - yB, z_pcb - z_floor]);

    // 2. 四角 L 型平面定位挡墙（完全避让压板通道与 J5 GY-521 左舷悬伸区 X=122..144, Y>+50）
    // 艉左舷外挡墙 (+Y 边与 -X 上侧防转耳)
    translate([xL - w_rim, yT, z_floor])      cube([66.0 - xL + w_rim, w_rim, z_pcb - z_floor + h_rim]);
    translate([xL - w_rim, 47.6, z_floor])    cube([w_rim, yT - 47.6, z_pcb - z_floor + h_rim]);
    // 艉右舷外挡墙 (-Y 边与 -X 下侧防转耳)
    translate([xL - w_rim, yB - w_rim, z_floor]) cube([64.0 - xL + w_rim, w_rim, z_pcb - z_floor + h_rim]);
    translate([xL - w_rim, yB, z_floor])         cube([w_rim, -49.0 - yB, z_pcb - z_floor + h_rim]);
    // 艏左舷防转定位墙 (+X 边在压板北侧 Y=32.1..37.0)
    translate([xR, 32.1, z_floor])            cube([w_rim, 4.9, z_pcb - z_floor + h_rim]);
    // 艏右舷外挡墙 (-Y 边与 +X 下侧防转耳)
    translate([147.5, yB - w_rim, z_floor])   cube([xR - 147.5 + w_rim, w_rim, z_pcb - z_floor + h_rim]);
    translate([xR, yB, z_floor])              cube([w_rim, -47.2 - yB, z_pcb - z_floor + h_rim]);

    // 3. 四颗板外 M3 压板螺柱（顶面 Z = z_pcb + 1.5mm，提供 0.1mm 压紧预紧力）
    a6_boss_positions() translate([0, 0, z_floor]) {
        cylinder(h = (z_pcb + PCB_T - 0.1) - z_floor, d = 8.8);
        cylinder(h = min(16.0, z_pcb - z_floor), d1 = 13.2, d2 = 8.8);
    }
    // 将螺柱与相邻承托台连成一体防折断（顶面严格低于 z_pcb = 40.0）
    translate([BOSS_SP[0], 39.0, z_floor]) cube([xL - BOSS_SP[0] + 1.0, 8.0, z_pcb - z_floor]);
    translate([BOSS_SS[0], -48.5, z_floor]) cube([xL - BOSS_SS[0] + 1.0, 8.0, z_pcb - z_floor]);
    translate([xR - 1.0, 23.5, z_floor])   cube([BOSS_BP[0] - xR + 1.0, 8.0, z_pcb - z_floor]);
    translate([xR - 1.0, -46.5, z_floor])  cube([BOSS_BS[0] - xR + 1.0, 8.0, z_pcb - z_floor]);
}

module a6_boss_pilots(z_pcb = PCB_Z) {
    a6_boss_positions()
        translate([0, 0, z_pcb + PCB_T - 11.2])
        cylinder(h = 12.2, d = PCB_PILOT);
}

// ---------------- 无孔载板 4 件套免支撑平打压板 ----------------
// 压板底面严格位于 z=0（装船位于 Z = PCB_Z + PCB_T = 41.6mm，零悬垂平放打印）
module a6_clamp_c1_installed(z0 = PCB_Z + PCB_T) {
    // C1 艉左舷: 压在 u=0..8.0, v=3.0..11.0 (距离最近焊盘 TP3 > 12mm)
    difference() {
        translate([45.5, 39.0, z0]) cube([17.5, 8.0, CLAMP_T]);
        translate([BOSS_SP[0], BOSS_SP[1], z0 - 1]) cylinder(h = CLAMP_T + 2, d = CLAMP_HOLE);
    }
}
module a6_clamp_c2_installed(z0 = PCB_Z + PCB_T) {
    // C2 艉右舷: 压在 u=0..6.5, v=90.5..98.5 (避开 F1 与 Q2 > 3.4mm)
    difference() {
        translate([45.5, -48.5, z0]) cube([16.0, 8.0, CLAMP_T]);
        translate([BOSS_SS[0], BOSS_SS[1], z0 - 1]) cylinder(h = CLAMP_T + 2, d = CLAMP_HOLE);
    }
}
module a6_clamp_c3_installed(z0 = PCB_Z + PCB_T) {
    // C3 艏左舷: 压在 u=93.0..100.0, v=18.5..26.5 (避开 J3 排母 > 4.0mm，避开 R12/J4 > 5mm)
    difference() {
        translate([148.0, 23.5, z0]) cube([16.5, 8.0, CLAMP_T]);
        translate([BOSS_BP[0], BOSS_BP[1], z0 - 1]) cylinder(h = CLAMP_T + 2, d = CLAMP_HOLE);
    }
}
module a6_clamp_c4_installed(z0 = PCB_Z + PCB_T) {
    // C4 艏右舷: 螺柱端 8mm 宽包覆 M3 过孔，压指收窄至 4.8mm (u=96.0..100, v=90.0..94.8，避开 D2/TP4/TP9 > 1.5mm)
    difference() {
        union() {
            translate([156.2, -46.5, z0]) cube([8.3, 8.0, CLAMP_T]);
            translate([151.0, -44.8, z0]) cube([6.0, 4.8, CLAMP_T]);
        }
        translate([BOSS_BS[0], BOSS_BS[1], z0 - 1]) cylinder(h = CLAMP_T + 2, d = CLAMP_HOLE);
    }
}

module a6_clamps_installed(z0 = PCB_Z + PCB_T) {
    a6_clamp_c1_installed(z0);
    a6_clamp_c2_installed(z0);
    a6_clamp_c3_installed(z0);
    a6_clamp_c4_installed(z0);
}

// 平放排布用于一键打印的 4 件套压板 (pcb_a6_clamp.stl)
module a6_clamps_print_plate() {
    translate([-45.5,  -39.0, 0])          a6_clamp_c1_installed(0);
    translate([-45.5,   48.5 + 12.0, 0])   a6_clamp_c2_installed(0);
    translate([-148.0 + 24.0, -23.5, 0])   a6_clamp_c3_installed(0);
    translate([-151.0 + 24.0,  46.5 + 12.0, 0]) a6_clamp_c4_installed(0);
}

// ---------------- A6 低耗材试装框 (pcb_fit_jig_a6.stl) ----------------
module pcb_jig_a6() {
    z_pcb = 8.0;
    difference() {
        union() {
            // 外框底板（四周环形镂空省耗材，涵盖板外螺柱）
            translate([PCB_CX, 0, 1.2]) difference() {
                cube([122, 114, 2.4], center = true);
                cube([92, 92, 5.0], center = true);
            }
            a6_pcb_cradle_solid(z_floor = 0.0, z_pcb = z_pcb);
        }
        a6_boss_pilots(z_pcb = z_pcb);
    }
}

// ---------------- 复用 v3.2 的内部功能座（电池/电机/双舵机/轴管/舵架加强柱） ----------------
module battery_tray() {
    translate([BAT_X, 0, 0]) difference() {
        union() {
            translate([-38, -20.6, 2.5]) cube([76, 41.2, BAT_Z - 2.5]);
            for (side = [-1, 1]) {
                translate([0, side * 21, 10]) cube([78, 2.4, 15], center = true);
                for (sy = [-15, 15])
                    translate([side * 39.2, sy, 9]) cube([2.4, 10, 13], center = true);
            }
        }
        for (tx = [-24, 24])
            translate([tx, 0, 10]) cube([6, 48, 10], center = true);
    }
}

// 电源线扎带耳（适配 A6 100mm 宽板，位于右舷 Y=-49.5、PCB 下方 6mm，靠近 J1 电源与 F1 保险）
module cable_anchors_a6() {
    for (x = [73, 91]) translate([x, -49.5, 0]) difference() {
        translate([0, 0, 23]) cube([9, 4, 24], center = true);
        translate([0, 0, 30]) cube([5.4, 8, 3.2], center = true);
    }
}

module motor_cradle() {
    motor_z = SHAFT_Z0 + (MOTOR_X - SHAFT_X0) * tan(SHAFT_ANG);
    difference() {
        translate([MOTOR_X, 0, 13.5]) cube([30, 34, 22], center = true);
        hull() for (dz = [0, 20])
            translate([MOTOR_X, 0, motor_z + dz]) rotate([0, 90 - SHAFT_ANG, 0])
                cylinder(h = 42, d = MOTOR_DIA, center = true);
        for (dx = [-2, 10]) translate([MOTOR_X + dx, 0, 4.7])
            cube([5.2, 40, 2.4], center = true);
    }
}

module sg90_mount_pedestal(top_z, leg_h, wire_dir = 1) {
    difference() {
        union() {
            translate([0, 0, top_z - 3]) cube([34, 18, 6], center = true);
            for (sx = [-14.35, 14.35])
                translate([sx, 0, top_z - leg_h / 2]) cube([5.3, 18, leg_h], center = true);
        }
        translate([0, 0, top_z - leg_h / 2 - 1]) cube([23.4, 12.8, leg_h + 6], center = true);
        for (dx = [-14, 14])
            translate([dx, 0, top_z - 6]) cylinder(h = 13, d = 2.0, center = true);
        translate([wire_dir * 14.5, 0, top_z - 16]) cube([10, 6.5, 10], center = true);
    }
}

module fin_cradle() {
    difference() {
        union() {
            translate([178, -9.5, 3]) cube([13, 19, 28]);
            for (side = [-1, 1])
                translate([184.5, 8 * side, 36]) cube([13, 3, 16], center = true);
        }
        for (x = [181.25, 187.75])
            translate([x, 0, 27.5]) cube([3.7, 22, 2.6], center = true);
    }
}

module internal_mounts_a6() {
    a6_pcb_cradle_solid();
    battery_tray();
    cable_anchors_a6();
    motor_cradle();

    // 1. 船艉转向舵机座（与 v3.1 坐标 100% 一致）
    translate([22, 26, 0])
        sg90_mount_pedestal(top_z = 40, leg_h = 38, wire_dir = 1);

    // 2. 船艏减摇鳍舵机座（与 v3.2 坐标 100% 一致）
    fin_cradle();

    // 3. 船艉推进轴管加强座
    translate([SHAFT_X0, 0, SHAFT_Z0])
        rotate([0, 90 - SHAFT_ANG, 0])
        translate([0, 0, -14]) cylinder(h = 15, d = 14);

    // 4. 船艉外挂舵架内侧 M3 加强柱
    for (sy = [-BRKT_MY, BRKT_MY])
        translate([5.5, sy, BRKT_Z])
            rotate([0, 90, 0])
            cylinder(h = 11, d = 8.5, center = true);

    // 5. 左右减摇鳍穿舱轴加强座
    for (sy = [-34, 34])
        translate([172, sy, 22])
            rotate([90, 0, 0])
            cylinder(h = 34, d = 9.5, center = true);
}

// ---------------- 部件 1: A6 专用船体主壳 ----------------
module boat_hull_part_a6() {
    difference() {
        union() {
            difference() {
                hull_outer_solid_a6(0, 0);
                intersection() {
                    hull_outer_solid_a6(WALL, WALL);
                    translate([102, 0, (HULL_H - WALL) / 2]) cube([194, 170, HULL_H - WALL], center = true);
                }
            }

            // 甲板周围 5mm 高防水围堰
            translate([0, 0, HULL_H - WALL + 0.4])
                linear_extrude(height = COAMING_H + WALL - 0.4)
                hatch_footprint_a6(2.4);

            // 全部内部安装座（裁剪在船壳内部不穿出外壁）
            intersection() {
                hull_outer_solid_a6(0.2, 0.2);
                internal_mounts_a6();
            }
        }

        // 板外 4 颗 M3 压板螺柱底孔
        a6_boss_pilots();

        // 顶部宽体舱口贯通开窗
        translate([0, 0, HULL_H - WALL - 2])
            linear_extrude(height = COAMING_H + WALL + 6)
            hatch_footprint_a6(0);

        // 1) 船艉推进轴管孔 (Ø8.2mm)
        translate([SHAFT_X0, 0, SHAFT_Z0])
            rotate([0, 90 - SHAFT_ANG, 0])
            cylinder(h = 46, d = 8.2, center = true);

        // 2) 船艉外挂舵架 2x M3 底孔
        for (sy = [-BRKT_MY, BRKT_MY])
            translate([4.5, sy, BRKT_Z])
                rotate([0, 90, 0])
                cylinder(h = 13, d = 2.8, center = true);

        // 3) 船艉拉杆防水波纹管穿舱孔 (v3.1)
        translate([0, 16.7, 54.5]) rotate([0, 90, 0]) cylinder(h = 16, d = 6.4, center = true);

        // 4) 左右减摇鳍穿舱轴孔 (Ø4.5mm)
        translate([172, 0, 22])
            rotate([90, 0, 0])
            cylinder(h = 140, d = 4.5, center = true);
    }
}

// ---------------- 部件 2: A6 宽体防溅裙边盖 + 12864 仪表台 ----------------
module visor_plane_a6() {
    translate([98, 0, HULL_H + COAMING_H + 32]) rotate([0, LCD_ANG, 0]) children();
}

module lid_base_a6() {
    z = HULL_H + COAMING_H;
    translate([0, 0, z]) linear_extrude(height = 2.6)
        hatch_footprint_a6(2.4 + FIT_CLEAR + 2.2);
    difference() {
        translate([0, 0, HULL_H + 0.35]) linear_extrude(height = COAMING_H)
            difference() {
                hatch_footprint_a6(2.4 + FIT_CLEAR + 2.2);
                hatch_footprint_a6(2.4 + FIT_CLEAR);
            }
        translate([150, -90, HULL_H + 0.45]) rotate([0, -2.5, 0])
            translate([0, 0, -10]) cube([65, 180, 10]);
    }
}

module deck_lid_part_a6(screen = true) {
    z = HULL_H + COAMING_H;
    difference() {
        union() {
            lid_base_a6();
            if (screen) difference() {
                translate([53, -51, z + 1]) cube([90, 102, 64]);
                visor_plane_a6() translate([-80, -70, 2.8]) cube([160, 140, 90]);
            }
        }
        if (screen) {
            intersection() {
                translate([55.5, -48.5, z - 1]) cube([85, 97, 70]);
                visor_plane_a6() translate([-90, -60, -85]) cube([180, 120, 85]);
            }
            visor_plane_a6() {
                cube([40, 72, 14], center = true);
                for (dx = [-LCD_HX / 2, LCD_HX / 2], dy = [-LCD_HY / 2, LCD_HY / 2])
                    translate([dx, dy, -1]) cylinder(d = 2.8, h = 7);
            }
        }
    }
}

// ---------------- 导出路由 ----------------
if (PART == "hull_a6") {
    boat_hull_part_a6();
} else if (PART == "clamp_a6") {
    a6_clamps_print_plate();
} else if (PART == "jig_a6") {
    pcb_jig_a6();
} else if (PART == "lid_a6") {
    deck_lid_part_a6(true);
} else if (PART == "blank_a6") {
    deck_lid_part_a6(false);
} else {
    // 整船装配预览
    color("#1e3a5f") boat_hull_part_a6();
    color("#16a34a", 0.90) translate([PCB_CX, 0, PCB_Z + PCB_T/2]) cube([PCB_W, PCB_D, PCB_T], center = true);
    color("#2563eb", 0.85) translate([133, 56.5, PCB_Z + PCB_T + 3.5]) cube([21, 15.5, 4.0], center = true); // J5 GY-521 悬伸包络
    color("#f59e0b", 0.95) a6_clamps_installed();
    color("#c78d4f") translate([BAT_X, 0, BAT_Z + BAT_SIZE.z/2]) cube(BAT_SIZE, center = true);
    color("#a0aab6") translate([30, 0, SHAFT_Z0 + (30 - SHAFT_X0) * tan(SHAFT_ANG)])
        rotate([0, 90 - SHAFT_ANG, 0]) cylinder(d = 25, h = MOTOR_LEN);
    color("#38bdf8", 0.55) translate([0, 0, 14]) deck_lid_part_a6(true);
}
