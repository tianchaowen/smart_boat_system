// ============================================================================
// 智能报警船体系统 —— 240x130x65mm 紧凑一体 3D 打印船模 (OpenSCAD 参数化源码 v2.4)
// 完美适配：ESP32 Carrier PCB v2.3 (100x80mm, 4xM3 90x70mm 孔距)
//          + ST7920 12864 液晶屏 + JGA25-370 推进电机 + 双 SG90/MG90S 舵机 + 2S 7.4V 锂电池
//
// 导出部件选择 (通过命令行 -D 'PART="hull"' 切换)：
//   "hull"       : 船体主壳（240x130x65mm，平底免支撑打印，船艉预留外挂舵架 M3 孔，无船底舵孔）
//   "test_stern" : 船尾试打印截取件（X=0..56mm，含推进轴管/同轴电机槽/舵机座/艉板外挂舵架孔）
//   "lid"        : 防水卡扣甲板盖 + 25° 倾斜 12864 驾驶舱仪表台
//   "appendages" : 船艉中心线外挂舵架 x1 + 方向舵片 x1 + 主动减摇鳍片 x2
//   "assembly"   : 整船装配预览（用于视觉检查，不直接打印）
// ============================================================================

PART = "assembly";
$fn = 48;

// ---------------- 全局关键尺寸参数 (单位: mm) ----------------
HULL_LEN   = 240.0;
HULL_BEAM  = 130.0;
HULL_H     = 60.0;   // 主甲板高度（含 5mm 挡水围堰总高 65mm）
WALL       = 3.0;    // 船壳壁厚（3~4圈外壁即防水）
COAMING_H  = 5.0;    // 甲板挡水围堰高度
FIT_CLEAR  = 0.35;   // 3D 打印盖板配合间隙

// PCB 中心位置与孔距（严格对应 smart_boat_esp32.kicad_pcb v2.3: 100x80mm, 孔距 90x70mm）
PCB_CX     = 105.0;  // 占 X = 55 .. 155 mm
PCB_Z      = 28.0;   // 底部留 25mm 放 2S 7.4V 锂电池降低重心（v2.3 DRV8833 严禁接 3S！）
PCB_HX     = 90.0;
PCB_HY     = 70.0;

// 轴系与舵桨参数（v2.4：桨与舵均严格位于船体对称中心线 Y=0！舵在桨正后方外挂，零相交且免船底开孔）
SHAFT_X0   = 12.0;
SHAFT_Z0   = 14.0;
SHAFT_ANG  = 8.0;    // 推进轴向船艉下倾 8°（在 X=0 船艉穿出 Z≈12.31mm）
MOTOR_X    = 40.0;   // 电机托槽中心 X（与推进轴同轴，Z≈17.94mm）
MOTOR_DIA  = 25.6;   // JGA25-370 外径 Ø25mm + 0.6mm 打印间隙（用 520 电机可改 28.5）
RUDDER_X   = -32.0;  // 船艉外挂舵轴中心 X（桨在 X≈-14，舵前缘在 X=-24，留 10mm 尾流净空）
RUDDER_Y   = 0.0;    // 严格位于船体对称轴 Y=0！
BRKT_Z     = 42.0;   // 外挂舵架在船艉板的安装中心高度（远高于水线，2x M3 孔距 Y=±14mm）
BRKT_MY    = 14.0;   // 外挂舵架两颗 M3 安装螺丝半距

// ---------------- 船体多站位深 V 横截面放样 ----------------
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

module hull_outer_solid(inset = 0, z_lift = 0) {
    t = inset;
    // 段 1: 船艉 -> 船舯 (X = 0 .. 155)
    hull() {
        station_slice(0 + t,   max(2, 22 - t), max(4, 46 - t), 22, max(6, 63 - t), HULL_H, z_lift);
        station_slice(155,     max(2, 22 - t), max(4, 48 - t), 22, max(6, 65 - t), HULL_H, z_lift);
    }
    // 段 2: 船舯 -> 船艏过渡 (X = 155 .. 205)
    hull() {
        station_slice(155,     max(2, 22 - t), max(4, 48 - t), 22, max(6, 65 - t), HULL_H, z_lift);
        station_slice(205,     max(1, 10 - t), max(3, 28 - t), 28, max(5, 38 - t), HULL_H + 2, 8 + z_lift);
    }
    // 段 3: 尖艏破浪段 (X = 205 .. 240)
    hull() {
        station_slice(205,     max(1, 10 - t), max(3, 28 - t), 28, max(5, 38 - t), HULL_H + 2, 8 + z_lift);
        station_slice(HULL_LEN - t, 1.5,       2.5,            36, 3.5,            HULL_H + 5, 28 + z_lift);
    }
}

// 舱口矩形轮廓（带圆角，用于挡水围堰与甲板盖）
module hatch_footprint(expand = 0) {
    offset(r = expand)
    hull() {
        translate([20,  -46]) circle(r = 5);
        translate([20,   46]) circle(r = 5);
        translate([158, -48]) circle(r = 5);
        translate([158,  48]) circle(r = 5);
        translate([188, -26]) circle(r = 5);
        translate([188,  26]) circle(r = 5);
    }
}

// ---------------- 内部功能安装座 ----------------
module pcb_standoffs() {
    for (dx = [-PCB_HX/2, PCB_HX/2], dy = [-PCB_HY/2, PCB_HY/2]) {
        translate([PCB_CX + dx, dy, WALL - 0.5]) {
            difference() {
                union() {
                    cylinder(h = PCB_Z - WALL + 0.5, d = 7.6);
                    // 底部加强筋底座
                    cylinder(h = 5.0, d1 = 11.0, d2 = 7.6);
                }
                // M3 自攻/热熔螺母预留孔 (Ø2.8mm, 深 10mm)
                translate([0, 0, PCB_Z - WALL - 9.5])
                    cylinder(h = 11.0, d = 2.8);
            }
        }
    }
}

module battery_tray() {
    // 位于 PCB 正下方龙骨中央（最低重心，兼容 75x38x22mm 2S 7.4V 锂电池）
    translate([PCB_CX, 0, WALL - 0.5]) {
        for (sy = [-21.5, 21.5]) {
            difference() {
                translate([0, sy, 6]) cube([78, 2.6, 12], center = true);
                // 扎带穿孔
                for (tx = [-24, 24])
                    translate([tx, sy, 5]) cube([5, 5, 4], center = true);
            }
        }
        // 前后防滑挡块
        for (sx = [-40, 40])
            translate([sx, 0, 4.5]) cube([2.6, 36, 9], center = true);
    }
}

module motor_cradle() {
    // 推进电机弧形托架（v2.3：与推进轴 8° 严格同轴对中，默认适配 Ø25mm JGA25-370）
    motor_z = SHAFT_Z0 + (MOTOR_X - SHAFT_X0) * tan(SHAFT_ANG);
    difference() {
        // 实心托座直达船底
        translate([MOTOR_X, 0, WALL - 0.5 + 11])
            cube([24, 34, 22], center = true);
        // 与推进轴同轴的 8° 倾斜电机槽
        translate([MOTOR_X, 0, motor_z])
            rotate([0, 90 - SHAFT_ANG, 0])
            cylinder(h = 34, d = MOTOR_DIA, center = true);
        // 贯穿式扎带通道（方便穿入尼龙扎带捆紧马达）
        translate([MOTOR_X, 0, WALL + 2.5])
            cube([8, 40, 4.0], center = true);
    }
}

module sg90_mount_pedestal(top_z, leg_h, wire_dir = 1) {
    // v2.3 修复：镂空双腿舵机座（机身下方净深 >= 20mm，留出 SG90/MG90S 机身与出线槽）
    // top_z = 舵机安装耳下表面高度；leg_h = 支撑腿向下总高度
    difference() {
        union() {
            // 顶部安装法兰块（厚 6mm）
            translate([0, 0, top_z - 3])
                cube([34, 18, 6], center = true);
            // 左右双支撑腿（仅占两端 X=±14.35，中间 23.4mm 机身区完全镂空）
            for (sx = [-14.35, 14.35])
                translate([sx, 0, top_z - leg_h / 2])
                    cube([5.3, 18, leg_h], center = true);
        }
        // 机身通槽（23.4 x 12.8mm，向下全贯通让位 >= 20mm）
        translate([0, 0, top_z - leg_h / 2 - 1])
            cube([23.4, 12.8, leg_h + 6], center = true);
        // 2x M2 安装螺丝孔（深 12mm）
        for (dx = [-14, 14])
            translate([dx, 0, top_z - 6])
                cylinder(h = 13, d = 2.0, center = true);
        // 舵机线侧向出口槽（宽 6mm、高 10mm，避免压线）
        translate([wire_dir * 14.5, 0, top_z - 16])
            cube([10, 6.5, 10], center = true);
    }
}

module internal_mounts() {
    pcb_standoffs();
    battery_tray();
    motor_cradle();

    // 1. 船艉舵机座（右舷 Y=+26，安装面 Z=40，机身下方净深 24mm，向 +X 出线）
    translate([22, 26, 0])
        sg90_mount_pedestal(top_z = 40, leg_h = 38, wire_dir = 1);

    // 2. 主动减摇鳍舵机座（X=172，安装面抬高至 Z=48，下方净深 >=20mm，完全避开 Z=22 横轴）
    translate([172, 0, 0])
        rotate([0, 0, 90])
        sg90_mount_pedestal(top_z = 48, leg_h = 20, wire_dir = 1);
    // 减摇鳍舵机座两侧立柱直达船底（落在 Y=±14.35，避开中央横轴摆臂区）
    for (sy = [-14.35, 14.35])
        translate([172, sy, 16])
            cube([18, 5.3, 28], center = true);

    // 3. 船艉推进轴管加强座（Ø8.2mm 轴套孔，Y=0 中心线）
    translate([SHAFT_X0, 0, SHAFT_Z0])
        rotate([0, 90 - SHAFT_ANG, 0])
        cylinder(h = 28, d = 14, center = true);

    // 4. 船艉外挂舵架内侧 M3 加强柱（v2.4：Y=±14mm, Z=42mm，取消船底舵孔更防水）
    for (sy = [-BRKT_MY, BRKT_MY])
        translate([5.5, sy, BRKT_Z])
            rotate([0, 90, 0])
            cylinder(h = 11, d = 8.5, center = true);

    // 5. 左右减摇鳍穿舱轴加强座（左右分段，中央 Y=-16..+16 敞开给横轴舵臂转动）
    for (sy = [-34, 34])
        translate([172, sy, 22])
            rotate([90, 0, 0])
            cylinder(h = 34, d = 9.5, center = true);
}

// ---------------- 部件 1: 船体主壳 ----------------
module boat_hull_part() {
    difference() {
        union() {
            // 外壳减去内腔（保留 3mm 实心甲板边沿 + 前尖艏实心浮力舱）
            difference() {
                hull_outer_solid(0, 0);
                intersection() {
                    hull_outer_solid(WALL, WALL);
                    translate([102, 0, (HULL_H - WALL) / 2]) cube([194, 130, HULL_H - WALL], center = true);
                }
            }

            // 甲板周围 5mm 高防水围堰（向下嵌入实心甲板一体成型）
            translate([0, 0, HULL_H - WALL + 0.4])
                linear_extrude(height = COAMING_H + WALL - 0.4)
                hatch_footprint(2.4);

            // 全部内部安装座（裁剪在船壳内部不穿出外壁）
            intersection() {
                hull_outer_solid(0.2, 0.2);
                internal_mounts();
            }
        }

        // 顶部舱口开窗（一次性精准贯通围堰与 3mm 实心甲板，消除共面棱边）
        translate([0, 0, HULL_H - WALL - 2])
            linear_extrude(height = COAMING_H + WALL + 6)
            hatch_footprint(0);

        // 贯穿孔：1) 船艉推进轴管孔 (Ø8.2mm，向下倾 8°，严格在对称轴 Y=0)
        translate([SHAFT_X0, 0, SHAFT_Z0])
            rotate([0, 90 - SHAFT_ANG, 0])
            cylinder(h = 46, d = 8.2, center = true);

        // 2) 船艉外挂舵架 2x M3 自攻/热熔螺母孔（X=0 艉板，Y=±14mm, Z=42mm，水线以上）
        for (sy = [-BRKT_MY, BRKT_MY])
            translate([4.5, sy, BRKT_Z])
                rotate([0, 90, 0])
                cylinder(h = 13, d = 2.8, center = true);

        // 3) 船艉高水线舵机拉杆穿孔（Ø4.5mm，X=0, Y=+26mm, Z=44mm，直对右舷舵机臂）
        translate([0, 26, 44])
            rotate([0, 90, 0])
            cylinder(h = 12, d = 4.5, center = true);

        // 4) 左右减摇鳍穿舱轴孔 (Ø4.5mm)
        translate([172, 0, 22])
            rotate([90, 0, 0])
            cylinder(h = 120, d = 4.5, center = true);
    }
}

// ---------------- 试打印截取件: 船尾轴系与舵机座 (X = 0..56mm) ----------------
module test_stern_part() {
    intersection() {
        boat_hull_part();
        translate([28, 0, 35]) cube([56, 140, 80], center = true);
    }
}

// ---------------- 部件 2: 防水卡扣甲板盖 + 12864 仪表台 ----------------
module deck_lid_part() {
    lid_z = HULL_H + COAMING_H;
    difference() {
        union() {
            // 顶板（2.6mm 厚）
            translate([0, 0, lid_z])
                linear_extrude(height = 2.6)
                hatch_footprint(2.4 + FIT_CLEAR + 2.2);

            // 向下扣合防溅裙边（包覆船体围堰外壁）
            translate([0, 0, lid_z - COAMING_H])
                linear_extrude(height = COAMING_H + 0.5)
                difference() {
                    hatch_footprint(2.4 + FIT_CLEAR + 2.2);
                    hatch_footprint(2.4 + FIT_CLEAR);
                }

            // 驾驶舱 25° 倾斜 12864 仪表罩（位于 X = 95mm 居中）
            translate([95, 0, lid_z + 2.0])
            difference() {
                hull() {
                    translate([-36, 0, 0]) cube([10, 98, 2], center = true);
                    translate([ 42, 0, 0]) cube([10, 98, 2], center = true);
                    translate([-28, 0, 32]) rotate([0, 25, 0]) cube([8, 96, 2], center = true);
                    translate([ 34, 0, 6])  rotate([0, 25, 0]) cube([8, 96, 2], center = true);
                }
                // 内部掏空（留 2.5mm 壁厚走 12864 排线）
                translate([0, 0, -2])
                hull() {
                    translate([-33, 0, 0]) cube([8, 91, 2], center = true);
                    translate([ 38, 0, 0]) cube([8, 91, 2], center = true);
                    translate([-26, 0, 28]) rotate([0, 25, 0]) cube([6, 89, 2], center = true);
                    translate([ 31, 0, 4])  rotate([0, 25, 0]) cube([6, 89, 2], center = true);
                }
            }
        }

        // 12864 液晶屏可视窗开孔 (72 x 40mm) + 4x M2.5 固定孔 (88 x 65mm)
        translate([98, 0, lid_z + 21.0])
        rotate([0, 25, 0]) {
            cube([40, 72, 22], center = true);
            for (dx = [-32.5, 32.5], dy = [-44, 44])
                translate([dx, dy, 0]) cylinder(h = 24, d = 2.6, center = true);
        }

        // 盖板底部贯通开孔（供 12864 排线穿入电子舱）
        translate([96, 0, lid_z + 1.0])
            cube([60, 78, 12], center = true);

        // 船艉红/绿 LED 导光孔 (2x Ø5.2mm) + 蜂鸣器传声槽
        for (dy = [-12, 12])
            translate([38, dy, lid_z + 1.3]) cylinder(h = 8, d = 5.2, center = true);
        for (dx = [26, 30, 34])
            translate([dx, 0, lid_z + 1.3]) cube([1.8, 16, 8], center = true);
    }
}

// ---------------- 部件 3: 船艉方向舵 + 双侧减摇鳍 ----------------
module hydrofoil(chord, span, thick) {
    linear_extrude(height = span)
    hull() {
        translate([chord * 0.25, 0]) circle(d = thick);
        translate([-chord * 0.65, 0]) circle(d = 1.2);
    }
}

module transom_rudder_bracket() {
    // v2.4: 船艉对称中心线外挂舵架（2x M3 螺丝锁在船艉 X=0, Y=±14, Z=42，舵轴中心在 X=-32, Y=0）
    // 以 Z=0..16 平放免支撑打印；装船时安装板底面位于 Z=34, 顶面位于 Z=50（中心 Z=42）
    difference() {
        union() {
            // 船艉安装背板 (厚 5mm, 宽 40mm, 高 16mm)
            translate([-2.5, 0, 8]) cube([5, 40, 16], center = true);
            // 对称悬臂梁（从 X=-5 伸至 X=-32, 宽 10mm 过渡加强，免支撑一体成型）
            hull() {
                translate([-5, 0, 8]) cube([2, 18, 16], center = true);
                translate([RUDDER_X, 0, 8]) cylinder(h = 16, d = 11, center = true);
            }
            // 舵轴套筒座 (Ø11mm x 16mm)
            translate([RUDDER_X, 0, 8]) cylinder(h = 16, d = 11, center = true);
        }
        // Ø6.2mm 舵轴套管通孔（严格在对称轴 Y=0, X=-32）
        translate([RUDDER_X, 0, 8]) cylinder(h = 22, d = 6.2, center = true);
        // 2x M3 过孔 (Ø3.4mm, Y=±14mm, 中心高度 Z=8)
        for (sy = [-BRKT_MY, BRKT_MY])
            translate([-2.5, sy, 8])
                rotate([0, 90, 0])
                cylinder(h = 12, d = 3.4, center = true);
    }
}

module rudder_and_fins_part() {
    // 1. 船艉方向舵 (弦长 32mm, 展长 40mm, 顶部 Ø4.2mm 轴套)
    translate([0, 0, 0]) {
        difference() {
            union() {
                hydrofoil(32, 40, 5.2);
                translate([8, 0, 0]) cylinder(h = 46, d = 8.0);
            }
            translate([8, 0, 22]) cylinder(h = 26, d = 4.2);
        }
    }

    // 2. 主动减摇鳍 x2 (弦长 24mm, 展长 22mm, Ø3.2mm 轴孔)
    for (idx = [0, 1]) {
        translate([45 + idx * 35, 0, 0]) {
            difference() {
                union() {
                    hydrofoil(24, 22, 4.2);
                    translate([6, 0, 0]) cylinder(h = 26, d = 6.5);
                }
                translate([6, 0, 8]) cylinder(h = 20, d = 3.2);
            }
        }
    }

    // 3. 船艉对称外挂舵架 x1（平放免支撑直打）
    translate([130, 0, 0])
        transom_rudder_bracket();
}

// ---------------- 导出路由 ----------------
if (PART == "hull") {
    boat_hull_part();
} else if (PART == "test_stern") {
    test_stern_part();
} else if (PART == "lid") {
    translate([0, 0, 0]) deck_lid_part();
} else if (PART == "appendages") {
    rudder_and_fins_part();
} else {
    // 整船装配预览
    color("#1e3a5f") boat_hull_part();
    color("#f59e0b") translate([0, 0, BRKT_Z - 8]) transom_rudder_bracket();
    color("#38bdf8", 0.72) translate([0, 0, 12]) deck_lid_part();
    color("#16a34a", 0.85) translate([PCB_CX, 0, PCB_Z + 0.8]) cube([100, 80, 1.6], center = true);
}
