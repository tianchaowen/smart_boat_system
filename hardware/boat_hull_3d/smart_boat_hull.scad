// ============================================================================
// 智能报警船体系统 —— 240x130x65mm 紧凑一体 3D 打印船模 (OpenSCAD 参数化源码 v3.2)
// 设计基准：ESP32 方案 B v3.0 (100x80mm, 4xM3 90x70mm 孔距)
//          + ST7920 12864 液晶屏 + JGA25-370 推进电机 + 双 SG90/MG90S 舵机 + 2S 7.4V 锂电池
//
// 导出部件选择 (通过命令行 -D 'PART="hull"' 切换)：
//   "hull"       : 船体主壳（240x130x65mm，平底，切片检查悬垂，船艉预留外挂舵架 M3 孔，无船底舵孔）
//   "test_stern" : 船尾试打印截取件（X=0..68mm，含推进轴管/同轴电机槽/舵机座/艉板外挂舵架孔）
//   "lid"        : 防溅裙边盖 + 25° 倾斜 12864 驾驶舱仪表台
//   "appendages" : 船艉中心线外挂舵架 x1 + 方向舵片 x1 + 主动减摇鳍片 x2
//   "blank"      : 无开窗试水盖
//   "jig"        : 平放试装框，先核孔距
//   "assembly"   : 整船装配预览（用于视觉检查，不直接打印）
// ============================================================================

PART = "assembly";
$fn = 48;

// ---------------- 全局关键尺寸参数 (单位: mm) ----------------
HULL_LEN   = 240.0;
HULL_BEAM  = 130.0;
HULL_H     = 60.0;   // 主甲板高度（含 5mm 挡水围堰总高 65mm）
WALL       = 3.0;    // 船壳壁厚（下水前需做独立检漏）
COAMING_H  = 5.0;    // 甲板挡水围堰高度
FIT_CLEAR  = 0.35;   // 3D 打印盖板配合间隙

// PCB 中心位置与孔距（严格对应 smart_boat_esp32_smt.kicad_pcb v3.0: 100x80mm, 孔距 90x70mm）
PCB_CX     = 105.0;  // 占 X = 55 .. 155 mm
PCB_Z      = 40.0;  // PCB 下表面，舱盖内顶 Z=65
BAT_X      = 122;
BAT_Z      = 8.2;   // 平台上表面，扎带通道在平台下方
BAT_SIZE   = [75,38,22]; // 验算包络，不含引线
MOTOR_LEN  = 50;    // 验算圆柱体长度，装之前测量实际尾盖与线束
LCD_HX     = 65;
LCD_HY     = 88;
LCD_ANG    = 25;
PCB_PILOT  = 2.8;
assert(PCB_Z >= BAT_Z + BAT_SIZE.z + 5);
assert(PCB_Z <= HULL_H + COAMING_H - 23);
PCB_HX     = 90.0;
PCB_HY     = 70.0;

// 轴系与舵桨参数（v2.4：桨与舵均严格位于船体对称中心线 Y=0！舵在桨正后方外挂，零相交且免船底开孔）
SHAFT_X0   = 12.0;
SHAFT_Z0   = 14.0;
SHAFT_ANG  = 8.0;    // 推进轴向船艉下倾 8°（在 X=0 船艉穿出 Z≈12.31mm）
MOTOR_X    = 52.0;  // 电机支承中心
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
        station_slice(0.1 + t,   max(2, 22 - t), max(4, 46 - t), 22, max(6, 63 - t), HULL_H, z_lift);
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
        station_slice(HULL_LEN - t - 0.1, 1.5,       2.5,            36, 3.5,            HULL_H + 5, 28 + z_lift);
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
module pcb_points() {
    for (dx = [-PCB_HX/2, PCB_HX/2], dy = [-PCB_HY/2, PCB_HY/2])
        translate([PCB_CX + dx, dy, 0]) children();
}
module pcb_standoffs() {
    pcb_points() translate([0,0,WALL-0.5]) {
        cylinder(h=PCB_Z-WALL+0.5,d=7.6);
        cylinder(h=18,d1=13,d2=7.6);
    }
}
// 试装框的外轮廓和四个支柱与板上安装位置一致
module pcb_jig() {
    difference() {
        union() {
            translate([PCB_CX,0,1.2]) difference() {
                cube([100,80,2.4],center=true);
                cube([88,68,4],center=true);
            }
            pcb_points() cylinder(h=8,d=7.6);
        }
        pcb_points() translate([0,0,-1]) cylinder(h=10,d=PCB_PILOT);
    }
}
module battery_tray() {
    // 平台横向预留两条 6mm 宽通道，侧壁开窗和通道对齐
    translate([BAT_X,0,0]) difference() {
        union() {
            translate([-38,-20.6,2.5]) cube([76,41.2,BAT_Z-2.5]);
            for (side=[-1,1]) {
                translate([0,side*21,10]) cube([78,2.4,15],center=true);
                // 分段挡块，在电机尾端中间留出走线间隙
                for (sy=[-15,15])
                    translate([side*39.2,sy,9]) cube([2.4,10,13],center=true);
            }
        }
        for (tx=[-24,24])
            translate([tx,0,10]) cube([6,48,10],center=true);
    }
}
// 保险座和电源线扎带耳，靠近 J_BAT 和 F1，开孔完全位于船内
module cable_anchors() {
    for (x=[73,91]) translate([x,-43.5,0]) difference() {
        translate([0,0,23]) cube([9,4,24],center=true);
        translate([0,0,30]) cube([5.4,8,3.2],center=true);
    }
}
module motor_cradle() {
    motor_z = SHAFT_Z0 + (MOTOR_X - SHAFT_X0)*tan(SHAFT_ANG);
    difference() {
        translate([MOTOR_X,0,13.5]) cube([30,34,22],center=true);
        // 沿竖直方向开放，电机可以从舱口直接放入
        hull() for (dz=[0,20])
            translate([MOTOR_X,0,motor_z+dz]) rotate([0,90-SHAFT_ANG,0])
                cylinder(h=42,d=MOTOR_DIA,center=true);
        for (dx=[-2,10]) translate([MOTOR_X+dx,0,4.7])
            cube([5.2,40,2.4],center=true);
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

module fin_cradle(){
    difference(){
        union(){
            translate([178,-9.5,3]) cube([13,19,28]);
            for(side=[-1,1])
                translate([184.5,8*side,36]) cube([13,3,16],center=true);
        }
        for(x=[181.25,187.75])
            translate([x,0,27.5]) cube([3.7,22,2.6],center=true);
    }
}
// Two identical flat cranks. Local +Z = shaft direction; -X points aft.
module fin_crank(){
    difference(){
        union(){
            hull(){
                cylinder(d=9,h=4);
                translate([-8,0,0]) cylinder(d=6,h=4);
            }
        }
        translate([0,0,-1]) cylinder(d=3.15,h=6);
        translate([-8,0,-1]) cylinder(d=2.2,h=6);
        translate([0,0,2]) rotate([0,90,0]) cylinder(d=1.6,h=7);
    }
}
module fin_fit(){
    intersection(){
        boat_hull_part();
        translate([176,0,33]) cube([48,140,72],center=true);
    }
}
function fin_error(a,b,k)=pow(172-8*cos(b)-161.5,2)+pow(10-8*cos(a),2)+pow(26+k*8*sin(a)-8*sin(b),2)-686.25;
function fin_beta(a,k,lo=-45,hi=45,n=22)=let(mid=(lo+hi)/2)
    n==0?mid:(fin_error(a,mid,k)>0?fin_beta(a,k,mid,hi,n-1):fin_beta(a,k,lo,mid,n-1));
module fin_preview(a){
    color("royalblue") translate([168,-6.05,31]) cube([24,12.1,22.8]);
    color("orange") translate([165,0,48]) rotate([a,0,0]) cube([2,20,4],center=true);
    for(k=[-1,1]){
        b=fin_beta(a,k);
        color("silver") translate([172,3*k,22]) rotate([-90*k,0,0]) cylinder(h=67,d=3);
        color("teal") translate([172,3*k,22]) rotate([0,b,0]) rotate([-90*k,0,0]) fin_crank();
        u=[161.5,k*8*cos(a),48+k*8*sin(a)];
        v=[172-8*cos(b),10*k,22+8*sin(b)];
        color("gold") hull() for(pt=[u,v]) translate(pt) sphere(d=2);
        color("orange") for(pt=[u,v]) translate(pt) sphere(d=4.5);
        color("teal") translate([172,k*79,22]) rotate([0,b,0]) rotate([90*k,0,0]) translate([-6,0,0]) fin_blade();
    }
}
module internal_mounts() {
    pcb_standoffs();
    battery_tray();
    cable_anchors();
    motor_cradle();

    // 1. 船艉舵机座（右舷 Y=+26，安装面 Z=40，机身下方净深 24mm，向 +X 出线）
    translate([22, 26, 0])
        sg90_mount_pedestal(top_z = 40, leg_h = 38, wire_dir = 1);

    // v3.2: horizontal servo cradle, shaft facing aft. Two strap passages.
    fin_cradle();

    // 3. 船艉推进轴管加强座（Ø8.2mm 轴套孔，Y=0 中心线）
    translate([SHAFT_X0, 0, SHAFT_Z0])
        rotate([0, 90 - SHAFT_ANG, 0])
        translate([0,0,-14]) cylinder(h=15,d=14); // 内端约 X=13，给联轴器让位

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

        pcb_points() translate([0,0,PCB_Z-10]) cylinder(h=11,d=PCB_PILOT);

        // 顶部舱口开窗（一次性精准贯通围堰与 3mm 实心甲板，消除共面棱边）
        translate([0, 0, HULL_H - WALL - 2])
            linear_extrude(height = COAMING_H + WALL + 6)
            hatch_footprint(0);

        // 贯穿孔：1) 船艉推进轴管孔 (Ø8.2mm，向下倾 8°，严格在对称轴 Y=0)
        translate([SHAFT_X0, 0, SHAFT_Z0])
            rotate([0, 90 - SHAFT_ANG, 0])
            cylinder(h = 46, d = 8.2, center = true);

        // 2) 船艉外挂舵架 2x M3 试配底孔（X=0 艉板，Y=±14mm, Z=42mm，水线以上）
        for (sy = [-BRKT_MY, BRKT_MY])
            translate([4.5, sy, BRKT_Z])
                rotate([0, 90, 0])
                cylinder(h = 13, d = 2.8, center = true);

        // v3.1: transverse position follows the two ball centres, not the servo axis.
        translate([0,16.7,54.5]) rotate([0,90,0]) cylinder(h=16,d=6.4,center=true);

        // 4) 左右减摇鳍穿舱轴孔 (Ø4.5mm)
        translate([172, 0, 22])
            rotate([90, 0, 0])
            cylinder(h = 120, d = 4.5, center = true);
    }
}

// ---------------- 试打印截取件: 船尾轴系与舵机座 (X = 0..68mm) ----------------
module test_stern_part() {
    intersection() {
        boat_hull_part();
        translate([34, 0, 35]) cube([68, 140, 80], center = true);
    }
}

// ---------------- 部件 2: 防溅裙边盖 + 12864 仪表台 ----------------
module visor_plane() {
    translate([98,0,HULL_H+COAMING_H+32]) rotate([0,LCD_ANG,0]) children();
}
module lid_base() {
    z = HULL_H + COAMING_H;
    translate([0,0,z]) linear_extrude(height=2.6)
        hatch_footprint(2.4+FIT_CLEAR+2.2);
    // 裙边前段抬起，给船头上扬的甲板留间隙
    difference() {
        translate([0,0,HULL_H+0.35]) linear_extrude(height=COAMING_H)
            difference() {
                hatch_footprint(2.4+FIT_CLEAR+2.2);
                hatch_footprint(2.4+FIT_CLEAR);
            }
        translate([150,-80,HULL_H+0.45]) rotate([0,-2.5,0])
            translate([0,0,-10]) cube([65,160,10]);
    }
}
module deck_lid_part(screen=true) {
    // 同一个倾斜基准面生成面板内外表面、开窗和孔轴
    z=HULL_H+COAMING_H;
    difference() {
        union() {
            lid_base();
            if(screen) difference() {
                translate([53,-51,z+1]) cube([90,102,64]);
                visor_plane() translate([-80,-70,2.8]) cube([160,140,90]);
            }
        }
        if(screen) {
            intersection() {
                translate([55.5,-48.5,z-1]) cube([85,97,70]);
                visor_plane() translate([-90,-60,-85]) cube([180,120,85]);
            }
            visor_plane() {
                cube([40,72,14],center=true);
                for(dx=[-LCD_HX/2,LCD_HX/2],dy=[-LCD_HY/2,LCD_HY/2])
                    translate([dx,dy,-1]) cylinder(d=2.8,h=7);
            }
        }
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

module rudder_blade() {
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

}
module fin_blade(){
            difference() {
                union() {
                    hydrofoil(24, 22, 4.2);
                    translate([6, 0, 0]) cylinder(h = 26, d = 6.5);
                }
                translate([6, 0, 8]) cylinder(h = 20, d = 3.2);
            }
}
module rudder_and_fins_part() {
    rudder_blade();
    // 2. 主动减摇鳍 x2 (弦长 24mm, 展长 22mm, Ø3.2mm 轴孔)
    for (idx = [0, 1]) {
        translate([45 + idx * 35, 0, 0]) {
            fin_blade();
        }
    }

    // 3. 船艉对称外挂舵架 x1（平放免支撑直打）
    translate([130, 0, 0])
        transom_rudder_bracket();
}

// v3.1: print flat. Use the supplied splined horn on the servo.
module tiller() {
    difference() {
        union() {
            hull() for(y=[0,16]) translate([0,y,0]) cylinder(d=y==0?13:8,h=3.6);
            cylinder(d=13,h=9);
        }
        translate([0,0,-1]) cylinder(d=4.15,h=11);
        translate([0,16,-1]) cylinder(d=2.25,h=6);
        // M3 pilot for a grub screw onto a filed shaft flat
        translate([0,-8,4.5]) rotate([-90,0,0]) cylinder(d=2.5,h=9);
    }
}
// Through-transom boot spigot, print flange down. Bond outside, avoid obstructing the bore.
module boot_seat() {
    difference() {
        union() {
            cylinder(d=7.8,h=1.6);
            cylinder(d=7.4,h=5.6);
            translate([0,0,5.1]) cylinder(d=7.8,h=1.2);
        }
        translate([0,0,-1]) cylinder(d=5.6,h=9);
    }
}
module steering_preview(a=0) {
    sx=27+10*sin(a); sy=26-10*cos(a);
    dx=sx+32; dist=sqrt(dx*dx+sy*sy);
    b=atan2(sy,dx)-asin((dist*dist+16*16-59*59)/(32*dist));
    tx=-32-16*sin(b); ty=16*cos(b);
    translate([-32,0,0]) rotate([0,0,b]) {
        color("orange") translate([0,0,58]) tiller();
        color("silver") translate([0,0,7]) cylinder(d=4,h=61);
        color("teal") translate([-8,0,-16]) rudder_blade();
    }
    color("silver") translate([-32,0,30.5]) cylinder(d=8,h=3);
    color("teal") translate([0,16.7,54.5]) rotate([0,-90,0]) boot_seat();
    color("orange") hull() for(xy=[[27,26],[sx,sy]]) translate([xy.x,xy.y,49]) cylinder(d=5,h=2);
    color("gold") hull() for(xy=[[sx,sy],[tx,ty]]) translate([xy.x,xy.y,54.5]) sphere(d=2);
    color("orange") for(xy=[[sx,sy],[tx,ty]]) translate([xy.x,xy.y,54.5]) sphere(d=5);
}

// ---------------- 导出路由 ----------------
STEER = 0; // servo offset, degrees, -34..34
FIN = 0; // servo command from -30 to +30 deg
if (PART == "fin_crank") fin_crank();
else if(PART=="fin_fit") fin_fit();
else if(PART=="fin_motion"){fin_fit(); fin_preview(-FIN);}
else if (PART == "tiller") tiller();
else if (PART == "boot") boot_seat();
else if (PART == "steering") {
    test_stern_part();
    translate([0,0,BRKT_Z-8]) transom_rudder_bracket();
    steering_preview(STEER);
} else if (PART == "hull") {
    boat_hull_part();
} else if (PART == "test_stern") {
    test_stern_part();
} else if (PART == "lid") {
    deck_lid_part();
} else if (PART == "blank") {
    deck_lid_part(false);
} else if (PART == "jig") {
    pcb_jig();
} else if (PART == "appendages") {
    rudder_and_fins_part();
} else {
    color("#c78d4f") translate([BAT_X,0,BAT_Z+BAT_SIZE.z/2]) cube(BAT_SIZE,center=true);
    color("#a0aab6") translate([30,0,SHAFT_Z0+(30-SHAFT_X0)*tan(SHAFT_ANG)])
        rotate([0,90-SHAFT_ANG,0]) cylinder(d=25,h=MOTOR_LEN);
    steering_preview(STEER);
    fin_preview(-FIN);
    // 整船装配预览
    color("#1e3a5f") boat_hull_part();
    color("#f59e0b") translate([0, 0, BRKT_Z - 8]) transom_rudder_bracket();
    color("#38bdf8", 0.72) translate([0, 0, 12]) deck_lid_part();
    color("#16a34a", 0.85) translate([PCB_CX, 0, PCB_Z + 0.8]) cube([100, 80, 1.6], center = true);
}
