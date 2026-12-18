/**
 * 网页端 3D 船体数字孪生实时航行渲染引擎 (纯原生 Canvas 3D 透视投影，零外部依赖)
 * 特性：
 *  - 7 站位参数化深 V 折角船壳 + 实时 Lambertian/Specular 光照与真实欧氏深度排序
 *  - 4 套海上环境场景（近海航道 / 港口水域 / 远洋风暴 / 夜间雷达）：地平线海岸/防波堤、灯塔光束、
 *    动态掠过红绿航道浮标、海面白沫、船艏破浪飞沫、暴雨闪电与夜间探照灯/雷达扫描环
 *  - 后掠梯形差动减摇鳍、流线船舵、斜尾轴 + V 型人字架 + 四叶螺旋桨 + 开尔文 V 字尾流
 */

class Boat3DViewer {
  constructor(canvasId) {
    this.canvas = document.getElementById(canvasId);
    this.ctx = this.canvas ? this.canvas.getContext("2d") : null;

    // 观察相机角度（默认位于水平面以上右舷船艏 3/4 俯视视角）
    this.camYaw = 2.38;
    this.camPitch = 0.40;
    this.camDist = 4.35;
    this.targetCamYaw = 2.38;
    this.targetCamPitch = 0.40;
    this.targetCamDist = 4.35;
    this.dragging = false;

    // 实时船体物理状态与 A6 硬件同步状态
    this.headingDeg = 90;
    this.targetHeadingDeg = 90;
    this.rollDeg = 0;
    this.pitchDeg = 0;
    this.rudderDeg = 0;
    this.rudderBladeDeg = 0;
    this.finDeg = 0;
    this.finPortDeg = 0;
    this.finStarboardDeg = 0;
    this.finEnabled = true;
    this.rpm = 0;
    this.alarmLevel = "normal";
    this.motorArmed = true;
    this.estopActive = false;
    this.mpuFault = false;
    this.servoTestMode = false;
    this.boardRev = "A6";
    this.sceneTheme = "channel"; // channel | harbor | storm | night
    this.seaState = "normal";    // normal | rough
    this.voyageMode = "manual";  // manual | patrol | zigzag | circle

    this.propAngle = 0;
    this.radarAngle = 0;
    this.seaOffset = 0;
    this.radarRingPhase = 0;
    this.lightningAlpha = 0;
    this.wakeParticles = [];
    this.bowSpray = [];
    this.buoys = this._initBuoys();
    this.whitecaps = this._initWhitecaps();
    this.rainDrops = this._initRain();
    this.stars = this._initStars();
    this.lastTime = performance.now();

    this._lightDir = this._norm([0.38, 0.85, 0.36]);

    this._bindMouse();
    this._startLoop();
  }

  static computeRudderBladeDeg(servoDeg) {
    const clamped = Math.max(-34, Math.min(34, Number(servoDeg) || 0));
    const a = (clamped * Math.PI) / 180;
    const x = 27.0 + 10.0 * Math.sin(a);
    const y = 26.0 - 10.0 * Math.cos(a);
    const dist = Math.hypot(x + 32.0, y);
    if (dist < 1e-6) return 0;
    const arg = Math.max(-1, Math.min(1, (dist * dist + 256.0 - 3481.0) / (32.0 * dist)));
    return ((Math.atan2(y, x + 32.0) - Math.asin(arg)) * 180) / Math.PI;
  }

  static computeFinBladeDeg(servoDeg) {
    const clamped = Math.max(-30, Math.min(30, Number(servoDeg) || 0));
    const a = (-clamped * Math.PI) / 180;
    const solveSide = (k) => {
      const ux = 161.5;
      const uy = 8.0 * k * Math.cos(a);
      const uz = 48.0 + 8.0 * k * Math.sin(a);
      let lo = -45, hi = 45;
      for (let i = 0; i < 24; i++) {
        const mid = 0.5 * (lo + hi);
        const rad = (mid * Math.PI) / 180;
        const vx = 172.0 - 8.0 * Math.cos(rad);
        const vy = 10.0 * k;
        const vz = 22.0 + 8.0 * Math.sin(rad);
        const d2 = (ux - vx) ** 2 + (uy - vy) ** 2 + (uz - vz) ** 2;
        if (d2 > 686.25) lo = mid;
        else hi = mid;
      }
      return 0.5 * (lo + hi);
    };
    return { starboard: solveSide(-1), port: solveSide(1) };
  }

  _initBuoys() {
    const list = [];
    for (let i = 0; i < 4; i++) {
      const z = -4.8 + i * 3.2;
      list.push({ x: -2.65, z, side: "port", phase: i * 1.1 });
      list.push({ x: 2.65, z: z + 1.4, side: "stbd", phase: i * 1.4 + 0.6 });
    }
    return list;
  }

  _initWhitecaps() {
    const list = [];
    for (let i = 0; i < 24; i++) {
      list.push({
        x: (Math.random() - 0.5) * 11,
        z: (Math.random() - 0.5) * 11,
        len: 0.16 + Math.random() * 0.22,
        phase: Math.random() * Math.PI * 2,
      });
    }
    return list;
  }

  _initRain() {
    const list = [];
    for (let i = 0; i < 85; i++) {
      list.push({ x: Math.random(), y: Math.random(), l: 14 + Math.random() * 14, v: 1.5 + Math.random() * 0.8 });
    }
    return list;
  }

  _initStars() {
    const list = [];
    for (let i = 0; i < 48; i++) {
      list.push({ rx: Math.random(), ry: Math.random() * 0.38, a: 0.25 + Math.random() * 0.65 });
    }
    return list;
  }

  _bindMouse() {
    if (!this.canvas) return;
    let lastX = 0;
    let lastY = 0;

    this.canvas.addEventListener("mousedown", (e) => {
      this.dragging = true;
      lastX = e.clientX;
      lastY = e.clientY;
    });
    window.addEventListener("mouseup", () => {
      this.dragging = false;
    });
    window.addEventListener("mousemove", (e) => {
      if (!this.dragging) return;
      const dx = e.clientX - lastX;
      const dy = e.clientY - lastY;
      lastX = e.clientX;
      lastY = e.clientY;
      this.camYaw += dx * 0.008;
      this.camPitch = Math.max(-0.45, Math.min(1.42, this.camPitch + dy * 0.008));
      this.targetCamYaw = this.camYaw;
      this.targetCamPitch = this.camPitch;
    });
    this.canvas.addEventListener(
      "wheel",
      (e) => {
        e.preventDefault();
        this.camDist = Math.max(2.8, Math.min(8.5, this.camDist + e.deltaY * 0.003));
        this.targetCamDist = this.camDist;
      },
      { passive: false }
    );
  }

  setCameraPreset(preset) {
    const boatYaw = ((this.headingDeg - 90) * Math.PI) / 180;
    const presets = {
      iso:        { yaw: -boatYaw + 2.38, pitch: 0.40, dist: 4.35 },
      beam:       { yaw: -boatYaw + 1.57, pitch: 0.18, dist: 4.10 },
      stern:      { yaw: -boatYaw + 0.30, pitch: 0.32, dist: 3.85 },
      top:        { yaw: 0.00,            pitch: 1.32, dist: 5.00 },
      underwater: { yaw: -boatYaw + 1.25, pitch: -0.24, dist: 3.90 },
    };
    const cfg = presets[preset] || presets.iso;
    this.targetCamYaw = cfg.yaw;
    this.targetCamPitch = cfg.pitch;
    this.targetCamDist = cfg.dist;
  }

  setSceneTheme(theme) {
    if (["channel", "harbor", "storm", "night"].includes(theme)) {
      this.sceneTheme = theme;
    }
  }

  resetCamera() {
    this.setCameraPreset("iso");
  }

  updateState({
    heading,
    targetHeading,
    roll,
    pitch,
    rudder,
    rudderBlade,
    finAngle,
    finPort,
    finStarboard,
    finEnabled,
    rpm,
    alarmLevel,
    seaState,
    voyageMode,
    motorArmed,
    estopActive,
    mpuFault,
    servoTestMode,
    boardRev,
  }) {
    if (heading !== null && heading !== undefined) this.headingDeg = heading;
    if (targetHeading !== null && targetHeading !== undefined) this.targetHeadingDeg = targetHeading;
    if (roll !== null && roll !== undefined) this.rollDeg = roll;
    if (pitch !== null && pitch !== undefined) this.pitchDeg = pitch;
    if (rudder !== null && rudder !== undefined) {
      this.rudderDeg = rudder;
      this.rudderBladeDeg = (rudderBlade !== null && rudderBlade !== undefined)
        ? rudderBlade
        : Boat3DViewer.computeRudderBladeDeg(rudder);
    } else if (rudderBlade !== null && rudderBlade !== undefined) {
      this.rudderBladeDeg = rudderBlade;
    }
    if (finAngle !== null && finAngle !== undefined) {
      this.finDeg = finAngle;
      if (finPort !== null && finPort !== undefined && finStarboard !== null && finStarboard !== undefined) {
        this.finPortDeg = finPort;
        this.finStarboardDeg = finStarboard;
      } else {
        const calc = Boat3DViewer.computeFinBladeDeg(finAngle);
        this.finPortDeg = calc.port;
        this.finStarboardDeg = calc.starboard;
      }
    }
    if (finEnabled !== null && finEnabled !== undefined) this.finEnabled = finEnabled;
    if (rpm !== null && rpm !== undefined) this.rpm = rpm;
    if (alarmLevel) this.alarmLevel = alarmLevel;
    if (seaState) this.seaState = seaState;
    if (voyageMode) this.voyageMode = voyageMode;
    if (motorArmed !== null && motorArmed !== undefined) this.motorArmed = !!motorArmed;
    if (estopActive !== null && estopActive !== undefined) this.estopActive = !!estopActive;
    if (mpuFault !== null && mpuFault !== undefined) this.mpuFault = !!mpuFault;
    if (servoTestMode !== null && servoTestMode !== undefined) this.servoTestMode = !!servoTestMode;
    if (boardRev) this.boardRev = boardRev;
  }

  _fitCanvas() {
    const dpr = window.devicePixelRatio || 1;
    const cw = Math.max(1, Math.round(this.canvas.clientWidth * dpr));
    const ch = Math.max(1, Math.round(this.canvas.clientHeight * dpr));
    if (this.canvas.width !== cw || this.canvas.height !== ch) {
      this.canvas.width = cw;
      this.canvas.height = ch;
    }
    return dpr;
  }

  _waveAmpFactor() {
    if (this.sceneTheme === "storm" || this.seaState === "rough") return 2.3;
    if (this.sceneTheme === "harbor") return 0.55;
    return 1.0;
  }

  // ---------------- 三维向量 & 实时光照工具 ----------------
  _sub(a, b) {
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  }
  _cross(a, b) {
    return [
      a[1] * b[2] - a[2] * b[1],
      a[2] * b[0] - a[0] * b[2],
      a[0] * b[1] - a[1] * b[0],
    ];
  }
  _dot(a, b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  }
  _norm(v) {
    const len = Math.hypot(v[0], v[1], v[2]) || 1;
    return [v[0] / len, v[1] / len, v[2] / len];
  }
  _avg(pts) {
    const n = pts.length;
    let x = 0, y = 0, z = 0;
    for (let i = 0; i < n; i++) {
      x += pts[i][0];
      y += pts[i][1];
      z += pts[i][2];
    }
    return [x / n, y / n, z / n];
  }

  _rotatePoint(p, rollRad, pitchRad, yawRad, heaveY = 0) {
    let [x, y, z] = p;
    const cr = Math.cos(rollRad), sr = Math.sin(rollRad);
    [x, y] = [x * cr - y * sr, x * sr + y * cr];
    const cp = Math.cos(pitchRad), sp = Math.sin(pitchRad);
    [y, z] = [y * cp - z * sp, y * sp + z * cp];
    const cy = Math.cos(yawRad), sy = Math.sin(yawRad);
    [x, z] = [x * cy + z * sy, -x * sy + z * cy];
    return [x, y + heaveY, z];
  }

  _toCamera(p) {
    let [x, y, z] = p;
    const cy = Math.cos(this.camYaw), sy = Math.sin(this.camYaw);
    [x, z] = [x * cy + z * sy, -x * sy + z * cy];
    const cp = Math.cos(this.camPitch), sp = Math.sin(this.camPitch);
    [y, z] = [y * cp + z * sp, -y * sp + z * cp];
    return [x, y, z + this.camDist];
  }

  _projectCam(camPt) {
    const [x, y, depth] = camPt;
    if (depth <= 0.35) return null;
    const fov = Math.min(this.canvas.width, this.canvas.height) * 0.98;
    return {
      x: this.canvas.width * 0.5 + (x / depth) * fov,
      y: this.canvas.height * 0.50 - (y / depth) * fov,
      z: depth,
    };
  }

  _project(p) {
    return this._projectCam(this._toCamera(p));
  }

  _shadeHex(hex, worldPts, camPts, opts = {}) {
    if (worldPts.length < 3) return hex;
    let n = this._norm(this._cross(
      this._sub(worldPts[1], worldPts[0]),
      this._sub(worldPts[2], worldPts[0])
    ));

    if (opts.solidCenter) {
      const fc = this._avg(worldPts);
      if (this._dot(n, this._sub(fc, opts.solidCenter)) < 0) {
        n = [-n[0], -n[1], -n[2]];
      }
    } else if (opts.doubleSided) {
      const c0 = this._avg(camPts);
      const cn = this._norm(this._cross(
        this._sub(camPts[1], camPts[0]),
        this._sub(camPts[2], camPts[0])
      ));
      if (this._dot(cn, [-c0[0], -c0[1], -c0[2]]) < 0) {
        n = [-n[0], -n[1], -n[2]];
      }
    }

    const themeLight = this.sceneTheme === "night" ? 0.72 : (this.sceneTheme === "storm" ? 0.84 : 1.0);
    const diff = Math.max(0, this._dot(n, this._lightDir));
    const amb = 0.56 + 0.18 * n[1];
    const intensity = Math.min(1.22, (amb + 0.44 * diff) * themeLight);

    let specAdd = 0;
    if (opts.spec) {
      const camDir = [
        Math.cos(this.camPitch) * Math.sin(this.camYaw),
        Math.sin(this.camPitch),
        -Math.cos(this.camPitch) * Math.cos(this.camYaw),
      ];
      const ndl = Math.max(0, this._dot(n, this._lightDir));
      if (ndl > 0) {
        const refl = [
          2 * ndl * n[0] - this._lightDir[0],
          2 * ndl * n[1] - this._lightDir[1],
          2 * ndl * n[2] - this._lightDir[2],
        ];
        const s = Math.pow(Math.max(0, this._dot(this._norm(refl), camDir)), 12);
        specAdd = opts.spec * s * 165;
      }
    }

    const num = parseInt(hex.slice(1), 16);
    const r = Math.min(255, Math.max(0, Math.round(((num >> 16) & 255) * intensity + specAdd)));
    const g = Math.min(255, Math.max(0, Math.round(((num >> 8) & 255) * intensity + specAdd)));
    const b = Math.min(255, Math.max(0, Math.round((num & 255) * intensity + specAdd)));
    return `rgb(${r},${g},${b})`;
  }

  // ---------------- 大气天际线、远景海岸线与灯塔 ----------------
  _drawBackdropAndHorizon(nowSec, dt, dpr) {
    const ctx = this.ctx;
    const w = this.canvas.width;
    const h = this.canvas.height;
    const theme = this.sceneTheme;

    const palettes = {
      channel: ["#040c18", "#0b223f", "#051222", "rgba(56, 189, 248, 0.16)"],
      harbor:  ["#0a1324", "#282b44", "#081a30", "rgba(251, 191, 36, 0.22)"],
      storm:   ["#080d14", "#182332", "#050d18", "rgba(148, 163, 184, 0.14)"],
      night:   ["#02050c", "#050f20", "#020812", "rgba(56, 189, 248, 0.10)"],
    };
    const pal = palettes[theme] || palettes.channel;

    const bg = ctx.createLinearGradient(0, 0, 0, h);
    bg.addColorStop(0, pal[0]);
    bg.addColorStop(0.36, pal[1]);
    bg.addColorStop(1, pal[2]);
    ctx.fillStyle = bg;
    ctx.fillRect(0, 0, w, h);

    // 风暴闪电衰减
    if (theme === "storm") {
      if (Math.random() < dt * 0.22) this.lightningAlpha = 0.28;
      this.lightningAlpha = Math.max(0, this.lightningAlpha - dt * 1.4);
      if (this.lightningAlpha > 0.01) {
        ctx.fillStyle = `rgba(224, 242, 254, ${this.lightningAlpha.toFixed(3)})`;
        ctx.fillRect(0, 0, w, h * 0.45);
      }
    }

    // 透视地平线与远景海岸/防波堤轮廓（仅在水上仰角范围内显示）
    if (this.camPitch > 0.02 && this.camPitch < 1.05) {
      const horY = Math.max(h * 0.06, Math.min(h * 0.56, h * (0.44 - Math.tan(this.camPitch) * 0.46)));

      // 星空（夜间与近海晴夜）
      if (theme === "night" || theme === "channel") {
        const starMul = theme === "night" ? 1.0 : 0.35;
        for (const s of this.stars) {
          const sy = s.ry * horY * 0.92;
          const tw = 0.7 + 0.3 * Math.sin(nowSec * 2 + s.rx * 20);
          ctx.fillStyle = `rgba(226, 232, 240, ${(s.a * starMul * tw).toFixed(2)})`;
          ctx.fillRect(s.rx * w, sy, 1.4 * dpr, 1.4 * dpr);
        }
      }

      // 地平线辉光带
      const hGlow = ctx.createLinearGradient(0, horY - 22 * dpr, 0, horY + 18 * dpr);
      hGlow.addColorStop(0, "rgba(0,0,0,0)");
      hGlow.addColorStop(0.55, pal[3]);
      hGlow.addColorStop(1, "rgba(0,0,0,0)");
      ctx.fillStyle = hGlow;
      ctx.fillRect(0, horY - 22 * dpr, w, 40 * dpr);

      // 远景海岸/防波堤剪影（随 camYaw 视差移动）
      const px = ((this.camYaw * 150 * dpr) % w + w) % w;
      const drawCoastSegment = (offsetX) => {
        ctx.fillStyle = theme === "harbor" ? "rgba(15, 23, 42, 0.85)" : "rgba(7, 17, 32, 0.82)";
        ctx.beginPath();
        ctx.moveTo(offsetX, horY + 1);
        const pts = theme === "harbor"
          ? [[0.00, 0], [0.08, -14], [0.16, -14], [0.18, -26], [0.22, -26], [0.24, -10], [0.42, -8], [0.48, -20], [0.58, -18], [0.64, -6], [0.80, -12], [0.92, -4], [1.00, 0]]
          : [[0.00, 0], [0.12, -10], [0.26, -24], [0.38, -14], [0.52, -20], [0.68, -8], [0.82, -16], [0.94, -6], [1.00, 0]];
        for (const [rx, dy] of pts) {
          ctx.lineTo(offsetX + rx * w, horY + dy * dpr);
        }
        ctx.closePath();
        ctx.fill();

        // 港口防波堤/海岛灯塔与扫射光束
        const lhX = offsetX + 0.20 * w;
        const lhY = horY - (theme === "harbor" ? 28 : 16) * dpr;
        ctx.fillStyle = "#fde68a";
        ctx.beginPath();
        ctx.arc(lhX, lhY, 2.2 * dpr, 0, Math.PI * 2);
        ctx.fill();
        const beamSweep = Math.sin(nowSec * 0.9) * 0.55;
        if (beamSweep > -0.2) {
          ctx.fillStyle = `rgba(253, 224, 71, ${(0.10 * (beamSweep + 0.3)).toFixed(3)})`;
          ctx.beginPath();
          ctx.moveTo(lhX, lhY);
          ctx.lineTo(lhX + Math.cos(beamSweep - 0.14) * 90 * dpr, lhY - 10 * dpr);
          ctx.lineTo(lhX + Math.cos(beamSweep + 0.14) * 90 * dpr, lhY + 6 * dpr);
          ctx.closePath();
          ctx.fill();
        }
      };
      drawCoastSegment(px - w);
      drawCoastSegment(px);
    }
  }

  // ---------------- 7 站位参数化深 V 船体 & 舾装建模 ----------------
  _buildBoatFaces(rollRad, pitchRad, yawRad, heaveY) {
    const transform = (pt) => this._rotatePoint(pt, rollRad, pitchRad, yawRad, heaveY);
    const hullCenter = transform([0, 0.04, 0]);
    const cabinCenter = transform([0, 0.42, 0.04]);
    const rawFaces = [];

    const pushBox = (x0, x1, y0, y1, z0, z1, color, stroke, center, spec = 0) => {
      const p000 = [x0, y0, z0], p100 = [x1, y0, z0], p110 = [x1, y1, z0], p010 = [x0, y1, z0];
      const p001 = [x0, y0, z1], p101 = [x1, y0, z1], p111 = [x1, y1, z1], p011 = [x0, y1, z1];
      [
        [p010, p110, p111, p011],
        [p000, p001, p101, p100],
        [p001, p011, p111, p101],
        [p000, p100, p110, p010],
        [p000, p010, p011, p001],
        [p100, p101, p111, p110],
      ].forEach((pts) => rawFaces.push({ pts, color, stroke, solidCenter: center, spec }));
    };

    // A6 专用宽体船壳站位（对应 240 × 156 mm 船体，容纳 100×100 无孔 A6 载板 + GY-521 悬伸）
    const stations = [
      [-1.42, 0.50, 0.42, 0.21, -0.06, -0.19],
      [-0.95, 0.56, 0.47, 0.21, -0.08, -0.23],
      [-0.35, 0.62, 0.50, 0.23, -0.09, -0.25],
      [ 0.25, 0.62, 0.49, 0.25, -0.08, -0.25],
      [ 0.82, 0.46, 0.34, 0.28, -0.05, -0.22],
      [ 1.32, 0.24, 0.14, 0.33, -0.01, -0.16],
      [ 1.72, 0.00, 0.00, 0.38,  0.10,  0.03],
    ];

    const lerpPt = (a, b, t) => [
      a[0] + (b[0] - a[0]) * t,
      a[1] + (b[1] - a[1]) * t,
      a[2] + (b[2] - a[2]) * t,
    ];

    for (let i = 0; i < stations.length - 1; i++) {
      const a = stations[i];
      const b = stations[i + 1];
      const isBow = i === stations.length - 2;
      const isFore = i >= 3;

      const kA = [0, a[5], a[0]], kB = [0, b[5], b[0]];
      const cMidA = [0, a[3] + 0.03 * (a[1] / 0.62), a[0]];
      const cMidB = [0, b[3] + 0.03 * (b[1] / 0.62), b[0]];

      [-1, 1].forEach((side) => {
        const chA = [side * a[2], a[4], a[0]];
        const chB = [side * b[2], b[4], b[0]];
        const shA = [side * a[1], a[3], a[0]];
        const shB = [side * b[1], b[3], b[0]];

        const wlA = lerpPt(chA, shA, 0.22);
        const wlB = lerpPt(chB, shB, 0.22);
        const rubA = lerpPt(chA, shA, 0.86);
        const rubB = lerpPt(chB, shB, 0.86);

        rawFaces.push({ pts: isBow ? [kA, chA, kB] : [kA, chA, chB, kB], color: "#0b2844", stroke: "#103457", solidCenter: hullCenter });
        rawFaces.push({ pts: isBow ? [chA, wlA, chB] : [chA, wlA, wlB, chB], color: "#38bdf8", stroke: "#7dd3fc", solidCenter: hullCenter, spec: 0.15 });
        rawFaces.push({ pts: isBow ? [wlA, rubA, chB] : [wlA, rubA, rubB, wlB], color: "#1d436b", stroke: "#234f7d", solidCenter: hullCenter, spec: 0.12 });
        rawFaces.push({ pts: isBow ? [rubA, shA, shB] : [rubA, shA, shB, rubB], color: "#0f172a", stroke: "#60a5fa", solidCenter: hullCenter });
        rawFaces.push({ pts: isBow ? [cMidA, shA, cMidB] : [cMidA, shA, shB, cMidB], color: isFore ? "#214166" : "#17304d", stroke: "#2e5480", solidCenter: hullCenter });
      });
    }

    const s0 = stations[0];
    rawFaces.push({
      pts: [[-s0[1], s0[3], s0[0]], [s0[1], s0[3], s0[0]], [s0[2], s0[4], s0[0]], [0, s0[5], s0[0]], [-s0[2], s0[4], s0[0]]],
      color: "#0e1d33",
      stroke: "#38bdf8",
      solidCenter: hullCenter,
    });

    // 船艏舱盖与系缆桩
    pushBox(-0.16, 0.16, 0.28, 0.325, 0.88, 1.16, "#334155", "#64748b", hullCenter);
    pushBox(-0.18, -0.13, 0.30, 0.37, 1.24, 1.29, "#94a3b8", "#cbd5e1", hullCenter);
    pushBox(0.13, 0.18, 0.30, 0.37, 1.24, 1.29, "#94a3b8", "#cbd5e1", hullCenter);

    // A6 宽口主电子舱盖（内藏 100×100 无孔 PCB 与压板）+ 12864 倾斜液晶遮光罩
    pushBox(-0.38, 0.38, 0.21, 0.34, -0.86, 0.58, "#28384d", "#475569", cabinCenter);
    // A6 绿色无孔载板视窗与压板特征条
    rawFaces.push({
      pts: [[-0.28, 0.344, -0.76], [0.28, 0.344, -0.76], [0.28, 0.344, -0.44], [-0.28, 0.344, -0.44]],
      color: "#14532d",
      stroke: "#22c55e",
      solidCenter: cabinCenter,
    });
    pushBox(-0.30, -0.25, 0.342, 0.362, -0.78, -0.66, "#94a3b8", "#cbd5e1", cabinCenter);
    pushBox(0.25, 0.30, 0.342, 0.362, -0.78, -0.66, "#94a3b8", "#cbd5e1", cabinCenter);
    pushBox(-0.18, 0.18, 0.342, 0.362, -0.48, -0.43, "#94a3b8", "#cbd5e1", cabinCenter);

    const C = {
      fl: [-0.30, 0.34, 0.50],  fr: [0.30, 0.34, 0.50],
      bl: [-0.30, 0.34, -0.36], br: [0.30, 0.34, -0.36],
      tfl: [-0.24, 0.57, 0.26], tfr: [0.24, 0.57, 0.26],
      tbl: [-0.24, 0.57, -0.32], tbr: [0.24, 0.57, -0.32],
      visL: [-0.25, 0.57, 0.36], visR: [0.25, 0.57, 0.36],
    };
    [
      { pts: [C.fl, C.fr, C.tfr, C.tfl], color: "#cbd5e1", stroke: "#94a3b8" },
      { pts: [C.bl, C.br, C.tbr, C.tbl], color: "#475569", stroke: "#64748b" },
      { pts: [C.fl, C.tfl, C.tbl, C.bl], color: "#94a3b8", stroke: "#cbd5e1" },
      { pts: [C.fr, C.br, C.tbr, C.tfr], color: "#94a3b8", stroke: "#cbd5e1" },
      { pts: [C.tfl, C.tfr, C.tbr, C.tbl], color: "#e2e8f0", stroke: "#cbd5e1" },
      { pts: [C.tfl, C.tfr, C.visR, C.visL], color: "#334155", stroke: "#64748b", doubleSided: true },
    ].forEach((f) => rawFaces.push({ ...f, solidCenter: f.doubleSided ? null : cabinCenter, spec: 0.15 }));

    // 12864 背光液晶屏视窗（对应 deck_lid_12864_a6.stl 前倾屏幕窗）
    rawFaces.push({
      pts: [[-0.22, 0.39, 0.455], [0.22, 0.39, 0.455], [0.18, 0.525, 0.315], [-0.18, 0.525, 0.315]],
      color: this.estopActive || this.mpuFault ? "#b91c1c" : "#0d9488",
      stroke: "#99f6e4",
      solidCenter: cabinCenter,
      spec: 0.48,
    });
    [-1, 1].forEach((side) => {
      rawFaces.push({
        pts: [[side * 0.296, 0.40, 0.30], [side * 0.296, 0.40, -0.22], [side * 0.252, 0.52, -0.20], [side * 0.252, 0.52, 0.18]],
        color: "#0ea5e9",
        stroke: "#bae6fd",
        solidCenter: cabinCenter,
        spec: 0.42,
      });
    });

    pushBox(-0.07, 0.07, 0.57, 0.62, 0.08, 0.20, "#f1f5f9", "#cbd5e1", cabinCenter);
    pushBox(-0.10, -0.075, 0.57, 0.88, -0.24, -0.21, "#cbd5e1", "#94a3b8", cabinCenter);
    pushBox(0.075, 0.10, 0.57, 0.88, -0.24, -0.21, "#cbd5e1", "#94a3b8", cabinCenter);
    pushBox(-0.12, 0.12, 0.72, 0.75, -0.25, -0.20, "#cbd5e1", "#94a3b8", cabinCenter);

    // v3.2 / A6 船艏差动减摇鳍（X=172/240 -> 前置 finZ = +0.58，左右鳍按真实四连杆差动角驱动）
    const finColor = this.mpuFault ? "#ef4444" : (this.finEnabled ? "#10b981" : "#475569");
    const finStroke = this.mpuFault ? "#fca5a5" : (this.finEnabled ? "#6ee7b7" : "#94a3b8");
    const finZ = 0.58;
    const finY = -0.12;
    const rootHalf = 0.14;
    const tipHalf = 0.08;
    const finSpan = 0.36;
    const sweep = -0.06;

    [-1, 1].forEach((side) => {
      const fx0 = side * 0.36;
      const fx1 = side * 0.42;
      pushBox(Math.min(fx0, fx1), Math.max(fx0, fx1), finY - 0.03, finY + 0.03, finZ - 0.14, finZ + 0.14, "#1e293b", "#475569", hullCenter);

      const rootX = side * 0.41;
      const tipX = side * (0.41 + finSpan);
      // side=-1 为左舷 (+Y 机械轴), side=+1 为右舷 (-Y 机械轴)
      const bladeDeg = side < 0 ? this.finPortDeg : this.finStarboardDeg;
      const a = (bladeDeg * Math.PI) / 180;
      const dyR = Math.sin(a) * rootHalf, dzR = Math.cos(a) * rootHalf;
      const dyT = Math.sin(a) * tipHalf,  dzT = Math.cos(a) * tipHalf;
      rawFaces.push({
        pts: [
          [rootX, finY + dyR, finZ + dzR],
          [tipX,  finY + dyT, finZ + sweep + dzT],
          [tipX,  finY - dyT, finZ + sweep - dzT],
          [rootX, finY - dyR, finZ - dzR],
        ],
        color: finColor,
        stroke: finStroke,
        doubleSided: true,
        spec: 0.25,
      });
    });

    // v3.1 / A6 船艉 10:16 四连杆舵机转向系统（由真实舵片角 rudderBladeDeg 驱动，硬限位 ±34° → +20.2°..-20.7°）
    pushBox(-0.04, 0.04, 0.02, 0.06, -1.58, -1.42, "#334155", "#64748b", hullCenter);
    const rudRad = (-this.rudderBladeDeg * Math.PI) / 180;
    const rudZ = -1.52;
    const sinR = Math.sin(rudRad), cosR = Math.cos(rudRad);
    const rudTop = 0.26, rudBot = 0.17;
    // 舵柄连杆臂
    rawFaces.push({
      pts: [
        [0, 0.08, rudZ],
        [sinR * 0.12, 0.08, rudZ + cosR * 0.12],
        [sinR * 0.12, 0.11, rudZ + cosR * 0.12],
        [0, 0.11, rudZ],
      ],
      color: "#cbd5e1",
      stroke: "#f8fafc",
      doubleSided: true,
    });
    // 舵片本体
    rawFaces.push({
      pts: [
        [0, 0.04, rudZ + 0.04],
        [sinR * rudTop, 0.04, rudZ + 0.04 - cosR * rudTop],
        [sinR * rudBot, -0.29, rudZ + 0.02 - cosR * rudBot],
        [0, -0.29, rudZ + 0.02],
      ],
      color: this.estopActive ? "#dc2626" : "#f59e0b",
      stroke: "#fde68a",
      doubleSided: true,
      spec: 0.25,
    });

    const projectedFaces = [];
    for (const f of rawFaces) {
      const worldPts = f.pts.map(transform);
      const camPts = worldPts.map((wp) => this._toCamera(wp));
      const projPts = camPts.map((cp) => this._projectCam(cp));
      if (projPts.some((p) => p === null)) continue;

      const avgCam = this._avg(camPts);
      const distSq = avgCam[0] * avgCam[0] + avgCam[1] * avgCam[1] + avgCam[2] * avgCam[2];
      const fillColor = this._shadeHex(f.color, worldPts, camPts, {
        solidCenter: f.solidCenter,
        doubleSided: f.doubleSided,
        spec: f.spec || 0,
      });
      projectedFaces.push({ projPts, distSq, color: fillColor, stroke: f.stroke });
    }
    projectedFaces.sort((a, b) => b.distSq - a.distSq);
    return projectedFaces;
  }

  _waveHeight(x, z, nowSec) {
    const amp = this._waveAmpFactor();
    return -0.18 + amp * (0.030 * Math.sin(x * 1.4 + z * 1.25 + nowSec * 2.1) + 0.014 * Math.cos(x * 0.7 - z * 1.7 + nowSec * 1.5));
  }

  _drawSeaGrid(nowSec, dpr) {
    const ctx = this.ctx;
    ctx.lineWidth = 1 * dpr;
    const span = 5.4;
    const step = 0.72;
    const shift = this.seaOffset % step;
    const gridRgb = this.sceneTheme === "storm" ? "148, 163, 184" : (this.sceneTheme === "night" ? "34, 211, 238" : "56, 189, 248");

    for (let x = -span; x <= span; x += step) {
      const alpha = Math.max(0.04, 0.22 - Math.abs(x) * 0.024);
      ctx.strokeStyle = `rgba(${gridRgb}, ${alpha.toFixed(3)})`;
      ctx.beginPath();
      let started = false;
      for (let z = -span; z <= span; z += 0.5) {
        const p = this._project([x, this._waveHeight(x, z + shift, nowSec), z - shift]);
        if (!p) continue;
        if (!started) { ctx.moveTo(p.x, p.y); started = true; }
        else ctx.lineTo(p.x, p.y);
      }
      ctx.stroke();
    }

    for (let z = -span; z <= span; z += step) {
      const alpha = Math.max(0.04, 0.20 - Math.abs(z) * 0.022);
      ctx.strokeStyle = `rgba(${gridRgb}, ${alpha.toFixed(3)})`;
      ctx.beginPath();
      let started = false;
      for (let x = -span; x <= span; x += 0.5) {
        const p = this._project([x, this._waveHeight(x, z, nowSec), z - shift]);
        if (!p) continue;
        if (!started) { ctx.moveTo(p.x, p.y); started = true; }
        else ctx.lineTo(p.x, p.y);
      }
      ctx.stroke();
    }
  }

  _drawWaterCompass(dpr) {
    const ctx = this.ctx;
    const r = 2.15;
    const y = -0.18;

    ctx.save();
    ctx.strokeStyle = "rgba(56, 189, 248, 0.30)";
    ctx.lineWidth = 1.2 * dpr;
    ctx.setLineDash([5 * dpr, 4 * dpr]);
    ctx.beginPath();
    let started = false;
    for (let deg = 0; deg <= 360; deg += 6) {
      const rad = (deg * Math.PI) / 180;
      const p = this._project([Math.sin(rad) * r, y, Math.cos(rad) * r]);
      if (!p) continue;
      if (!started) { ctx.moveTo(p.x, p.y); started = true; }
      else ctx.lineTo(p.x, p.y);
    }
    ctx.stroke();
    ctx.restore();

    const cardinals = { 0: "N", 90: "E", 180: "S", 270: "W" };
    ctx.font = `600 ${11 * dpr}px sans-serif`;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    for (let deg = 0; deg < 360; deg += 30) {
      const worldRad = ((deg - 90) * Math.PI) / 180;
      const p1 = this._project([Math.sin(worldRad) * (r - 0.08), y, Math.cos(worldRad) * (r - 0.08)]);
      const p2 = this._project([Math.sin(worldRad) * r, y, Math.cos(worldRad) * r]);
      if (p1 && p2) {
        ctx.strokeStyle = cardinals[deg] ? "rgba(125, 211, 252, 0.7)" : "rgba(56, 189, 248, 0.35)";
        ctx.lineWidth = (cardinals[deg] ? 1.8 : 1) * dpr;
        ctx.beginPath();
        ctx.moveTo(p1.x, p1.y);
        ctx.lineTo(p2.x, p2.y);
        ctx.stroke();
      }
      if (cardinals[deg]) {
        const pt = this._project([Math.sin(worldRad) * (r + 0.22), y, Math.cos(worldRad) * (r + 0.22)]);
        if (pt) {
          ctx.fillStyle = deg === 0 ? "#38bdf8" : "#94a3b8";
          ctx.fillText(cardinals[deg], pt.x, pt.y);
        }
      }
    }

    const drawHeadingRay = (deg, color, dashed) => {
      const rad = ((deg - 90) * Math.PI) / 180;
      const p0 = this._project([Math.sin(rad) * 1.65, y + 0.02, Math.cos(rad) * 1.65]);
      const p1 = this._project([Math.sin(rad) * r, y + 0.02, Math.cos(rad) * r]);
      if (!p0 || !p1) return;
      ctx.save();
      ctx.strokeStyle = color;
      ctx.lineWidth = 2 * dpr;
      if (dashed) ctx.setLineDash([4 * dpr, 3 * dpr]);
      ctx.beginPath();
      ctx.moveTo(p0.x, p0.y);
      ctx.lineTo(p1.x, p1.y);
      ctx.stroke();
      ctx.restore();
    };
    drawHeadingRay(this.targetHeadingDeg, "rgba(56, 189, 248, 0.85)", true);
    drawHeadingRay(this.headingDeg, "rgba(34, 197, 94, 0.85)", false);
  }

  // ---------------- 航道浮标、浪花白沫、破浪飞沫、探照灯与雷达环 ----------------
  _updateAndDrawWorldProps(dt, yawRad, nowSec, dpr) {
    const ctx = this.ctx;
    const speedNorm = Math.max(0, this.rpm / 1500);
    const vx = -Math.sin(yawRad) * speedNorm * 1.7;
    const vz = -Math.cos(yawRad) * speedNorm * 1.7;
    const wrap = (v) => (v > 6.4 ? v - 12.8 : (v < -6.4 ? v + 12.8 : v));

    // 1. 海面白沫波纹
    const wcAlpha = this.sceneTheme === "storm" || this.seaState === "rough" ? 0.55 : 0.24;
    ctx.lineWidth = 1.4 * dpr;
    for (const wc of this.whitecaps) {
      wc.x = wrap(wc.x + vx * dt * 0.7);
      wc.z = wrap(wc.z + vz * dt * 0.7);
      const wy = this._waveHeight(wc.x, wc.z, nowSec);
      const p1 = this._project([wc.x - wc.len, wy + 0.01, wc.z]);
      const p2 = this._project([wc.x + wc.len, wy + 0.01, wc.z + 0.08]);
      if (!p1 || !p2) continue;
      const pulse = 0.5 + 0.5 * Math.sin(nowSec * 2.5 + wc.phase);
      ctx.strokeStyle = `rgba(224, 242, 254, ${(wcAlpha * pulse).toFixed(2)})`;
      ctx.beginPath();
      ctx.moveTo(p1.x, p1.y);
      ctx.lineTo(p2.x, p2.y);
      ctx.stroke();
    }

    // 2. 航道红绿浮标（避开中心 1.8m 防止与船体碰撞重叠）
    for (const b of this.buoys) {
      b.x = wrap(b.x + vx * dt);
      b.z = wrap(b.z + vz * dt);
      if (Math.hypot(b.x, b.z) < 1.85) continue;
      const wy = this._waveHeight(b.x, b.z, nowSec);
      const sway = Math.sin(nowSec * 2.4 + b.phase) * 0.04;
      const baseL = this._project([b.x - 0.11, wy, b.z]);
      const baseR = this._project([b.x + 0.11, wy, b.z]);
      const top = this._project([b.x + sway, wy + 0.34, b.z]);
      if (!baseL || !baseR || !top) continue;

      const isPort = b.side === "port";
      ctx.fillStyle = isPort ? "rgba(220, 38, 38, 0.85)" : "rgba(22, 163, 74, 0.85)";
      ctx.strokeStyle = isPort ? "#fca5a5" : "#86efac";
      ctx.lineWidth = 1.2 * dpr;
      ctx.beginPath();
      ctx.moveTo(baseL.x, baseL.y);
      ctx.lineTo(baseR.x, baseR.y);
      ctx.lineTo(top.x, top.y);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();

      // 浮标顶部闪烁灯
      const blink = Math.sin(nowSec * 4.5 + b.phase) > 0.15;
      if (blink) {
        ctx.fillStyle = isPort ? "#f87171" : "#4ade80";
        ctx.beginPath();
        ctx.arc(top.x, top.y, 2.8 * dpr, 0, Math.PI * 2);
        ctx.fill();
      }
    }

    // 3. 夜间模式：船艏探照灯光锥 + 水面雷达扫描环
    if (this.sceneTheme === "night") {
      const bowPos = this._rotatePoint([0, 0.25, 1.56], 0, 0, yawRad);
      const beamL = this._rotatePoint([-0.95, -0.12, 4.6], 0, 0, yawRad);
      const beamR = this._rotatePoint([0.95, -0.12, 4.6], 0, 0, yawRad);
      const pBow = this._project(bowPos);
      const pL = this._project(beamL);
      const pR = this._project(beamR);
      if (pBow && pL && pR) {
        const g = ctx.createLinearGradient(pBow.x, pBow.y, (pL.x + pR.x) * 0.5, (pL.y + pR.y) * 0.5);
        g.addColorStop(0, "rgba(186, 230, 253, 0.34)");
        g.addColorStop(1, "rgba(56, 189, 248, 0.0)");
        ctx.fillStyle = g;
        ctx.beginPath();
        ctx.moveTo(pBow.x, pBow.y);
        ctx.lineTo(pL.x, pL.y);
        ctx.lineTo(pR.x, pR.y);
        ctx.closePath();
        ctx.fill();
      }

      // 扩散 3D 雷达扫描环
      this.radarRingPhase = (this.radarRingPhase + dt * 0.55) % 1;
      const ringR = 0.6 + this.radarRingPhase * 3.8;
      ctx.strokeStyle = `rgba(52, 211, 153, ${((1 - this.radarRingPhase) * 0.45).toFixed(2)})`;
      ctx.lineWidth = 1.4 * dpr;
      ctx.beginPath();
      let started = false;
      for (let deg = 0; deg <= 360; deg += 12) {
        const rad = (deg * Math.PI) / 180;
        const p = this._project([Math.sin(rad) * ringR, -0.17, Math.cos(rad) * ringR]);
        if (!p) continue;
        if (!started) { ctx.moveTo(p.x, p.y); started = true; }
        else ctx.lineTo(p.x, p.y);
      }
      ctx.stroke();
    }
  }

  _updateAndDrawWakeAndSpray(dt, yawRad, dpr) {
    const ctx = this.ctx;
    const speedNorm = Math.max(0, this.rpm / 1500);
    if (this.rpm > 80 && Math.random() < Math.min(0.95, 0.35 + speedNorm * 0.6)) {
      const propOrigin = this._rotatePoint([(Math.random() - 0.5) * 0.14, -0.17, -1.46], 0, 0, yawRad);
      const propVel = this._rotatePoint([(Math.random() - 0.5) * 0.22, 0, -1.1 - speedNorm * 1.4], 0, 0, yawRad);
      this.wakeParticles.push({ pos: propOrigin, vel: propVel, age: 0, life: 1.0 + Math.random() * 0.5, size: 0.045, type: "ring" });

      [-1, 1].forEach((side) => {
        if (Math.random() < 0.6) {
          const vOrigin = this._rotatePoint([side * 0.42, -0.17, -1.30], 0, 0, yawRad);
          const vVel = this._rotatePoint([side * (0.48 + speedNorm * 0.32), 0, -1.0 - speedNorm * 1.2], 0, 0, yawRad);
          this.wakeParticles.push({ pos: vOrigin, vel: vVel, age: 0, life: 1.25 + Math.random() * 0.4, size: 0.03, type: "kelvin" });
        }
      });
      while (this.wakeParticles.length > 90) this.wakeParticles.shift();
    }

    // 船艏破浪飞沫（Storm 或高航速加强）
    const sprayRate = (this.sceneTheme === "storm" || this.seaState === "rough" ? 0.85 : 0.4) * speedNorm;
    if (speedNorm > 0.25 && Math.random() < sprayRate) {
      [-1, 1].forEach((side) => {
        const sPos = this._rotatePoint([side * 0.18, -0.02, 1.38], 0, 0, yawRad);
        const sVel = this._rotatePoint([side * (0.45 + Math.random() * 0.35), 0.35 + Math.random() * 0.25, -0.5 - speedNorm * 0.6], 0, 0, yawRad);
        this.bowSpray.push({ pos: sPos, vel: sVel, age: 0, life: 0.55 + Math.random() * 0.25 });
      });
      while (this.bowSpray.length > 40) this.bowSpray.shift();
    }

    const aliveWake = [];
    for (const pt of this.wakeParticles) {
      pt.age += dt;
      if (pt.age >= pt.life) continue;
      pt.pos[0] += pt.vel[0] * dt;
      pt.pos[2] += pt.vel[2] * dt;
      aliveWake.push(pt);
      const proj = this._project(pt.pos);
      if (!proj) continue;
      const t = pt.age / pt.life;
      const alpha = (1 - t) * (pt.type === "kelvin" ? 0.36 : 0.45);
      const rad = ((pt.size + t * 0.14) * this.canvas.height * 0.13) / proj.z;
      ctx.strokeStyle = pt.type === "kelvin"
        ? `rgba(125, 211, 252, ${alpha.toFixed(3)})`
        : `rgba(186, 230, 253, ${alpha.toFixed(3)})`;
      ctx.lineWidth = 1.2 * dpr;
      ctx.beginPath();
      ctx.arc(proj.x, proj.y, Math.max(1.5 * dpr, rad), 0, Math.PI * 2);
      ctx.stroke();
    }
    this.wakeParticles = aliveWake;

    const aliveSpray = [];
    for (const sp of this.bowSpray) {
      sp.age += dt;
      if (sp.age >= sp.life) continue;
      sp.vel[1] -= 1.5 * dt;
      sp.pos[0] += sp.vel[0] * dt;
      sp.pos[1] += sp.vel[1] * dt;
      sp.pos[2] += sp.vel[2] * dt;
      aliveSpray.push(sp);
      const proj = this._project(sp.pos);
      if (!proj) continue;
      const alpha = (1 - sp.age / sp.life) * 0.72;
      ctx.fillStyle = `rgba(224, 242, 254, ${alpha.toFixed(2)})`;
      ctx.beginPath();
      ctx.arc(proj.x, proj.y, 1.8 * dpr, 0, Math.PI * 2);
      ctx.fill();
    }
    this.bowSpray = aliveSpray;
  }

  _drawStormRain(dt, dpr) {
    if (this.sceneTheme !== "storm") return;
    const ctx = this.ctx;
    const w = this.canvas.width;
    const h = this.canvas.height;
    ctx.strokeStyle = "rgba(186, 230, 253, 0.24)";
    ctx.lineWidth = 1 * dpr;
    ctx.beginPath();
    for (const r of this.rainDrops) {
      r.x = (r.x - dt * 0.22 + 1) % 1;
      r.y = (r.y + dt * r.v) % 1;
      const x = r.x * w;
      const y = r.y * h;
      ctx.moveTo(x, y);
      ctx.lineTo(x - r.l * 0.35 * dpr, y + r.l * dpr);
    }
    ctx.stroke();
  }

  _drawFinForceArrows(rollRad, pitchRad, yawRad, heaveY, dpr) {
    if (!this.finEnabled || this.mpuFault || Math.abs(this.finDeg) <= 0.8) return;
    const ctx = this.ctx;
    const transform = (pt) => this._rotatePoint(pt, rollRad, pitchRad, yawRad, heaveY);
    const finZ = 0.58;
    const finY = -0.12;

    [-1, 1].forEach((side) => {
      const bladeDeg = side < 0 ? this.finPortDeg : this.finStarboardDeg;
      if (Math.abs(bladeDeg) <= 0.8) return;
      const mag = Math.min(1, Math.abs(bladeDeg) / 28) * 0.46 + 0.12;
      const liftY = (bladeDeg >= 0 ? 1 : -1) * mag;
      const base = this._project(transform([side * 0.59, finY, finZ]));
      const tip = this._project(transform([side * 0.59, finY + liftY, finZ]));
      if (!base || !tip) return;
      ctx.strokeStyle = "#34d399";
      ctx.fillStyle = "#34d399";
      ctx.lineWidth = 2.4 * dpr;
      ctx.beginPath();
      ctx.moveTo(base.x, base.y);
      ctx.lineTo(tip.x, tip.y);
      ctx.stroke();

      const ang = Math.atan2(tip.y - base.y, tip.x - base.x);
      const head = 7 * dpr;
      ctx.beginPath();
      ctx.moveTo(tip.x, tip.y);
      ctx.lineTo(tip.x - head * Math.cos(ang - 0.5), tip.y - head * Math.sin(ang - 0.5));
      ctx.lineTo(tip.x - head * Math.cos(ang + 0.5), tip.y - head * Math.sin(ang + 0.5));
      ctx.closePath();
      ctx.fill();
    });
  }

  _drawUnderwaterPropulsion(rollRad, pitchRad, yawRad, heaveY, dpr) {
    const ctx = this.ctx;
    const transform = (pt) => this._rotatePoint(pt, rollRad, pitchRad, yawRad, heaveY);

    const shaftIn = this._project(transform([0, -0.21, -0.80]));
    const hub = this._project(transform([0, -0.23, -1.22]));
    const strutBaseL = this._project(transform([-0.14, -0.16, -1.14]));
    const strutBaseR = this._project(transform([0.14, -0.16, -1.14]));
    if (shaftIn && hub) {
      ctx.strokeStyle = "#94a3b8";
      ctx.lineWidth = 3 * dpr;
      ctx.beginPath();
      ctx.moveTo(shaftIn.x, shaftIn.y);
      ctx.lineTo(hub.x, hub.y);
      ctx.stroke();
    }
    if (hub && strutBaseL && strutBaseR) {
      ctx.strokeStyle = "#64748b";
      ctx.lineWidth = 2 * dpr;
      ctx.beginPath();
      ctx.moveTo(strutBaseL.x, strutBaseL.y);
      ctx.lineTo(hub.x, hub.y);
      ctx.lineTo(strutBaseR.x, strutBaseR.y);
      ctx.stroke();
    }

    if (hub) {
      const propColor = this.estopActive || !this.motorArmed ? "rgba(148, 163, 184, 0.72)" : "rgba(56, 189, 248, 0.78)";
      for (let i = 0; i < 4; i++) {
        const a = this.propAngle + (i * Math.PI) / 2;
        const tip = this._project(transform([Math.cos(a) * 0.16, -0.23 + Math.sin(a) * 0.16, -1.23]));
        const side = this._project(transform([Math.cos(a + 0.25) * 0.10, -0.23 + Math.sin(a + 0.25) * 0.10, -1.23]));
        if (tip && side) {
          ctx.fillStyle = propColor;
          ctx.strokeStyle = "#bae6fd";
          ctx.lineWidth = 1.2 * dpr;
          ctx.beginPath();
          ctx.moveTo(hub.x, hub.y);
          ctx.lineTo(tip.x, tip.y);
          ctx.lineTo(side.x, side.y);
          ctx.closePath();
          ctx.fill();
          ctx.stroke();
        }
      }
      ctx.fillStyle = this.estopActive ? "#ef4444" : "#f59e0b";
      ctx.beginPath();
      ctx.arc(hub.x, hub.y, 3.2 * dpr, 0, Math.PI * 2);
      ctx.fill();
    }
  }

  _drawAboveDeckDetails(rollRad, pitchRad, yawRad, heaveY, nowSec, dpr) {
    const ctx = this.ctx;
    const transform = (pt) => this._rotatePoint(pt, rollRad, pitchRad, yawRad, heaveY);

    [[-0.36, 0.38, 0.34, "#ef4444", "rgba(239,68,68,0.45)"], [0.36, 0.38, 0.34, "#22c55e", "rgba(34,197,94,0.45)"]].forEach(([x, y, z, col, glow]) => {
      const p = this._project(transform([x, y, z]));
      if (!p) return;
      ctx.fillStyle = glow;
      ctx.beginPath();
      ctx.arc(p.x, p.y, 6 * dpr, 0, Math.PI * 2);
      ctx.fill();
      ctx.fillStyle = col;
      ctx.beginPath();
      ctx.arc(p.x, p.y, 2.5 * dpr, 0, Math.PI * 2);
      ctx.fill();
    });

    const rdx = Math.cos(this.radarAngle) * 0.18;
    const rdz = Math.sin(this.radarAngle) * 0.18;
    const radL = this._project(transform([-rdx, 0.78, -0.22 - rdz]));
    const radR = this._project(transform([rdx, 0.78, -0.22 + rdz]));
    if (radL && radR) {
      ctx.strokeStyle = "#e2e8f0";
      ctx.lineWidth = 2.6 * dpr;
      ctx.beginPath();
      ctx.moveTo(radL.x, radL.y);
      ctx.lineTo(radR.x, radR.y);
      ctx.stroke();
    }

    const antTip = this._project(transform([0, 0.94, -0.22]));
    const mastTop = this._project(transform([0, 0.88, -0.22]));
    if (mastTop && antTip) {
      ctx.strokeStyle = "#cbd5e1";
      ctx.lineWidth = 1.8 * dpr;
      ctx.beginPath();
      ctx.moveTo(mastTop.x, mastTop.y);
      ctx.lineTo(antTip.x, antTip.y);
      ctx.stroke();

      const blinkRate = this.estopActive || this.mpuFault ? 7 : 4;
      const blink = Math.floor(nowSec * blinkRate) % 2 === 0;
      let ledColor = "#22c55e";
      let glowRgba = "rgba(34, 197, 94, 0.45)";
      if (this.estopActive || this.mpuFault || this.alarmLevel === "critical") {
        ledColor = blink ? "#ef4444" : "#7f1d1d";
        glowRgba = blink ? "rgba(239, 68, 68, 0.82)" : "rgba(127, 29, 29, 0.2)";
      } else if (this.servoTestMode || this.alarmLevel === "warning") {
        ledColor = "#f59e0b";
        glowRgba = "rgba(245, 158, 11, 0.55)";
      }

      const glowR = 14 * dpr;
      const g = ctx.createRadialGradient(antTip.x, antTip.y, 1 * dpr, antTip.x, antTip.y, glowR);
      g.addColorStop(0, glowRgba);
      g.addColorStop(1, "rgba(0,0,0,0)");
      ctx.fillStyle = g;
      ctx.beginPath();
      ctx.arc(antTip.x, antTip.y, glowR, 0, Math.PI * 2);
      ctx.fill();

      ctx.fillStyle = ledColor;
      ctx.beginPath();
      ctx.arc(antTip.x, antTip.y, 4.5 * dpr, 0, Math.PI * 2);
      ctx.fill();
    }
  }

  _drawHud(dpr) {
    const ctx = this.ctx;
    const w = this.canvas.width;
    const h = this.canvas.height;
    const m = 12 * dpr;
    const len = 14 * dpr;

    ctx.strokeStyle = this.estopActive ? "rgba(239, 68, 68, 0.65)" : "rgba(56, 189, 248, 0.45)";
    ctx.lineWidth = 1.5 * dpr;
    [
      [m, m + len, m, m, m + len, m],
      [w - m - len, m, w - m, m, w - m, m + len],
      [m, h - m - len, m, h - m, m + len, h - m],
      [w - m - len, h - m, w - m, h - m, w - m, h - m - len],
    ].forEach(([x1, y1, x2, y2, x3, y3]) => {
      ctx.beginPath();
      ctx.moveTo(x1, y1);
      ctx.lineTo(x2, y2);
      ctx.lineTo(x3, y3);
      ctx.stroke();
    });

    ctx.font = `600 ${11 * dpr}px ui-monospace, SFMono-Regular, Menlo, monospace`;
    ctx.textAlign = "left";
    ctx.textBaseline = "middle";

    const sceneLabels = { channel: "近海航道", harbor: "港口水域", storm: "远洋风暴", night: "夜间雷达" };
    const voyageLabels = { manual: "定航保持", patrol: "S型巡航", zigzag: "Z形操纵", circle: "回转盘旋" };
    const topText = `HDG ${this.headingDeg.toFixed(1)}°   ROLL ${this.rollDeg.toFixed(1)}°   PITCH ${this.pitchDeg.toFixed(1)}°`;
    const finLabel = this.mpuFault ? "SAFE 0°" : (this.finEnabled ? `${this.finDeg.toFixed(1)}°` : "OFF");
    const botText = `RPM ${Math.round(this.rpm)}   RUD ${this.rudderDeg.toFixed(1)}°→${this.rudderBladeDeg.toFixed(1)}°   FIN ${finLabel}`;
    const envText = `${sceneLabels[this.sceneTheme] || "近海航道"} · ${voyageLabels[this.voyageMode] || "定航保持"}`;

    let safetyText = `${this.boardRev || "A6"} · ARMED`;
    let safetyStroke = "rgba(34, 197, 94, 0.5)";
    let safetyColor = "#86efac";
    if (this.estopActive) {
      safetyText = `${this.boardRev || "A6"} · E-STOP`;
      safetyStroke = "rgba(239, 68, 68, 0.78)";
      safetyColor = "#fca5a5";
    } else if (this.mpuFault) {
      safetyText = `${this.boardRev || "A6"} · IMU FAULT`;
      safetyStroke = "rgba(239, 68, 68, 0.78)";
      safetyColor = "#fca5a5";
    } else if (this.servoTestMode) {
      safetyText = `${this.boardRev || "A6"} · SERVO CAL`;
      safetyStroke = "rgba(245, 158, 11, 0.65)";
      safetyColor = "#fcd34d";
    } else if (!this.motorArmed) {
      safetyText = `${this.boardRev || "A6"} · LOCKED`;
      safetyStroke = "rgba(148, 163, 184, 0.55)";
      safetyColor = "#cbd5e1";
    }

    const drawPill = (x, y, text, stroke = "rgba(56, 189, 248, 0.28)", color = "#bae6fd") => {
      const tw = ctx.measureText(text).width + 16 * dpr;
      const th = 22 * dpr;
      ctx.fillStyle = "rgba(6, 16, 30, 0.76)";
      ctx.strokeStyle = stroke;
      ctx.lineWidth = 1 * dpr;
      ctx.beginPath();
      ctx.roundRect ? ctx.roundRect(x, y, tw, th, 4 * dpr) : ctx.rect(x, y, tw, th);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = color;
      ctx.fillText(text, x + 8 * dpr, y + th * 0.52);
    };

    drawPill(m + 6 * dpr, m + 6 * dpr, topText);
    drawPill(m + 6 * dpr, h - m - 28 * dpr, botText);
    const envW = ctx.measureText(envText).width + 16 * dpr;
    drawPill(w - m - 6 * dpr - envW, m + 6 * dpr, envText);
    const safeW = ctx.measureText(safetyText).width + 16 * dpr;
    drawPill(w - m - 6 * dpr - safeW, h - m - 28 * dpr, safetyText, safetyStroke, safetyColor);
  }

  _startLoop() {
    const render = (now) => {
      const dt = Math.min(0.1, (now - this.lastTime) / 1000);
      this.lastTime = now;
      const nowSec = now / 1000;

      if (this.ctx && this.canvas) {
        const dpr = this._fitCanvas();

        if (!this.dragging) {
          const k = 1 - Math.exp(-dt * 8);
          this.camYaw += (this.targetCamYaw - this.camYaw) * k;
          this.camPitch += (this.targetCamPitch - this.camPitch) * k;
          this.camDist += (this.targetCamDist - this.camDist) * k;
        }

        const propAllowed = this.motorArmed && !this.estopActive && !this.servoTestMode && !this.mpuFault;
        const effectiveRpm = propAllowed ? this.rpm : 0;
        const speedNorm = Math.max(0, effectiveRpm / 1500);
        this.seaOffset += dt * speedNorm * 1.8;
        if (effectiveRpm > 15) {
          this.propAngle += dt * (1.2 + speedNorm * 22);
        }
        this.radarAngle += dt * 3.2;

        const ctx = this.ctx;
        ctx.clearRect(0, 0, this.canvas.width, this.canvas.height);

        this._drawBackdropAndHorizon(nowSec, dt, dpr);
        this._drawSeaGrid(nowSec, dpr);
        this._drawWaterCompass(dpr);

        const rollRad = (this.rollDeg * Math.PI) / 180;
        const pitchRad = (this.pitchDeg * Math.PI) / 180;
        const yawRad = ((this.headingDeg - 90) * Math.PI) / 180;
        const heaveY = this._waveAmpFactor() * 0.022 * Math.sin(nowSec * 1.8);

        this._updateAndDrawWorldProps(dt, yawRad, nowSec, dpr);
        this._updateAndDrawWakeAndSpray(dt, yawRad, dpr);

        const faces = this._buildBoatFaces(rollRad, pitchRad, yawRad, heaveY);
        const propCam = this._toCamera(this._rotatePoint([0, -0.23, -1.22], rollRad, pitchRad, yawRad, heaveY));
        const propDistSq = propCam[0] * propCam[0] + propCam[1] * propCam[1] + propCam[2] * propCam[2];
        let propDrawn = false;

        for (const f of faces) {
          if (!propDrawn && f.distSq < propDistSq) {
            this._drawUnderwaterPropulsion(rollRad, pitchRad, yawRad, heaveY, dpr);
            propDrawn = true;
          }
          ctx.beginPath();
          f.projPts.forEach((p, idx) => {
            if (idx === 0) ctx.moveTo(p.x, p.y);
            else ctx.lineTo(p.x, p.y);
          });
          ctx.closePath();
          ctx.fillStyle = f.color;
          ctx.fill();
          ctx.strokeStyle = f.stroke;
          ctx.lineWidth = 0.85 * dpr;
          ctx.stroke();
        }
        if (!propDrawn) {
          this._drawUnderwaterPropulsion(rollRad, pitchRad, yawRad, heaveY, dpr);
        }

        this._drawFinForceArrows(rollRad, pitchRad, yawRad, heaveY, dpr);
        this._drawAboveDeckDetails(rollRad, pitchRad, yawRad, heaveY, nowSec, dpr);
        this._drawStormRain(dt, dpr);
        this._drawHud(dpr);
      }

      requestAnimationFrame(render);
    };
    requestAnimationFrame(render);
  }
}

window.Boat3DViewer = Boat3DViewer;
