/* =====================================================================
 * 船舶多系统数字孪生控制与故障监测报警平台 —— 前端主逻辑
 * ===================================================================== */

// ---------------- 元数据 ----------------
const CHANNEL_META = {
  heading:     { name: "航向角",   unit: "°",   color: "#38bdf8", min: 0,   max: 360,  digits: 1 },
  roll:        { name: "横摇角",   unit: "°",   color: "#f472b6", min: -45, max: 45,   digits: 2 },
  pitch:       { name: "纵摇角",   unit: "°",   color: "#a78bfa", min: -30, max: 30,   digits: 2 },
  rpm:         { name: "主机转速", unit: "RPM", color: "#22c55e", min: 0,   max: 3200, digits: 0 },
  temp:        { name: "机舱温度", unit: "°C",  color: "#fb923c", min: 0,   max: 100,  digits: 1 },
  water_level: { name: "舱底水位", unit: "%",   color: "#60a5fa", min: 0,   max: 100,  digits: 1 },
  voltage:     { name: "供电电压", unit: "V",   color: "#facc15", min: 0,   max: 15,   digits: 2 },
};

const SUBSYSTEM_META = {
  cooling:    { title: "🌡️ 主机冷却" },
  bilge:      { title: "💧 舱底排水" },
  power:      { title: "⚡ 主/备供电" },
  fin:        { title: "🛡️ 减摇鳍 / 横摇" },
  propulsion: { title: "⚙️ 推进离合" },
  rudder:     { title: "🧭 舵机液压" },
};

const STEPPER_LABELS = {
  bilge: ["水位监测", "启泵指令", "排水运行", "水位恢复"],
  power: ["主电监测", "启动备机", "建压发电", "合闸恢复"],
};

const SCENARIO_GROUPS = [
  { title: "主机冷却", items: [
    ["cooling_low_flow", "冷却流量不足", "danger"],
    ["cooling_high_temp_only", "高温(流量正常)", "warning"],
  ]},
  { title: "舱底排水", items: [
    ["bilge_normal_drain", "进水·正常排水", "primary"],
    ["bilge_pump_no_start", "进水·泵未启动", "danger"],
    ["bilge_pump_low_capacity", "进水·排水不足", "danger"],
  ]},
  { title: "横摇 / 鳍", items: [
    ["wave_large", "海浪变大", "warning"],
    ["fin_jam", "减摇鳍卡滞", "danger"],
  ]},
  { title: "供电切换", items: [
    ["power_loss_ok", "失电·备用恢复", "primary"],
    ["power_backup_start_fail", "备用机启动失败", "danger"],
    ["power_backup_output_fail", "备用机输出异常", "danger"],
    ["power_breaker_fail", "备用接入失败", "danger"],
    ["power_bus_not_recovered", "母线未恢复", "danger"],
  ]},
  { title: "推进离合", items: [
    ["clutch_slip", "离合器意外脱开", "danger"],
    ["neutral_gear", "主动挂空挡", "secondary"],
  ]},
  { title: "舵机液压", items: [
    ["rudder_bypass_open", "旁通阀开启", "warning"],
  ]},
];
const SCENARIO_NAMES = { normal: "正常运行" };
SCENARIO_GROUPS.forEach((g) => g.items.forEach(([k, n]) => (SCENARIO_NAMES[k] = n)));

const FAULT_TYPE_NAMES = {
  DISCONNECT: "断线", CRIT_HIGH: "严重超上限", CRIT_LOW: "严重超下限", WARN_HIGH: "偏高预警", WARN_LOW: "偏低预警",
  SPIKE: "信号突变", STUCK: "数值卡死", DRIFT: "零点漂移",
  COOLING_LOW_FLOW: "冷却流量不足", COOLING_TEMP_HIGH: "冷却液高温",
  BILGE_HIGH: "舱底水位高", PUMP_NO_START: "排水泵未启动", PUMP_INEFFECTIVE: "排水未能控制水位",
  ROLL_OVER_LIMIT: "横摇超限", FIN_JAM: "减摇鳍卡滞",
  MAIN_POWER_LOSS: "主电源失电", BACKUP_START_FAIL: "备用机启动失败", BACKUP_OUTPUT_ABNORMAL: "备用机输出异常",
  BACKUP_BREAKER_FAIL: "备用接入失败", BUS_NOT_RECOVERED: "母线未恢复",
  CLUTCH_DISENGAGED: "离合器脱开", RUDDER_HYD_WEAK: "液压驱动力不足",
  ESTOP_ACTIVE: "急停触发", LINK_LOST: "通信断联急停", MPU_FAULT: "MPU6050 故障保护",
};
const CHANNEL_DISPLAY = {
  cooling: "主机冷却系统", bilge: "舱底排水系统", power: "主/备供电系统",
  fin: "减摇鳍系统", propulsion: "推进传动系统", rudder: "舵机液压系统",
  safety: "安全联锁系统",
};

// ---------------- 状态 ----------------
const MAX_POINTS = 150;
const SPARK_POINTS = 60;
const waveHistory = {};
Object.keys(CHANNEL_META).forEach((k) => (waveHistory[k] = []));
const visibleChannels = new Set(["heading", "roll", "rpm", "temp", "water_level"]);

let soundEnabled = true;
let audioCtx = null;
let lastBeepTime = 0;
let latestAlarmLog = [];
let latestScenarioLog = [];
let currentMode = "sim";
let currentLinkage = "off";
let finEnabledState = true;
let motorArmedState = true;
let estopActiveState = false;
let servoTestActiveState = false;
let mpuFaultState = false;
let wavePaused = false;
let waveHoverRatio = null;
let alarmFilter = "all";
let lastAlarmSig = "";
let lastScenarioSig = "";
let frameCount = 0;
let lastFrameTs = 0;
let autoRandomTimer = null;
let blindHiddenTs = null;
let latestRandomEvent = null;

const isSimInteractive = () => currentMode === "sim" || currentLinkage !== "off";

const $ = (id) => document.getElementById(id);
const fmt = (v, d = 1) => (v === null || v === undefined || Number.isNaN(Number(v)) ? "--" : Number(v).toFixed(d));
const boat3d = new window.Boat3DViewer("boat3dCanvas");

// ================= 1. 初始化 UI 骨架 =================
function initSensorCards() {
  $("sensorGrid").innerHTML = Object.entries(CHANNEL_META)
    .map(([key, meta]) => `
      <div class="sensor-card" id="card-${key}" style="--ch-accent:${meta.color}">
        <div class="sensor-top">
          <span class="sensor-name">${meta.name}</span>
          <span class="status-pill normal" id="pill-${key}">正常</span>
        </div>
        <div class="sensor-value"><span id="val-${key}">--</span><span class="sensor-unit">${meta.unit}</span></div>
        <canvas class="sparkline" id="spark-${key}"></canvas>
        <div class="sensor-fault-tag" id="fault-${key}"></div>
      </div>`)
    .join("");

  $("faultChannelSelect").innerHTML = Object.entries(CHANNEL_META)
    .map(([k, m]) => `<option value="${k}">${m.name} (${k})</option>`)
    .join("");
}

function initChartToggles() {
  const container = $("chartToggles");
  container.innerHTML = Object.entries(CHANNEL_META)
    .map(([key, meta]) => `
      <label class="toggle-chip" style="border-color:${meta.color}66">
        <input type="checkbox" ${visibleChannels.has(key) ? "checked" : ""} data-ch="${key}" />
        <span style="color:${meta.color}">●</span>${meta.name}
        <b id="legend-${key}" style="color:${meta.color}">--</b>
      </label>`)
    .join("");

  container.addEventListener("change", (e) => {
    const ch = e.target.dataset.ch;
    if (!ch) return;
    if (e.target.checked) visibleChannels.add(ch);
    else visibleChannels.delete(ch);
    drawWaveform();
  });
}

function metricRow(label, id) {
  return `<div><span>${label}</span><b id="${id}">--</b></div>`;
}

function initSubsystemCards() {
  const metrics = {
    cooling:    [["冷却流量", "m-flow"], ["冷却液温", "m-ctemp"], ["主机转速", "m-crpm"], ["主机状态", "m-eng"]],
    bilge:      [["舱底水位", "m-water"], ["启泵指令", "m-pumpcmd"], ["泵端供电", "m-pumppwr"], ["泵运行", "m-pumprun"]],
    power:      [["母线电压", "m-bus"], ["备用机转速", "m-genrpm"], ["输出 V/Hz", "m-genout"], ["断路器", "m-brk"]],
    fin:        [["横摇角", "m-roll"], ["鳍角指令", "m-fintgt"], ["鳍角实际", "m-finact"], ["跟踪误差", "m-finerr"]],
    propulsion: [["推进指令", "m-propcmd"], ["离合器", "m-clutch"], ["主机转速", "m-prpm"], ["推进轴转速", "m-shaft"]],
    rudder:     [["舵角指令", "m-rudtgt"], ["舵角实际", "m-rudact"], ["油缸压差", "m-dp"], ["工况需求", "m-dpreq"]],
  };
  $("subsystemGrid").innerHTML = Object.entries(SUBSYSTEM_META)
    .map(([k, meta]) => {
      const steps = STEPPER_LABELS[k]
        ? `<div class="sub-stepper" id="stepper-${k}">${STEPPER_LABELS[k].map((s, idx) => `<div class="step-pill" id="step-${k}-${idx}">${s}</div>`).join("")}</div>`
        : "";
      return `
        <div class="sub-card" id="subcard-${k}">
          <div class="sub-head">
            <span class="sub-title">${meta.title}</span>
            <span class="sub-state" id="sub-${k}">--</span>
          </div>
          <div class="sub-metrics">${metrics[k].map(([l, id]) => metricRow(l, id)).join("")}</div>
          ${steps}
        </div>`;
    })
    .join("");
}

function initScenarioButtons() {
  $("scenarioGroups").innerHTML = SCENARIO_GROUPS
    .map((g) => `
      <div class="scenario-group">
        <div class="scenario-group-title">${g.title}</div>
        <div class="scenario-group-btns">
          ${g.items.map(([k, n, style]) => `<button class="btn btn-${style} btn-sm" data-scenario="${k}">${n}</button>`).join("")}
        </div>
      </div>`)
    .join("");
}

// ================= 2. 工具：Canvas 高清适配 / Toast / 请求 =================
function fitCanvas(canvas) {
  const dpr = window.devicePixelRatio || 1;
  const w = Math.max(1, Math.round(canvas.clientWidth * dpr));
  const h = Math.max(1, Math.round(canvas.clientHeight * dpr));
  if (canvas.width !== w || canvas.height !== h) {
    canvas.width = w;
    canvas.height = h;
  }
  return dpr;
}

let toastTimer = null;
function toast(msg, isError = false) {
  const el = $("toast");
  el.textContent = msg;
  el.className = `toast show${isError ? " error" : ""}`;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => (el.className = "toast"), 1800);
}

async function postJson(url, payload = {}, okMsg = null) {
  try {
    const res = await fetch(url, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(payload),
    });
    const data = await res.json();
    if (data.ok === false) toast(`操作失败：${data.error || res.status}`, true);
    else if (okMsg) toast(okMsg);
    return data;
  } catch (err) {
    toast(`请求失败：${err.message}`, true);
    return { ok: false };
  }
}

// ================= 3. 声音报警 =================
function playAlarmBeep(severity) {
  if (!soundEnabled) return;
  const now = Date.now();
  const interval = severity === "critical" ? 900 : 2000;
  if (now - lastBeepTime < interval) return;
  lastBeepTime = now;
  try {
    if (!audioCtx) audioCtx = new (window.AudioContext || window.webkitAudioContext)();
    if (audioCtx.state === "suspended") audioCtx.resume();
    const osc = audioCtx.createOscillator();
    const gain = audioCtx.createGain();
    osc.type = severity === "critical" ? "square" : "sine";
    osc.frequency.value = severity === "critical" ? 880 : 580;
    gain.gain.setValueAtTime(0.06, audioCtx.currentTime);
    gain.gain.exponentialRampToValueAtTime(0.001, audioCtx.currentTime + 0.18);
    osc.connect(gain);
    gain.connect(audioCtx.destination);
    osc.start();
    osc.stop(audioCtx.currentTime + 0.19);
  } catch (_) {}
}

// ================= 4. 主渲染 =================
let buzzerMuted = null;
let buzzerPending = null;
let buzzerTimer;
function renderBuzzer() {
  const btn = $("buzzerBtn");
  btn.disabled = typeof buzzerMuted !== "boolean" || buzzerPending !== null;
  btn.textContent = buzzerPending !== null ? "等待板端确认…" :
    buzzerMuted ? "🔕 已静音 · 恢复蜂鸣器" : "静音蜂鸣器";
  btn.classList.toggle("btn-warning", buzzerMuted === true);
  btn.classList.toggle("btn-secondary", buzzerMuted !== true);
  btn.title = typeof buzzerMuted === "boolean" ?
    "仅控制板载蜂鸣器，静音持续至手动恢复或开发板重启" : "等待支持静音的 A6 硬件连接";
}

function renderStuckToggle(ignored) {
  const btn = $("ignoreStuckBtn");
  btn.setAttribute("aria-pressed", String(ignored));
  btn.textContent = ignored ? "测试中 · 恢复卡死检测" : "忽略数据卡死";
  btn.classList.toggle("btn-warning", ignored);
  btn.classList.toggle("btn-secondary", !ignored);
  btn.disabled = false;
}

function updateDashboard(frame) {
  buzzerMuted = frame.buzzer_muted;
  if (buzzerPending !== null && buzzerPending === buzzerMuted) {
    clearTimeout(buzzerTimer);
    buzzerPending = null;
    toast(buzzerMuted ? "板载蜂鸣器已静音，报警仍有效" : "板载蜂鸣器已恢复");
  }
  renderBuzzer();
  frameCount++;
  const sensors = frame.sensors || {};
  const act = frame.actuators || {};
  const sub = frame.subsystems || {};
  const diag = frame.diagnostics || {};
  if (typeof diag.ignore_stuck === "boolean" && !$("ignoreStuckBtn").dataset.pending) {
    renderStuckToggle(diag.ignore_stuck);
  }
  const chStatus = diag.channel_status || {};
  const summary = diag.summary || { overall: "normal", unacked_count: 0, active_count: 0 };
  const activeAlarms = diag.active_alarms || [];
  const injected = frame.faults_injected || {};

  renderModeAndHealth(frame, summary, activeAlarms);
  renderSensors(sensors, chStatus, injected, frame);
  renderAttitude(frame, sensors, act, sub, summary);
  renderSubsystems(frame, sensors, act, sub, diag, activeAlarms);
  if (!wavePaused) drawWaveform();
  latestScenarioLog = frame.scenario_log || [];
  renderIgnored(diag.ignored_alarms || []);
  renderAlarms(diag.alarm_log || []);
  renderScenarioLog();
}

function renderModeAndHealth(frame, summary, activeAlarms) {
  currentMode = frame.mode || "sim";
  currentLinkage = frame.linkage_mode || "off";
  const boardRev = frame.board_rev || frame.hw_board_rev || "";
  const revSuffix = boardRev ? ` · ${boardRev}` : "";
  const modeBadge = $("modeBadge");
  const wifiBtn = $("wifiToggleBtn");
  const serialBtn = $("connectSerialBtn");
  modeBadge.classList.remove("serial", "wifi", "hybrid", "sim-master");

  if (currentMode === "serial") {
    if (currentLinkage === "hybrid") {
      modeBadge.textContent = `A·半物理混合 (${frame.port}${revSuffix})`;
      modeBadge.classList.add("hybrid");
    } else if (currentLinkage === "sim_master") {
      modeBadge.textContent = `B·仿真主控 (${frame.port}${revSuffix})`;
      modeBadge.classList.add("sim-master");
    } else {
      modeBadge.textContent = `串口模式 (${frame.port}${revSuffix})`;
      modeBadge.classList.add("serial");
    }
    wifiBtn.textContent = "📡 开启 Wi-Fi 接收";
    if (serialBtn) serialBtn.textContent = "断开串口";
  } else if (currentMode === "wifi") {
    const peer = frame.wifi_remote ? "已连 " + frame.wifi_remote : "等待 ESP32 连入...";
    if (currentLinkage === "hybrid") {
      modeBadge.textContent = `A·半物理混合 (Wi-Fi ${peer}${revSuffix})`;
      modeBadge.classList.add("hybrid");
    } else if (currentLinkage === "sim_master") {
      modeBadge.textContent = `B·仿真主控 (Wi-Fi ${peer}${revSuffix})`;
      modeBadge.classList.add("sim-master");
    } else {
      modeBadge.textContent = `Wi-Fi 无线 (${peer}${revSuffix})`;
      modeBadge.classList.add("wifi");
    }
    wifiBtn.textContent = "⏹ 切回仿真模式";
    if (serialBtn) serialBtn.textContent = "连接串口";
  } else {
    modeBadge.textContent = "内置仿真模式";
    wifiBtn.textContent = "📡 开启 Wi-Fi 接收";
    if (serialBtn) serialBtn.textContent = "连接串口";
  }

  document.querySelectorAll("#linkageModeGroup .seg").forEach((s) =>
    s.classList.toggle("active", s.dataset.linkage === currentLinkage));

  // 安全联锁状态（电机解锁 / 急停 / 通信断联 / MPU6050 保护 / 舵机调试）
  const safety = frame.safety || {};
  if (safety.motor_armed !== undefined) motorArmedState = !!safety.motor_armed;
  if (safety.estop_active !== undefined) estopActiveState = !!safety.estop_active;
  if (safety.servo_test_mode !== undefined) servoTestActiveState = !!safety.servo_test_mode;
  if (safety.mpu_fault !== undefined) mpuFaultState = !!safety.mpu_fault;

  const armBtn = $("motorArmBtn");
  if (armBtn) {
    if (motorArmedState) {
      armBtn.textContent = "🔓 电机已解锁 (点此锁定)";
      armBtn.className = "btn btn-success btn-sm";
    } else {
      armBtn.textContent = "🔒 电机已锁定 (点此解锁)";
      armBtn.className = "btn btn-secondary btn-sm";
    }
  }
  const estopBtn = $("estopBtn");
  if (estopBtn) {
    estopBtn.textContent = estopActiveState ? "↺ 解除急停" : "🛑 急停";
    estopBtn.className = `btn btn-estop btn-sm${estopActiveState ? " is-estopped" : ""}`;
  }
  const safetyBadge = $("safetyBadge");
  if (safetyBadge) {
    if (estopActiveState) {
      safetyBadge.textContent = safety.link_lost ? "🚨 断联急停" : "🚨 急停锁定";
      safetyBadge.className = "safety-badge crit";
    } else if (mpuFaultState) {
      safetyBadge.textContent = "⚠ MPU6050保护";
      safetyBadge.className = "safety-badge crit";
    } else if (servoTestActiveState) {
      safetyBadge.textContent = "🔧 舵机调试(锁桨)";
      safetyBadge.className = "safety-badge warn";
    } else if (!motorArmedState) {
      safetyBadge.textContent = "🔒 电机锁定";
      safetyBadge.className = "safety-badge locked";
    } else {
      safetyBadge.textContent = "🔓 电机已解锁";
      safetyBadge.className = "safety-badge";
    }
  }
  const testBtn = $("servoTestToggleBtn");
  if (testBtn) {
    testBtn.textContent = servoTestActiveState ? "⏹ 退出独立调试 (恢复闭环)" : "🔧 进入独立调试 (锁电机)";
    testBtn.className = `btn btn-sm ${servoTestActiveState ? "btn-danger" : "btn-warning"}`;
  }
  if (frame.servo_cal && frame.servo_cal.saved !== undefined) {
    const saveEl = $("configSaveStatus");
    if (saveEl) {
      saveEl.textContent = frame.servo_cal.saved ? "✔ 参数已保存" : "未保存";
      saveEl.className = `save-status-pill${frame.servo_cal.saved ? " saved" : ""}`;
    }
  }

  const overall = summary.overall || "normal";
  $("systemHealthDot").className = "brand-dot " + (overall !== "normal" ? overall : "");
  $("unackedCount").textContent = summary.unacked_count ?? 0;

  const overallText = { normal: "正常", warning: "预警", critical: "故障报警" }[overall];
  $("kpiOverall").className = `kpi-card ${overall}`;
  $("kpiOverallVal").textContent = overallText;
  $("kpiActive").textContent = summary.active_count ?? activeAlarms.length;
  $("kpiUnacked").textContent = summary.unacked_count ?? 0;
  const sc = frame.active_scenario || "normal";
  const latestEntry = latestScenarioLog[0];
  const isBlindActive = blindHiddenTs !== null && latestEntry && Math.abs(latestEntry.injected_at - blindHiddenTs) < 0.05;
  $("kpiScenario").textContent = !isSimInteractive()
    ? (boardRev ? `硬件实测 (${boardRev})` : "硬件实测")
    : isBlindActive
      ? "🙈 未知盲测事件（待揭晓）"
      : (frame.active_scenario_label || SCENARIO_NAMES[sc] || sc);

  document.querySelectorAll("[data-scenario]").forEach((b) =>
    b.classList.toggle("is-active", !isBlindActive && b.dataset.scenario === sc && sc !== "normal"));

  const banner = $("alarmBanner");
  if (activeAlarms.length) {
    const sorted = [...activeAlarms].sort((a, b) =>
      (b.severity === "critical") - (a.severity === "critical") || (a.acknowledged - b.acknowledged) || b.timestamp - a.timestamp);
    const top = sorted[0];
    const more = activeAlarms.length > 1 ? `（另有 ${activeAlarms.length - 1} 条）` : "";
    banner.className = `alarm-banner ${overall === "critical" ? "" : "warning"}`;
    $("alarmBannerText").textContent = `${channelLabel(top)} · ${top.message} ${more}`;
  } else {
    banner.className = "alarm-banner hidden";
  }

  if (summary.unacked_count > 0 && overall !== "normal") playAlarmBeep(overall);
}

function renderSensors(sensors, chStatus, injected, frame = {}) {
  const labelMap = { normal: "正常", warning: "预警", critical: "故障报警" };
  const boardRev = frame.board_rev || frame.hw_board_rev || "";
  Object.entries(CHANNEL_META).forEach(([ch, meta]) => {
    const val = sensors[ch];
    const st = chStatus[ch] || "normal";
    $(`card-${ch}`).className = `sensor-card ${st}`;
    const pill = $(`pill-${ch}`);
    pill.className = `status-pill ${st}`;
    pill.textContent = labelMap[st] || "正常";
    const text = val === null || val === undefined ? "断线" : Number(val).toFixed(meta.digits);
    $(`val-${ch}`).textContent = text;
    $(`legend-${ch}`).textContent = text;
    let faultTag = injected[ch] ? `已注入: ${injected[ch]}` : "";
    if (!faultTag && ch === "voltage" && frame.mode && frame.mode !== "sim") {
      if (frame.battery_cells === 2) {
        if (frame.battery_present === false) {
          faultTag = `${boardRev || "2S"} · USB台架(未接电池)`;
        } else {
          faultTag = `${boardRev || "ESP32"} · 2S实测(6.6~9.6V)`;
        }
      } else if (frame.hw_board_rev) {
        faultTag = frame.hw_battery_present === false
          ? `${frame.hw_board_rev} · USB台架联动`
          : `${frame.hw_board_rev} · 联动仿真供电`;
      }
    }
    $(`fault-${ch}`).textContent = faultTag;

    if (!wavePaused) {
      waveHistory[ch].push(val === null || val === undefined ? null : Number(val));
      if (waveHistory[ch].length > MAX_POINTS) waveHistory[ch].shift();
    }
    drawSparkline(ch, st);
  });
}

function setCenterBar(barId, value, range) {
  const pct = Math.min(50, (Math.abs(value) / range) * 50);
  const bar = $(barId);
  bar.style.width = `${pct}%`;
  bar.style.left = value >= 0 ? "50%" : `${50 - pct}%`;
}
function setMarker(markerId, value, range) {
  const clamped = Math.max(-range, Math.min(range, value));
  $(markerId).style.left = `${50 + (clamped / range) * 50}%`;
}

function renderAttitude(frame, sensors, act, sub, summary) {
  const heading = sensors.heading ?? 0;
  const targetH = frame.targets?.heading ?? 0;
  const roll = sensors.roll ?? 0;
  const pitch = sensors.pitch ?? 0;

  $("actualHeadingNeedle").setAttribute("transform", `rotate(${heading} 90 90)`);
  $("targetHeadingNeedle").setAttribute("transform", `rotate(${targetH} 90 90)`);
  $("compassVal").textContent = sensors.heading == null ? "--°" : `${heading.toFixed(1)}°`;
  $("compassTarget").textContent = `${targetH.toFixed(0)}°`;

  $("hullShape").setAttribute("transform", `rotate(${Math.max(-45, Math.min(45, roll))} 90 96)`);
  $("rollWidgetVal").textContent = sensors.roll == null ? "--°" : `${roll.toFixed(1)}°`;
  $("rollTargetVal").textContent = `${(frame.targets?.roll ?? 0).toFixed(1)}°`;
  $("pitchWidgetVal").textContent = sensors.pitch == null ? "--°" : `${pitch.toFixed(1)}°`;

  const rudder = act.rudder_angle ?? 0;
  const rudderActual = sub.rudder_actual ?? rudder;
  const rudderBlade = act.rudder_blade_angle ?? window.Boat3DViewer.computeRudderBladeDeg(rudderActual);
  const rudderUs = act.rudder_us ?? 1500;
  const finAngle = act.fin_angle ?? 0;
  const finActual = sub.fin_actual ?? finAngle;
  const finCalc = window.Boat3DViewer.computeFinBladeDeg(finActual);
  const finPort = act.fin_port_angle ?? finCalc.port;
  const finStarboard = act.fin_starboard_angle ?? finCalc.starboard;
  const finUs = act.fin_us ?? 1500;
  const pwm = act.motor_pwm ?? 0;
  finEnabledState = act.fin_enabled ?? true;
  const safety = frame.safety || {};

  // 联动 2D 横摇仪中的左右减摇鳍叶片偏转
  $("finBladeL").setAttribute("transform", `rotate(${Math.max(-35, Math.min(35, finPort))} 45 104)`);
  $("finBladeR").setAttribute("transform", `rotate(${Math.max(-35, Math.min(35, -finStarboard))} 135 104)`);
  const finColor = safety.mpu_fault ? "#ef4444" : (finEnabledState ? "#10b981" : "#475569");
  $("finBladeL").querySelector("polygon, path, rect").setAttribute("fill", finColor);
  $("finBladeR").querySelector("polygon, path, rect").setAttribute("fill", finColor);

  $("rudderVal").textContent = `${rudder.toFixed(1)}°`;
  $("rudderActualVal").textContent = `${rudderActual.toFixed(1)}°`;
  if ($("rudderBladeVal")) $("rudderBladeVal").textContent = `${Number(rudderBlade).toFixed(1)}°`;
  if ($("rudderUsVal")) $("rudderUsVal").textContent = `${Math.round(rudderUs)}µs`;
  $("finVal").textContent = finEnabledState ? `${finAngle.toFixed(1)}°` : "已关闭";
  $("finActualVal").textContent = `${finActual.toFixed(1)}°`;
  if ($("finUsVal")) $("finUsVal").textContent = `${Math.round(finUs)}µs`;
  $("pwmVal").textContent = `${pwm.toFixed(1)}%`;
  $("pwmBar").style.width = `${Math.max(0, Math.min(100, pwm))}%`;
  setCenterBar("rudderBar", rudder, 34);
  setMarker("rudderActualMarker", rudderActual, 34);
  setCenterBar("finBar", finAngle, 30);
  setMarker("finActualMarker", finActual, 30);

  const finBtn = $("finToggleBtn");
  finBtn.textContent = finEnabledState ? "🛡️ 减摇鳍: 开启" : "🛡️ 减摇鳍: 关闭";
  finBtn.className = `btn btn-sm ${finEnabledState ? "btn-success" : "btn-secondary"}`;

  const voyageMode = frame.voyage_mode || "manual";
  document.querySelectorAll("#voyageModeGroup .seg").forEach((s) =>
    s.classList.toggle("active", s.dataset.voyage === voyageMode));

  boat3d.updateState({
    heading: sensors.heading,
    targetHeading: targetH,
    roll: sensors.roll,
    pitch: sensors.pitch,
    rudder: rudderActual,
    rudderBlade,
    finAngle: finActual,
    finPort,
    finStarboard,
    finEnabled: finEnabledState,
    rpm: sub.shaft_rpm ?? sensors.rpm,
    alarmLevel: summary.overall || "normal",
    seaState: frame.sea_state || "normal",
    voyageMode,
    motorArmed: safety.motor_armed ?? motorArmedState,
    estopActive: safety.estop_active ?? estopActiveState,
    mpuFault: safety.mpu_fault ?? mpuFaultState,
    servoTestMode: safety.servo_test_mode ?? servoTestActiveState,
    boardRev: frame.board_rev || frame.hw_board_rev || "A6",
  });
}

const tag = (on, onText, offText, bad = false) =>
  `<span class="tag ${on ? "on" : bad ? "bad" : "off"}">${on ? onText : offText}</span>`;
const setHtml = (id, html) => { const el = $(id); if (el && el.innerHTML !== html) el.innerHTML = html; };
const setText = (id, txt) => { const el = $(id); if (el) el.textContent = txt; };

function applyStepper(key, statuses) {
  statuses.forEach((st, idx) => {
    const el = $(`step-${key}-${idx}`);
    if (el) el.className = `step-pill ${st}`;
  });
}

function renderSubsystems(frame, sensors, act, sub, diag, activeAlarms) {
  const states = diag.subsystem_states || {};
  const cmds = diag.commands || {};
  const hasSub = Object.keys(sub).length > 0;

  Object.keys(SUBSYSTEM_META).forEach((k) => {
    const alarms = activeAlarms.filter((a) => a.channel === k);
    const level = alarms.some((a) => a.severity === "critical") ? "critical" : alarms.length ? "warning" : "normal";
    $(`subcard-${k}`).className = `sub-card ${level}`;
    const st = hasSub ? states[k] || "正常" : "无子系统数据";
    setText(`sub-${k}`, st);
  });
  if (!hasSub) return;

  const rpm = sensors.rpm;
  setText("m-flow", `${fmt(sub.coolant_flow)} L/min`);
  setText("m-ctemp", `${fmt(sensors.temp)} °C`);
  setText("m-crpm", `${fmt(rpm, 0)}`);
  setHtml("m-eng", tag((rpm ?? 0) > 300, "运行", "停机"));

  setText("m-water", `${fmt(sensors.water_level)} %`);
  setHtml("m-pumpcmd", tag(!!cmds.pump_cmd, "启泵", "停泵"));
  setHtml("m-pumppwr", tag(!!sub.pump_powered, "有电", "失压", true));
  setHtml("m-pumprun", tag(!!sub.pump_running, "运行", "停止", !!cmds.pump_cmd));

  // 舱底排水状态机步进条
  const bilgeSt = states.bilge || "正常";
  if (bilgeSt === "正常") {
    applyStepper("bilge", ["done", "idle", "idle", "done"]);
  } else if (bilgeSt.includes("启泵等待")) {
    applyStepper("bilge", ["fail", "active", "idle", "idle"]);
  } else if (bilgeSt.includes("未启动")) {
    applyStepper("bilge", ["fail", "done", "fail", "idle"]);
  } else if (bilgeSt === "排水中") {
    applyStepper("bilge", ["fail", "done", "active", "idle"]);
  } else {
    applyStepper("bilge", ["fail", "done", "done", "fail"]);
  }

  setText("m-bus", `${fmt(sub.bus_voltage, 2)} V`);
  setText("m-genrpm", `${fmt(sub.gen_rpm, 0)}`);
  setText("m-genout", `${fmt(sub.gen_voltage)}V/${fmt(sub.gen_freq, 0)}Hz`);
  setHtml("m-brk", tag(!!sub.breaker_closed, "合闸", "分闸"));

  // 主/备供电状态机步进条
  const pwrSt = states.power || "主电源正常";
  if (pwrSt === "主电源正常") {
    applyStepper("power", ["done", "idle", "idle", "idle"]);
  } else if (pwrSt === "备用发电机启动失败") {
    applyStepper("power", ["fail", "fail", "idle", "idle"]);
  } else if (pwrSt === "备用机输出异常") {
    applyStepper("power", ["fail", "done", "fail", "idle"]);
  } else if (pwrSt === "备用电源接入失败" || pwrSt === "母线未恢复供电") {
    applyStepper("power", ["fail", "done", "done", "fail"]);
  } else if (pwrSt === "备用供电已恢复") {
    applyStepper("power", ["fail", "done", "done", "done"]);
  } else {
    applyStepper("power", ["fail", "active", "idle", "idle"]);
  }

  const finT = act.fin_angle ?? 0;
  const finA = sub.fin_actual ?? 0;
  setText("m-roll", `${fmt(sensors.roll)}°`);
  setText("m-fintgt", `${fmt(finT)}°`);
  setText("m-finact", `${fmt(finA)}°`);
  setText("m-finerr", `${fmt(Math.abs(finT - finA))}°`);

  setHtml("m-propcmd", tag(!!sub.propulsion_cmd, "推进", "空挡"));
  setHtml("m-clutch", tag(!!sub.clutch_engaged, "接合", "脱开", !!sub.propulsion_cmd));
  setText("m-prpm", `${fmt(rpm, 0)}`);
  setText("m-shaft", `${fmt(sub.shaft_rpm, 0)}`);

  const reqDp = 1.5 + 3.5 * Math.min(1.5, (rpm ?? 0) / 2000);
  setText("m-rudtgt", `${fmt(act.rudder_angle)}°`);
  setText("m-rudact", `${fmt(sub.rudder_actual)}°`);
  setText("m-dp", `${fmt(sub.hyd_pressure_diff)} MPa`);
  setText("m-dpreq", `≥${fmt(reqDp)} MPa`);
}

// ================= 5. 渐变面积 Sparkline & 交互示波器 =================
function drawSparkline(ch, status) {
  const canvas = $(`spark-${ch}`);
  if (!canvas) return;
  const dpr = fitCanvas(canvas);
  const ctx = canvas.getContext("2d");
  const w = canvas.width, h = canvas.height;
  ctx.clearRect(0, 0, w, h);
  const data = waveHistory[ch].slice(-SPARK_POINTS).filter((v) => v !== null);
  if (data.length < 2) return;

  let lo = Math.min(...data), hi = Math.max(...data);
  if (hi - lo < 1e-6) { hi += 1; lo -= 1; }
  const color = status === "critical" ? "#ef4444" : status === "warning" ? "#f59e0b" : CHANNEL_META[ch].color;
  const padY = 4 * dpr;
  const pts = data.map((v, i) => ({
    x: (i / (SPARK_POINTS - 1)) * w,
    y: h - padY - ((v - lo) / (hi - lo)) * (h - padY * 2),
  }));

  // 面积渐变填充
  const grad = ctx.createLinearGradient(0, 0, 0, h);
  grad.addColorStop(0, color + "48");
  grad.addColorStop(1, color + "00");
  ctx.fillStyle = grad;
  ctx.beginPath();
  ctx.moveTo(pts[0].x, h);
  pts.forEach((p) => ctx.lineTo(p.x, p.y));
  ctx.lineTo(pts[pts.length - 1].x, h);
  ctx.closePath();
  ctx.fill();

  // 折线 + 末端发光圆点
  ctx.strokeStyle = color;
  ctx.lineWidth = 1.6 * dpr;
  ctx.beginPath();
  pts.forEach((p, i) => (i ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y)));
  ctx.stroke();

  const last = pts[pts.length - 1];
  ctx.fillStyle = color;
  ctx.beginPath();
  ctx.arc(last.x, last.y, 2.4 * dpr, 0, Math.PI * 2);
  ctx.fill();
}

function drawWaveform() {
  const canvas = $("waveCanvas");
  const dpr = fitCanvas(canvas);
  const ctx = canvas.getContext("2d");
  const w = canvas.width, h = canvas.height;
  const padL = 8 * dpr, padR = 38 * dpr, padB = 18 * dpr, padT = 8 * dpr;
  const plotW = w - padL - padR;
  const plotH = h - padB - padT;
  ctx.clearRect(0, 0, w, h);

  // 背景网格与右侧归一化刻度
  ctx.strokeStyle = "#13253e";
  ctx.lineWidth = 1;
  ctx.fillStyle = "#5b7393";
  ctx.font = `${10 * dpr}px sans-serif`;
  for (let i = 0; i <= 4; i++) {
    const y = padT + (plotH / 4) * i;
    ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(padL + plotW, y); ctx.stroke();
    if (i === 0 || i === 2 || i === 4) {
      ctx.fillText(`${100 - i * 25}%`, padL + plotW + 4 * dpr, y + 3 * dpr);
    }
  }
  for (let i = 0; i <= 5; i++) {
    const x = padL + (plotW / 5) * i;
    ctx.beginPath(); ctx.moveTo(x, padT); ctx.lineTo(x, padT + plotH); ctx.stroke();
    ctx.fillText(i === 5 ? "0s" : `${-15 + i * 3}s`, Math.min(x + 3 * dpr, padL + plotW - 18 * dpr), h - 5 * dpr);
  }

  // 绘制曲线
  visibleChannels.forEach((ch) => {
    const meta = CHANNEL_META[ch];
    const data = waveHistory[ch];
    if (!data.length) return;
    ctx.save();
    ctx.strokeStyle = meta.color;
    ctx.lineWidth = 2 * dpr;
    ctx.shadowColor = meta.color + "55";
    ctx.shadowBlur = 4 * dpr;
    ctx.beginPath();
    let started = false;
    const offset = MAX_POINTS - data.length;
    data.forEach((v, idx) => {
      if (v === null) { started = false; return; }
      const x = padL + ((idx + offset) / (MAX_POINTS - 1)) * plotW;
      const norm = Math.max(0, Math.min(1, (v - meta.min) / (meta.max - meta.min)));
      const y = padT + plotH - norm * plotH;
      if (!started) { ctx.moveTo(x, y); started = true; } else ctx.lineTo(x, y);
    });
    ctx.stroke();
    ctx.restore();
  });

  // 鼠标悬停十字准星与读数提示
  const readout = $("waveHoverReadout");
  if (waveHoverRatio !== null) {
    const slot = Math.max(0, Math.min(MAX_POINTS - 1, Math.round(waveHoverRatio * (MAX_POINTS - 1))));
    const cx = padL + (slot / (MAX_POINTS - 1)) * plotW;
    ctx.save();
    ctx.strokeStyle = "rgba(186, 230, 253, 0.55)";
    ctx.lineWidth = 1 * dpr;
    ctx.setLineDash([4 * dpr, 3 * dpr]);
    ctx.beginPath();
    ctx.moveTo(cx, padT);
    ctx.lineTo(cx, padT + plotH);
    ctx.stroke();
    ctx.restore();

    const parts = [];
    visibleChannels.forEach((ch) => {
      const meta = CHANNEL_META[ch];
      const data = waveHistory[ch];
      const offset = MAX_POINTS - data.length;
      const val = slot >= offset ? data[slot - offset] : null;
      if (val !== null && val !== undefined) {
        const norm = Math.max(0, Math.min(1, (val - meta.min) / (meta.max - meta.min)));
        const cy = padT + plotH - norm * plotH;
        ctx.fillStyle = meta.color;
        ctx.beginPath();
        ctx.arc(cx, cy, 3.5 * dpr, 0, Math.PI * 2);
        ctx.fill();
        parts.push(`${meta.name}: ${Number(val).toFixed(meta.digits)}${meta.unit}`);
      }
    });
    const relSec = -((MAX_POINTS - 1 - slot) * 0.1).toFixed(1);
    readout.textContent = parts.length ? `${relSec}s | ${parts.join("  ·  ")}` : `${relSec}s | 无采样数据`;
  } else if (readout) {
    readout.textContent = "悬停波形查看时刻读数";
  }

  if (wavePaused) {
    ctx.fillStyle = "rgba(245, 158, 11, 0.9)";
    ctx.font = `bold ${12 * dpr}px sans-serif`;
    ctx.fillText("⏸ 已暂停", padL + plotW - 65 * dpr, padT + 14 * dpr);
  }
}

// ================= 6. 报警表 & 注入记录 =================
function channelLabel(r) {
  return CHANNEL_DISPLAY[r.channel] || r.channel_name || r.channel;
}

let ignoredIds = [];
let restoringAlarms = false;

function renderRestoreButton() {
  const btn = $("restoreAlarmsBtn");
  btn.disabled = restoringAlarms || !ignoredIds.length;
  btn.textContent = restoringAlarms ? "恢复中…" : `恢复全部报警（${ignoredIds.length}）`;
}

function renderIgnored(items) {
  const box = $("ignoredAlarms");
  const signature = items.map(r => r.id).join(",");
  if (box.dataset.signature === signature) return;
  box.dataset.signature = signature;
  ignoredIds = items.map(r => r.id);
  renderRestoreButton();
  box.replaceChildren();
  if (!items.length) return;
  box.append("已忽略 " + items.length + " 项");
  for (const r of items) {
    const button = document.createElement("button");
    button.className = "btn btn-secondary btn-sm";
    button.textContent = "恢复 · " + channelLabel(r) + " / " + (FAULT_TYPE_NAMES[r.fault_type] || r.fault_type);
    button.onclick = () => postJson("/api/alarms/restore", { id: r.id }, "已恢复该项报警检测");
    box.append(button);
  }
}

function renderAlarms(logs) {
  latestAlarmLog = logs;
  const filtered = logs.filter((r) => {
    if (alarmFilter === "active") return r.active;
    if (alarmFilter === "unacked") return r.active && !r.acknowledged;
    if (alarmFilter === "critical") return r.severity === "critical";
    return true;
  });
  const sig = alarmFilter + "|" + filtered.map((r) => `${r.id}${+r.active}${+r.acknowledged}${r.message}`).join(",");
  if (sig === lastAlarmSig) return;
  lastAlarmSig = sig;

  const tbody = $("alarmTableBody");
  if (!filtered.length) {
    tbody.innerHTML = `<tr><td colspan="7" class="empty-row">${logs.length ? "当前筛选条件下无记录" : "当前系统运行正常，暂无报警记录"}</td></tr>`;
    return;
  }
  tbody.innerHTML = filtered
    .map((r) => {
      const t = new Date(r.timestamp * 1000).toLocaleTimeString();
      const sevClass = r.severity === "critical" ? "sev-critical" : "sev-warning";
      const sevText = r.severity === "critical" ? "严重" : "预警";
      const stateHtml = r.active
        ? r.acknowledged
          ? '<span style="color:#fbbf24">激活 (已确认)</span>'
          : `<button class="btn btn-warning btn-sm" data-ack="${r.id}">${r.channel === "safety" ? "确认" : "确认并忽略"}</button>`
        : (r.acknowledged ? "已确认" : "已恢复");
      return `<tr class="${r.active ? "row-active" : ""}">
          <td>${r.id}</td><td>${t}</td><td>${channelLabel(r)}</td>
          <td>${FAULT_TYPE_NAMES[r.fault_type] || r.fault_type}</td>
          <td class="${sevClass}">${sevText}</td><td>${r.message}</td><td>${stateHtml}</td>
        </tr>`;
    })
    .join("");
}

function renderScenarioLog() {
  const logs = latestScenarioLog.slice(0, 6);
  const alarmsAsc = [...latestAlarmLog].sort((a, b) => a.timestamp - b.timestamp);
  const rows = logs.map((entry, i) => {
    const t0 = entry.injected_at;
    const tEnd = i > 0 ? logs[i - 1].injected_at : Infinity;
    const inWindow = alarmsAsc.filter((a) => a.timestamp >= t0 && a.timestamp < tEnd);
    const first = inWindow.find((a) => CHANNEL_DISPLAY[a.channel]) || inWindow[0];
    return { entry, first, delta: first ? first.timestamp - t0 : null };
  });
  if (rows.length) {
    const r0 = rows[0];
    $("kpiResponse").textContent = r0.delta !== null ? `${r0.delta.toFixed(1)} s` : r0.entry.scenario === "normal" ? "--" : "等待报警…";
  }
  const sig = `${blindHiddenTs || 0}|` + rows.map((r) => `${r.entry.injected_at}${r.first ? r.first.id : ""}`).join(",");
  if (sig === lastScenarioSig) return;
  lastScenarioSig = sig;

  const tbody = $("scenarioLogBody");
  if (!rows.length) {
    tbody.innerHTML = '<tr><td colspan="4" class="empty-row">暂无注入记录</td></tr>';
    return;
  }
  tbody.innerHTML = rows
    .map(({ entry, first, delta }) => {
      const hidden = blindHiddenTs !== null && Math.abs(entry.injected_at - blindHiddenTs) < 0.05;
      const scText = hidden ? "🙈 未知盲测事件（待揭晓）" : (entry.label || SCENARIO_NAMES[entry.scenario] || entry.scenario);
      return `<tr>
        <td>${new Date(entry.injected_at * 1000).toLocaleTimeString()}</td>
        <td>${scText}</td>
        <td>${first ? `${FAULT_TYPE_NAMES[first.fault_type] || first.fault_type}` : "—"}</td>
        <td>${delta !== null ? delta.toFixed(1) + " s" : "—"}</td>
      </tr>`;
    })
    .join("");
}

// ================= 7. 串口 / 事件绑定 =================
async function refreshPorts() {
  try {
    const data = await (await fetch("/api/ports")).json();
    const sel = $("serialPortSelect");
    sel.innerHTML = data.ports.length
      ? data.ports.map((p) => `<option value="${p.device}">${p.device} - ${p.description}</option>`).join("")
      : '<option value="">未检测到串口</option>';
    const ip = data.local_ips && data.local_ips.length ? data.local_ips[0] : "127.0.0.1";
    $("wifiInfoText").textContent = `${ip}:${data.wifi_port || 8888}`;
    if (data.linkage_mode) {
      currentLinkage = data.linkage_mode;
      document.querySelectorAll("#linkageModeGroup .seg").forEach((s) =>
        s.classList.toggle("active", s.dataset.linkage === currentLinkage));
    }
  } catch (_) {}
}

function readPid(prefix) {
  const ids = { heading: ["hKp", "hKi", "hKd"], roll: ["rollKp", "rollKi", "rollKd"], rpm: ["rKp", "rKi", "rKd"] }[prefix];
  return { kp: parseFloat($(ids[0]).value), ki: parseFloat($(ids[1]).value), kd: parseFloat($(ids[2]).value) };
}

function stopAutoRandom() {
  if (autoRandomTimer) {
    clearInterval(autoRandomTimer);
    autoRandomTimer = null;
  }
  const btn = $("autoRandomBtn");
  if (btn) {
    btn.classList.remove("is-running");
    btn.textContent = "▶ 自动演练";
  }
}

async function triggerRandomEvent() {
  if (!isSimInteractive()) return toast("请切回仿真模式，或开启 A/B 硬件-仿真联动后再触发随机事件", true);
  const res = await postJson("/api/scenario/random", {});
  if (!res.ok || !res.event) return;
  latestRandomEvent = res.event;
  if ($("blindTestCheck").checked) {
    blindHiddenTs = res.event.injected_at;
    $("revealBlindBtn").classList.remove("hidden");
    toast("🎲 已触发未知随机事件，请观察系统自动诊断…");
  } else {
    blindHiddenTs = null;
    $("revealBlindBtn").classList.add("hidden");
    toast(`🎲 随机事件：[${res.event.category}] ${res.event.name}`);
  }
  lastScenarioSig = "";
  renderScenarioLog();
}

function applyServoConfigToUi(cfg) {
  if (!cfg || !cfg.servo_cal) return;
  const r = cfg.servo_cal.rudder || {};
  const f = cfg.servo_cal.fin || {};
  if ($("calRudCenter") && r.center_us !== undefined) $("calRudCenter").value = r.center_us;
  if ($("calRudTrim") && r.trim_deg !== undefined) $("calRudTrim").value = r.trim_deg;
  if ($("calRudMin") && r.min_deg !== undefined) $("calRudMin").value = r.min_deg;
  if ($("calRudMax") && r.max_deg !== undefined) $("calRudMax").value = r.max_deg;
  if ($("calRudRev") && r.reversed !== undefined) $("calRudRev").checked = !!r.reversed;

  if ($("calFinCenter") && f.center_us !== undefined) $("calFinCenter").value = f.center_us;
  if ($("calFinTrim") && f.trim_deg !== undefined) $("calFinTrim").value = f.trim_deg;
  if ($("calFinMin") && f.min_deg !== undefined) $("calFinMin").value = f.min_deg;
  if ($("calFinMax") && f.max_deg !== undefined) $("calFinMax").value = f.max_deg;
  if ($("calFinRev") && f.reversed !== undefined) $("calFinRev").checked = !!f.reversed;

  if (cfg.pid) {
    if (cfg.pid.heading) {
      $("hKp").value = cfg.pid.heading.kp;
      $("hKi").value = cfg.pid.heading.ki;
      $("hKd").value = cfg.pid.heading.kd;
    }
    if (cfg.pid.roll) {
      $("rollKp").value = cfg.pid.roll.kp;
      $("rollKi").value = cfg.pid.roll.ki;
      $("rollKd").value = cfg.pid.roll.kd;
    }
    if (cfg.pid.rpm) {
      $("rKp").value = cfg.pid.rpm.kp;
      $("rKi").value = cfg.pid.rpm.ki;
      $("rKd").value = cfg.pid.rpm.kd;
    }
  }
  if (cfg.servo_test) {
    servoTestActiveState = !!cfg.servo_test.active;
    if ($("testRudderSlider")) $("testRudderSlider").value = cfg.servo_test.rudder ?? 0;
    if ($("testFinSlider")) $("testFinSlider").value = cfg.servo_test.fin ?? 0;
  }
  const saveEl = $("configSaveStatus");
  if (saveEl && cfg.saved !== undefined) {
    saveEl.textContent = cfg.saved ? "✔ 参数已保存" : "未保存";
    saveEl.className = `save-status-pill${cfg.saved ? " saved" : ""}`;
  }
  updateServoTestReadouts();
}

function readServoCalInputs(channel) {
  if (channel === "rudder") {
    return {
      center_us: parseFloat($("calRudCenter").value),
      trim_deg: parseFloat($("calRudTrim").value),
      min_deg: parseFloat($("calRudMin").value),
      max_deg: parseFloat($("calRudMax").value),
      reversed: $("calRudRev").checked,
    };
  }
  return {
    center_us: parseFloat($("calFinCenter").value),
    trim_deg: parseFloat($("calFinTrim").value),
    min_deg: parseFloat($("calFinMin").value),
    max_deg: parseFloat($("calFinMax").value),
    reversed: $("calFinRev").checked,
  };
}

function estimateServoUs(angle, cal, hardMax) {
  const clamped = Math.max(-hardMax, Math.min(hardMax, Math.max(cal.min_deg, Math.min(cal.max_deg, angle))));
  const signed = cal.reversed ? -clamped : clamped;
  const eff = Math.max(-hardMax, Math.min(hardMax, signed + cal.trim_deg));
  return Math.round(Math.max(500, Math.min(2500, cal.center_us + eff * (2000 / 180))));
}

function updateServoTestReadouts() {
  if (!$("testRudderSlider") || !$("testFinSlider")) return;
  const rud = parseFloat($("testRudderSlider").value) || 0;
  const fin = parseFloat($("testFinSlider").value) || 0;
  const rudCal = readServoCalInputs("rudder");
  const finCal = readServoCalInputs("fin");
  const blade = window.Boat3DViewer.computeRudderBladeDeg(rud);
  const rudUs = estimateServoUs(rud, rudCal, 34);
  const finCalc = window.Boat3DViewer.computeFinBladeDeg(fin);
  const finUs = estimateServoUs(fin, finCal, 30);
  if ($("testRudderReadout")) {
    $("testRudderReadout").textContent = `${rud.toFixed(1)}° · 舵片 ${blade.toFixed(1)}° · ${rudUs}µs`;
  }
  if ($("testFinReadout")) {
    $("testFinReadout").textContent = `${fin.toFixed(1)}° · 左 ${finCalc.port.toFixed(1)}° / 右 ${finCalc.starboard.toFixed(1)}° · ${finUs}µs`;
  }
}

async function loadServoConfig() {
  try {
    const res = await (await fetch("/api/servo/config")).json();
    if (res && res.ok) applyServoConfigToUi(res);
  } catch (_) {}
}

let servoSliderTimer = null;
async function pushServoTest(active = true, immediate = false) {
  const rud = parseFloat($("testRudderSlider").value) || 0;
  const fin = parseFloat($("testFinSlider").value) || 0;
  updateServoTestReadouts();
  const send = async () => {
    const res = await postJson("/api/servo/test", { active, rudder: rud, fin });
    if (res.ok) {
      servoTestActiveState = !!res.active;
      if ($("testRudderReadout") && res.rudder_us) {
        $("testRudderReadout").textContent = `${Number(res.rudder).toFixed(1)}° · 舵片 ${Number(res.rudder_blade_angle).toFixed(1)}° · ${res.rudder_us}µs`;
      }
      if ($("testFinReadout") && res.fin_us) {
        $("testFinReadout").textContent = `${Number(res.fin).toFixed(1)}° · 左 ${Number(res.fin_port_angle).toFixed(1)}° / 右 ${Number(res.fin_starboard_angle).toFixed(1)}° · ${res.fin_us}µs`;
      }
    }
  };
  clearTimeout(servoSliderTimer);
  if (immediate) await send();
  else servoSliderTimer = setTimeout(send, 40);
}

function bindEvents() {
  // 电机解锁/锁定 & 急停开关
  $("motorArmBtn")?.addEventListener("click", async () => {
    const targetArm = !motorArmedState;
    const res = await postJson("/api/safety/arm", { armed: targetArm });
    if (res.ok) {
      if (targetArm && !res.motor_armed) {
        toast("⚠ 拒绝解锁：请先解除急停、退出舵机调试并确认 MPU6050 正常", true);
      } else {
        toast(res.motor_armed ? "🔓 推进电机已解锁" : "🔒 推进电机已锁定");
      }
    }
  });
  $("estopBtn")?.addEventListener("click", async () => {
    const nextEstop = !estopActiveState;
    const res = await postJson(
      "/api/safety/estop",
      { active: nextEstop },
      nextEstop ? "🛑 已触发急停：电机停转、舵/鳍回中" : "✔ 急停已解除（电机仍保持锁定，请确认安全后手动解锁）"
    );
    if (res.ok) {
      estopActiveState = !!res.estop_active;
      motorArmedState = false;
    }
  });

  // 舵机独立调试、机械校准与参数保存
  $("servoTestToggleBtn")?.addEventListener("click", async () => {
    if (estopActiveState && !servoTestActiveState) {
      return toast("急停锁定中，请先解除急停再进入舵机独立调试", true);
    }
    const next = !servoTestActiveState;
    await pushServoTest(next, true);
    toast(next ? "🔧 已进入舵机独立调试模式（推进电机已自动锁定）" : "✔ 已退出舵机调试，恢复三路 PID 闭环");
  });
  $("servoCenterBtn")?.addEventListener("click", async () => {
    $("testRudderSlider").value = 0;
    $("testFinSlider").value = 0;
    await pushServoTest(true, true);
    toast("🎯 双舵已回中 0°（独立调试中）");
  });
  $("testRudderSlider")?.addEventListener("input", () => pushServoTest(true, false));
  $("testFinSlider")?.addEventListener("input", () => pushServoTest(true, false));
  document.querySelectorAll("[data-servo-preset]").forEach((btn) =>
    btn.addEventListener("click", async () => {
      const [ch, degStr] = btn.dataset.servoPreset.split(":");
      if (ch === "rudder") $("testRudderSlider").value = degStr;
      else if (ch === "fin") $("testFinSlider").value = degStr;
      await pushServoTest(true, true);
    }));
  $("applyRudCalBtn")?.addEventListener("click", async () => {
    const res = await postJson("/api/servo/calibrate", { channel: "rudder", ...readServoCalInputs("rudder") }, "转向舵校准已应用（±34° 限位内）");
    if (res.ok) applyServoConfigToUi(res);
  });
  $("applyFinCalBtn")?.addEventListener("click", async () => {
    const res = await postJson("/api/servo/calibrate", { channel: "fin", ...readServoCalInputs("fin") }, "减摇鳍校准已应用（±30° 限位内）");
    if (res.ok) applyServoConfigToUi(res);
  });
  $("saveConfigBtn")?.addEventListener("click", async () => {
    // 先把当前输入框中的校准参数同步，再统一持久化至本地 JSON 与 ESP32 NVS
    await postJson("/api/servo/calibrate", { channel: "rudder", ...readServoCalInputs("rudder"), save: false });
    await postJson("/api/servo/calibrate", { channel: "fin", ...readServoCalInputs("fin"), save: false });
    const res = await postJson("/api/config/save", {}, "💾 舵机校准与 PID 参数已保存至本地与下位机 NVS");
    if (res.ok) applyServoConfigToUi(res);
  });
  $("resetConfigBtn")?.addEventListener("click", async () => {
    const res = await postJson("/api/config/reset", {}, "↺ 已恢复出厂默认校准与 PID 参数");
    if (res.ok) applyServoConfigToUi(res);
  });

  // 3D 视角预设与重置
  $("camPresetGroup").addEventListener("click", (e) => {
    const btn = e.target.closest("[data-cam]");
    if (!btn) return;
    boat3d.setCameraPreset(btn.dataset.cam);
    document.querySelectorAll("#camPresetGroup .seg").forEach((s) => s.classList.toggle("active", s === btn));
  });
  $("resetCamBtn").addEventListener("click", () => {
    boat3d.resetCamera();
    document.querySelectorAll("#camPresetGroup .seg").forEach((s) => s.classList.toggle("active", s.dataset.cam === "iso"));
  });

  // 3D 场景环境 & 航行任务切换
  $("sceneThemeGroup").addEventListener("click", (e) => {
    const btn = e.target.closest("[data-scene]");
    if (!btn) return;
    boat3d.setSceneTheme(btn.dataset.scene);
    document.querySelectorAll("#sceneThemeGroup .seg").forEach((s) => s.classList.toggle("active", s === btn));
    toast(`🌊 已切换场景：${btn.textContent}`);
  });
  $("voyageModeGroup").addEventListener("click", async (e) => {
    const btn = e.target.closest("[data-voyage]");
    if (!btn) return;
    if (!isSimInteractive()) return toast("航行任务模式需在仿真模式或开启 A/B 硬件-仿真联动后使用", true);
    const mode = btn.dataset.voyage;
    const res = await postJson("/api/voyage/mode", { mode }, `🧭 航行任务：${btn.textContent}`);
    if (res.ok) {
      document.querySelectorAll("#voyageModeGroup .seg").forEach((s) => s.classList.toggle("active", s === btn));
    }
  });

  $("wifiToggleBtn").addEventListener("click", async () => {
    if (currentMode === "wifi") await postJson("/api/wifi/stop", {}, "已切回仿真模式");
    else await postJson("/api/wifi/start", { port: 8888 }, "Wi-Fi UDP 监听已开启");
  });
  $("refreshPortsBtn").addEventListener("click", refreshPorts);
  $("connectSerialBtn").addEventListener("click", async () => {
    if (currentMode === "serial") {
      await postJson("/api/serial/disconnect", {}, "已断开串口并切回内置仿真模式");
      return;
    }
    const port = $("serialPortSelect").value;
    if (!port) return toast("请先选择有效的串口设备", true);
    await postJson("/api/serial/connect", { port, baudrate: 115200 }, `已连接 ${port}`);
  });

  // 硬件-仿真联动模式切换（纯硬件 / A·半物理混合 / B·仿真主控）
  $("linkageModeGroup").addEventListener("click", async (e) => {
    const btn = e.target.closest("[data-linkage]");
    if (!btn) return;
    const mode = btn.dataset.linkage;
    const labels = {
      off: "纯硬件模式（仅显示单片机实测数据）",
      hybrid: "方案 A · 半物理混合（MPU6050 实测姿态 + 仿真故障/任务 + 实物声光执行器联动）",
      sim_master: "方案 B · 仿真主控硬件（全仿真演练驱动实物声光与舵机/马达）",
    };
    const res = await postJson("/api/linkage", { mode });
    if (res.ok) {
      currentLinkage = res.linkage_mode;
      document.querySelectorAll("#linkageModeGroup .seg").forEach((s) =>
        s.classList.toggle("active", s.dataset.linkage === currentLinkage));
      const suffix = currentMode === "sim" && mode !== "off" ? "（已预设，连接串口后自动生效）" : "";
      toast(`🔗 ${labels[mode] || mode}${suffix}`);
    }
  });

  $("restoreAlarmsBtn").addEventListener("click", async () => {
    if (restoringAlarms || !ignoredIds.length) return;
    restoringAlarms = true;
    renderRestoreButton();
    try {
      const results = await Promise.all(ignoredIds.map(id => postJson("/api/alarms/restore", { id })));
      const count = results.filter(result => result.ok).length;
      if (count === results.length) toast(`已恢复 ${count} 项报警检测`);
      else toast("部分报警未能恢复，请检查已忽略列表", true);
    } finally {
      restoringAlarms = false;
      renderRestoreButton();
    }
  });

  $("ignoreStuckBtn").addEventListener("click", async (event) => {
    const btn = event.currentTarget;
    const enabled = btn.getAttribute("aria-pressed") !== "true";
    btn.dataset.pending = "1";
    btn.disabled = true;
    const result = await postJson("/api/alarms/ignore_stuck", { enabled },
      enabled ? "已忽略数据卡死，其他检测继续运行" : "已恢复数据卡死检测");
    delete btn.dataset.pending;
    renderStuckToggle(result.ok ? result.ignore_stuck : !enabled);
  });

  $("buzzerBtn").addEventListener("click", async () => {
    const muted = !buzzerMuted;
    buzzerPending = muted;
    renderBuzzer();
    buzzerTimer = setTimeout(() => {
      if (buzzerPending !== muted) return;
      buzzerPending = null;
      renderBuzzer();
      toast("未收到蜂鸣器状态确认，请检查连接", true);
    }, 3000);
    const result = await postJson("/api/buzzer", { muted });
    if (!result.ok && buzzerPending === muted) {
      clearTimeout(buzzerTimer);
      buzzerPending = null;
      renderBuzzer();
    }
  });
  $("soundToggleBtn").addEventListener("click", (e) => {
    soundEnabled = !soundEnabled;
    e.target.textContent = soundEnabled ? "🔔 网页音: 开" : "🔕 网页音: 关";
  });

  $("ackAllBtn").addEventListener("click", () => postJson("/api/alarms/ack", {}, "已确认全部报警"));
  $("clearLogBtn").addEventListener("click", () => postJson("/api/alarms/clear_log", {}, "历史日志已清空"));
  $("waveDisturbBtn").addEventListener("click", () => postJson("/api/disturbance/wave", { magnitude: 22 }, "已注入风浪扰动"));
  $("clearFaultsBtn").addEventListener("click", () => {
    stopAutoRandom();
    blindHiddenTs = null;
    $("revealBlindBtn").classList.add("hidden");
    postJson("/api/fault/clear", {}, "已清除全部注入故障");
  });
  $("randomEventBtn").addEventListener("click", triggerRandomEvent);
  $("topRandomEventBtn").addEventListener("click", triggerRandomEvent);
  $("revealBlindBtn").addEventListener("click", () => {
    const label = latestRandomEvent ? `[${latestRandomEvent.category}] ${latestRandomEvent.name}` : "已揭晓";
    blindHiddenTs = null;
    $("revealBlindBtn").classList.add("hidden");
    lastScenarioSig = "";
    renderScenarioLog();
    toast(`👁 盲测答案揭晓：${label}`);
  });
  $("autoRandomBtn").addEventListener("click", () => {
    if (autoRandomTimer) {
      stopAutoRandom();
      toast("⏹ 已停止自动随机演练");
      return;
    }
    if (!isSimInteractive()) return toast("自动演练需在仿真模式或开启 A/B 硬件-仿真联动后使用", true);
    const btn = $("autoRandomBtn");
    btn.classList.add("is-running");
    btn.textContent = "⏹ 停止演练";
    triggerRandomEvent();
    autoRandomTimer = setInterval(() => {
      if (isSimInteractive()) triggerRandomEvent();
      else stopAutoRandom();
    }, 12000);
  });
  $("finToggleBtn").addEventListener("click", () =>
    postJson("/api/targets", { fin_enabled: !finEnabledState }, finEnabledState ? "减摇鳍已关闭" : "减摇鳍已开启"));

  $("applyTargetsBtn").addEventListener("click", () =>
    postJson("/api/targets", { heading: parseFloat($("targetHeadingInput").value) }, "航向目标已下发"));
  $("applyRpmTargetBtn").addEventListener("click", () =>
    postJson("/api/targets", { rpm: parseFloat($("targetRpmInput").value) }, "转速目标已下发"));
  $("applyRollTargetBtn").addEventListener("click", () =>
    postJson("/api/targets", { roll: parseFloat($("targetRollInput").value) }, "横摇目标已下发"));

  document.querySelectorAll("[data-pid]").forEach((btn) =>
    btn.addEventListener("click", () => {
      const loop = btn.dataset.pid;
      postJson("/api/pid", { loop, ...readPid(loop) }, `${loop} 回路 PID 已更新`);
    }));

  document.querySelectorAll("[data-fault]").forEach((btn) =>
    btn.addEventListener("click", () => {
      const ch = $("faultChannelSelect").value;
      postJson("/api/fault/inject", { channel: ch, fault: btn.dataset.fault }, `${CHANNEL_META[ch].name}：${btn.textContent}`);
    }));

  document.addEventListener("click", (e) => {
    const sc = e.target.closest("[data-scenario]");
    if (sc) {
      const name = sc.dataset.scenario;
      if (!isSimInteractive()) return toast("场景注入需在仿真模式或开启 A/B 硬件-仿真联动后使用", true);
      if (name === "normal") stopAutoRandom();
      blindHiddenTs = null;
      $("revealBlindBtn").classList.add("hidden");
      postJson("/api/scenario/inject", { scenario: name }, `已注入场景：${SCENARIO_NAMES[name] || name}`);
    }
  });

  $("alarmTableBody").addEventListener("click", (e) => {
    const btn = e.target.closest("[data-ack]");
    if (btn) postJson("/api/alarms/ack", { id: btn.dataset.ack }, "已确认该项报警");
  });

  $("alarmFilter").addEventListener("click", (e) => {
    const seg = e.target.closest("[data-filter]");
    if (!seg) return;
    alarmFilter = seg.dataset.filter;
    document.querySelectorAll("#alarmFilter .seg").forEach((s) => s.classList.toggle("active", s === seg));
    lastAlarmSig = "";
    renderAlarms(latestAlarmLog);
  });

  // 示波器暂停 & 鼠标悬停十字准星
  $("pauseWaveBtn").addEventListener("click", (e) => {
    wavePaused = !wavePaused;
    e.target.textContent = wavePaused ? "▶ 继续" : "⏸ 暂停";
    drawWaveform();
  });
  const waveCanvas = $("waveCanvas");
  waveCanvas.addEventListener("mousemove", (e) => {
    const rect = waveCanvas.getBoundingClientRect();
    const plotW = Math.max(1, rect.width - 46);
    const ratio = (e.clientX - rect.left - 8) / plotW;
    waveHoverRatio = Math.max(0, Math.min(1, ratio));
    drawWaveform();
  });
  waveCanvas.addEventListener("mouseleave", () => {
    waveHoverRatio = null;
    drawWaveform();
  });

  $("exportLogBtn").addEventListener("click", () => {
    if (!latestAlarmLog.length) return toast("暂无报警记录可导出", true);
    const header = "ID,时间,通道,故障类型,级别,详情,状态\n";
    const rows = latestAlarmLog
      .map((r) => [r.id, new Date(r.timestamp * 1000).toLocaleString(), channelLabel(r),
        FAULT_TYPE_NAMES[r.fault_type] || r.fault_type, r.severity, `"${r.message}"`, r.active ? "激活" : "已恢复"].join(","))
      .join("\n");
    const blob = new Blob(["\ufeff" + header + rows], { type: "text/csv;charset=utf-8;" });
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = `ship_alarm_log_${Date.now()}.csv`;
    a.click();
    URL.revokeObjectURL(url);
  });

  const navLinks = [...document.querySelectorAll(".section-nav a")];
  const observer = new IntersectionObserver((entries) => {
    entries.forEach((en) => {
      if (en.isIntersecting) {
        navLinks.forEach((a) => a.classList.toggle("active", a.getAttribute("href") === `#${en.target.id}`));
      }
    });
  }, { rootMargin: "-40% 0px -55% 0px" });
  navLinks.forEach((a) => { const t = document.querySelector(a.getAttribute("href")); if (t) observer.observe(t); });

  window.addEventListener("resize", () => drawWaveform());
}

// ================= 8. SSE 订阅与链路监测 =================
function startStream() {
  const link = $("linkBadge");
  const es = new EventSource("/api/stream");
  es.onopen = () => { link.className = "link-badge ok"; link.textContent = "● 数据流正常"; };
  es.onerror = () => { link.className = "link-badge lost"; link.textContent = "● 数据流中断，重连中"; };
  es.onmessage = (evt) => {
    lastFrameTs = Date.now();
    try { updateDashboard(JSON.parse(evt.data)); } catch (err) { console.error(err); }
  };

  setInterval(() => {
    $("kpiFps").textContent = frameCount.toFixed(1);
    frameCount = 0;
    if (lastFrameTs && Date.now() - lastFrameTs > 3000) {
      link.className = "link-badge lost";
      link.textContent = "● 无遥测数据";
    }
  }, 1000);
}

initSensorCards();
initChartToggles();
initSubsystemCards();
initScenarioButtons();
bindEvents();
refreshPorts();
loadServoConfig();
startStream();
