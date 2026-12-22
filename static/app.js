"use strict";

(() => {
  const JOINTS = [
    ["shoulder_pan", "底座"], ["shoulder_lift", "肩部"],
    ["elbow_flex", "肘部"], ["wrist_flex", "腕俯仰"],
    ["wrist_roll", "腕旋转"], ["gripper", "夹爪"],
  ];
  const VIEW_BUTTONS = [["viewIsoBtn", "iso"], ["viewFrontBtn", "front"], ["viewSideBtn", "side"], ["viewTopBtn", "top"],
    ["viewOverheadPovBtn", "overhead_pov"], ["viewWristPovBtn", "wrist_pov"]];
  const CAMERA_MODE_LABELS = {overhead_pov: "顶视 200W POV", wrist_pov: "腕部 100W POV"};
  const LAYOUT_BUTTONS = [["layoutSideBySideBtn", "side_by_side"], ["layoutOverlayBtn", "overlay"]];
  const PROP_BUTTONS = [["selectPropOverheadBtn", "overhead"], ["selectPropMatABtn", "matA"], ["selectPropMatBBtn", "matB"]];
  const $ = (id) => document.getElementById(id);
  const publicView = document.body.hasAttribute("data-public-view");

  // 兼容防护：Node VM 测试夹具没有 classList / localStorage / navigator，这里统一做存在性判断。
  function toggleClass(node, name, on) {
    if (!node) return;
    if (node.classList && typeof node.classList.toggle === "function") {
      node.classList.toggle(name, !!on);
      return;
    }
    const parts = String(node.className || "").split(/\s+/).filter(Boolean);
    const at = parts.indexOf(name);
    if (on && at < 0) parts.push(name);
    if (!on && at >= 0) parts.splice(at, 1);
    node.className = parts.join(" ");
  }
  function setAttr(node, name, value) {
    if (!node) return;
    if (typeof node.setAttribute === "function") node.setAttribute(name, String(value));
    else if (name.startsWith("aria-")) node[name] = String(value);
  }
  function clearSubtreeIds(node) {
    if (!node) return;
    if (node.id) node.id = "";
    const children = node.children || [];
    for (let i = 0; i < children.length; i += 1) clearSubtreeIds(children[i]);
  }
  function storageGet(key) {
    try {
      if (typeof localStorage === "undefined" || !localStorage) return null;
      return localStorage.getItem(key);
    } catch (_) { return null; }
  }
  function storageSet(key, value) {
    try {
      if (typeof localStorage === "undefined" || !localStorage) return false;
      localStorage.setItem(key, value);
      return true;
    } catch (_) { return false; }
  }
  const state = {
    csrf: "", server: {}, online: false, polling: false, busy: false, pollFailures: 0,
    unloadToastTimer: null, unloadToastDismissed: false, prevUnloadKey: "",
    motionBlocked: true, heartbeatPending: false, emergencyPending: false,
    armPending: false, safetyGeneration: 0, mutationVersion: 0,
    lastGoodPoll: 0, clientId: "", ports: [], recordings: [],
    presetSignature: "", ghostVisible: true, ghostLabel: "未设置",
    sourceMode: "auto", layoutMode: "side_by_side", viewName: "iso", followPending: false, followStopQueued: false,
    previewActive: false, viewerErrorLogged: false, viewerBound: false,
    showLegacyPorts: false, hoveredJoint: null, selectedJoint: null, selectedProp: "",
    scene: null, sceneLocked: false, trailVisible: true, sceneRestored: false,
    uvc: {}, uvcDevices: [], uvcEnumerated: false, uvcUnsupported: false, uvcAutoEnumeratedAfterGrant: false,
    cameras: [], cameraDockOpen: true, cameraMirrorAll: true, cameraNextId: 3,
    productActions: [], productPending: false, renameRecordingPending: false, productSelectSignature: "",
    aiPending: false, aiPlan: null,
  };
  try {
    // A duplicated tab can inherit sessionStorage; do not inherit motion ownership.
    state.clientId = crypto.randomUUID();
  } catch (_) {
    state.clientId = "page-" + Math.random().toString(36).slice(2) + Date.now().toString(36);
  }

  function log(message, error = false) {
    const item = document.createElement("li");
    const stamp = document.createElement("time");
    stamp.textContent = new Date().toLocaleTimeString("zh-CN", {hour12:false});
    item.append(stamp, document.createTextNode(String(message)));
    if (error) item.className = "error";
    $("eventLog").prepend(item);
    while ($("eventLog").children.length > 40) $("eventLog").lastElementChild.remove();
  }

  function showError(message) {
    $("connectionError").hidden = !message;
    $("connectionError").textContent = message || "";
  }

  async function request(path, body, options = {}) {
    if (publicView) throw new Error("设备操作请使用本机控制台。");
    const controller = new AbortController();
    const timeout = setTimeout(() => controller.abort(), options.timeout || 6000);
    const headers = {};
    const init = {method:body === undefined ? "GET" : "POST", headers,
      credentials:"same-origin", cache:"no-store", signal:controller.signal};
    if (body !== undefined) {
      headers["Content-Type"] = "application/json";
      headers["X-SO101-Token"] = state.csrf;
      init.body = JSON.stringify({...body, client_id:state.clientId});
    }
    if (options.keepalive) init.keepalive = true;
    try {
      const response = await fetch("." + path, init);
      let result;
      try { result = await response.json(); }
      catch (_) { throw new Error("服务没有返回有效状态，请检查控制台窗口。"); }
      if (!response.ok || result.ok === false) {
        throw new Error(typeof result.error === "string" ? result.error : result.message || "操作未完成（" + response.status + "）");
      }
      return result;
    } finally { clearTimeout(timeout); }
  }

  function recordingState() {
    const value = state.server.recording;
    return value && typeof value === "object" ? value : {active:!!value};
  }
  function playbackState() {
    const value = state.server.playback;
    return value && typeof value === "object" ? value : {active:!!value};
  }
  function motorAt(index) {
    const motors = state.server.motors || [];
    return motors.find((m) => m.name === JOINTS[index][0]) || motors[index] || null;
  }
  function limitsState() {
    const limits = state.server.limits || {};
    const ready = state.server.motion_ready !== undefined ? !!state.server.motion_ready : !!limits.ready;
    return {ready, reason:state.server.motion_block_reason || limits.reason || "请配置并确认六轴软件限位；原始 EEPROM 全行程不能直接当作机械安全范围。"};
  }
  function softLimits() {
    const limits = state.server.limits;
    return limits && Array.isArray(limits.joints) ? limits.joints : [];
  }
  function leaderState() {
    const value = state.server.leader;
    return value && typeof value === "object" ? value : {};
  }
  function teleopState() {
    const value = state.server.teleop;
    return value && typeof value === "object" ? value : {};
  }
  function presetList() {
    const value = state.server.presets;
    return Array.isArray(value) ? value : [];
  }
  function mayMove() {
    return state.online && state.server.connected && state.server.armed && !state.server.estop_latched &&
      !state.motionBlocked && !document.hidden && document.hasFocus() && !state.busy && !state.server.busy;
  }
  function acceptState(server) {
    const released = state.server.armed && !server.armed;
    state.server = server;
    state.online = true;
    state.pollFailures = 0;
    state.lastGoodPoll = Date.now();
    if (!server.armed || server.estop_latched) state.motionBlocked = true;
    if (state.aiPlan && (released || server.estop_latched)) {
      displayAiPlan(null);
      $("aiPlanStatus").textContent = "从臂已退出动作，请重新生成。";
    }
    if (!server.error) showError("");
    const unloadKey = [
      server.last_unload_verified,
      !!server.connected,
      !!server.estop_latched,
      !!server.armed,
      server.last_unload_error || "",
    ].join("|");
    if (unloadKey !== state.prevUnloadKey) {
      state.prevUnloadKey = unloadKey;
      if (state.unloadToastTimer) {
        clearTimeout(state.unloadToastTimer);
        state.unloadToastTimer = null;
      }
      state.unloadToastDismissed = false;
      if (server.last_unload_verified === true && server.connected && !server.estop_latched && !server.armed) {
        const timer = setTimeout(() => {
          state.unloadToastTimer = null;
          state.unloadToastDismissed = true;
          render();
        }, 3500);
        if (timer && typeof timer.unref === "function") timer.unref();
        state.unloadToastTimer = timer;
      }
    }
  }

  // ---------------------------------------------------------------- 3D 视口（可选依赖）

  function viewer() {
    return typeof window !== "undefined" && window.SO101Viewer ? window.SO101Viewer : null;
  }
  function callViewer(name, ...args) {
    const api = viewer();
    if (!api || typeof api[name] !== "function") return;
    try { api[name](...args); }
    catch (error) {
      if (!state.viewerErrorLogged) {
        state.viewerErrorLogged = true;
        log("3D 视口调用失败：" + (error && error.message ? error.message : String(error)), true);
      }
    }
  }
  function liveRaw6() {
    if (!(state.online && state.server.connected)) return null;
    const values = JOINTS.map((_, index) => { const m = motorAt(index); return m && Number.isFinite(m.raw) ? m.raw : null; });
    return values.every((v) => v !== null) ? values : null;
  }
  function leaderRaw6() {
    const leader = leaderState();
    if (!leader.connected) return null;
    const motors = Array.isArray(leader.motors) ? leader.motors : [];
    const values = JOINTS.map(([name], index) => {
      const m = motors.find((x) => x && x.name === name) || motors[index];
      return m && Number.isFinite(m.raw) ? m.raw : null;
    });
    return values.every((v) => v !== null) ? values : null;
  }
  function targetRaw6() {
    const values = JOINTS.map((_, index) => {
      const raw = String($("target-" + index).value || "").trim();
      return /^\d+$/.test(raw) ? Number(raw) : null;
    });
    return values.every((v) => v !== null) ? values : null;
  }
  function syncViewer() {
    if (!state.viewerBound && viewer()) bindViewer(0);
    const limits = softLimits();
    const leader = leaderRaw6();
    const sourceLabel = publicView ? "公开浏览（待机参考姿态）" : !state.online
      ? "服务未连接（待机参考姿态）"
      : state.server.connected
        ? "12V 从臂编码器读回"
        : leader !== null
          ? "7.4V 主臂只读姿态"
          : "待机参考姿态（未连接硬件）";
    callViewer("setLivePose", liveRaw6(), limits, sourceLabel);
    callViewer("setLeaderPose", leader, limits, leader !== null);
    if (!state.previewActive) {
      const target = targetRaw6();
      callViewer("setGhostPose", target, limits, state.ghostVisible && target !== null, state.ghostLabel);
    }
    callViewer("setSourceMode", state.sourceMode);
    callViewer("setLayoutMode", state.layoutMode);
    callViewer("setOverheadCameraVisible", state.scene.overhead.visible);
    callViewer("setWristCameraVisible", state.scene.wrist.visible);
    callViewer("setWristFrustumVisible", state.scene.wrist.frustum);
  }

  // ---------------------------------------------------------------- 滑块与目标联动

  function softLimitAt(index) {
    const joints = softLimits();
    const name = JOINTS[index][0];
    const row = joints.find((j) => j && j.name === name) || joints[index];
    if (!row) return null;
    const low = Number(row.min !== undefined ? row.min : row.range_min);
    const high = Number(row.max !== undefined ? row.max : row.range_max);
    if (!Number.isFinite(low) || !Number.isFinite(high) || low >= high) return null;
    return {low, high};
  }
  function sliderBounds(index) {
    const limit = state.server.connected && state.server.limits?.ready ? softLimitAt(index) : null;
    return limit ? [limit.low, limit.high] : [0, 4095];
  }
  function setSliderValue(index, value) {
    const slider = $("slider-" + index);
    if (!slider) return;
    const bounds = sliderBounds(index);
    const numeric = Number(value);
    const clamped = Number.isFinite(numeric) ? Math.min(bounds[1], Math.max(bounds[0], Math.round(numeric))) : bounds[0];
    slider.value = String(clamped);
    const label = $("slider-value-" + index);
    if (label) label.textContent = String(clamped);
  }
  function applySliderBounds() {
    JOINTS.forEach((_, index) => {
      const slider = $("slider-" + index);
      if (!slider) return;
      const bounds = sliderBounds(index);
      slider.min = String(bounds[0]);
      slider.max = String(bounds[1]);
      setSliderValue(index, slider.value);
    });
  }
  // 虚影需要完整六轴姿态：未填写的目标轴用当前读回补齐，没有读回时用滑块当前值。
  function ensureTargetsFilled() {
    JOINTS.forEach((_, index) => {
      const input = $("target-" + index);
      if (/^\d+$/.test(String(input.value || "").trim())) return;
      const motor = motorAt(index);
      const slider = $("slider-" + index);
      const fallback = motor && Number.isFinite(motor.raw) ? motor.raw : Number(slider ? slider.value : 2048);
      input.value = String(Math.round(Number.isFinite(fallback) ? fallback : 2048));
    });
  }
  function onSliderInput(index) {
    const slider = $("slider-" + index);
    const raw = String(slider.value || "").trim();
    if (!/^\d+$/.test(raw)) return;
    $("target-" + index).value = raw;
    setSliderValue(index, Number(raw));
    ensureTargetsFilled();
    state.ghostLabel = "滑块目标";
    render();
  }
  function onTargetInput(index) {
    const raw = String($("target-" + index).value || "").trim();
    if (/^\d+$/.test(raw)) {
      setSliderValue(index, Number(raw));
      ensureTargetsFilled();
      state.ghostLabel = "输入框目标";
    }
    render();
  }

  // ---------------------------------------------------------------- 预设点位

  function presetById(id) {
    return presetList().find((p) => p && String(p.id) === String(id)) || null;
  }
  function outOfRangeMessage(raw) {
    if (!state.server.connected || !state.server.limits?.ready || !Array.isArray(raw)) return "";
    return JOINTS.flatMap(([, label], index) => {
      const limit = softLimitAt(index);
      const value = raw[index];
      return limit && (value < limit.low || value > limit.high)
        ? [label + " " + value + "（允许 " + limit.low + "–" + limit.high + "）"] : [];
    }).join("、");
  }
  function presetIssue(preset) {
    const range = outOfRangeMessage(preset?.raw);
    return range ? "预设值超出本机安全限位：" + range + "。这是预设值不适用，不是限位采错；请重新摆姿后保存。" : "";
  }
  function presetSignature() {
    return JSON.stringify(presetList().map(p => [p.id, p.name, p.builtin, p.raw, p.adapted_joints, presetIssue(p)]));
  }
  function rebuildPresets() {
    const signature = presetSignature();
    if (signature === state.presetSignature) return;
    state.presetSignature = signature;
    const buttons = $("presetButtons");
    buttons.replaceChildren();
    const select = $("presetSelect");
    const old = select.value;
    select.replaceChildren(new Option(presetList().length ? "选择预设" : "尚无预设", ""));
    presetList().forEach((preset) => {
      const id = String(preset.id || "");
      const name = String(preset.name || id);
      const button = document.createElement("button");
      button.type = "button";
      button.className = "secondary small-button";
      const issue = presetIssue(preset);
      button.textContent = preset.builtin ? name : name + (issue ? " · 超限" : " · 自定义");
      button.title = issue || (preset.adapted_joints?.length ? "已按本机限位适配，点击先看虚影" : "点击只预览，不移动");
      button.dataset.presetId = id;
      button.addEventListener("click", () => applyPreset(id));
      buttons.append(button);
      select.append(new Option(name, id));
    });
    if ([...select.options].some((o) => o.value === old)) select.value = old;
  }
  function applyPreset(id) {
    const preset = presetById(id);
    if (!preset) { log("未找到该预设。", true); return; }
    const raw = Array.isArray(preset.raw) ? preset.raw : null;
    if (!raw || raw.length !== 6 || raw.some((v) => !Number.isFinite(Number(v)))) {
      log("预设数据不完整，无法填入。", true);
      return;
    }
    const issue = presetIssue(preset);
    if (issue) {
      $("presetSelect").value = String(id);
      log(issue, true);
      render();
      return;  // Preserve the previous inputs and target preview.
    }
    raw.forEach((value, index) => {
      $("target-" + index).value = String(Math.round(Number(value)));
      setSliderValue(index, Number(value));
    });
    $("presetSelect").value = String(id);
    state.ghostLabel = "预设 " + String(preset.name || id);
    log("已填入预设：" + String(preset.name || id) + "（只更新目标与虚影，未发送动作指令）");
    render();
  }

  // ---------------------------------------------------------------- 主从跟随

  function teleopClampedLabels(teleop) {
    if (Array.isArray(teleop.clamped_joint_names)) {
      return teleop.clamped_joint_names.map((name) => {
        const entry = JOINTS.find(([key]) => key === name);
        return entry ? entry[1] : String(name);
      });
    }
    const clamped = Array.isArray(teleop.clamped_joints) ? teleop.clamped_joints : [];
    if (clamped.length !== JOINTS.length) return [];
    const names = [];
    JOINTS.forEach(([, label], index) => {
      const value = Number(clamped[index]);
      const limit = softLimitAt(index);
      if (limit && Number.isFinite(value) && (value <= limit.low || value >= limit.high)) {
        names.push(label);
      }
    });
    return names;
  }
  function followGate() {
    const teleop = teleopState();
    const leader = leaderState();
    return {
      ready: !!teleop.ready && !!leader.connected && !state.server.estop_latched,
      enabled: !!teleop.follow_enabled,
      reason: teleop.block_reason || "请先挂载 7.4V 只读主臂并使能 12V 从臂",
    };
  }
  async function setFollow(enabled, reason) {
    const toggle = $("teleopFollowToggle");
    if (!toggle) return;
    if (!enabled && !toggle.checked && !teleopState().follow_enabled) return;
    toggle.checked = !!enabled;
    if (state.followPending) {
      // 跟随请求在途时不能直接丢弃停止请求，否则服务端可能仍处于跟随状态。
      if (!enabled) state.followStopQueued = true;
      return;
    }
    state.followPending = true;
    try {
      // 跟随开关不排队：急停、失焦与卸力时必须立刻把关闭请求发出去。
      const result = await request("/api/teleop/follow", {enabled: !!enabled});
      state.mutationVersion += 1;
      if (result.state) acceptState(result.state);
      log(enabled ? "已开启主从安全跟随。" : "已停止主从跟随（" + (reason || "手动") + "）。");
    } catch (error) {
      toggle.checked = false;
      log(error.message, true);
      showError(error.message);
    } finally {
      state.followPending = false;
      const queued = state.followStopQueued;
      state.followStopQueued = false;
      render();
      if (queued) void setFollow(false, "排队停止");
    }
  }
  function stopFollow(reason) {
    const toggle = $("teleopFollowToggle");
    if (!toggle || !toggle.checked) return;
    void setFollow(false, reason);
  }

  // ---------------------------------------------------------------- UVC 实时相机显示区（仅在点击后调用本机浏览器接口）

  const CAMERA_STORAGE_KEY = "so101_win11_cameras_v1";
  // 主双摄（200W 顶视 / 100W 腕部）固定常驻：没有删除入口，旧存档缺失时自动补齐。
  const FIXED_CAMERA_IDS = new Set(["top", "wrist"]);
  function isFixedCamera(id) {
    return FIXED_CAMERA_IDS.has(id);
  }
  const cameraDomMap = new Map();
  let cameraEmptyNode = null;

  function defaultCameras() {
    return [
      {id: "top", name: "200W 顶视", deviceId: "", mirror: true},
      {id: "wrist", name: "100W 腕部", deviceId: "", mirror: true},
    ];
  }
  function cameraIds(id) {
    if (id === "top") {
      return {
        card: "camera-card-top", badge: "camera-badge-top",
        select: "uvcTopSelect", video: "uvcTopVideo", placeholder: "uvcTopPlaceholder",
        start: "uvcTopStartBtn", stop: "uvcTopStopBtn",
        mirror: "camera-mirror-top", snap: "camera-snap-top",
      };
    }
    if (id === "wrist") {
      return {
        card: "camera-card-wrist", badge: "camera-badge-wrist",
        select: "uvcWristSelect", video: "uvcWristVideo", placeholder: "uvcWristPlaceholder",
        start: "uvcWristStartBtn", stop: "uvcWristStopBtn",
        mirror: "camera-mirror-wrist", snap: "camera-snap-wrist",
      };
    }
    return {
      card: "camera-card-" + id, badge: "camera-badge-" + id, del: "camera-del-" + id,
      select: "camera-select-" + id, video: "camera-video-" + id, placeholder: "camera-placeholder-" + id,
      start: "camera-start-" + id, stop: "camera-stop-" + id,
      mirror: "camera-mirror-" + id, snap: "camera-snap-" + id,
    };
  }
  function cameraById(id) {
    return state.cameras.find((cam) => cam.id === id) || null;
  }
  function uvcSlot(id) {
    if (!state.uvc[id]) {
      state.uvc[id] = {stream: null, active: false, pending: false, error: "", placeholderText: "", token: 0, activeDeviceId: ""};
    }
    return state.uvc[id];
  }
  function uvcSupported() {
    return typeof navigator !== "undefined" && !!navigator.mediaDevices &&
      typeof navigator.mediaDevices.getUserMedia === "function";
  }
  function uvcCanEnumerate() {
    return uvcSupported() && typeof navigator.mediaDevices.enumerateDevices === "function";
  }
  function uvcSetStatus(text) {
    const node = $("uvcStatus");
    if (node) node.textContent = text;
  }
  function uvcStopStream(stream) {
    try {
      if (stream && typeof stream.getTracks === "function") {
        stream.getTracks().forEach((track) => {
          if (track && typeof track.stop === "function") track.stop();
        });
      }
    } catch (_) { /* 已停止或已关闭的轨道不得影响页面 */ }
  }
  function sanitizeCameraItem(raw, fallbackMirror, usedIds) {
    if (!raw || typeof raw !== "object") return null;
    const id = typeof raw.id === "string" ? raw.id.trim() : "";
    if (!id || !/^[a-zA-Z0-9_-]{1,32}$/.test(id) || usedIds.has(id)) return null;
    usedIds.add(id);
    const rawName = typeof raw.name === "string" ? raw.name.trim().slice(0, 24) : "";
    const name = rawName || (id === "top" ? "200W 顶视" : id === "wrist" ? "100W 腕部" : id);
    const deviceId = typeof raw.deviceId === "string" ? raw.deviceId : "";
    const mirror = typeof raw.mirror === "boolean" ? raw.mirror : !!fallbackMirror;
    return {id, name, deviceId, mirror};
  }
  function loadCameras() {
    const text = storageGet(CAMERA_STORAGE_KEY);
    let stored = null;
    if (text) { try { stored = JSON.parse(text); } catch (_) { stored = null; } }
    if (!stored || typeof stored !== "object") {
      state.cameraDockOpen = true;
      state.cameraMirrorAll = true;
      state.cameraNextId = 3;
      state.cameras = defaultCameras();
      return;
    }
    state.cameraDockOpen = typeof stored.dockOpen === "boolean" ? stored.dockOpen : true;
    state.cameraMirrorAll = typeof stored.mirrorAll === "boolean" ? stored.mirrorAll : true;
    state.cameras = Array.isArray(stored.cameras)
      ? ensureFixedCameras(stored.cameras
        .map((item) => sanitizeCameraItem(item, state.cameraMirrorAll, new Set()))
        .filter(Boolean))
      : defaultCameras();
    let maxSeq = 2;
    state.cameras.forEach((cam) => {
      const match = /^cam_(\d+)$/.exec(cam.id);
      if (match) maxSeq = Math.max(maxSeq, Number(match[1]));
    });
    const storedNext = Number.isInteger(stored.nextId) && stored.nextId >= 1 ? stored.nextId : 3;
    state.cameraNextId = Math.max(storedNext, maxSeq + 1);
  }
  // 旧版本允许删除主双摄：读档时把缺失的那一路按默认位置补回，已记忆的另一路与扩展卡原样保留。
  function ensureFixedCameras(list) {
    const stored = Array.isArray(list) ? list : [];
    const fixed = defaultCameras().map((fallback) => stored.find((cam) => cam && cam.id === fallback.id) || fallback);
    return fixed.concat(stored.filter((cam) => cam && !isFixedCamera(cam.id)));
  }
  function persistCameras() {
    const payload = {
      dockOpen: !!state.cameraDockOpen,
      mirrorAll: !!state.cameraMirrorAll,
      nextId: state.cameraNextId,
      cameras: state.cameras.map((cam) => ({
        id: cam.id,
        name: cam.name,
        deviceId: cam.deviceId,
        mirror: !!cam.mirror,
      })),
    };
    return storageSet(CAMERA_STORAGE_KEY, JSON.stringify(payload));
  }
  function clearCameraEmptyHint() {
    if (cameraEmptyNode) {
      cameraEmptyNode.remove();
      cameraEmptyNode = null;
    }
  }
  function ensureCameraEmptyHint() {
    const list = $("cameraCardList");
    if (!list) return;
    if (state.cameras.length > 0) {
      clearCameraEmptyHint();
      return;
    }
    if (!cameraEmptyNode) {
      const box = document.createElement("div");
      box.className = "camera-empty";
      box.textContent = "当前没有可用摄像头机位。点击上方“恢复默认”可恢复固定的主双摄。";
      list.append(box);
      cameraEmptyNode = box;
    }
  }
  function clearAllCameraDom() {
    cameraDomMap.forEach((dom) => {
      if (dom && dom.card) {
        clearSubtreeIds(dom.card);
        dom.card.remove();
      }
    });
    cameraDomMap.clear();
    clearCameraEmptyHint();
  }
  function populateCameraSelect(cam, dom) {
    const ref = dom || cameraDomMap.get(cam.id);
    if (!ref || !ref.select) return;
    const select = ref.select;
    const desired = String(cam.deviceId || "");
    if (state.uvcUnsupported) {
      select.replaceChildren(new Option("当前环境无浏览器摄像头接口", ""));
      return;
    }
    const devices = Array.isArray(state.uvcDevices) ? state.uvcDevices : [];
    const firstLabel = state.uvcEnumerated && !devices.length ? "未发现摄像头" : "浏览器默认摄像头";
    select.replaceChildren(new Option(firstLabel, ""));
    let matched = desired === "";
    devices.forEach((device, index) => {
      const devId = String(device && device.deviceId ? device.deviceId : "");
      const label = String(device && device.label ? device.label : "USB 摄像头 " + (index + 1));
      select.append(new Option(label, devId));
      if (desired && devId === desired) matched = true;
    });
    if (desired && !matched) {
      const fallbackLabel = state.uvcEnumerated ? "已记忆设备（当前未检测到）" : "已记忆设备";
      select.append(new Option(fallbackLabel, desired));
    }
    select.value = desired;
  }
  function syncCameraDockChrome() {
    const dock = $("cameraDock");
    if (dock) dock.hidden = !state.cameraDockOpen;
    const toggleBtn = $("cameraDockToggleBtn");
    if (toggleBtn) {
      toggleBtn.textContent = state.cameraDockOpen ? "收起相机" : "展开相机 (" + state.cameras.length + ")";
      setAttr(toggleBtn, "aria-expanded", state.cameraDockOpen ? "true" : "false");
    }
    const badge = $("cameraCountBadge");
    if (badge) badge.textContent = state.cameras.length + " 路";
    const mirrorToggle = $("uvcMirrorToggle");
    if (mirrorToggle) {
      mirrorToggle.checked = state.cameras.length > 0
        ? state.cameras.every((c) => !!c.mirror)
        : !!state.cameraMirrorAll;
    }
  }
  function syncCameraCard(cam, dom) {
    const ref = dom || cameraDomMap.get(cam.id);
    if (!ref) return;
    const slot = uvcSlot(cam.id);
    const active = !!slot.active;
    const pending = !!slot.pending;
    ref.start.disabled = active || pending;
    ref.stop.disabled = !(active || pending);
    ref.snap.disabled = !active;
    ref.mirror.className = "secondary small-button" + (cam.mirror ? " active-view" : "");
    setAttr(ref.mirror, "aria-pressed", cam.mirror ? "true" : "false");
    ref.video.hidden = !active;
    toggleClass(ref.video, "mirrored", !!cam.mirror);
    ref.placeholder.hidden = active;
    if (!active && slot.placeholderText) ref.placeholder.textContent = slot.placeholderText;
    if (ref.badge) {
      ref.badge.textContent = active ? "预览中" : pending ? "连接中" : (slot.error ? "未开启" : "待机");
      ref.badge.className = "badge camera-state-badge" + (active ? " good" : pending ? " active" : slot.error ? " danger" : "");
    }
  }
  function syncAllCamerasUI() {
    state.cameras.forEach((cam) => syncCameraCard(cam));
    syncCameraDockChrome();
  }
  function mountCameraCard(cam) {
    const list = $("cameraCardList");
    if (!list) return null;
    clearCameraEmptyHint();
    const ids = cameraIds(cam.id);

    const card = document.createElement("article");
    card.id = ids.card;
    card.className = "camera-card";
    card.dataset.cameraId = cam.id;

    const head = document.createElement("div");
    head.className = "camera-card-head";

    const titleWrap = document.createElement("div");
    titleWrap.className = "camera-card-title";
    const heading = document.createElement("h3");
    heading.className = "camera-card-name";
    heading.textContent = cam.name;
    heading.title = cam.name;
    const badge = document.createElement("span");
    badge.id = ids.badge;
    badge.className = "badge camera-state-badge";
    badge.textContent = "待机";
    titleWrap.append(heading, badge);

    // 主双摄固定常驻：不创建也不挂载删除按钮；只有用户自行添加的扩展卡才带「删除」。
    let delBtn = null;
    if (!isFixedCamera(cam.id)) {
      delBtn = document.createElement("button");
      delBtn.id = ids.del;
      delBtn.type = "button";
      delBtn.className = "secondary small-button camera-del-btn";
      delBtn.textContent = "删除";
      setAttr(delBtn, "aria-label", "删除 " + cam.name);
      delBtn.addEventListener("click", () => removeCamera(cam.id));
    }
    head.append(titleWrap);
    if (delBtn) head.append(delBtn);

    const select = document.createElement("select");
    select.id = ids.select;
    select.className = "camera-device-select";
    setAttr(select, "aria-label", "选择摄像头设备");
    select.addEventListener("change", () => onCameraDeviceChange(cam.id));

    const stage = document.createElement("div");
    stage.className = "uvc-stage camera-stage";
    const video = document.createElement("video");
    video.id = ids.video;
    video.className = "uvc-video" + (cam.mirror ? " mirrored" : "");
    video.playsInline = true;
    video.muted = true;
    video.hidden = true;
    setAttr(video, "playsinline", "");
    setAttr(video, "muted", "");

    const placeholder = document.createElement("div");
    placeholder.id = ids.placeholder;
    placeholder.className = "uvc-placeholder";
    const slot = uvcSlot(cam.id);
    if (!slot.placeholderText) {
      slot.placeholderText = "尚未开启 " + cam.name + " 画面。无相机时不影响机械臂安全控制。";
    }
    placeholder.textContent = slot.placeholderText;
    stage.append(video, placeholder);

    const actions = document.createElement("div");
    actions.className = "camera-card-actions";

    const startBtn = document.createElement("button");
    startBtn.id = ids.start;
    startBtn.type = "button";
    startBtn.className = "small-button";
    startBtn.textContent = "开启";
    startBtn.addEventListener("click", () => void uvcStartCamera(cam.id));

    const stopBtn = document.createElement("button");
    stopBtn.id = ids.stop;
    stopBtn.type = "button";
    stopBtn.className = "secondary small-button";
    stopBtn.textContent = "停止";
    stopBtn.disabled = true;
    stopBtn.addEventListener("click", () => uvcStopCamera(cam.id, true));

    const mirrorBtn = document.createElement("button");
    mirrorBtn.id = ids.mirror;
    mirrorBtn.type = "button";
    mirrorBtn.className = "secondary small-button" + (cam.mirror ? " active-view" : "");
    mirrorBtn.textContent = "镜像";
    setAttr(mirrorBtn, "aria-pressed", cam.mirror ? "true" : "false");
    mirrorBtn.addEventListener("click", () => toggleCameraMirror(cam.id));

    const snapBtn = document.createElement("button");
    snapBtn.id = ids.snap;
    snapBtn.type = "button";
    snapBtn.className = "secondary small-button";
    snapBtn.textContent = "抓拍 PNG";
    snapBtn.disabled = true;
    snapBtn.addEventListener("click", () => captureCameraPng(cam.id));

    actions.append(startBtn, stopBtn, mirrorBtn, snapBtn);
    card.append(head, select, stage, actions);
    list.append(card);

    const dom = {card, heading, badge, del: delBtn, select, video, placeholder, start: startBtn, stop: stopBtn, mirror: mirrorBtn, snap: snapBtn};
    cameraDomMap.set(cam.id, dom);
    populateCameraSelect(cam, dom);
    syncCameraCard(cam, dom);
    return dom;
  }
  function initCameras() {
    clearAllCameraDom();
    state.cameras.forEach((cam) => mountCameraCard(cam));
    ensureCameraEmptyHint();
    syncCameraDockChrome();
  }
  function setCameraDockOpen(open, persist = true) {
    state.cameraDockOpen = !!open;
    syncCameraDockChrome();
    if (persist) persistCameras();
  }
  function addCamera() {
    const input = $("cameraNameInput");
    const rawName = input ? String(input.value || "").trim().slice(0, 24) : "";
    let seq = Math.max(1, Number(state.cameraNextId) || 3);
    while (state.cameras.some((cam) => cam.id === "cam_" + seq)) seq += 1;
    const id = "cam_" + seq;
    state.cameraNextId = seq + 1;
    const cam = {
      id,
      name: rawName || "摄像头 " + seq,
      deviceId: "",
      mirror: !!state.cameraMirrorAll,
    };
    state.cameras.push(cam);
    mountCameraCard(cam);
    if (input) input.value = "";
    persistCameras();
    syncCameraDockChrome();
    uvcSetStatus("已添加摄像头：" + cam.name + "（当前 " + state.cameras.length + " 路）。点击开启即可预览。");
    log("已添加摄像头机位：" + cam.name + "。");
    const list = $("cameraCardList");
    if (list && typeof list.scrollHeight === "number") list.scrollTop = list.scrollHeight;
  }
  function removeCamera(id) {
    if (isFixedCamera(id)) return;
    const index = state.cameras.findIndex((cam) => cam.id === id);
    if (index < 0) return;
    const cam = state.cameras[index];
    uvcStopCamera(id, false);
    state.cameras.splice(index, 1);
    delete state.uvc[id];
    const dom = cameraDomMap.get(id);
    if (dom && dom.card) {
      clearSubtreeIds(dom.card);
      dom.card.remove();
    }
    cameraDomMap.delete(id);
    if (state.cameras.length > 0) {
      state.cameraMirrorAll = state.cameras.every((item) => !!item.mirror);
    }
    ensureCameraEmptyHint();
    persistCameras();
    syncCameraDockChrome();
    uvcSetStatus("已删除摄像头：" + cam.name + "（当前 " + state.cameras.length + " 路）。");
    log("已删除摄像头机位：" + cam.name + "。");
  }
  function resetCameras() {
    stopAllCameras(true);
    clearAllCameraDom();
    state.cameras = defaultCameras();
    state.cameraNextId = 3;
    state.cameraMirrorAll = true;
    state.uvc = {};
    state.cameras.forEach((cam) => mountCameraCard(cam));
    ensureCameraEmptyHint();
    persistCameras();
    syncCameraDockChrome();
    uvcSetStatus("已恢复默认双摄机位（200W 顶视、100W 腕部）。点击开启即可预览。");
    log("已恢复默认 UVC 摄像头机位列表。");
    render();
  }
  function onMirrorAllChange() {
    const toggle = $("uvcMirrorToggle");
    state.cameraMirrorAll = !!(toggle && toggle.checked);
    state.cameras.forEach((cam) => { cam.mirror = state.cameraMirrorAll; });
    persistCameras();
    syncAllCamerasUI();
  }
  function toggleCameraMirror(id) {
    const cam = cameraById(id);
    if (!cam) return;
    cam.mirror = !cam.mirror;
    state.cameraMirrorAll = state.cameras.length > 0 && state.cameras.every((item) => !!item.mirror);
    const toggle = $("uvcMirrorToggle");
    if (toggle) toggle.checked = state.cameraMirrorAll;
    persistCameras();
    syncCameraCard(cam);
    syncCameraDockChrome();
  }
  function onCameraDeviceChange(id) {
    const cam = cameraById(id);
    const dom = cameraDomMap.get(id);
    if (!cam || !dom || !dom.select) return;
    cam.deviceId = String(dom.select.value || "");
    persistCameras();
    const slot = uvcSlot(id);
    if (slot.active || slot.pending) {
      void uvcStartCamera(id);
    }
  }
  // 枚举视频输入设备并刷新全部卡片下拉框；silent 时不覆盖 #uvcStatus（例如保留“预览中”提示）。
  async function uvcRefreshDevices(options = {}) {
    const silent = !!(options && options.silent);
    if (!uvcCanEnumerate()) {
      state.uvcUnsupported = true;
      state.uvcDevices = [];
      state.cameras.forEach((cam) => populateCameraSelect(cam));
      if (!silent) uvcSetStatus("浏览器未提供摄像头接口；这不是机械臂故障，也不影响动作使能。");
      return false;
    }
    try {
      const devices = await navigator.mediaDevices.enumerateDevices();
      const cameras = (Array.isArray(devices) ? devices : []).filter((device) => device && device.kind === "videoinput");
      state.uvcUnsupported = false;
      state.uvcEnumerated = true;
      state.uvcDevices = cameras;
      state.cameras.forEach((cam) => populateCameraSelect(cam));
      if (!silent) uvcSetStatus(cameras.length ? "已枚举 " + cameras.length + " 个视频输入设备。" : "浏览器未枚举到视频输入设备。");
      return true;
    } catch (error) {
      const message = error && error.message ? error.message : String(error);
      if (!silent) uvcSetStatus("摄像头枚举失败：" + message + "。可检查系统隐私权限；不影响机械臂控制。");
      return false;
    }
  }
  // ---- 多路同时开启：设备占用、空闲避让与分辨率降级（全部只在本机浏览器内完成） ----

  // 分辨率依次尝试 1280x720 -> 640x480 -> 默认分辨率；只有可降级错误才降档重试。
  const UVC_VIDEO_TIERS = [
    {label: "1280x720", width: 1280, height: 720, note: "", logNote: ""},
    {label: "640x480", width: 640, height: 480, note: "分辨率已自动适配，降级为 640x480", logNote: "已自动降级为 640x480"},
    {label: "默认分辨率", width: 0, height: 0, note: "分辨率已自动适配，降级为默认分辨率", logNote: "已自动降级为默认分辨率"},
  ];
  const UVC_RETRYABLE_ERRORS = ["OverconstrainedError", "NotReadableError", "AbortError", "ConstraintNotSatisfiedError"];
  // 权限类错误对每台设备都一样：立即终止，不逐台、不降档做无意义重试。
  const UVC_PERMISSION_ERRORS = ["NotAllowedError", "SecurityError", "PermissionDeniedError"];
  function uvcErrorName(error) {
    return error && typeof error.name === "string" ? error.name : "";
  }
  function isRetryableUvcError(error) {
    if (!error) return false;
    if (UVC_RETRYABLE_ERRORS.includes(uvcErrorName(error))) return true;
    const message = typeof error.message === "string" ? error.message : typeof error === "string" ? error : "";
    return UVC_RETRYABLE_ERRORS.some((name) => message.includes(name));
  }
  async function uvcOpenWithFallback(targetDeviceId) {
    const deviceId = typeof targetDeviceId === "string" ? targetDeviceId.trim() : "";
    for (let index = 0; index < UVC_VIDEO_TIERS.length; index += 1) {
      const tier = UVC_VIDEO_TIERS[index];
      let video = true;
      if (deviceId && tier.width) video = {deviceId: {exact: deviceId}, width: {ideal: tier.width}, height: {ideal: tier.height}};
      else if (deviceId) video = {deviceId: {exact: deviceId}};
      else if (tier.width) video = {width: {ideal: tier.width}, height: {ideal: tier.height}};
      try {
        const stream = await navigator.mediaDevices.getUserMedia({audio: false, video});
        return {stream, label: tier.label, note: tier.note, logNote: tier.logNote, attempts: index + 1, deviceId};
      } catch (error) {
        // NotAllowedError / NotFoundError / SecurityError 等不可降级错误立即抛出，不做无意义重试。
        if (!isRetryableUvcError(error) || index === UVC_VIDEO_TIERS.length - 1) throw error;
      }
    }
    throw new Error("无法打开摄像头");
  }
  function uvcStreamDeviceId(stream) {
    try {
      const track = stream && typeof stream.getVideoTracks === "function" ? stream.getVideoTracks()[0] : null;
      const settings = track && typeof track.getSettings === "function" ? track.getSettings() : null;
      return settings && typeof settings.deviceId === "string" ? settings.deviceId : "";
    } catch (_) { return ""; }
  }
  function uvcKnownDevices() {
    return (Array.isArray(state.uvcDevices) ? state.uvcDevices : [])
      .filter((device) => device && typeof device.deviceId === "string" && device.deviceId);
  }
  // 其他处于预览中或连接中的通道实际占用的设备：优先取轨道回报的 deviceId，其次取该卡选择的设备。
  function uvcOccupiedDeviceIds(excludeId) {
    const occupied = new Set();
    state.cameras.forEach((cam) => {
      if (cam.id === excludeId) return;
      const slot = state.uvc[cam.id];
      if (!slot || !(slot.active || slot.pending)) return;
      const held = String(slot.activeDeviceId || cam.deviceId || "");
      if (held) occupied.add(held);
    });
    return occupied;
  }
  function uvcDeviceLabel(deviceId) {
    const index = state.uvcDevices.findIndex((device) => device && device.deviceId === deviceId);
    if (index < 0) return "已选设备";
    const device = state.uvcDevices[index];
    return String(device.label || "摄像头 " + (index + 1));
  }
  function uvcNoFreeDeviceError(id) {
    const occupied = uvcOccupiedDeviceIds(id);
    const holders = [];
    state.cameras.forEach((cam) => {
      const slot = state.uvc[cam.id];
      if (cam.id !== id && slot && (slot.active || slot.pending) && String(slot.activeDeviceId || cam.deviceId || "")) holders.push(cam.name);
    });
    const holderText = holders.length ? holders.map((name) => "「" + name + "」").join("、") : "其他通道";
    const deviceText = occupied.size ? [...occupied].map((deviceId) => "「" + uvcDeviceLabel(deviceId) + "」").join("、") : "";
    const head = deviceText ? "摄像头 " + deviceText + " 已被 " + holderText + " 占用" : "摄像头已被 " + holderText + " 占用";
    return new Error(head + "，本机暂无空闲摄像头。请先停止 " + holderText + " 中的一路，或接入第二台摄像头后再开启。");
  }
  // 这条流是否与其他通道重复：轨道回报了 deviceId 时直接比对；流未报告 deviceId（简化环境）时，
  // 若枚举到的摄像头已全部被其他通道占用，则这一路必然是重复占用同一台设备。
  function uvcStreamConflicts(id, stream) {
    const occupied = uvcOccupiedDeviceIds(id);
    if (!occupied.size) return false;
    const actual = uvcStreamDeviceId(stream);
    if (actual) return occupied.has(actual);
    const known = uvcKnownDevices();
    return known.length > 0 && known.every((device) => occupied.has(device.deviceId));
  }
  // 依次尝试空闲设备；单台失败（已拔出、带宽不足等）换下一台，权限类错误立即终止。
  async function uvcTryFreeDevices(free) {
    let lastError = null;
    for (let index = 0; index < free.length; index += 1) {
      try {
        return await uvcOpenWithFallback(free[index].deviceId);
      } catch (error) {
        lastError = error;
        if (UVC_PERMISSION_ERRORS.includes(uvcErrorName(error))) throw error;
      }
    }
    throw lastError || uvcNoFreeDeviceError("");
  }
  // 正在进行中的开启请求：按开始先后登记，后开始的默认设备通道先等更早的其他通道确定设备再避让。
  const uvcStartWaiters = new Map();
  let uvcStartCounter = 0;
  function uvcTrackStart(id) {
    const seq = uvcStartCounter + 1;
    uvcStartCounter = seq;
    let release = () => {};
    const promise = new Promise((resolve) => { release = resolve; });
    uvcStartWaiters.set(id, {seq, promise});
    return {
      seq,
      done() {
        release();
        const current = uvcStartWaiters.get(id);
        if (current && current.seq === seq) uvcStartWaiters.delete(id);
      },
    };
  }
  async function uvcWaitEarlierStarts(id, seq) {
    for (let guard = 0; guard < 20; guard += 1) {
      const earlier = [];
      uvcStartWaiters.forEach((entry, key) => {
        if (key !== id && entry.seq < seq) earlier.push(entry.promise);
      });
      if (!earlier.length) return;
      await Promise.all(earlier);
    }
  }
  // 卡片未指定设备时的选取策略：没有其他通道占用就沿用浏览器默认摄像头；有占用则只在空闲设备中按序选取，
  // 绝不再去抢已被其他通道占用的默认相机。两路同时开启拿到同一台时停掉重复流并重新选取。
  async function uvcAcquireDefaultStream(id, alive, seq) {
    let lastError = null;
    let looseTried = false;
    for (let round = 0; round < 3; round += 1) {
      if (!alive()) return null;
      const occupied = uvcOccupiedDeviceIds(id);
      let outcome = null;
      const occupiedAtOpen = occupied.size > 0;
      if (!occupiedAtOpen) {
        // 另一路可能正在同时开启、尚未确定设备：先等它结束，再按实际占用决定是否需要避让。
        await uvcWaitEarlierStarts(id, seq);
        if (!alive()) return null;
        if (uvcOccupiedDeviceIds(id).size) continue;
        looseTried = true;
        outcome = await uvcOpenWithFallback("");
      } else {
        if (!uvcKnownDevices().length && uvcCanEnumerate()) await uvcRefreshDevices({silent: true});
        if (!alive()) return null;
        const free = uvcKnownDevices().filter((device) => !uvcOccupiedDeviceIds(id).has(device.deviceId));
        if (free.length) {
          outcome = await uvcTryFreeDevices(free);
        } else if (looseTried) {
          break;
        } else {
          // 枚举后仍拿不到空闲 deviceId（例如尚未授权）：先用宽松约束唤醒授权，再按轨道回报复核。
          looseTried = true;
          outcome = await uvcOpenWithFallback("");
        }
      }
      if (!outcome) break;
      if (!alive()) {
        uvcStopStream(outcome.stream);
        return null;
      }
      if (!uvcStreamConflicts(id, outcome.stream)) return Object.assign(outcome, {occupiedAtOpen});
      // 打开的是其他通道已占用的摄像头：立刻停止这条重复流，重新枚举后只找空闲设备。
      uvcStopStream(outcome.stream);
      lastError = uvcNoFreeDeviceError(id);
      if (uvcCanEnumerate()) await uvcRefreshDevices({silent: true});
    }
    throw lastError || uvcNoFreeDeviceError(id);
  }
  // 授权成功后的收尾：静默枚举真实设备名刷新全部卡片下拉框，并把默认空值回写为真实占用的设备。
  async function uvcAfterGrant(id, cam, dom, slot, context) {
    const {alive, explicit, activeDeviceId, outcome} = context;
    const missingLabel = state.uvcDevices.some((device) => !device || !device.label);
    const activeUnknown = !!activeDeviceId && !state.uvcDevices.some((device) => device && device.deviceId === activeDeviceId);
    if ((!state.uvcAutoEnumeratedAfterGrant || !state.uvcEnumerated || missingLabel || activeUnknown) && uvcCanEnumerate()) {
      await uvcRefreshDevices({silent: true});
      state.uvcAutoEnumeratedAfterGrant = true;
    }
    if (!alive()) return;
    const pinned = activeDeviceId || outcome.deviceId || "";
    if (explicit) return;
    if (pinned) {
      // 默认空值打开：把真实占用的设备回写到卡片并记忆，下拉框不再停留在“浏览器默认摄像头”。
      cam.deviceId = pinned;
      if (dom.select) populateCameraSelect(cam, dom);
      persistCameras();
    } else if (!outcome.occupiedAtOpen) {
      // 简化环境兜底（流未报告 deviceId）：默认空值打开的第一路把枚举到的第一台空闲设备记为本路占用，
      // 仅供后续空闲避让计算，不改动卡片选择。
      const first = state.uvcDevices[0];
      if (first && first.deviceId && !uvcOccupiedDeviceIds(id).has(first.deviceId)) slot.activeDeviceId = first.deviceId;
    }
  }
  async function uvcStartCamera(id) {
    const cam = cameraById(id);
    const dom = cameraDomMap.get(id);
    if (!cam || !dom) return;
    const slot = uvcSlot(id);
    if (!uvcSupported()) {
      slot.stream = null;
      slot.active = false;
      slot.pending = false;
      slot.error = "当前浏览器未提供摄像头接口";
      slot.placeholderText = "当前浏览器未提供摄像头接口；请使用 Chrome 或 Edge 打开本机页面。机械臂安全控制不受影响。";
      syncCameraCard(cam, dom);
      uvcSetStatus("浏览器未提供摄像头接口；这不是机械臂故障。");
      return;
    }
    uvcStopCamera(id, false);
    const token = (slot.token || 0) + 1;
    slot.token = token;
    slot.pending = true;
    slot.error = "";
    slot.placeholderText = "正在请求 " + cam.name + " 摄像头权限…";
    syncCameraCard(cam, dom);
    const deviceId = dom.select ? String(dom.select.value || "") : String(cam.deviceId || "");
    cam.deviceId = deviceId;
    const alive = () => state.uvc[id] === slot && cameraDomMap.get(id) === dom && slot.token === token && !!cameraById(id);
    const start = uvcTrackStart(id);
    try {
      // 明确选择了设备就只开这一台；停在“浏览器默认摄像头”时由空闲避让决定实际设备。
      const outcome = deviceId ? await uvcOpenWithFallback(deviceId) : await uvcAcquireDefaultStream(id, alive, start.seq);
      if (!outcome) return;
      if (!alive()) {
        uvcStopStream(outcome.stream);
        return;
      }
      const activeDeviceId = uvcStreamDeviceId(outcome.stream);
      slot.pending = false;
      slot.stream = outcome.stream;
      slot.active = true;
      slot.error = "";
      slot.activeDeviceId = activeDeviceId || outcome.deviceId || "";
      dom.video.srcObject = outcome.stream;
      dom.video.hidden = false;
      if (typeof dom.video.play === "function") {
        const promise = dom.video.play();
        if (promise && typeof promise.catch === "function") promise.catch(() => {});
      }
      dom.placeholder.hidden = true;
      syncCameraCard(cam, dom);
      const degraded = outcome.attempts > 1;
      uvcSetStatus(cam.name + " 预览中：本机浏览器原生采集，画面不会离开本机。" + (degraded ? "（" + outcome.note + "）" : ""));
      log("已开启 " + cam.name + " UVC 画面预览（仅本机浏览器采集）" + (degraded ? "（" + outcome.logNote + "）" : "") + "。");
      await uvcAfterGrant(id, cam, dom, slot, {alive, explicit: deviceId, activeDeviceId, outcome});
    } catch (error) {
      if (!alive()) return;
      const message = error && error.message ? error.message : String(error);
      slot.pending = false;
      slot.stream = null;
      slot.active = false;
      slot.activeDeviceId = "";
      slot.error = message;
      slot.placeholderText = "无法打开 " + cam.name + " 摄像头：" + message + "。请检查设备占用与浏览器权限；不影响机械臂控制。";
      syncCameraCard(cam, dom);
      uvcSetStatus(cam.name + " 未开启：" + message);
      log(cam.name + " 摄像头未开启：" + message, true);
    } finally {
      start.done();
    }
    render();
  }
  function uvcStopCamera(id, renderNow = true) {
    const cam = cameraById(id);
    const dom = cameraDomMap.get(id);
    const slot = uvcSlot(id);
    slot.token = (slot.token || 0) + 1;
    uvcStopStream(slot.stream);
    slot.stream = null;
    slot.active = false;
    slot.pending = false;
    slot.error = "";
    slot.activeDeviceId = "";
    const label = cam ? cam.name : id;
    slot.placeholderText = label + " 画面已停止。可重新选择设备并开启预览；无相机时不影响机械臂安全控制。";
    if (dom && dom.video) {
      dom.video.srcObject = null;
      dom.video.hidden = true;
    }
    if (dom && dom.placeholder) {
      dom.placeholder.textContent = slot.placeholderText;
      dom.placeholder.hidden = false;
    }
    if (cam && dom) syncCameraCard(cam, dom);
    if (renderNow) {
      uvcSetStatus(label + " 预览已停止。");
      render();
    }
  }
  function stopAllCameras(silent = false) {
    const ids = new Set(Object.keys(state.uvc));
    state.cameras.forEach((cam) => ids.add(cam.id));
    ids.forEach((id) => uvcStopCamera(id, false));
    if (!silent) render();
  }
  function safeCameraFilename(name) {
    const cleaned = String(name || "")
      .trim()
      .replace(/[\x00-\x1f\x7f\\/:*?"<>|\s]+/g, "_")
      .replace(/_+/g, "_")
      .replace(/^_+|_+$/g, "");
    return cleaned || "camera";
  }
  function formatSnapshotTimestamp(now) {
    const pad = (n) => String(n).padStart(2, "0");
    return now.getFullYear() + pad(now.getMonth() + 1) + pad(now.getDate()) + "_" +
      pad(now.getHours()) + pad(now.getMinutes()) + pad(now.getSeconds());
  }
  function captureCameraPng(id) {
    const cam = cameraById(id);
    const dom = cameraDomMap.get(id);
    const slot = uvcSlot(id);
    if (!cam || !dom || !slot.active || !dom.video) {
      uvcSetStatus("请先开启摄像头，再抓拍 PNG。");
      return;
    }
    try {
      const canvas = document.createElement("canvas");
      const ctx = canvas && typeof canvas.getContext === "function" ? canvas.getContext("2d") : null;
      if (!ctx || typeof ctx.drawImage !== "function" || typeof canvas.toDataURL !== "function") {
        uvcSetStatus("当前环境不支持离屏画布抓拍 PNG；不影响机械臂控制。");
        log(cam.name + " 抓拍未执行：当前环境无 2D Canvas 能力。", true);
        return;
      }
      const video = dom.video;
      const width = Number(video.videoWidth) || Number(video.width) || 1280;
      const height = Number(video.videoHeight) || Number(video.height) || 720;
      canvas.width = width;
      canvas.height = height;
      if (typeof ctx.save === "function") ctx.save();
      if (cam.mirror) {
        if (typeof ctx.translate === "function") ctx.translate(width, 0);
        if (typeof ctx.scale === "function") ctx.scale(-1, 1);
      }
      ctx.drawImage(video, 0, 0, width, height);
      if (typeof ctx.restore === "function") ctx.restore();
      const dataUrl = canvas.toDataURL("image/png");
      if (!dataUrl || typeof dataUrl !== "string") throw new Error("未能导出 PNG 图像");
      const filename = "so101_" + safeCameraFilename(cam.name || cam.id) + "_" + formatSnapshotTimestamp(new Date()) + ".png";
      const link = document.createElement("a");
      link.href = dataUrl;
      link.download = filename;
      setAttr(link, "href", dataUrl);
      setAttr(link, "download", filename);
      const body = document.body;
      if (body && typeof body.append === "function") body.append(link);
      if (typeof link.click === "function") link.click();
      if (typeof link.remove === "function") link.remove();
      uvcSetStatus("已抓拍 PNG：" + filename + "（仅本机下载）。");
      log("已抓拍 " + cam.name + " PNG：" + filename);
    } catch (error) {
      const message = error && error.message ? error.message : String(error);
      uvcSetStatus("抓拍 PNG 失败：" + message + "；不影响机械臂控制。");
      log(cam.name + " 抓拍 PNG 失败：" + message, true);
    }
  }

  // ---------------------------------------------------------------- 工位布局与双摄道具（仅 3D 视口，零网络请求、零串口写入）

  const LAYOUT_STORAGE_KEY = "so101_win11_workcell_layout_v1";
  const SCENE_GROUPS = ["overhead", "matA", "matB", "wrist"];
  const SCENE_FIELDS = [
    ["overheadXInput", "overhead", "xMm", 340, -355, 355],
    ["overheadYInput", "overhead", "yMm", 70, 45, 555],
    ["overheadHeightInput", "overhead", "heightMm", 550, 300, 800],
    ["overheadYawInput", "overhead", "yawDeg", -24, -180, 180],
    ["overheadPitchInput", "overhead", "pitchDeg", -70, -90, 0],
    ["matAXInput", "matA", "xMm", 105, -335, 335],
    ["matAYInput", "matA", "yMm", 350, 55, 545],
    ["matAYawInput", "matA", "yawDeg", 0, -180, 180],
    ["matBXInput", "matB", "xMm", 295, -335, 335],
    ["matBYInput", "matB", "yMm", 350, 55, 545],
    ["matBYawInput", "matB", "yawDeg", 0, -180, 180],
    ["wristOffsetAxialInput", "wrist", "offsetAxialMm", 0, -40, 40],
    ["wristOffsetRadialInput", "wrist", "offsetRadialMm", 0, -40, 40],
    ["wristPitchInput", "wrist", "pitchDeg", 0, -45, 45],
  ];
  const SCENE_TOGGLES = [
    ["overheadCamToggle", "overhead", "visible", true],
    ["overheadFrustumToggle", "overhead", "frustum", false],
    ["wristCamToggle", "wrist", "visible", true],
    ["wristFrustumToggle", "wrist", "frustum", false],
  ];
  // 与并行 viewer 的字段别名：读回时 showFrustum 优先于 frustum，下发时两个名字同值。
  const SCENE_TOGGLE_ALIASES = {frustum: "showFrustum"};
  // 3D 自定义相机道具：字段、范围、上限与 so101_viewer.js 的 sceneLayout.customCameras 严格一致。
  // 行定义：[输入框 id, 字段名, 下限, 上限, 新增默认值, 每台错位步进]。
  const CUSTOM_POV_PREFIX = "custom_pov:";
  const CUSTOM3D_MAX = 8;
  const CUSTOM3D_ID_PREFIX = "cam3d_";
  const CUSTOM3D_NAME_MAX = 20;
  const CUSTOM3D_FIELDS = [
    ["custom3dXInput", "xMm", -355, 355, -240, 70],
    ["custom3dYInput", "yMm", 45, 555, 140, 45],
    ["custom3dHeightInput", "heightMm", 180, 800, 420, 0],
    ["custom3dYawInput", "yawDeg", -180, 180, 35, 0],
    ["custom3dPitchInput", "pitchDeg", -90, 0, -45, 0],
  ];
  const customCamDomMap = new Map();
  let customCamListSignature = null;

  function defaultSceneLayout() {
    const layout = {};
    SCENE_GROUPS.forEach((group) => { layout[group] = {}; });
    SCENE_FIELDS.forEach(([, group, key, fallback]) => { layout[group][key] = fallback; });
    SCENE_TOGGLES.forEach(([, group, key, fallback]) => { layout[group][key] = fallback; });
    layout.customCameras = [];
    return layout;
  }
  function clampSceneValue(value, low, high, fallback) {
    const numeric = Number(value);
    if (!Number.isFinite(numeric)) return fallback;
    return Math.min(high, Math.max(low, numeric));
  }
  function customSceneNumber(value) {
    if (typeof value === "number") return Number.isFinite(value) ? value : null;
    if (typeof value === "string" && value.trim() !== "") {
      const numeric = Number(value);
      return Number.isFinite(numeric) ? numeric : null;
    }
    return null;
  }
  // 与 viewer 的 normalizeCustomCameras 同规则：非法 id、保留字与重复 id 丢弃，最多 8 台，数值一律钳制。
  function sanitizeCustomCameras(raw) {
    const out = [];
    if (!Array.isArray(raw)) return out;
    const used = new Set();
    for (let index = 0; index < raw.length && out.length < CUSTOM3D_MAX; index += 1) {
      const item = raw[index];
      const id = item && typeof item.id === "string" ? item.id : "";
      if (!/^[a-zA-Z0-9_-]{1,32}$/.test(id) || SCENE_GROUPS.includes(id) || used.has(id)) continue;
      used.add(id);
      const rawName = typeof item.name === "string" ? item.name.trim().slice(0, CUSTOM3D_NAME_MAX) : "";
      const cam = {id, name: rawName || id.slice(0, CUSTOM3D_NAME_MAX)};
      CUSTOM3D_FIELDS.forEach(([, key, low, high, fallback]) => {
        const numeric = customSceneNumber(item[key]);
        cam[key] = numeric === null ? fallback : Math.min(high, Math.max(low, numeric));
      });
      // 读回时 showFrustum 优先于别名 frustum。
      const flag = item.showFrustum !== undefined && item.showFrustum !== null ? item.showFrustum : item.frustum;
      cam.frustum = !!flag;
      out.push(cam);
    }
    return out;
  }
  function sanitizeSceneLayout(raw, base) {
    const layout = defaultSceneLayout();
    const fallbackBase = base && typeof base === "object" ? base : null;
    SCENE_FIELDS.forEach(([, group, key, fallback, low, high]) => {
      const baseBucket = fallbackBase && fallbackBase[group];
      if (baseBucket && typeof baseBucket === "object" && baseBucket[key] !== undefined && baseBucket[key] !== null && baseBucket[key] !== "") {
        layout[group][key] = clampSceneValue(baseBucket[key], low, high, fallback);
      }
      const bucket = raw && typeof raw === "object" ? raw[group] : null;
      if (!bucket || typeof bucket !== "object") return;
      const value = bucket[key];
      if (value === undefined || value === null || value === "") return;
      layout[group][key] = clampSceneValue(value, low, high, layout[group][key]);
    });
    SCENE_TOGGLES.forEach(([, group, key]) => {
      const baseBucket = fallbackBase && fallbackBase[group];
      if (baseBucket && typeof baseBucket === "object" && typeof baseBucket[key] === "boolean") {
        layout[group][key] = baseBucket[key];
      }
      const bucket = raw && typeof raw === "object" ? raw[group] : null;
      if (!bucket || typeof bucket !== "object") return;
      const alias = SCENE_TOGGLE_ALIASES[key];
      const value = alias && bucket[alias] !== undefined ? bucket[alias] : bucket[key];
      if (typeof value === "boolean") layout[group][key] = value;
    });
    // 自定义相机列表：只在传入数组时更新（从而支持删除），局部布局回调不得抹掉未传入的相机。
    const baseCameras = fallbackBase && Array.isArray(fallbackBase.customCameras) ? fallbackBase.customCameras : [];
    layout.customCameras = sanitizeCustomCameras(raw && Array.isArray(raw.customCameras) ? raw.customCameras : baseCameras);
    return layout;
  }
  function scenePayload() {
    const payload = {};
    SCENE_GROUPS.forEach((group) => { payload[group] = Object.assign({}, state.scene[group]); });
    SCENE_GROUPS.forEach((group) => {
      if (typeof payload[group].frustum === "boolean") payload[group].showFrustum = payload[group].frustum;
    });
    payload.customCameras = state.scene.customCameras.map((cam) =>
      Object.assign({}, cam, {frustum: !!cam.frustum, showFrustum: !!cam.frustum}));
    payload.locked = state.sceneLocked;
    payload.trail = state.trailVisible;
    payload.trailEnabled = state.trailVisible;
    return payload;
  }
  function lockHintText() {
    return state.sceneLocked
      ? "布局已锁定：3D 视口内道具不可拖拽；数值微调仍会实时生效并自动记忆。"
      : "布局未锁定：可在 3D 视口内拖拽道具，微调会自动记忆到本机浏览器。";
  }
  function loadScene() {
    const text = storageGet(LAYOUT_STORAGE_KEY);
    let stored = null;
    if (text) { try { stored = JSON.parse(text); } catch (_) { stored = null; } }
    state.scene = sanitizeSceneLayout(stored);
    state.sceneLocked = !!(stored && stored.locked === true);
    const storedTrail = stored && typeof stored === "object"
      ? (stored.trailEnabled !== undefined ? stored.trailEnabled : stored.trail)
      : undefined;
    state.trailVisible = storedTrail !== false;
    state.sceneRestored = !!stored;
  }
  function persistScene() {
    const ok = storageSet(LAYOUT_STORAGE_KEY, JSON.stringify(scenePayload()));
    const node = $("layoutPersistStatus");
    if (node) node.textContent = ok ? "布局已记忆到本机" : "当前环境不支持本机记忆";
    return ok;
  }
  function syncSceneInputs() {
    SCENE_FIELDS.forEach(([id, group, key]) => {
      const node = $(id);
      if (node && document.activeElement !== node) node.value = String(state.scene[group][key]);
    });
    SCENE_TOGGLES.forEach(([id, group, key]) => {
      const node = $(id);
      if (node) node.checked = !!state.scene[group][key];
    });
    const lock = $("propsLockToggle");
    if (lock) lock.checked = state.sceneLocked;
    const trail = $("trailToggle");
    if (trail) trail.checked = state.trailVisible;
    const hint = $("layoutLockHint");
    if (hint) hint.textContent = lockHintText();
    const status = $("layoutPersistStatus");
    if (status && state.sceneRestored) status.textContent = "已恢复上次记忆的布局";
  }
  function pushSceneLayout() {
    callViewer("setSceneLayout", scenePayload());
    callViewer("setPropsLocked", state.sceneLocked);
    callViewer("setTrailVisible", state.trailVisible);
    callViewer("setOverheadCameraVisible", state.scene.overhead.visible);
    callViewer("setWristCameraVisible", state.scene.wrist.visible);
    callViewer("setWristFrustumVisible", state.scene.wrist.frustum);
  }
  // 当前视角所依赖的相机被隐藏时退回等轴测，不让视口停留在已经隐藏的镜头上。
  function leaveHiddenCameraView() {
    const group = state.viewName === "overhead_pov" ? "overhead" : state.viewName === "wrist_pov" ? "wrist" : null;
    if (!group || state.scene[group].visible) return;
    if (group === "overhead" && state.selectedProp === "overhead") {
      state.selectedProp = "";
      callViewer("selectProp", "");
    }
    state.viewName = "iso";
    callViewer("setCameraView", "iso");
  }
  // POV 入口可用性：相机隐藏后对应的 POV 按钮置灰，点击守卫统一退回等轴测。
  function viewAvailable(view) {
    if (view === "overhead_pov") return !!state.scene.overhead.visible;
    if (view === "wrist_pov") return !!state.scene.wrist.visible;
    return true;
  }
  function setView(view) {
    const next = viewAvailable(view) ? view : "iso";
    state.viewName = next;
    callViewer("setCameraView", next);
    render();
  }
  function onSceneField(id) {
    const field = SCENE_FIELDS.find((row) => row[0] === id);
    if (!field) return;
    const [, group, key, , low, high] = field;
    const node = $(id);
    const raw = node ? String(node.value || "").trim() : "";
    const numeric = Number(raw);
    if (raw === "" || !Number.isFinite(numeric)) {
      if (node) node.value = String(state.scene[group][key]);
      log("该输入不是有效数值，已恢复为当前布局值。", true);
      return;
    }
    const clamped = Math.min(high, Math.max(low, numeric));
    state.scene[group][key] = clamped;
    if (node && clamped !== numeric) {
      node.value = String(clamped);
      log("已按允许范围调整为 " + clamped + "（仅 3D 布局，未发送任何指令）。");
    }
    persistScene();
    pushSceneLayout();
    render();
  }
  function onSceneToggle(id) {
    const row = SCENE_TOGGLES.find((item) => item[0] === id);
    if (!row) return;
    const [, group, key] = row;
    const node = $(id);
    state.scene[group][key] = !!(node && node.checked);
    // 取消显示相机时，它的 POV 与选中态立即失效并退回等轴测。
    if (key === "visible") leaveHiddenCameraView();
    persistScene();
    pushSceneLayout();
    render();
  }
  function onPropsLockChange() {
    const node = $("propsLockToggle");
    state.sceneLocked = !!(node && node.checked);
    persistScene();
    callViewer("setPropsLocked", state.sceneLocked);
    const hint = $("layoutLockHint");
    if (hint) hint.textContent = lockHintText();
    render();
  }
  function onTrailChange() {
    const node = $("trailToggle");
    state.trailVisible = !!(node && node.checked);
    persistScene();
    callViewer("setTrailVisible", state.trailVisible);
    render();
  }
  function resetSceneLayout() {
    state.scene = defaultSceneLayout();
    state.sceneLocked = false;
    state.trailVisible = true;
    state.selectedProp = "";
    if (isCustomPovView(state.viewName)) {
      state.viewName = "iso";
      callViewer("setCameraView", "iso");
    }
    callViewer("resetSceneLayout");
    pushSceneLayout();
    persistScene();
    syncSceneInputs();
    log("已恢复默认工位布局（仅 3D 视口，未发送任何指令）。");
    render();
  }
  function clearTcpTrail() {
    callViewer("clearTcpTrail");
    log("已清空 3D TCP 尾迹（仅视口显示，未发送任何指令）。");
  }
  function selectProp(propId) {
    const next = typeof propId === "string" ? propId : "";
    // 顶视相机隐藏后不可选中；自定义相机只在列表中仍存在时才可选中。
    if (next === "overhead" && !state.scene.overhead.visible) return;
    if (next && !SCENE_GROUPS.includes(next) && !state.scene.customCameras.some((cam) => cam.id === next)) return;
    state.selectedProp = next;
    callViewer("selectProp", next);
    render();
  }

  // ---------------------------------------------------------------- 3D 自定义相机道具（增删、选中微调与 POV）

  function isCustomPovView(viewName) {
    return typeof viewName === "string" && viewName.startsWith(CUSTOM_POV_PREFIX);
  }
  function customCameraLabel(cam) {
    return cam ? String(cam.name || cam.id) : "";
  }
  function customCameraFromView(viewName) {
    if (!isCustomPovView(viewName)) return null;
    const id = viewName.slice(CUSTOM_POV_PREFIX.length);
    return state.scene.customCameras.find((cam) => cam.id === id) || null;
  }
  function selectedCustomCamera() {
    return state.scene.customCameras.find((cam) => cam.id === state.selectedProp) || null;
  }
  // 新增机位在 800×600 台面安全范围内按序错位：首台 (X -240, Y 140)，后续每台 X/Y 递增并钳制。
  function addCustom3dCamera() {
    if (state.scene.customCameras.length >= CUSTOM3D_MAX) {
      log("3D 自定义相机道具最多 " + CUSTOM3D_MAX + " 台。", true);
      return;
    }
    const input = $("custom3dCamNameInput");
    const rawName = input ? String(input.value || "").trim().slice(0, CUSTOM3D_NAME_MAX) : "";
    let seq = 1;
    while (state.scene.customCameras.some((cam) => cam.id === CUSTOM3D_ID_PREFIX + seq)) seq += 1;
    const id = CUSTOM3D_ID_PREFIX + seq;
    const slot = (seq - 1) % CUSTOM3D_MAX;
    const cam = {id, name: rawName || "3D 相机 " + seq};
    CUSTOM3D_FIELDS.forEach(([, key, low, high, fallback, step]) => {
      cam[key] = Math.min(high, Math.max(low, fallback + step * slot));
    });
    cam.frustum = false;
    state.scene.customCameras.push(cam);
    if (input) input.value = "";
    state.selectedProp = id;
    persistScene();
    pushSceneLayout();
    callViewer("selectProp", id);
    render();
    log("已添加 3D 自定义相机道具：" + cam.name + "（已选中，可拖拽或微调；未发送任何指令）。");
  }
  function dropCustomCamRow(id) {
    const dom = customCamDomMap.get(id);
    if (dom && dom.row) {
      clearSubtreeIds(dom.row);
      dom.row.remove();
    }
    customCamDomMap.delete(id);
  }
  function removeCustom3dCamera(id) {
    const index = state.scene.customCameras.findIndex((cam) => cam.id === id);
    if (index < 0) return;
    const label = customCameraLabel(state.scene.customCameras[index]);
    // 先退出该相机的 POV，再下发不含它的布局，视口不会停在已删除的镜头上。
    if (state.viewName === CUSTOM_POV_PREFIX + id) {
      state.viewName = "iso";
      callViewer("setCameraView", "iso");
    }
    state.scene.customCameras.splice(index, 1);
    if (state.selectedProp === id) state.selectedProp = "";
    persistScene();
    pushSceneLayout();
    dropCustomCamRow(id);
    render();
    log("已删除 3D 自定义相机道具：" + label + "（仅 3D 视口，未发送任何指令）。");
  }
  function onCustom3dPov(id) {
    if (!state.scene.customCameras.some((cam) => cam.id === id)) return;
    state.viewName = CUSTOM_POV_PREFIX + id;
    callViewer("setCameraView", state.viewName);
    render();
  }
  // 输入过程中（input）只接收合法数值并实时钳制；离开输入框（change）时才把非法输入恢复为当前值。
  function onCustom3dField(id, commit) {
    const field = CUSTOM3D_FIELDS.find((row) => row[0] === id);
    const cam = selectedCustomCamera();
    if (!field || !cam) return;
    const [, key, low, high] = field;
    const node = $(id);
    const raw = node ? String(node.value || "").trim() : "";
    const numeric = Number(raw);
    if (raw === "" || !Number.isFinite(numeric)) {
      if (commit && node) node.value = String(cam[key]);
      return;
    }
    const clamped = Math.min(high, Math.max(low, numeric));
    cam[key] = clamped;
    if (node && String(clamped) !== raw) node.value = String(clamped);
    persistScene();
    pushSceneLayout();
    render();
  }
  function onCustom3dFrustumToggle() {
    const cam = selectedCustomCamera();
    const node = $("custom3dFrustumToggle");
    if (!cam || !node) return;
    cam.frustum = !!node.checked;
    persistScene();
    pushSceneLayout();
    render();
  }
  function buildCustomCamRow(cam) {
    const label = customCameraLabel(cam);
    const row = document.createElement("div");
    row.id = "custom-3d-cam-row-" + cam.id;
    row.className = "custom-cam-row";

    const selectBtn = document.createElement("button");
    selectBtn.id = "custom-3d-cam-select-" + cam.id;
    selectBtn.type = "button";
    selectBtn.className = "secondary small-button custom-cam-select";
    selectBtn.textContent = label;
    selectBtn.title = label;
    setAttr(selectBtn, "aria-pressed", "false");
    selectBtn.addEventListener("click", () => selectProp(cam.id));

    const povBtn = document.createElement("button");
    povBtn.id = "custom-3d-cam-pov-" + cam.id;
    povBtn.type = "button";
    povBtn.className = "secondary small-button custom-cam-pov";
    povBtn.textContent = "POV";
    setAttr(povBtn, "aria-label", label + " 第一视角");
    setAttr(povBtn, "aria-pressed", "false");
    povBtn.addEventListener("click", () => onCustom3dPov(cam.id));

    const delBtn = document.createElement("button");
    delBtn.id = "custom-3d-cam-del-" + cam.id;
    delBtn.type = "button";
    delBtn.className = "secondary small-button custom-cam-del-btn";
    delBtn.textContent = "删除";
    setAttr(delBtn, "aria-label", "删除 3D 相机 " + label);
    delBtn.addEventListener("click", () => removeCustom3dCamera(cam.id));

    row.append(selectBtn, povBtn, delBtn);
    customCamDomMap.set(cam.id, {row, select: selectBtn, pov: povBtn, del: delBtn});
    return row;
  }
  function syncCustomCamRow(cam) {
    const dom = customCamDomMap.get(cam.id);
    if (!dom) return;
    const label = customCameraLabel(cam);
    if (dom.select.textContent !== label) dom.select.textContent = label;
    const selected = state.selectedProp === cam.id;
    const inPov = state.viewName === CUSTOM_POV_PREFIX + cam.id;
    toggleClass(dom.select, "active-view", selected);
    setAttr(dom.select, "aria-pressed", selected ? "true" : "false");
    toggleClass(dom.pov, "active-view", inPov);
    setAttr(dom.pov, "aria-pressed", inPov ? "true" : "false");
  }
  // 列表只在相机增删时重建，其余刷新只就地同步选中态与 POV 高亮（拖拽过程中不重建 DOM）。
  function renderCustom3dCameras() {
    const list = $("custom3dCamList");
    const cameras = state.scene.customCameras;
    if (list) {
      const signature = cameras.map((cam) => cam.id).join("|");
      if (signature !== customCamListSignature) {
        customCamDomMap.forEach((dom) => {
          if (dom && dom.row) {
            clearSubtreeIds(dom.row);
            dom.row.remove();
          }
        });
        customCamDomMap.clear();
        list.replaceChildren();
        if (!cameras.length) {
          const empty = document.createElement("p");
          empty.className = "small muted custom-cam-empty";
          empty.textContent = "尚未添加 3D 自定义相机。点击「+ 添加 3D 相机」新增机位，可在 3D 视口内拖拽摆放并切换 POV。";
          list.append(empty);
        } else {
          cameras.forEach((cam) => list.append(buildCustomCamRow(cam)));
        }
        customCamListSignature = signature;
      }
    }
    cameras.forEach((cam) => syncCustomCamRow(cam));

    // 选中某台自定义相机时展开微调区；正在输入的数值框不被回写打断。
    const cam = selectedCustomCamera();
    const editor = $("custom3dCamEditor");
    if (editor) editor.hidden = !cam;
    const title = $("custom3dEditorTitle");
    if (title) title.textContent = cam ? "已选中：" + customCameraLabel(cam) + "（可在 3D 视口内拖拽，或修改数值微调）" : "";
    if (!cam) return;
    CUSTOM3D_FIELDS.forEach(([id, key]) => {
      const node = $(id);
      if (node && document.activeElement !== node) node.value = String(cam[key]);
    });
    const frustum = $("custom3dFrustumToggle");
    if (frustum) frustum.checked = !!cam.frustum;
  }
  // 射线拾取联动：3D 悬停/点击 -> 底部六轴卡片高亮；卡片悬停 -> 反向高亮 3D 关节。
  function setJointCardFlag(index, name, on) {
    toggleClass($("joint-card-" + index), name, on);
  }
  function onViewerJointHover(index) {
    const next = Number.isInteger(index) && index >= 0 && index < JOINTS.length ? index : null;
    if (state.hoveredJoint === next) return;
    if (state.hoveredJoint !== null) setJointCardFlag(state.hoveredJoint, "is-hovered", false);
    state.hoveredJoint = next;
    if (next !== null) setJointCardFlag(next, "is-hovered", true);
  }
  function onViewerJointSelect(index) {
    const next = Number.isInteger(index) && index >= 0 && index < JOINTS.length ? index : null;
    if (state.selectedJoint === next) return;
    if (state.selectedJoint !== null) setJointCardFlag(state.selectedJoint, "is-selected", false);
    state.selectedJoint = next;
    if (next !== null) {
      setJointCardFlag(next, "is-selected", true);
      log("已在 3D 视口选中关节：" + JOINTS[next][1] + "（仅高亮卡片，未发送任何指令）。");
    }
  }
  function onViewerLayoutChange(layout) {
    if (!layout || typeof layout !== "object") return;
    state.scene = sanitizeSceneLayout(layout, state.scene);
    if (typeof layout.locked === "boolean") state.sceneLocked = layout.locked;
    const incomingTrail = layout.trailEnabled !== undefined ? layout.trailEnabled : layout.trail;
    if (typeof incomingTrail === "boolean") state.trailVisible = incomingTrail;
    leaveHiddenCameraView();
    persistScene();
    syncSceneInputs();
    render();
  }
  function onViewerPropSelect(propId) {
    state.selectedProp = typeof propId === "string" ? propId : "";
    // 在 3D 视口点选自定义相机时同步展开微调区。
    render();
  }
  // viewer 内部退回等轴测（相机被隐藏、自定义相机被删除等）时同步视角名与按钮高亮；不回推 setCameraView。
  function onViewerCameraModeChange(mode) {
    const next = typeof mode === "string" ? mode : "";
    const known = VIEW_BUTTONS.some(([, view]) => view === next) || isCustomPovView(next);
    if (!known) return;
    state.viewName = next;
    render();
  }
  function registerViewerCallbacks() {
    callViewer("setCallbacks", {
      onJointHover: onViewerJointHover,
      onJointSelect: onViewerJointSelect,
      onLayoutChange: onViewerLayoutChange,
      onPropSelect: onViewerPropSelect,
      onCameraModeChange: onViewerCameraModeChange,
    });
  }
  let viewerBindTimer = null;
  function bindViewer(attempt = 0) {
    if (viewer()) {
      if (viewerBindTimer) { clearTimeout(viewerBindTimer); viewerBindTimer = null; }
      if (!state.viewerBound) {
        state.viewerBound = true;
        registerViewerCallbacks();
        pushSceneLayout();
      }
      return;
    }
    // so101_viewer.js 是 ES module，可能晚于 defer 脚本就绪：短轮询保证回调与布局必定注册成功。
    if (attempt >= 120) return;
    viewerBindTimer = setTimeout(() => { viewerBindTimer = null; bindViewer(attempt + 1); }, 50);
  }

  // ---------------------------------------------------------------- 工单编排

  function productSourceRows(type) {
    return type === "preset" ? presetList() : state.recordings;
  }
  function rebuildProductSelect() {
    const typeNode = $("productActionType");
    const select = $("productActionSelect");
    if (!typeNode || !select) return;
    const type = typeNode.value === "preset" ? "preset" : "recording";
    const rows = productSourceRows(type);
    const signature = type + ":" + rows.map((row) =>
      String(row.id || row.recording_id || "") + "|" + String(row.name || "") + "|" + String(row.samples || row.frame_count || "")).join(",");
    if (signature === state.productSelectSignature) return;
    state.productSelectSignature = signature;
    const old = select.value;
    select.replaceChildren(new Option(rows.length ? "选择动作" : "尚无动作", ""));
    rows.forEach((row) => {
      const id = String(row.id || row.recording_id || "");
      if (!id) return;
      const name = String(row.name || id);
      const count = row.samples || row.frame_count;
      select.append(new Option(type === "recording" && count ? name + " · " + count + " 帧" : name, id));
    });
    if ([...select.options].some((option) => option.value === old)) select.value = old;
  }
  function productActionLabel(action) {
    const row = productSourceRows(action.type).find((item) => String(item.id || item.recording_id) === String(action.id));
    return (action.type === "preset" ? "预设 · " : "动作 · ") + (row ? String(row.name || row.id) : action.id);
  }
  function renderProductList() {
    const list = $("productActionList");
    if (!list) return;
    list.replaceChildren();
    if (!state.productActions.length) {
      const item = document.createElement("li");
      item.className = "muted";
      item.textContent = "工单为空。可串联已保存动作和预设点位。";
      list.append(item);
      return;
    }
    state.productActions.forEach((action, index) => {
      const item = document.createElement("li");
      const label = document.createElement("span");
      label.textContent = (index + 1) + ". " + productActionLabel(action);
      const remove = document.createElement("button");
      remove.type = "button";
      remove.className = "secondary small-button";
      remove.textContent = "移除";
      remove.addEventListener("click", () => {
        state.productActions.splice(index, 1);
        renderProductList();
        render();
      });
      item.append(label, remove);
      list.append(item);
    });
  }
  function addProductAction() {
    const type = $("productActionType").value === "preset" ? "preset" : "recording";
    const id = $("productActionSelect").value;
    if (!id) { log("请先选择要加入工单的动作。", true); return; }
    if (state.productActions.length >= 12) { log("单个工单最多 12 个动作段。", true); return; }
    state.productActions.push({type, id});
    renderProductList();
    render();
  }
  async function runProduct() {
    if (!mayMove()) { log("执行工单需要先使能动作并确保软限位就绪。", true); return; }
    if (!state.productActions.length) { log("工单为空，请先加入动作段。", true); return; }
    const loops = Math.max(1, Math.min(20, Math.round(Number($("productLoops").value) || 1)));
    await action("/api/product/run", {actions: state.productActions.map((a) => ({type: a.type, id: a.id})), loops},
      "已提交 " + state.productActions.length + " 段 × " + loops + " 次工单");
  }
  function productSummaryText(summary) {
    if (!summary || typeof summary !== "object") return "";
    return "本回合统计：耗时 " + (summary.duration_s ?? "—") + " s · 动作段数 " +
      (summary.segments ?? "—") + " · 最大追踪误差 " + (summary.max_tracking_error_deg ?? "—") +
      "° · 触及软限位 " + (summary.soft_limit_hit ? "是" : "否") + (summary.aborted ? " · 已中止" : "");
  }

  // ---------------------------------------------------------------- 主从边跟边录

  async function toggleFollowRecording(enabled) {
    const toggle = $("followRecordToggle");
    if (!toggle) return;
    if (state.busy) { toggle.checked = !enabled; return; }
    if (enabled) {
      if (!teleopState().follow_enabled) {
        toggle.checked = false;
        log("请先开启主从安全跟随，再开始边跟边录。", true);
        render();
        return;
      }
      const name = $("followRecordName").value.trim() || "主从跟随";
      const result = await action("/api/teleop/record", {name}, "已开始主从边跟边录");
      if (!result) toggle.checked = false;
    } else {
      await action("/api/record/stop", {}, "已结束主从跟随录制并保存");
      await recordings();
    }
    render();
  }

  // ---------------------------------------------------------------- 录制重命名与删除

  async function renameSelectedRecording() {
    const id = $("recordingSelect").value;
    const name = $("recordingNameInput").value.trim();
    if (!id) { log("请先选择一条已保存动作。", true); return; }
    if (!name) { log("请填写新的动作名称。", true); return; }
    const result = await action("/api/recordings/rename", {recording_id: id, name}, "已重命名动作");
    if (result) {
      $("recordingNameInput").value = "";
      await recordings();
    }
  }
  async function deleteSelectedRecording() {
    const id = $("recordingSelect").value;
    if (!id) { log("请先选择一条已保存动作。", true); return; }
    if (typeof window !== "undefined" && typeof window.confirm === "function" &&
        !window.confirm("确认删除所选动作文件？此操作不可恢复。")) return;
    const result = await action("/api/recordings/delete", {recording_id: id}, "已删除动作文件");
    if (result) await recordings();
  }

  // ---------------------------------------------------------------- 读回卡片

  function buildJoints() {
    JOINTS.forEach(([name, label], index) => {
      const card = document.createElement("article");
      card.className = "joint-card";
      card.id = "joint-card-" + index;
      card.addEventListener("mouseenter", () => callViewer("setHighlightedJoint", index));
      card.addEventListener("mouseleave", () => callViewer("setHighlightedJoint", null));
      // Only fixed labels are interpolated here. All device and user data use textContent below.
      card.innerHTML = '<div class="joint-title"><h3>' + label + '</h3><span id="joint-meta-' + index + '" class="joint-meta">ID — · 型号 —</span></div>' +
        '<div class="joint-readout"><span id="joint-deg-' + index + '" class="degrees">—</span><span id="joint-raw-' + index + '" class="raw">raw —</span></div>' +
        '<div id="joint-torque-' + index + '" class="torque">力矩状态未知</div>' +
        '<dl class="joint-fields"><div><dt>Homing Offset</dt><dd id="joint-offset-' + index + '">—</dd></div><div><dt>EEPROM 限位</dt><dd id="joint-range-' + index + '">—</dd></div><div><dt>模式</dt><dd id="joint-mode-' + index + '">—</dd></div><div><dt>软件限位</dt><dd id="joint-soft-' + index + '">未确认</dd></div></dl>' +
        '<div id="joint-leader-' + index + '" class="leader-readout" hidden>主臂只读 raw —</div>' +
        '<div class="jog-row"><button type="button" class="secondary jog" data-joint="' + index + '" data-delta="-1" disabled>−1°</button><span>电机轴小步</span><button type="button" class="secondary jog" data-joint="' + index + '" data-delta="1" disabled>+1°</button></div>';
      $("jointCards").append(card);
      const field = document.createElement("label");
      field.textContent = label;
      const input = document.createElement("input");
      input.type = "number"; input.min = "0"; input.max = "4095"; input.step = "1";
      input.id = "target-" + index; input.placeholder = "raw"; input.name = name;
      field.append(input); $("targetInputs").append(field);
      input.addEventListener("input", () => onTargetInput(index));
      const slider = $("slider-" + index);
      if (slider) slider.addEventListener("input", () => onSliderInput(index));
    });
    document.querySelectorAll(".jog").forEach((button) => {
      button.addEventListener("click", () => action("/api/jog", {joint:Number(button.dataset.joint),delta_deg:Number(button.dataset.delta)}, "已提交小幅移动"));
    });
  }

  function render() {
    const s = state.server;
    const connected = state.online && !!s.connected;
    const rec = recordingState();
    const play = playbackState();
    const limits = limitsState();
    const active = mayMove();
    const leader = leaderState();
    const teleop = teleopState();
    const gate = followGate();
    const product = state.server.product && typeof state.server.product === "object" ? state.server.product : {};
    const leaderMotors = Array.isArray(leader.motors) ? leader.motors : [];
    const readError = connected && s.mode === "read_error";
    $("connectionBadge").textContent = state.online
      ? (connected ? (readError ? "串口读回抖动 " + (s.port || "") : "已连接 " + (s.port || "")) : "未连接")
      : "服务未连接";
    $("connectionBadge").className = "badge" + (connected ? (readError ? " danger" : " good") : "");
    $("leaderBadge").textContent = leader.connected
      ? (leader.error ? "主臂读取异常 " + (leader.port || "") : "主臂只读 " + (leader.port || ""))
      : (leader.error ? "主臂挂载异常" : "主臂未挂载");
    $("leaderBadge").className = "badge" + (leader.error ? " danger" : leader.connected ? " good" : "");
    $("motionBadge").textContent = !state.online ? "动作状态未确认" : s.estop_latched ? "紧急卸力锁存" : s.armed ? (s.busy ? "动作执行中" : "动作已使能") : "只读 / 未使能";
    $("motionBadge").className = "badge" + (s.estop_latched ? " danger" : s.armed ? " active" : "");
    $("followBadge").textContent = teleop.follow_enabled ? "跟随中" : "跟随关闭";
    $("followBadge").className = "badge" + (teleop.follow_enabled ? " active" : "");
    $("estopNotice").hidden = !s.estop_latched;
    $("resetEstopBtn").disabled = !state.online || state.busy || !!s.armed;
    $("connectBtn").disabled = !state.online || connected || state.busy;
    $("disconnectBtn").disabled = !connected || state.busy;
    $("snapshotBtn").disabled = !connected || state.busy || !!s.armed;
    $("portsBtn").disabled = state.busy;
    $("portSelect").disabled = connected || state.busy;
    $("armBtn").disabled = !connected || !!s.armed || !!s.estop_latched || !limits.ready || !$("armConfirm").checked || state.busy || !!rec.active;
    $("disarmBtn").disabled = !connected || !s.armed || state.busy;
    $("limitsNotice").textContent = limits.ready ? "六轴软件限位已载入。启用动作前仍请确认当前姿态与现场活动空间。" : limits.reason;
    $("limitsNotice").className = "alert " + (limits.ready ? "good" : "warning");
    const settings = s.settings || {};
    if (Number.isFinite(settings.max_velocity_deg_s) && Number.isFinite(settings.max_acceleration_deg_s2)) {
      $("motionSettings").textContent = "限速 " + settings.max_velocity_deg_s + "°/s · 限加速度 " + settings.max_acceleration_deg_s2 + "°/s² · 首次缓入至少 " + (settings.soft_start_s || 3) + " 秒。回放按限制重新定时，不保证原录制速度。";
    }
    const softJoints = softLimits();
    JOINTS.forEach(([name], index) => {
      const m = connected ? motorAt(index) : null;
      $("joint-meta-" + index).textContent = m ? "ID " + m.id + " · 型号 " + m.model : "ID — · 型号 —";
      $("joint-raw-" + index).textContent = "raw " + (m && Number.isFinite(m.raw) ? m.raw : "—");
      const deg = m && Number.isFinite(m.encoder_deg) ? m.encoder_deg : m && Number.isFinite(m.raw) ? m.raw * 360 / 4096 : null;
      $("joint-deg-" + index).textContent = deg === null ? "—" : deg.toFixed(2) + "°";
      const torque = m ? m.torque_enabled : null;
      $("joint-torque-" + index).textContent = torque === 0 || torque === false ? "力矩关闭（读回）" : torque === 1 || torque === true ? "力矩开启（读回）" : "力矩状态未知";
      $("joint-torque-" + index).className = "torque" + (torque === 1 || torque === true ? " on" : torque === 0 || torque === false ? " off" : "");
      $("joint-offset-" + index).textContent = m && m.homing_offset !== undefined ? String(m.homing_offset) : "—";
      $("joint-range-" + index).textContent = m && m.min_angle_limit !== undefined ? m.min_angle_limit + " … " + m.max_angle_limit : "—";
      $("joint-mode-" + index).textContent = m && m.operating_mode !== undefined ? (m.operating_mode === 0 ? "位置模式 (0)" : "模式 " + m.operating_mode) : "—";
      const soft = softJoints.find((j) => j.name === name) || softJoints[index];
      $("joint-soft-" + index).textContent = soft ? soft.min + " … " + soft.max : "未确认";
      const leaderMotor = leader.connected ? (leaderMotors.find((x) => x && x.name === name) || leaderMotors[index]) : null;
      const leaderNode = $("joint-leader-" + index);
      leaderNode.hidden = !leaderMotor;
      leaderNode.textContent = leaderMotor && Number.isFinite(leaderMotor.raw) ? "主臂只读 raw " + leaderMotor.raw : "主臂只读 raw —";
      const input = $("target-" + index);
      input.disabled = !active || !!play.active || !!play.paused || !!rec.active;
    });
    document.querySelectorAll(".jog").forEach((b) => { b.disabled = !active || !!play.active || !!play.paused || !!rec.active; });
    $("fillTargetsBtn").disabled = !connected;
    $("targetBtn").disabled = !active || !!play.active || !!play.paused || !!rec.active;
    applySliderBounds();
    const allTorquesOff = connected && (s.motors || []).length === 6 && s.motors.every((m) => m.torque_enabled === 0 || m.torque_enabled === false);
    $("recordStartBtn").disabled = !connected || !!s.armed || !!rec.active || !!play.active || !!play.paused || state.busy || !allTorquesOff;
    $("recordStopBtn").disabled = !connected || !rec.active || state.busy;
    $("recordName").disabled = !!rec.active;
    $("recordStatus").textContent = rec.active ? "录制中 · " + (rec.samples || rec.frame_count || 0) + " 帧" : "未录制";
    $("recordStatus").className = "badge" + (rec.active ? " active" : "");
    $("playBtn").disabled = !active || !!rec.active || !!play.active || !!play.paused || !$("recordingSelect").value;
    $("pauseBtn").disabled = !connected || !play.active || !!play.paused || state.busy;
    $("resumeBtn").disabled = !active || !play.paused;
    $("stopBtn").disabled = !connected || (!play.active && !play.paused && !s.armed) || state.busy;
    $("recordingSelect").disabled = !!play.active || !!play.paused;
    $("playbackStatus").textContent = play.paused ? "回放已暂停并卸力。确认现场后重新启用动作，再继续回放；从实时位置缓入，不追赶原时钟。" : play.active ? "正在回放 " + (play.name || "") + " · " + (play.index || 0) + " / " + (play.total || "—") + "。" : "没有待执行动作。回放一次后结束，不自动循环。";
    $("previewRecordingBtn").disabled = !$("recordingSelect").value || !!play.active || !!play.paused || state.previewActive;
    $("stopPreviewBtn").disabled = !state.previewActive;

    // UVC 实时相机显示区：仅就地同步卡片状态，绝不重建 DOM，也不主动调用浏览器摄像头接口
    syncAllCamerasUI();

    // 工位布局、双摄道具与多动作工单
    PROP_BUTTONS.forEach(([id, propId]) => {
      const button = $(id);
      if (!button) return;
      button.className = "secondary small-button" + (state.selectedProp === propId ? " active-view" : "");
      if (propId === "overhead") button.disabled = !state.scene.overhead.visible;
    });
    renderCustom3dCameras();
    const trailToggle = $("trailToggle");
    if (trailToggle) trailToggle.checked = state.trailVisible;
    const propsLockToggle = $("propsLockToggle");
    if (propsLockToggle) propsLockToggle.checked = state.sceneLocked;
    rebuildProductSelect();
    renderProductList();
    $("productRunBtn").disabled = !active || !state.productActions.length || state.busy || !!product.active;
    $("productStopBtn").disabled = !connected || (!s.armed && !product.active) || state.busy;
    $("productLoops").disabled = !!product.active;
    if (product.active) {
      $("productStatus").textContent = "工单执行中 · 剩余 " + (product.remaining ?? "—") + " 段 · 已运行最大误差 " +
        (product.max_tracking_error_deg ?? 0) + "°。";
    } else if (product.summary) {
      $("productStatus").textContent = productSummaryText(product.summary);
    } else {
      $("productStatus").textContent = "尚未执行工单。完成后在此显示本回合耗时、动作段数、最大追踪误差与软限位接触。";
    }

    // 主从边跟边录
    const followRecord = $("followRecordToggle");
    followRecord.disabled = (!gate.enabled && !rec.active) || state.busy;
    followRecord.checked = !!rec.active && rec.follow === true;
    $("followRecordName").disabled = !gate.enabled || !!rec.active || state.busy;
    if (rec.active && rec.follow) {
      $("followRecordStatus").textContent = "边跟边录中 · " + (rec.samples || 0) + " 帧；停止跟随或点击取消时自动保存。";
    } else if (gate.enabled) {
      $("followRecordStatus").textContent = "跟随已就绪，可勾选“主从边跟边录”保存为可回放动作。";
    } else {
      $("followRecordStatus").textContent = "开启安全跟随后可一键边跟边录；停止跟随时自动保存为可回放动作。";
    }
    if (document.activeElement !== $("followDeadbandInput")) {
      $("followDeadbandInput").value = String(settings.follow_deadband_raw ?? 0);
    }
    if (document.activeElement !== $("followSmoothingInput")) {
      $("followSmoothingInput").value = String(settings.follow_smoothing ?? 0);
    }

    // 录制重命名与删除
    const selectedRecording = $("recordingSelect").value;
    $("recordingNameInput").disabled = !selectedRecording || !!play.active || !!play.paused || state.busy;
    $("renameRecordingBtn").disabled = $("recordingNameInput").disabled || !!rec.active;
    $("deleteRecordingBtn").disabled = !selectedRecording || !!play.active || !!play.paused || !!rec.active || state.busy;

    // 主臂只读区
    $("leaderStatusBadge").textContent = leader.connected
      ? (leader.error ? "只读抖动 " + (leader.port || "") : "只读已挂载 " + (leader.port || ""))
      : (leader.error ? "挂载失败" : "未挂载");
    $("leaderStatusBadge").className = "badge" + (leader.error ? " danger" : leader.connected ? " good" : "");
    $("leaderConnectBtn").disabled = !state.online || !!leader.connected || state.busy;
    $("leaderDisconnectBtn").disabled = !state.online || !leader.connected || state.busy;
    $("leaderPortSelect").disabled = !!leader.connected || state.busy;
    const followToggle = $("teleopFollowToggle");
    if (!state.followPending && teleop.follow_enabled === false && followToggle.checked) followToggle.checked = false;
    followToggle.disabled = !(gate.ready || followToggle.checked);
    const clampedNames = teleop.follow_enabled ? teleopClampedLabels(teleop) : [];
    $("teleopStatusNotice").textContent = teleop.follow_enabled
      ? "跟随已开启：从臂按相对偏移跟随主臂，受软件限位与缓入限速约束；急停、失焦或卸力会自动停止。" +
        (clampedNames.length ? " · 软限位已钳制：" + clampedNames.join("、") : "")
      : (leader.error ? leader.error : (gate.ready ? "可以勾选跟随：开启瞬间锚定相对偏移，从臂不会跳变。" : gate.reason));

    // 预设点位
    rebuildPresets();
    const selectedPreset = presetById($("presetSelect").value);
    const issue = presetIssue(selectedPreset);
    $("presetStatus").textContent = issue || (selectedPreset?.adapted_joints?.length
      ? "已按本机限位适配：" + selectedPreset.adapted_joints.map(
          name => JOINTS.find(([key]) => key === name)?.[1] || name).join("、") + "。请先确认虚影。"
      : "内置预设随本机限位适配；自定义保留原值，超限不会执行。");
    $("presetStatus").className = issue ? "small preset-warning" : "small muted";
    $("presetMoveBtn").disabled = !active || !!play.active || !!play.paused || !!rec.active || !selectedPreset || !!issue;
    $("deletePresetBtn").disabled = !selectedPreset || !!selectedPreset.builtin || state.busy;
    $("savePresetBtn").disabled = !connected || state.busy;
    $("presetNameInput").disabled = !connected || state.busy;
    const aiConfigured = !!s.ai?.configured;
    const aiIdle = connected && s.motion_ready && !s.busy && !teleop.follow_enabled &&
      !rec.active && !play.active && !play.paused;
    $("aiKeyBtn").disabled = !state.online || state.busy || state.aiPending;
    $("aiKeyStatus").textContent = aiConfigured ? "已设置密钥。" : "尚未设置密钥。";
    $("aiCommandInput").placeholder = s.ai?.automatic_steps ? "例如：让夹爪张开一点" : "例如：让夹爪张开";
    $("aiCommandInput").disabled = state.aiPending;
    $("aiPlanBtn").disabled = !aiConfigured || !aiIdle || state.busy || state.aiPending;
    if (!connected && state.aiPlan) {
      displayAiPlan(null);
      $("aiPlanStatus").textContent = "从臂已断开，连接后可以重新生成动作。";
    }
    $("aiExecuteBtn").disabled = !state.aiPlan || !active || !aiIdle || state.aiPending;

    // 3D 视口控件
    VIEW_BUTTONS.forEach(([id, view]) => {
      const button = $(id);
      button.className = "secondary small-button" + (state.viewName === view ? " active-view" : "");
      // 相机隐藏后其 POV 入口置灰（点击守卫见 setView）。
      button.disabled = !viewAvailable(view);
    });
    const cameraMode = $("cameraModeLabel");
    if (cameraMode) {
      const customCam = customCameraFromView(state.viewName);
      cameraMode.textContent = customCam
        ? customCameraLabel(customCam) + " POV"
        : CAMERA_MODE_LABELS[state.viewName] || "自由视角";
    }
    LAYOUT_BUTTONS.forEach(([id, mode]) => {
      $(id).className = "secondary small-button" + (state.layoutMode === mode ? " active-view" : "");
    });
    const effectiveSource = state.sourceMode === "leader" && !leader.connected ? "auto" : state.sourceMode;
    // 默认并排模式在待机（未连接串口）时也同时展示主臂与从臂两台 SO-101；
    // 仅当用户主动选择叠合或 3D 显示源=12V 从臂时才回到单臂。
    const sideBySideActive = state.layoutMode === "side_by_side" && effectiveSource === "auto";
    const overlayDualActive = state.layoutMode === "overlay" && effectiveSource === "auto";
    $("layoutModeLabel").textContent = sideBySideActive
      ? "并排（左 7.4V 主臂 / 右 12V 从臂）"
      : overlayDualActive
        ? "叠合（同轴对比）"
        : "单臂居中";
    $("sourceSelect").value = state.sourceMode;
    $("ghostToggle").checked = state.ghostVisible;

    if (connected) $("readTimestamp").textContent = "最近读回 " + (s.sample_time || s.updated_at || new Date(state.lastGoodPoll).toLocaleTimeString("zh-CN", {hour12:false})) + (Number.isFinite(s.feedback_age_s) ? " · 数据龄 " + s.feedback_age_s.toFixed(1) + " 秒" : "");
    else $("readTimestamp").textContent = "没有可确认的实时硬件读数";
    const isGoodUnloadToast = s.last_unload_verified === true && connected && !s.estop_latched;
    $("unloadFeedback").hidden = s.last_unload_verified === null || s.last_unload_verified === undefined || !!s.armed || (isGoodUnloadToast && state.unloadToastDismissed);
    $("unloadFeedback").className = "alert " + (s.last_unload_verified === true && connected ? "good" : "warning");
    $("unloadFeedback").title = isGoodUnloadToast ? "点击收起提示（3.5 秒自动消失）" : "";
    $("unloadFeedback").textContent = s.last_unload_verified === true ? (connected ? "最近一次卸力已逐轴回读确认：六轴力矩均为 0。请继续支撑机械臂。（点击可收起）" : "上次卸力曾逐轴回读确认，但当前未连接，无法确认实时力矩状态。") : s.last_unload_error || "尚未确认六轴全部卸力；请在现场核对状态，必要时直接断电。";
    if (state.online && s.error) showError(String(s.error));
    if (publicView) {
      $("connectionBadge").textContent = "公开浏览";
      $("motionBadge").textContent = "只读";
      $("aiPlanStatus").textContent = "文字控制在操作者的本机控制台使用。";
      for (const id of ["panelSerial", "panelControl", "panelRecord"]) {
        $(id).querySelectorAll("button, input, select, textarea").forEach(control => { control.disabled = true; });
      }
    }
    syncViewer();
    // Emergency release is deliberately never disabled or hidden by normal request state.
  }

  async function poll() {
    if (state.polling) return;
    state.polling = true;
    const version = state.mutationVersion;
    try {
      const result = await request("/api/status", undefined, {timeout:2500});
      if (result.csrf_token) state.csrf = result.csrf_token;
      // A status request begun before a mutation must not replace that mutation's fresh reply.
      if (version === state.mutationVersion) acceptState(result.state || result);
    } catch (error) {
      state.pollFailures = (state.pollFailures || 0) + 1;
      const wasArmed = !!state.server.armed || !!(state.server.teleop && state.server.teleop.follow_enabled);
      // 仅在未使能、未跟随的只读/待机状态下容忍连续 2 次瞬时抖动（如电脑休眠唤醒瞬间）；
      // 一旦处于动作使能或主从跟随，首次失联立即阻断并告警。
      if (!wasArmed && state.online && state.pollFailures < 3) {
        return;
      }
      state.online = false;
      state.motionBlocked = true;
      showError("服务通信中断，不能确认机械臂状态。请检查：1）切勿关闭桌面快捷方式弹出的黑色控制台窗口；2）可双击桌面“SO-101 数字孪生控制台”重启服务；3）若因休眠或 USB 线松动断连，重插后点“刷新串口”再连接。");
      if (wasArmed) $("focusNotice").hidden = false;
    } finally { state.polling = false; render(); }
  }

  function portRows() {
    const rows = Array.isArray(state.ports) ? state.ports : [];
    return rows.map((p) => {
      if (!p || typeof p !== "object") return null;
      const device = p.device || p.port || p.name;
      if (!device) return null;
      return {
        device: String(device),
        description: String(p.description || ""),
        usbDescription: String(p.usb_description || p.usbDescription || ""),
        preferred: !!p.preferred,
        legacy: !!p.legacy,
      };
    }).filter(Boolean);
  }
  function portLabel(row) {
    const source = row.preferred ? (row.usbDescription || row.description) : row.description;
    const cleaned = source.replace(/\s+/g, " ").trim();
    if (!cleaned) return row.device;
    const concise = cleaned.length > 40 ? cleaned.slice(0, 39) + "…" : cleaned;
    return row.device + " · " + concise;
  }
  // 传统串口（如 Linux /dev/ttyS*）默认折叠，不进入下拉列表；勾选后才追加到末尾。
  function renderPortSelects() {
    const rows = portRows();
    const active = rows.filter((row) => !row.legacy);
    const legacy = rows.filter((row) => row.legacy);
    const visible = state.showLegacyPorts ? active.concat(legacy) : active;
    [["portSelect", "auto", "自动匹配已配置设备"], ["leaderPortSelect", "", "选择主臂串口"]].forEach(([id, firstValue, firstLabel]) => {
      const select = $(id);
      if (!select) return;
      const old = select.value;
      select.replaceChildren(new Option(firstLabel, firstValue));
      visible.forEach((row) => select.append(new Option(portLabel(row), row.device)));
      if ([...select.options].some((option) => option.value === old)) select.value = old;
    });
    const wrap = $("legacyPortsWrap");
    if (wrap) wrap.hidden = legacy.length === 0;
    const toggle = $("showLegacyPortsToggle");
    if (toggle) toggle.checked = !!state.showLegacyPorts;
    const detail = $("portDetail");
    if (detail) {
      detail.textContent = legacy.length
        ? (state.showLegacyPorts
          ? "已枚举 " + active.length + " 个活动串口（已展开显示 " + legacy.length + " 个传统串口）"
          : "已枚举 " + active.length + " 个活动串口（已折叠 " + legacy.length + " 个传统串口）")
        : active.length
          ? "已枚举 " + active.length + " 个串口。请选择目标机械臂；枚举本身不发送查询。"
          : "未发现 COM 口。请检查设备管理器的 CH340 / FTDI 驱动、USB 线及接口。";
    }
  }
  async function ports() {
    try {
      const result = await request("/api/ports");
      state.ports = result.ports || [];
      renderPortSelects();
    } catch (error) { log(error.message, true); }
  }

  async function recordings() {
    try {
      const result = await request("/api/recordings");
      state.recordings = result.recordings || [];
      state.productSelectSignature = "";
      const old = $("recordingSelect").value;
      $("recordingSelect").replaceChildren(new Option(state.recordings.length ? "选择已保存动作" : "尚无录制", ""));
      state.recordings.forEach((r) => {
        const id = r.id || r.recording_id;
        const count = r.samples || r.frame_count;
        $("recordingSelect").append(new Option((r.name || id) + (count ? " · " + count + " 帧" : ""), id));
      });
      if ([...$("recordingSelect").options].some((o) => o.value === old)) $("recordingSelect").value = old;
      render();
    } catch (error) { log(error.message, true); }
  }

  async function action(path, body, message) {
    if (state.busy) return;
    state.busy = true; render();
    try {
      const result = await request(path, body);
      state.mutationVersion += 1;
      if (result.state) acceptState(result.state);
      if (message) log(message);
      if (result.message) log(result.message);
      await poll();
      return result;
    } catch (error) { log(error.message, true); showError(error.message); }
    finally { state.busy = false; render(); }
  }

  function displayAiPlan(plan) {
    state.aiPlan = plan;
    $("aiPlanOutput").hidden = !plan;
    if (!plan) return;
    const automatic = new Set(plan.automatic_joints || []);
    const changes = JOINTS.flatMap((joint, index) => {
      const delta = (plan.target[index] - plan.start[index]) * 360 / 4096;
      if (delta === 0) return [];
      const angle = (delta > 0 ? "+" : "") + delta.toFixed(1) + "°";
      return [joint[1] + " " + angle + (automatic.has(joint[0]) ? "（自动估算）" : "")];
    });
    $("aiPlanChanges").textContent = "预计编码器变化 " + changes.join(" · ");
    $("aiExecuteBtn").textContent = "执行 · " + plan.label;
  }

  function resetAiStatus() {
    $("aiPlanStatus").textContent = "描述一个目标姿态，生成后查看关节变化。";
  }

  $("aiKeyForm").addEventListener("submit", async (event) => {
    event.preventDefault();
    if ($("aiKeyBtn").disabled) return;
    const input = $("aiKeyInput");
    const result = await action("/api/ai/key", {key: input.value.trim()}, "已设置 DeepSeek 密钥");
    if (result) {
      input.value = "";
      resetAiStatus();
    }
  });

  $("aiCommandInput").addEventListener("input", () => {
    displayAiPlan(null);
    resetAiStatus();
    render();
  });

  $("aiCommandForm").addEventListener("submit", async (event) => {
    event.preventDefault();
    if ($("aiPlanBtn").disabled) return;
    const command = $("aiCommandInput").value.trim();
    if (!command) return;
    displayAiPlan(null);
    state.aiPending = true;
    $("aiPlanStatus").textContent = "正在读取从臂姿态并生成动作…";
    render();
    try {
      const response = await request("/api/ai/plan", {command}, {timeout: 22000});
      displayAiPlan(response.result);
      $("aiPlanStatus").textContent = "动作已生成。检查工作区并启用动作后，点击下方按钮执行。";
    } catch (error) {
      $("aiPlanStatus").textContent = error.message;
    } finally {
      state.aiPending = false;
      render();
    }
  });

  $("aiExecuteBtn").addEventListener("click", async () => {
    if ($("aiExecuteBtn").disabled || !state.aiPlan) return;
    const planId = state.aiPlan.id;
    displayAiPlan(null);
    const result = await action("/api/ai/execute", {plan_id: planId}, "已提交 AI 生成的姿态目标");
    $("aiPlanStatus").textContent = result ? "目标已提交，可在右侧查看关节读数。" : "动作未确认，请查看控制台提示。";
  });

  async function emergency(reason = "手动紧急卸力", keepalive = false) {
    state.safetyGeneration += 1;
    state.motionBlocked = true;
    $("armConfirm").checked = false;
    stopFollow("紧急卸力");
    render();
    if (state.emergencyPending) return;
    state.emergencyPending = true;
    log(reason + "：正在发送卸力请求。");
    try {
      // This path bypasses the normal mutation queue so a slow connect/play request cannot hide the button.
      if (!state.csrf) {
        const info = await request("/api/status", undefined, {timeout:1500});
        state.csrf = info.csrf_token || "";
      }
      const result = await request("/api/estop", {reason}, {keepalive,timeout:4000});
      state.mutationVersion += 1;
      if (result.state) acceptState(result.state);
      if (state.server.last_unload_verified === true) log("六轴卸力已逐轴回读确认，紧急停止已锁存。");
      else {
        const problem = state.server.last_unload_error || "未确认六轴均已卸力；请让现场人员核对状态并在必要时直接断电。";
        log(problem, true);
        showError(problem);
      }
      await poll();
    } catch (_) {
      showError("无法确认紧急卸力已送达。不要继续操作；请让现场人员确认状态并在必要时直接断电。");
      log("紧急卸力未得到确认。", true);
    } finally { state.emergencyPending = false; render(); }
  }

  function loseForeground(reason) {
    const needsStop = state.armPending || (!!state.server.armed && !state.motionBlocked);
    state.safetyGeneration += 1;
    state.motionBlocked = true;
    $("armConfirm").checked = false;
    stopFollow("页面失焦");
    if (needsStop) {
      $("focusNotice").hidden = false;
      void emergency(reason, true);
    }
    render();
  }

  async function heartbeat() {
    // A normal in-flight request disables duplicate buttons, not the safety heartbeat.
    if (!state.online || !state.server.connected || !state.server.armed || state.server.estop_latched ||
        state.motionBlocked || document.hidden || !document.hasFocus() || state.heartbeatPending) return;
    if (Date.now() - state.lastGoodPoll > 1500) {
      loseForeground("状态读回超时");
      return;
    }
    state.heartbeatPending = true;
    try { await request("/api/heartbeat", {}, {timeout:900}); }
    catch (_) { loseForeground("动作心跳失败"); }
    finally { state.heartbeatPending = false; }
  }

  loadScene();
  loadCameras();
  buildJoints();
  if (publicView) setCameraDockOpen(false, false);
  else initCameras();
  syncSceneInputs();
  renderCustom3dCameras();
  bindViewer(0);
  $("portsBtn").addEventListener("click", ports);
  $("connectBtn").addEventListener("click", () => action("/api/connect", {port:$("portSelect").value}, "已请求只读连接"));
  $("disconnectBtn").addEventListener("click", () => { state.motionBlocked = true; stopFollow("从臂断开"); void action("/api/disconnect", {}, "已请求断开连接"); });
  $("snapshotBtn").addEventListener("click", async () => {
    const result = await action("/api/snapshot", {}, "已导出只读基准快照");
    if (result) $("snapshotResult").textContent = result.path || result.file || (result.snapshot && result.snapshot.path) || "快照已写入 data/snapshots，新文件不会覆盖已有文件。";
  });
  $("armConfirm").addEventListener("change", render);
  $("armBtn").addEventListener("click", async () => {
    if (!$("armConfirm").checked || document.hidden || !document.hasFocus()) return;
    const generation = state.safetyGeneration;
    state.armPending = true;
    const result = await action("/api/arm", {confirm:true}, "动作已请求使能");
    state.armPending = false;
    if (result && state.server.armed && generation === state.safetyGeneration && document.hasFocus() && !document.hidden) {
      state.motionBlocked = false;
      $("focusNotice").hidden = true;
      render();
      void heartbeat();
    } else if (result && state.server.armed) {
      void emergency("使能完成前页面失焦或已请求停止", true);
    }
  });
  $("disarmBtn").addEventListener("click", () => { state.motionBlocked = true; $("armConfirm").checked = false; stopFollow("退出动作并卸力"); void action("/api/disarm", {}, "已请求退出动作并卸力"); });
  $("estopBtn").addEventListener("click", () => void emergency());
  $("resetEstopBtn").addEventListener("click", () => action("/api/reset-estop", {}, "已请求解除锁存，保持未使能"));
  $("fillTargetsBtn").addEventListener("click", () => {
    JOINTS.forEach((_, index) => {
      const m = motorAt(index);
      if (m && Number.isFinite(m.raw)) { $("target-" + index).value = String(m.raw); setSliderValue(index, m.raw); }
    });
    state.ghostLabel = "当前读数";
    render();
  });
  $("targetBtn").addEventListener("click", () => {
    const raw = JOINTS.map((_, index) => $("target-" + index).value.trim());
    if (raw.some((v) => !/^\d+$/.test(v))) { log("请填写六个完整的 raw 整数目标。", true); return; }
    const positions = raw.map(Number);
    if (positions.some((v) => v < 0 || v > 4095)) { log("raw 目标应在 0～4095 内，且满足各轴软件限位。", true); return; }
    void action("/api/target", {positions}, "已提交软启动目标");
  });

  $("presetSelect").addEventListener("change", () => {
    const id = $("presetSelect").value;
    if (id) applyPreset(id);
    else render();
  });
  $("presetMoveBtn").addEventListener("click", () => {
    const preset = presetById($("presetSelect").value);
    if (!preset || !Array.isArray(preset.raw) || preset.raw.length !== 6) { log("请先选择一个预设。", true); return; }
    const issue = presetIssue(preset);
    if (issue) { log(issue, true); return; }
    const positions = preset.raw.map((v) => Math.round(Number(v)));
    if (positions.some((v) => !Number.isFinite(v) || v < 0 || v > 4095)) { log("预设 raw 目标应在 0～4095 内。", true); return; }
    void action("/api/target", {positions}, "已提交预设软启动目标：" + String(preset.name || preset.id));
  });
  $("savePresetBtn").addEventListener("click", async () => {
    const name = $("presetNameInput").value.trim();
    if (!name) { log("请填写预设名称。", true); return; }
    const raw = liveRaw6();
    if (!raw) { log("没有可保存的六轴读数。", true); return; }
    const result = await action("/api/presets/save", {name, positions: raw.map((v) => Math.round(v))}, "已保存预设：" + name);
    if (result) { $("presetNameInput").value = ""; state.presetSignature = ""; render(); }
  });
  $("deletePresetBtn").addEventListener("click", async () => {
    const preset = presetById($("presetSelect").value);
    if (!preset) { log("请先选择一个预设。", true); return; }
    if (preset.builtin) { log("内置预设不可删除。", true); return; }
    const result = await action("/api/presets/delete", {preset_id: String(preset.id)}, "已删除预设：" + String(preset.name || preset.id));
    if (result) { state.presetSignature = ""; render(); }
  });

  $("leaderConnectBtn").addEventListener("click", () => {
    const port = $("leaderPortSelect").value;
    if (!port) { log("请选择 7.4V 主臂串口。", true); return; }
    void action("/api/leader/connect", {port}, "已请求只读挂载 7.4V 主臂");
  });
  $("leaderDisconnectBtn").addEventListener("click", () => {
    stopFollow("主臂断开");
    void action("/api/leader/disconnect", {}, "已请求断开 7.4V 主臂");
  });
  $("teleopFollowToggle").addEventListener("change", () => {
    const toggle = $("teleopFollowToggle");
    if (toggle.checked) {
      const gate = followGate();
      if (!gate.ready) { toggle.checked = false; log(gate.reason, true); render(); return; }
      void setFollow(true, "手动开启");
    } else {
      void setFollow(false, "手动关闭");
    }
  });

  $("followConfigBtn").addEventListener("click", () => {
    const deadband = Number($("followDeadbandInput").value);
    const smoothing = Number($("followSmoothingInput").value);
    if (!Number.isFinite(deadband) || deadband < 0 || deadband > 100 ||
        !Number.isFinite(smoothing) || smoothing < 0 || smoothing > 0.95) {
      log("跟随死区应为 0..100 raw，平滑应为 0..0.95。", true);
      return;
    }
    void action("/api/teleop/config", {deadband_raw: deadband, smoothing}, "已应用跟随死区与平滑参数（仅作用于 12V 从臂）");
  });
  $("followRecordToggle").addEventListener("change", () => void toggleFollowRecording($("followRecordToggle").checked));

  const cameraDockToggleBtn = $("cameraDockToggleBtn");
  if (cameraDockToggleBtn) cameraDockToggleBtn.addEventListener("click", () => setCameraDockOpen(!state.cameraDockOpen));
  const uvcDrawerOpenDockBtn = $("uvcDrawerOpenDockBtn");
  if (uvcDrawerOpenDockBtn) uvcDrawerOpenDockBtn.addEventListener("click", () => setCameraDockOpen(true));
  const cameraAddBtn = $("cameraAddBtn");
  if (cameraAddBtn) cameraAddBtn.addEventListener("click", addCamera);
  const cameraNameInput = $("cameraNameInput");
  if (cameraNameInput) {
    cameraNameInput.addEventListener("keydown", (event) => {
      if (event && event.key === "Enter") {
        if (typeof event.preventDefault === "function") event.preventDefault();
        addCamera();
      }
    });
  }
  const cameraResetBtn = $("cameraResetBtn");
  if (cameraResetBtn) cameraResetBtn.addEventListener("click", resetCameras);
  $("uvcRefreshBtn").addEventListener("click", () => void uvcRefreshDevices());
  $("uvcMirrorToggle").addEventListener("change", onMirrorAllChange);

  SCENE_FIELDS.forEach(([id]) => $(id).addEventListener("change", () => onSceneField(id)));
  SCENE_TOGGLES.forEach(([id]) => $(id).addEventListener("change", () => onSceneToggle(id)));
  $("propsLockToggle").addEventListener("change", onPropsLockChange);
  $("trailToggle").addEventListener("change", onTrailChange);
  $("resetLayoutBtn").addEventListener("click", resetSceneLayout);
  $("clearTrailBtn").addEventListener("click", clearTcpTrail);
  PROP_BUTTONS.forEach(([id, propId]) => $(id).addEventListener("click", () => selectProp(propId)));
  const addCustom3dCamBtn = $("addCustom3dCamBtn");
  if (addCustom3dCamBtn) addCustom3dCamBtn.addEventListener("click", addCustom3dCamera);
  const custom3dCamNameInput = $("custom3dCamNameInput");
  if (custom3dCamNameInput) {
    custom3dCamNameInput.addEventListener("keydown", (event) => {
      if (event && event.key === "Enter") {
        if (typeof event.preventDefault === "function") event.preventDefault();
        addCustom3dCamera();
      }
    });
  }
  CUSTOM3D_FIELDS.forEach(([id]) => {
    const node = $(id);
    if (!node) return;
    node.addEventListener("input", () => onCustom3dField(id, false));
    node.addEventListener("change", () => onCustom3dField(id, true));
  });
  const custom3dFrustumToggle = $("custom3dFrustumToggle");
  if (custom3dFrustumToggle) custom3dFrustumToggle.addEventListener("change", onCustom3dFrustumToggle);
  $("showLegacyPortsToggle").addEventListener("change", () => {
    state.showLegacyPorts = !!$("showLegacyPortsToggle").checked;
    renderPortSelects();
  });

  $("productActionType").addEventListener("change", () => { state.productSelectSignature = ""; rebuildProductSelect(); render(); });
  $("productAddBtn").addEventListener("click", addProductAction);
  $("productRunBtn").addEventListener("click", () => void runProduct());
  $("productStopBtn").addEventListener("click", () => {
    state.motionBlocked = true;
    $("armConfirm").checked = false;
    stopFollow("停止工单");
    void action("/api/stop", {}, "已停止工单并请求卸力");
  });

  $("renameRecordingBtn").addEventListener("click", () => void renameSelectedRecording());
  $("deleteRecordingBtn").addEventListener("click", () => void deleteSelectedRecording());

  VIEW_BUTTONS.forEach(([id, view]) => {
    $(id).addEventListener("click", () => setView(view));
  });
  LAYOUT_BUTTONS.forEach(([id, mode]) => {
    $(id).addEventListener("click", () => { state.layoutMode = mode; callViewer("setLayoutMode", mode); render(); });
  });
  $("sourceSelect").addEventListener("change", () => { state.sourceMode = $("sourceSelect").value || "auto"; syncViewer(); render(); });
  $("ghostToggle").addEventListener("change", () => { state.ghostVisible = $("ghostToggle").checked; syncViewer(); render(); });

  $("recordStartBtn").addEventListener("click", () => action("/api/record/start", {name:$("recordName").value.trim()}, "开始只读录制"));
  $("recordStopBtn").addEventListener("click", async () => { const result = await action("/api/record/stop", {}, "已结束并保存录制"); if (result) await recordings(); });
  $("recordingsBtn").addEventListener("click", async () => {
    await recordings();
    state.productSelectSignature = "";
    render();
  });
  $("recordingSelect").addEventListener("change", render);
  $("playBtn").addEventListener("click", () => action("/api/play", {recording_id:$("recordingSelect").value}, "开始单次回放"));
  $("pauseBtn").addEventListener("click", () => { state.motionBlocked = true; $("armConfirm").checked = false; void action("/api/pause", {}, "回放暂停并卸力；继续前需重新启用动作"); });
  $("resumeBtn").addEventListener("click", () => action("/api/resume", {}, "从当前实时位置缓入并继续回放"));
  $("stopBtn").addEventListener("click", () => { state.motionBlocked = true; $("armConfirm").checked = false; void action("/api/stop", {}, "停止回放并卸力"); });
  $("previewRecordingBtn").addEventListener("click", async () => {
    const id = $("recordingSelect").value;
    if (!id) { log("请先选择一条已保存动作。", true); return; }
    const api = viewer();
    if (!api || typeof api.playPreviewFrames !== "function") {
      log("当前环境没有可用的 3D 视口，无法离线预览轨迹。", true);
      return;
    }
    try {
      const result = await request("/api/recordings/" + encodeURIComponent(id));
      const frames = result.frames || (result.recording && result.recording.frames) || [];
      if (!Array.isArray(frames) || !frames.length) { log("该动作没有可预览的轨迹帧。", true); return; }
      state.previewActive = true;
      $("previewStatus").textContent = "离线预览中 · 0 / " + frames.length + " 帧（不写串口）";
      api.playPreviewFrames(frames, softLimits(), (index, total) => {
        $("previewStatus").textContent = "离线预览中 · " + index + " / " + total + " 帧（不写串口）";
      }, () => {
        state.previewActive = false;
        $("previewStatus").textContent = "离线预览结束 · 共 " + frames.length + " 帧（未驱动机械臂）";
        render();
      });
      log("已开始离线 3D 轨迹预览，不写串口、不驱动机械臂。");
    } catch (error) {
      state.previewActive = false;
      log(error.message, true);
    }
    render();
  });
  $("stopPreviewBtn").addEventListener("click", () => {
    const api = viewer();
    if (api && typeof api.stopPreview === "function") { try { api.stopPreview(); } catch (_) { /* 预览停止失败不影响安全链路 */ } }
    state.previewActive = false;
    $("previewStatus").textContent = "已停止离线预览（未驱动机械臂）";
    render();
  });
  // ---------------------------------------------------------------- 顶部标签页
  // 桌面单屏下五个面板共用一个区域，只切换可见性，不改变任何控制语义或网络行为。
  const TAB_PANELS = {serial:"panelSerial", control:"panelControl", record:"panelRecord",
    scene:"panelScene", log:"panelLog"};
  const TAB_BUTTONS = {serial:"tabSerialBtn", control:"tabControlBtn", record:"tabRecordBtn",
    scene:"tabSceneBtn", log:"tabLogBtn"};
  function showTab(name) {
    const target = TAB_PANELS[name] ? name : "serial";
    Object.entries(TAB_PANELS).forEach(([key, id]) => {
      const panel = $(id);
      if (panel) panel.hidden = key !== target;
    });
    Object.entries(TAB_BUTTONS).forEach(([key, id]) => {
      const button = $(id);
      if (!button) return;
      const on = key === target;
      button.className = "tab-btn" + (on ? " active" : "");
      if (typeof button.setAttribute === "function") button.setAttribute("aria-selected", on ? "true" : "false");
    });
  }
  Object.entries(TAB_BUTTONS).forEach(([key, id]) => {
    const button = $(id);
    if (button) button.addEventListener("click", () => showTab(key));
  });
  showTab("serial");

  $("unloadFeedback").addEventListener("click", () => {
    const s = state.server;
    if (s.last_unload_verified === true && state.online && s.connected && !s.estop_latched) {
      if (state.unloadToastTimer) {
        clearTimeout(state.unloadToastTimer);
        state.unloadToastTimer = null;
      }
      state.unloadToastDismissed = true;
      render();
    }
  });
  $("clearEventsBtn").addEventListener("click", () => $("eventLog").replaceChildren());
  if (publicView) {
    $("publicViewNotice").hidden = false;
    render();
  } else {
    window.addEventListener("blur", () => loseForeground("控制页离开前台"));
    document.addEventListener("visibilitychange", () => { if (document.hidden) loseForeground("控制页已隐藏"); });
    window.addEventListener("pagehide", () => { stopAllCameras(true); loseForeground("控制页正在关闭"); });
    document.addEventListener("keydown", (event) => { if (event.key === "Escape") { event.preventDefault(); void emergency("按下 Esc"); } });
    void poll().then(() => Promise.all([ports(), recordings()]));
    setInterval(poll, 500);
    setInterval(heartbeat, 250);
  }
})();
