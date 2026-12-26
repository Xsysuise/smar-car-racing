"use strict";
(() => {
  const $ = (id) => document.getElementById(id),
    text = (id, v) => ($(id).textContent = v);
  const all = (s) => [...document.querySelectorAll(s)];
  const fmt = (v, k = 2) => (Number.isFinite(v) ? (Math.abs(v) < 0.5 * 10 ** -k ? 0 : v).toFixed(k) : "—");
  let state,
    plan,
    token,
    owner,
    serial = 0,
    latest = 0,
    imageProfile, imageMap, picking = false, seedDrag, lastNote = "",
    decodedAt = 0,
    bitmap,
    imageId,
    unstableUntil = 0,
    scanWarning,
    loading = false;
  let held = "",
    pointer = null,
    keys = new Set(),
    timer, pendingTimer, keyDeadline = 0,
    flash,
    claim = 0, pendingClaim = 0, stopped = 0, stopping = false, transitioning = false,
    connected = false, armFrame = 0,
    manualTimer, linkTimer, neutralTimer, controlFrame, linkUntil = 0,
    requestOrder = 0, statusOrder = 0, neutralOrder = 0, acknowledged = 0,
    paused = false, pauseReason = "", neutralAt = 0, releasePointer = null;
  const releaseKeys = new Set();
  const LINK_LIMIT = 350, NEUTRAL_RETRY = 210, FIRST_KEY_LIMIT = 400;
  const PULSE_MS = 60;
  const controls = all("[data-key]"),
    bays = all("[data-bay]");
  const mint = "#51ebca",
    blue = "#77bbff",
    amber = "#ffb759";
  const notify = (msg) => {
    clearTimeout(flash);
    text("notice", msg);
    $("notice").hidden = false;
    flash = setTimeout(() => ($("notice").hidden = true), 3500);
  };
  async function post(action, extra = {}, keepalive = false) {
    const request = { revision: state?.revision, action, ...extra };
    const resp = await fetch("/api/live", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(request),
      keepalive,
      priority: ["drive", "manual_status", "disarm", "stop"].includes(action) ? "high" : "auto",
      signal: keepalive ? undefined : AbortSignal.timeout(
        action === "drive" || action === "manual_status" ? LINK_LIMIT :
        action === "watch" ? 500 : action === "map" ? 9000 : 1500),
    });
    const ans = await resp.json();
    if (!resp.ok) throw Object.assign(Error(ans.error || "操作失败"), { rejected: true });
    return ans;
  }
  function ask(title, description, label) {
    const d = $("dialog");
    text("title", title);
    text("description", description);
    text("confirm", label);
    d.returnValue = "";
    return new Promise((resolve) => {
      d.addEventListener("close", () => resolve(d.returnValue === "ok"), { once: true });
      d.showModal();
    });
  }
  function surface(el) {
    const { width: w, height: h } = el.getBoundingClientRect(),
      r = Math.min(devicePixelRatio || 1, 2);
    const c = el.getContext("2d");
    if (el.width !== Math.round(w * r) || el.height !== Math.round(h * r)) {
      el.width = Math.round(w * r);
      el.height = Math.round(h * r);
    }
    c.setTransform(r, 0, 0, r, 0, 0);
    c.clearRect(0, 0, w, h);
    return { c, w, h };
  }
  function line(c, pts, color, size = 1, dash = []) {
    c.beginPath();
    for (const [x, y] of pts) c.lineTo(x, y);
    c.strokeStyle = color;
    c.lineWidth = size;
    c.setLineDash(dash);
    c.stroke();
    c.setLineDash([]);
  }
  function disc(c, x, y, r, color) {
    c.beginPath();
    c.arc(x, y, r, 0, Math.PI * 2);
    c.fillStyle = color;
    c.fill();
  }
  function arrow(c, x, y, r, a) {
    c.save();
    c.translate(x, y);
    c.rotate(a);
    disc(c, 0, 0, r * 1.5, "#ffa83540");
    c.beginPath();
    for (const [u, v] of [
      [0, -1.2],
      [0.77, 0.91],
      [0, 0.54],
      [-0.77, 0.91],
    ])
      c.lineTo(r * u, r * v);
    c.closePath();
    c.fillStyle = amber;
    c.fill();
    c.lineWidth = 1.5;
    c.strokeStyle = "#fff2cb";
    c.stroke();
    c.restore();
  }
  function drawTrack() {
    const { c, w, h } = surface($("map"));
    if (!plan || !w) return;
    const scale = Math.min(w / 182, h / 139),
      xy = ([u, v]) => [w / 2 + (125 - v) * scale, h / 2 + (u - 175) * scale];
    const bay = state?.bay || "A",
      loc = state?.location,
      legs = plan.routes[bay] || [];
    c.lineCap = "round";
    c.lineJoin = "round";
    for (const [rows, color] of [
      [plan.floor, "#192f40"],
      [plan.walls, "#627f94"],
    ]) {
      c.fillStyle = color;
      for (const [u, v, n = 1] of rows) {
        const [x, y] = xy([u - 0.5, v - 0.5]);
        c.fillRect(x, y, -n * scale - 0.5, scale + 0.5);
      }
    }
    for (const leg of legs) line(c, leg.path.map(xy), "#0a1420", 5);
    legs.forEach((leg, i) => {
      const active = (state?.task?.active ? state.task.index : loc?.index) === i,
        isPark = leg.key === "park",
        color = active ? mint : isPark ? amber : "#629dda";
      line(c, leg.path.map(xy), color, active ? 3.7 : 1.8, isPark ? [4, 3] : []);
      const [x, y] = xy(leg.target);
      disc(c, x, y, active ? 4 : 2.5, color);
      disc(c, x, y, 1.1, "#071525");
    });
    if (loc?.trail?.length > 1) line(c, loc.trail.map(xy), mint, 2.2);
    c.font = "500 " + Math.min(15, Math.max(11, scale * 6.7)) + "px system-ui";
    c.textAlign = "center";
    c.textBaseline = "middle";
    // Keep text outside the track, aligned with each goal on the other axis.
    const marks = plan.markers[bay];
    for (const [label, u, v, color] of [
      ["起终点", plan.start[0], 48, blue],
      ["装货", 237, marks.load[1]],
      ["坡道", marks.ramp[0], 201],
      ["卸货", 114, marks.unload[1]],
      ["A", 114, plan.markers.A.park[1], bay === "A" ? amber : null],
      ["B", 114, plan.markers.B.park[1], bay === "B" ? amber : null],
    ]) {
      c.fillStyle = color || "#b1cadd";
      c.fillText(label, ...xy([u, v]));
    }
    const estimate = loc?.pose || (state?.map?.mode === "race" && state.map.pose);
    if (estimate) {
      if (!loc?.pose) c.globalAlpha = 0.63;
      const [x, y, yaw] = estimate,
        { origin, resolution, height } = plan.grid,
        [a, b] = xy([(x - origin) / resolution - 0.5, height - 0.5 - (y - origin) / resolution]);
      if (a > 0 && b > 0 && a < w && b < h) arrow(c, a, b, Math.min(scale * 5.7, 15), Math.PI - yaw);
      else {
        c.fillStyle = amber;
        c.fillText("车辆在图外", w / 2, h - 13);
      }
      c.globalAlpha = 1;
    }
  }
  // Only RViz interprets the map, TF, robot and laser data. The browser
  // presents its viewport without reconstructing a second scene.
  const scope = $("scope");
  function size(w, h) {
    const scale = Math.max(w / bitmap.width, h / bitmap.height);
    return [bitmap.width * scale, bitmap.height * scale];
  }
  function draw() {
    const { c, w, h } = surface(scope);
    if (!w || !h || !bitmap) return;
    const [sw, sh] = size(w, h);
    c.drawImage(bitmap, (w - sw) / 2, (h - sh) / 2, sw, sh);
  }
  function viewportStatus() {
    if (bitmap && (!state.image || imageProfile !== state.profile || imageMap?.id !== state.map.id)) {
      bitmap.close();
      imageId = bitmap = null;
      draw();
    }
    const now = performance.now();
    const seen = bitmap && now - decodedAt < 1600;
    const age = state.scanAge;
    const lost = age > 2;
    if (age > 0.75) unstableUntil = now + 1400;
    const uneven = now < unstableUntil;
    const waiting = !state.sample || age == null || !state.beams;
    // Keep a warning visible across alternating good and degraded frames.
    const issue = state.sample?.scan_issue;
    if (issue) scanWarning = {issue, profile: state.profile, until: now + 1400};
    else if (scanWarning && (scanWarning.profile !== state.profile || now >= scanWarning.until)) scanWarning = null;
    mark("scanStatus",
      !seen ? "视口未就绪" : lost ? "扫描中断" : waiting ? "等待扫描" : scanWarning ? "仅供观察" : uneven ? "间隔波动" : "实时扫描",
      !seen ? "warn" : lost ? "lost" : waiting || scanWarning || uneven ? "warn" : "good");
    $("scanStatus").title = scanWarning?.issue || "RViz 最近接收的激光扫描状态";
    text("frameAge", Number.isFinite(age) ? fmt(age, 2) + " s" : "");
    text("beam", state.beams ? state.beams + " 点" : "—");
    $("frameAge").classList.toggle("warn", age > 0.75);
    const status = !state.image ? state.renderer || (state.map.state === "loading" ? "正在加载地图…" : "RViz 画面中断")
      : !bitmap ? "正在读取 RViz 视口…"
      : !seen ? "画面已冻结，正在重连"
      : !state.sample && state.renderer ? state.renderer : "";
    $("empty").hidden = !status;
    text("empty", status);
    const gpu = state.gpu || "";
    $("renderer").hidden = !gpu;
    $("renderer").title = gpu;
    text("renderer", gpu.match(/RTX [0-9]+/)?.[0] || gpu);
    const m = state.map, live = m.mode === "live", frame = live ? state.fixedFrame : "local_map";
    const pose = live ? (frame === "map" ? state.sample?.mapped : state.sample?.odom) : m.pose;
    text("pose", pose && m.state !== "pick" ? "X " + fmt(pose[0]) + "  Y " + fmt(pose[1]) + " m  " + fmt(pose[2] * 180 / Math.PI, 0) + "°"
      : frame ? frame + " · 等待位姿" : "等待 TF");
    const labels = {preview:waiting || lost ? "起点初值 · 等待扫描" : "起点初值 · 可点本机重定位",
      done:"定位完成 · 里程计推算",timeout:"定位超时 · 已停止",cancelled:"定位已停止 · 里程计推算",
      failed:"定位失败 · 请重试",interrupted:"上次定位已中断",mapping:"GMapping 建图",loading:"加载中",live:frame === "map" ? "车端定位" : "里程计",
      matched:m.purpose==="tracking" ? "AMCL 跟踪中" : "起点已匹配 · 等待确认",
      weak:"匹配不足", pick:"请指定位姿", odom:"相对里程计", seeding:"定位中"};
    $("match").title = m.running ? "本机 AMCL 匹配中，百分比为激光端点吻合率" :
      m.state === "done" ? "AMCL 已退出，百分比为结束时的吻合率。当前位置由里程计推算" : "";
    const countdown = m.running && m.remaining != null ? " · 剩余 " + m.remaining + " s" : "";
    const local = state.autonomous && !live;
    text("match", (local ? "本机预览 · " : "") + (local && m.state === "matched" ? "已匹配" : labels[m.state] || "等待定位")
      + countdown + (m.quality != null ? " · " + m.quality + "%" : ""));
    $("match").className = ["matched","done"].includes(m.state) ? "good" :
      ["weak","pick","seeding","timeout","failed","interrupted"].includes(m.state) ? "warn" : "";
    const notes = {no_map:"尚无车端地图",no_pose:"请先在地图上指定位姿",occupied:"起点落在障碍物或未知区域，请重新指定"};
    if (m.note && m.note !== lastNote) notify(notes[m.note] || m.note);
    lastNote = m.note || "";
    $("mapChoice").value = m.mode;
    const locked = setupLocked() && !(state.autonomous && state.mode === "auto");
    $("mapChoice").disabled = locked && !previewAvailable();
    text("customName", m.name || "自选地图");
    $("mapChoice").title = m.name || "加载地图";
    $("fitMap").hidden = !m.extent;
    $("resetStart").hidden = m.mode !== "race";
    $("resetStart").disabled = locked || !seen;
    $("pick").disabled = locked || !seen || !m.basis;
    const matching = m.running && m.purpose !== "tracking";
    $("relocate").disabled = (locked && !(matching && previewAvailable())) ||
      (!matching && (!seen || m.state === "pick" || (live && !state.sample?.grid) ||
        (m.state === "preview" && (waiting || lost))));
    $("relocate").classList.toggle("matching", !!matching);
    $("relocate").title = matching ? "结束本机 AMCL，保留当前地图和里程计观察" :
      m.mode === "blank" ? "以当前位置为里程计原点" :
      "从当前位姿匹配一次，12 秒内未匹配会自动停止" + (state.autonomous ? "。仅用于本机观察，不改变车端定位" : "");
    text("relocate", matching ? "停止本机定位" : m.mode === "blank" ? "里程归零" : state.autonomous ? "本机重定位" : "重定位");
    if (picking && $("pick").disabled) setPicking(false);
    for (const id of ["view", "plus", "minus"]) $(id).disabled = !seen;
  }
  async function picture() {
    const id = state?.image, profile = state?.profile, map = state?.map;
    if (!id || id === imageId || loading) return;
    loading = true;
    try {
      const r = await fetch("/api/live/rviz.jpg?id=" + id, { signal: AbortSignal.timeout(900) });
      if (r.status !== 200) return;
      const next = await createImageBitmap(await r.blob());
      // Never discard a complete frame just because its successor has arrived.
      if (state?.profile !== profile || !state.image || map.id !== state.map.id || map.attempt !== state.map.attempt) {
        next.close();
        return;
      }
      bitmap?.close();
      bitmap = next;
      imageId = id;
      imageProfile = profile;
      imageMap = map;
      decodedAt = performance.now();
      draw();
    } catch {
      // Keep the last complete view until the next poll or a stale warning.
    } finally {
      loading = false;
    }
  }
  function mark(id, label, cls = "") {
    text(id, label);
    $(id).className = (id === "authority" ? "right dot " : "dot ") + cls;
  }
  function render() {
    const f = state.sample,
      loc = state.location,
      race = state.map.mode === "race",
      different = state.map.mode !== "live" || f?.grid === "different",
      leg = plan?.routes[state.bay]?.[state.task.active ? state.task.index : loc?.index];
    $("profile").value = state.profile;
    $("profile").disabled = state.mode !== "unknown" && (setupLocked() || state.armed);
    const online = state.autonomous ? vehicleFresh() : !!f;
    mark("status", online ? "实车在线" : f?.service === "waiting" ? "等待 ROS" :
      state.autonomous ? "等待车端" : "未连接", online ? "good" : "warn");
    text("speed", fmt(f?.v));
    text("turn", fmt(f?.w));
    text("hz", fmt(f?.hz, 1));
    text("age", f?.scan_age < 60 ? Math.round(f.scan_age * 1000) : "—");
    $("age").classList.toggle("warn", !f?.scan);
    const target = leg?.world, mapped = f?.mapped;
    text("distance", fmt(state.task.active ? (target && mapped ?
      Math.hypot(target[0] - mapped[0], target[1] - mapped[1]) : null) : loc?.distance));
    text("task", state.mode === "unknown" ? (f?.service === "waiting" ? "等待 ROS" : "状态未知") : state.task.preparing ?
      (vehicleReady() ? "起点已匹配" : "起点定位") : leg?.name || (loc?.pose ? loc.info : race ? "等待匹配" : different ? "未对齐赛道" : "等待赛道定位"));
    all("#stages li").forEach((li) => {
      li.classList.toggle("current", li.dataset.stage === leg?.stage);
      if (li.dataset.stage === leg?.stage) li.setAttribute("aria-current", "step");
      else li.removeAttribute("aria-current");
    });
    bays.forEach((b) => {
      b.title = "";
      b.setAttribute("aria-pressed", b.dataset.bay === state.bay);
      b.disabled = setupLocked() || !f;
    });
    const dr = loc?.source === "DR",
      xy = loc?.pose;
    text("position", dr ? "里程计推算" : xy ? loc.source + " 定位" : race ? "初始估计" : "未对齐");
    $("position").className = "right " + (xy && !dr ? "good" : "warn");
    text(
      "coords",
      xy
        ? "X " +
            fmt(xy[0]) +
            "  Y " +
            fmt(xy[1]) +
            " m  ·  " +
            fmt((Math.atan2(Math.sin(xy[2]), Math.cos(xy[2])) * 180) / Math.PI, 0) +
            "°"
        : race ? "位姿待核验，暂不判断阶段" : different ? "加载期末图后从起点定位" : loc?.info || "等待赛道定位",
    );
    text("align", dr ? "清除对齐" : loc?.canAlign && !different ? "起点对齐" : "加载期末图");
    $("align").hidden = race || (!!xy && !dr);
    $("align").disabled = (setupLocked() && !(previewAvailable() && !dr && !loc?.canAlign)) ||
      (state.armed && (dr || (loc?.canAlign && !different)));
    text(
      "info",
      state.message ||
        [
          dr
            ? "按里程计推算，位置可能漂移"
            : xy
              ? "期末地图已匹配"
              : "未对齐期末地图，暂停阶段估计",
          state.map.mode === "snapshot" ? "本机使用车端图快照" : state.map.mode === "blank" ? "空白图没有可匹配的障碍" : null,
          f?.odom ? "里程计 (" + fmt(f.odom[0]) + ", " + fmt(f.odom[1]) + ") m" : "无里程计",
          xy ? loc.info : null,
          state.renderer,
        ]
          .filter(Boolean)
          .join("  ·  "),
    );
    renderManual();
    try {
      viewportStatus();
      drawTrack();
      picture();
    } catch (error) {
      text("scanStatus", "视口暂不可用");
      console.error(error);
    }
    operations();
    devices?.updateLocks();
    if (devices?.changing() && !state.task.active && !state.armed && !token) {
      for (const id of ["arm","begin","record","survey","vehicleRelocate","profile"]) $(id).disabled = true;
    }
  }
  const details = (id, value) => {
    if ($(id).textContent !== value) text(id, value);
    $(id).title = value;
  };
  const flag = (id, label, cls = "") => {
    text(id, label);
    $(id).className = cls;
  };
  function duration(start) {
    const t = Math.max(0, Math.floor(Date.now()/1000 - start));
    return Math.floor(t/60) + " 分 " + String(t%60).padStart(2,"0") + " 秒";
  }
  function preflightLocked() {
    const f = state.sample;
    return setupLocked() || keys.size > 0 || pointer !== null || !!f?.driving ||
      Math.abs(f?.v) > 0.015 || Math.abs(f?.w) > 0.05;
  }
  function showPreflight() {
    const items = Array.isArray(state.preflight) ? state.preflight : null;
    const list = $("preflightIssues"), signature = JSON.stringify(items);
    if (list.dataset.signature === signature) return;
    list.dataset.signature = signature;
    flag("preflightSummary", !items ? "等待预检数据" : items.length ?
      items.length + " 项条件未满足" : "当前检查通过，仍需驾驶员确认自动驾驶",
      items && !items.length ? "good" : "warn");
    list.replaceChildren(...(items || []).map(reason => {
      const li = document.createElement("li");
      li.textContent = reason;
      return li;
    }));
  }
  $("preflight").onclick = () => {
    if (!state || preflightLocked() || $("dialog").open) return;
    showPreflight();
    $("preflightDialog").showModal();
  };
  function vehicleFresh() {
    return state.vehicleOnline === true && !!state.sample && state.mode !== "unknown";
  }
  function vehicleReady() {
    const loc = state.sample?.relocation;
    return vehicleFresh() && loc?.purpose === "start" && loc.state === "READY";
  }
  function canIntervene() {
    return state.autonomous && vehicleFresh() && state.canControl && !state.intervening && !transitioning;
  }
  function trialMode() {
    return state.autonomous && state.sample?.trial === true;
  }
  function trialNotice() {
    const link = state.sample?.residentTrial === true ?
      "断网或关闭页面后车端仍会行驶。断网期间无法远程停车，重连后可继续操作。" :
      "旧版车端断联会停车，请保持操作台连接。";
    return "上坡前和倒库前停车确认，其他路段自动衔接。遇近障停车保留任务，净空恢复后手动继续。普通前进最高 0.08 m/s，确认后直行过坡最高 0.14 m/s，倒车最高 0.05 m/s。雷达扫描存在缺口，仅限封闭空场且有人值守急停。" + link;
  }
  function awaitingTrial() {
    const t = state.task;
    return trialMode() && state.mode === "auto" && t.trial === true &&
      (t.state === "AWAITING" || (["OBSTACLE_HOLD","PLAN_HOLD"].includes(t.state) && Number.isInteger(t.hold_id))) &&
      !!t.id && Number.isInteger(t.index) && t.index >= 0 && !!t.next_name;
  }
  function trialCheckpoint(task) {
    if (task.state === "PLAN_HOLD") return "重新规划当前路段";
    if (task.state === "OBSTACLE_HOLD") return "继续当前路段";
    const stage = plan?.routes[state.bay]?.[task.index + 1]?.stage;
    if (stage === "过坡" || task.next_name.includes("坡")) return "上坡";
    if (stage === "倒库" || task.next_name.includes("库")) return "倒库";
    return "继续试车";
  }
  let trialButton, continuing = false;
  function syncTrial() {
    if (!awaitingTrial()) {
      if (trialButton) trialButton.hidden = true;
      return;
    }
    if (!trialButton) {
      trialButton = document.createElement("button");
      trialButton.id = "trialContinue";
      trialButton.className = "primary";
      trialButton.onclick = confirmNext;
      $("begin").after(trialButton);
    }
    trialButton.hidden = false;
    trialButton.textContent = (state.task.state === "AWAITING" ? "确认" : "") + trialCheckpoint(state.task);
    const pending = state.task.confirmation_issue || state.task.trial_hold;
    trialButton.title = pending || state.task.next_name + " · 确认后恢复自动行驶";
    trialButton.disabled = !!pending || continuing || !canIntervene() ||
      !!state.sample.conflict || !!state.sample.unconfirmed;
  }
  async function confirmNext() {
    if (!awaitingTrial() || trialButton.disabled) return;
    const {revision,task,bay} = state;
    continuing = true;
    syncTrial();
    try {
      const checkpoint = trialCheckpoint(task);
      if (!(await ask("确认" + checkpoint, "即将执行「" + task.next_name + "」。请核实车辆已停稳、路线清空。确认后恢复自动行驶。" +
        trialNotice(), "确认" + checkpoint))) return;
      if (!focused() || !awaitingTrial() || !canIntervene() || state.revision !== revision ||
          state.task.id !== task.id || state.task.index !== task.index ||
          state.task.state !== task.state || state.task.hold_id !== task.hold_id ||
          state.task.next_name !== task.next_name || state.task.confirmation_issue || state.task.trial_hold ||
          bay !== state.bay || state.sample.conflict || state.sample.unconfirmed)
        return notify("试车状态已变化，请重新核对下一段");
      const extra = task.state === "AWAITING" ? {} : {hold_id:task.hold_id};
      await choose("trial_continue", {confirm:true, revision, run_id:task.id, index:task.index, ...extra});
    } finally {
      continuing = false;
      syncTrial();
    }
  }
  let dwellRun;
  function editableDwell() {
    if (!canIntervene() || state.mode !== "auto" || !state.task.id) return [];
    return ["unload","park"].filter(leg => state.sample?.editable_dwell?.includes(leg)
      && Number.isInteger(state.task.dwell?.[leg]));
  }
  function syncDwell() {
    const options = editableDwell(), leg = $("dwellLeg").value;
    $("dwell").hidden = !state.autonomous || state.mode !== "auto" || !state.canControl;
    $("dwell").disabled = !options.length;
    if (!$("dwellDialog").open) return;
    if (state.task.id !== dwellRun || !options.length) {
      $("dwellDialog").close();
      return notify("任务状态已变化，停留时间未修改");
    }
    $("dwellUnload").disabled = !options.includes("unload");
    $("dwellPark").disabled = !options.includes("park");
    const seconds = +$("dwellSeconds").value, current = state.task.dwell[leg];
    text("dwellValue", seconds + " 秒");
    text("dwellHint", options.includes(leg) ? "车端当前设置为 " + current + " 秒，可调整为 2 至 10 秒" :
      "已进入该路段，请重新选择");
    $("dwellApply").disabled = !options.includes(leg) || current === seconds;
  }
  function loadDwell() {
    $("dwellSeconds").value = state.task.dwell[$("dwellLeg").value];
    syncDwell();
  }
  $("dwell").onclick = () => {
    const options = editableDwell();
    if (!options.length) return;
    dwellRun = state.task.id;
    $("dwellLeg").value = options[0];
    $("dwellDialog").showModal();
    loadDwell();
  };
  $("dwellLeg").onchange = loadDwell;
  $("dwellSeconds").oninput = syncDwell;
  $("dwellApply").onclick = () => {
    const leg = $("dwellLeg").value, seconds = +$("dwellSeconds").value;
    $("dwellDialog").close();
    if (!editableDwell().includes(leg) || state.task.id !== dwellRun) return notify("该路段已锁定");
    return choose("change_dwell", {run_id:dwellRun,leg,seconds});
  };
  const percent = value => Number.isFinite(value) ? fmt(value * 100, 0) + "%" : "—";
  function sensorStatus(f) {
    const fusion = f?.fusion;
    const fresh = fusion?.ready === true && f.odom_age >= 0 && f.odom_age <= .4;
    const fused = fresh && fusion.continuity === true;
    const issue = f?.scan_issue || fusion?.scan_issue;
    const age = f?.amcl_age, known = Number.isFinite(age) && age >= 0 && age < 99;
    flag("fusionState", fused ? "EKF 连续" : fresh && fusion.continuity === false ? "EKF 曾中断" : fusion ? "EKF 中断" : "EKF —",
      fused ? "good" : fusion || f?.localization_issue ? "warn" : "");
    $("fusionState").title = fused ? "轮速与 IMU 融合连续" :
      f?.localization_issue || "未收到连续的轮速与 IMU 融合回执";
    const observed = f?.relocation?.state === "OBSERVED" && f.preview && fresh && fusion.stationary;
    const amclIssue = f?.amcl_issue ?? f?.localization_issue;
    const drift = f?.trial && f.anchor_stamp > 0 && f.correction_age > .7 && Number.isFinite(f.uncorrected_distance);
    const tracking = f?.trial === true && (
      f.stop_matching ? "停点校正 " + f.stop_fixes + " 次" :
      drift ? "推算 " + fmt(f.uncorrected_distance,2) + " m" :
      f.tracking === "ekf" ? "轮速与 IMU 推算中" : f.tracking === "corrected" ? "融合校正" :
      f.tracking === "hold" ? f.tracking_detail || "定位恢复中" : "");
    flag("amclState", tracking || (observed ? "AMCL 预览完成" : "AMCL " + (known ? fmt(age,1) + " s" : "—")),
      tracking ? (drift || f.tracking === "hold" ? "warn" : f.tracking === "corrected" ? "good" : "") :
      observed ? "" : amclIssue ? "warn" : known ? "good" : "");
    $("amclState").title = [tracking ? f.tracking_detail || tracking :
      observed ? "上次静止匹配已结束，未持续请求定位" : amclIssue, "车端 AMCL 帧龄" + (known ? " " + fmt(age,1) + " s" : ""),
      drift && "距上次有效地图校正 " + (f.correction_age >= 99 ? "≥60" : fmt(f.correction_age,1)) + " s，推算距离不代表误差",
      Number.isFinite(f?.stop_score) && "停车墙线吻合率 " + percent(f.stop_score),
      f?.amcl_refresh_warning,
      Number.isFinite(f?.match_score) && "激光吻合率 " + percent(f.match_score)].filter(Boolean).join(" · ");
    flag("scanCoverage", "扫描覆盖 " + percent(fusion?.coverage), issue ? "warn" : "");
    const sectors = f?.trial && Number.isInteger(f.front_sectors) &&
      "前方 " + f.front_sectors + "/8 · 后方 " + f.rear_sectors + "/8 · 局部缺口仅提示";
    $("scanCoverage").title = [sectors, issue, "整圈有效角度占比", "相邻帧共同覆盖 " + percent(fusion?.overlap)]
      .filter(Boolean).join(" · ");
  }
  function onboardStatus() {
    syncDwell();
    $("onboardBar").hidden = !state.autonomous;
    if (!state.autonomous) return;
    const online = vehicleFresh(), f = online ? state.sample : null, loc = f?.relocation;
    const t = state.task, queued = state.intervening, auto = state.mode === "auto";
    const phase = {WAITING:"准备中",MATCHING:"匹配中",READY:"已匹配",MATCHED:"已完成",OBSERVED:"已匹配 · 仅预览",FAILED:"失败"}[loc?.state];
    const show = phase && state.mode === "manual" && !state.armed &&
      (loc.purpose === "current" || t.preparing || loc.state === "OBSERVED");
    const locating = ["WAITING","MATCHING"].includes(loc?.state);
    const waiting = state.sample?.service === "waiting";
    const mode = !online ? (waiting ? "车端待命" : "车端状态未知") : state.mode === "stopping" ? "停车核验" :
      state.mode === "unconfirmed" ? "需核实停车" : auto ? (t.trial ? "路线试车" : "车端自主") :
      show ? (loc.purpose === "current" ? "原地定位" : "起点定位") + phase :
      !state.canControl ? "车端只读" : state.armed ? "手动控制" : "手动待命";
    const risk = f?.conflict_reason || f?.scan_issue || f?.localization_issue;
    const total = plan?.routes[state.bay]?.length;
    const progress = [state.bay + " 库", Number.isInteger(t.index) && total && "路段 " + (t.index + 1) + "/" + total,
      Number.isFinite(t.elapsed) && Math.floor(t.elapsed) + " s",
      t.trial && f?.residentTrial !== true ? "旧版车端断联会停车" : "断网续行"].filter(Boolean).join(" · ");
    const location = show && [locating && !loc.preview && risk || loc.detail, Number.isFinite(loc.score) && loc.state !== "FAILED" &&
      "吻合率 " + percent(loc.score) + " · " + loc.matches + "/3 帧",
      Number.isFinite(loc.remaining) && loc.state !== "FAILED" && "剩余 " + Math.ceil(loc.remaining) + " s"]
      .filter(Boolean).join(" · ");
    const feedback = state.intervention || f?.intervention;
    const detail = !online ? (state.mode === "unknown" && t.detail || "等待车端回执，自动任务可能仍在运行") :
      queued ? "等待车端回执" : location || feedback ||
      (auto && t.state === "NAVIGATING" && f?.planner_notice && "近期拦截 · " + f.planner_notice) ||
      (auto && progress) || risk ||
      (state.armed ? "松键停车，空格解除接管" : "选择目标车库，在下方准备起点定位，确认自动驾驶后才发车");
    flag("onboardMode", mode, !online || state.mode === "unconfirmed" || t.state === "SCAN_HOLD" ||
      (show && loc.state === "FAILED") ? "warn" : "");
    details("onboardDetail", detail);
    $("onboardDetail").classList.toggle("warn", !online || detail === risk);
    sensorStatus(f);
    $("vehicleRelocate").disabled = !canIntervene() || locating || (auto ? !t.id : setupLocked()) ||
      state.survey.state === "mapping";
    text("vehicleRelocate",auto ? "停车并原地重定位" : "车端原地重定位");
    if (auto) {
      const allowed = canIntervene() && t.id && f?.can_change_bay;
      bays.forEach(b => {
        b.disabled = !allowed || b.dataset.bay === state.bay;
        b.title = allowed ? "分叉前可申请改库，以车端回执为准" : "本轮当前不可改库";
      });
    }
  }
  function operations() {
    const t = state.task, r = state.recording, s = state.survey;
    const mapping = s.state === "mapping", driving = state.mode === "auto" || state.mode === "stopping";
    const busy = t.active || mapping;
    if (busy) {
      $("profile").disabled = $("align").disabled = true;
      bays.forEach(b => b.disabled = true);
      if (!state.autonomous || mapping) {
        $("mapChoice").disabled = true;
        if (!t.preparing) $("relocate").disabled = $("pick").disabled = $("resetStart").disabled = true;
      }
    }
    onboardStatus();
    syncTrial();
    text("phaseLabel",driving ? "任务执行阶段" : t.preparing ? "定位准备 · 手动" : "赛道阶段估计");
    const ready = vehicleReady(), passed = Array.isArray(state.preflight) && state.preflight.length === 0;
    const label = {UNKNOWN:"状态未知",STARTING:"发车核验",IDLE:"待命",LOCALIZING:ready ? (passed ? "待确认发车" : "未放行") : "起点定位",BLOCKED:"未放行",STOPPING:"停车核验",ABORTED:"已取消",
      AWAITING:"已停稳 · 待确认",OBSTACLE_HOLD:"近障停车",PLAN_HOLD:"规划暂停",SCAN_HOLD:"停车等待扫描",UNCONFIRMED:"核查停车",FAILED:"失败",FINISHED:"已完成"}[t.state] || "执行中";
    const previewMatch = vehicleFresh() && !state.armed && !driving && state.sample?.relocation?.state === "OBSERVED";
    flag("taskFlag",previewMatch ? "预览定位成功" : label,["UNKNOWN","SCAN_HOLD","OBSTACLE_HOLD","PLAN_HOLD","UNCONFIRMED","BLOCKED","FAILED"].includes(t.state) ||
      (t.preparing && ready && !passed) ? "warn" : t.active ? "good" : "");
    const retry = retryLocalization();
    const loc = state.sample?.relocation;
    details("taskDetail",["OBSTACLE_HOLD","PLAN_HOLD"].includes(t.state) ? t.detail : awaitingTrial() ? trialCheckpoint(t) + "前已停稳 · " +
      (t.confirmation_issue || t.trial_hold || t.next_name) :
      previewMatch ? loc.detail : state.autonomous && t.preparing ?
      (state.intervening ? "等待车端起点定位" : retry ? loc?.detail || t.detail : !ready ? "等待车端起点匹配，保持车辆静止" :
      !passed ? state.preflight?.join(" · ") || "等待车端预检" : "车端预检通过，请核对起点和车头方向") :
      t.state==="LOCALIZING" ? (retry ? "定位已结束，请重新定位并核对起点" :
      state.map.state==="matched" ? "已匹配，请核对起点和车头方向" : "正在起点定位，可在 RViz 指定位姿") :
      t.detail || (trialMode() ? "上坡前、倒库前确认，近障停车后手动继续" : "先定位，保持手动。确认自动驾驶后执行 " + state.bay + " 库路线"));
    text("begin",driving ? "停止任务" : retry ? "重新定位起点" : t.preparing ? (trialMode() ? "确认路线试车" : "确认自动驾驶") : "准备起点定位");
    $("begin").classList.toggle("launch", !!t.preparing && !retry && !driving);
    $("begin").classList.toggle("interrupt", driving);
    $("begin").disabled = driving ? state.mode === "stopping" : mapping || setupLocked();
    if (state.autonomous && !driving) {
      if (!vehicleFresh()) text("begin","等待车端");
      else if (!state.canControl) text("begin","仅观察");
      else if (t.preparing && !retry && !ready) text("begin","车端定位中");
      else if (previewMatch) text("begin","重新定位起点");
      else if (t.preparing && !retry && !passed) text("begin","等待预检通过");
      $("begin").disabled ||= !canIntervene() || (t.preparing && !retry && (!ready || !passed));
    }
    text("preflight",state.autonomous && t.preparing && state.preflight?.length ? "预检 " + state.preflight.length : "预检");
    $("preflight").disabled = preflightLocked();
    if ($("preflightDialog").open) {
      if ($("preflight").disabled) $("preflightDialog").close();
      else showPreflight();
    }
    $("abortTask").hidden = !t.preparing;
    const recorder = {idle:"待机",starting:"连接相机",recording:"录制中",closing:"封装中",transferring:"传输中",
      saved:"已保存",interrupted:"待核实",retry:"传输失败",checking:"查询中",error:"录制失败"};
    flag("recFlag",r.state==="recording" ? "● "+duration(r.started) : recorder[r.state],r.state==="recording"?"recording":r.detail?"warn":"");
    const recordText = {recording:"结束录制并传输",retry:"重试传输",interrupted:"结束录制并传输"};
    text("record",recordText[r.state] || (["idle","error","saved"].includes(r.state) ? "开始录制" : recorder[r.state]+"…"));
    $("record").disabled = ["starting","closing","transferring","checking"].includes(r.state);
    $("recCheck").hidden = !["recording","interrupted"].includes(r.state);
    details("recDetail",r.detail || (r.state==="saved" ? "run/recordings/"+r.file :
      r.state==="transferring" ? "正在接收并校验 "+fmt(r.size/1048576,1)+" MB" :
      r.state==="recording" ? "车端录像中，结束前不传输视频" : "车端录制，结束后传至本机 run/recordings"));
    flag("surveyFlag",mapping ? duration(s.started) : s.file ? "已保存" : "待机",mapping ? "good" : "");
    text("survey",mapping ? "结束建图并保存" : "绘制地图");
    $("survey").disabled = t.active || state.armed || setupLocked();
    $("discard").hidden = !mapping;
    $("discard").disabled = state.armed || setupLocked();
    details("surveyDetail",mapping ? state.armed ? "请先退出手动控制，再保存地图" : state.map.note || (state.map.updates ? "地图已更新 "+state.map.updates+" 次，可手动驾驶探索" : "等待首张激光栅格图") :
      s.file ? "run/maps/"+s.file : "从空白图开始，手动探索后保存到 run/maps");
  }
  function retryLocalization() {
    if (state.autonomous) {
      const loc = state.sample?.relocation;
      return state.task.preparing && !state.intervening &&
        (loc?.purpose !== "start" || loc.state === "FAILED" || state.task.state === "BLOCKED");
    }
    return state.task.preparing && (state.task.state === "BLOCKED" ||
      ["timeout","failed","cancelled","interrupted"].includes(state.map.state));
  }
  $("begin").onclick = async () => {
    setPicking(false);
    const t = state.task, {revision,bay} = state;
    if (!t.active || retryLocalization()) {
      if (state.autonomous && !(await ask("准备车端起点定位",
        "仅当小车已停在期末起点且朝向正确时确认。此操作会解除手动接管并重设车端初始位姿。定位后仍需单独确认发车。", "确认在起点"))) return;
      if (state.autonomous && (!focused() || !canIntervene() || state.revision !== revision ||
          state.task.preparing !== t.preparing || $("begin").disabled))
        return notify("状态已变化，请重新确认起点");
      return choose(t.active ? "task_reset" : "task_start", {revision});
    }
    if (!t.preparing) return $("stop").click();
    const trial = trialMode();
    const description = "目标为 " + bay + " 库。请确认起点、车头方向、停车状态和控制权，检查通过后立即发车。" +
      (trial ? trialNotice() : state.autonomous ? "断网或关闭页面后车端仍会继续执行，需明确停止任务才会取消。" : "");
    if (await ask(trial ? "确认期末路线试车" : "确认开启期末自动驾驶", description,
        trial ? "确认试车发车" : "确认自动驾驶")) {
      if (trialMode() !== trial || !focused() || setupLocked() || state.revision !== revision || !state.task.preparing || bay !== state.bay ||
          (state.autonomous && (!canIntervene() || !vehicleReady() || !Array.isArray(state.preflight) ||
           state.preflight.length || retryLocalization())))
        return notify("状态已变化，请重新核对发车条件");
      await choose("task_launch",{confirm:true,revision,...(trial ? {trial:true} : {})});
    }
  };
  $("abortTask").onclick = () => $("stop").click();
  $("record").onclick = () => choose(["recording","interrupted","retry"].includes(state.recording.state) ? "record_stop" : "record_start");
  $("recCheck").onclick = () => choose("record_status");
  $("survey").onclick = () => {
    setPicking(false);
    return choose(state.survey.state==="mapping" ? "survey_stop" : "survey_start");
  };
  $("discard").onclick = async () => {
    const revision = state.revision;
    if (await ask("取消本次建图","退出建图并回到车端实时图，本次地图不会归档。","取消建图")) choose("survey_cancel",{revision});
  };
  for (const id of ["linear","angular"]) {
    $(id).oninput = () => text(id+"Value",fmt(+$(id).value)+(id==="linear"?" m/s":" rad/s"));
    // Do not leave arrow keys bound to a slider after a pointer adjustment.
    $(id).onpointerup = () => $(id).blur();
  }
  async function choose(action, extra = {}) {
    const intervention = ["change_bay","change_dwell","vehicle_relocate","trial_continue"].includes(action);
    const localView = (state.autonomous && state.mode === "auto" && ["map","relocate","relocate_stop"].includes(action)) ||
      (previewAvailable() && ["map","relocate_stop"].includes(action));
    const setup = !action.startsWith("record_") && !intervention && !localView &&
      !(action === "profile" && state.mode === "unknown"), before = stopped;
    if (setup && setupLocked()) return notify("请先停车并等待手动控制就绪");
    if (setup) {
      transitioning = true;
      clearInput();
      renderManual();
    }
    try {
      const session = token, id = claim;
      const next = await post(action, { token, ...extra });
      if (before !== stopped) return;
      if (next.autonomous && token && token === session && id === claim && !next.armed &&
          next.frame >= controlFrame && next.revision >= state.revision && next.frame >= state.frame) drop(false);
      if (action === "task_launch" && next.owner) {
        owner = next.owner;
        drop(false);
      }
      if (next.revision > state.revision || (next.revision === state.revision && next.frame >= state.frame)) state = next;
    } catch (e) {
      notify(e.message);
    } finally {
      if (setup) transitioning = false;
      render();
    }
  }
  $("profile").onchange = (e) => choose("profile", { profile: e.target.value });
  bays.forEach((b) => (b.onclick = async () => {
    const bay = b.dataset.bay;
    if (!state.autonomous || state.mode !== "auto") return choose("bay", {bay});
    const {revision,task} = state;
    if (await ask("更改本轮目标车库", "请求车端改为 " + bay + " 库。越过分叉点后车端将拒绝改库。", "申请改库")) {
      if (b.disabled || !focused() || !canIntervene() || state.task.id !== task.id || state.mode !== "auto")
        return notify("车端任务已变化，本次改库未发送");
      return choose("change_bay", {bay, run_id:task.id, revision});
    }
  }));
  $("vehicleRelocate").onclick = async () => {
    const {revision,task,mode} = state;
    const description = (mode === "auto" ? "车端将中断本轮任务，确认停稳后再定位。" : "请先停稳，操作将解除手动接管。") +
      "使用车端当前位置重新匹配，不会重置到起点或自动发车。";
    if (await ask("确认车端原地重定位", description, "确认原地定位")) {
      if ($("vehicleRelocate").disabled || !focused() || !canIntervene() || state.task.id !== task.id || state.mode !== mode)
        return notify("车端任务已变化，重定位未发送");
      return choose("vehicle_relocate", {confirm:true, run_id:mode === "auto" ? task.id : null, revision});
    }
  };
  $("align").onclick = async () => {
    if (state.location?.source === "DR") return choose("clear");
    if (!state.location?.canAlign || state.map.mode !== "live") return loadMap("race");
    const revision = state.revision;
    const heading = Number.isFinite(plan?.startHeading) ? "（地图航向 " + fmt(plan.startHeading, 1) + "°）" : "";
    if (
      await ask(
        "对齐期末赛道起点",
        "仅当小车已停在起点且车头对准起步方向" + heading + "时确认。本机将由此推算位置，误差会随行驶累积。此操作不会改变车端定位。",
        "确认在起点",
      )
    )
      choose("align", { confirm: true, revision });
  };
  const focused = () => !document.hidden && document.hasFocus();
  const releaseRequired = () => releaseKeys.size > 0 || releasePointer !== null;
  function previewAvailable() {
    return state.autonomous && state.mode === "unknown" && !state.armed && !pendingClaim &&
      !transitioning && !stopping && !state.intervening && state.survey.state !== "mapping";
  }
  function setupLocked() {
    return transitioning || !!held || !!pendingClaim || stopping ||
      state.mode !== "manual" || (state.armed && !token);
  }
  function canInput() {
    return (token || pendingClaim) && !transitioning && !$("dialog").open && !$("preflightDialog").open &&
      !$("deviceDialog").open && focused() && !paused && !releaseRequired() &&
      (!token || performance.now() < linkUntil);
  }
  function renderManual() {
    const auto = state.mode === "auto", waiting = stopping || state.mode === "stopping",
      unconfirmed = state.mode === "unconfirmed", other = !pendingClaim && !token && state.armed;
    const unknown = state.mode === "unknown" && !token;
    const status = unknown ? "车端状态未知" : waiting ? "核验停车" : auto ? "自动驾驶" : pendingClaim ? "正在交接" :
      token ? (paused ? "已停车，等待确认" : connected ? "手动已接管" : "连接底盘") : other ? "其他页面已接管" :
      unconfirmed ? "待核实停车" : "手动待命";
    mark("authority", status, connected ? "good" : waiting || unconfirmed || other ? "warn" : "");
    flag("driveFlag", status, connected ? "good" : "");
    $("arm").disabled = !token && (unknown || (state.autonomous && (!state.canControl || !vehicleFresh())) || !!state.intervening || waiting || !!pendingClaim || transitioning || other ||
      (!auto && (!state.sample || (!!state.blocked && !unconfirmed))));
    $("stop").disabled = !state.autonomous && !pendingClaim && !state.armed && !token && !state.task.active && !transitioning;
    text("arm", waiting ? "等待停车" : auto ? "停止任务，切回手动" : pendingClaim ? "正在交接" :
      token ? "解除手动接管" : unconfirmed ? "核实停车并接管" : "确认手动接管");
    text("route", state.profile === "shared" ? "共享遥控 · " + (token ? "已确认交接" : "需确认交接") : "本组遥控 · 独立 ROS");
    text("hint", paused ? (pauseReason ? "手动暂停 · " + pauseReason : "已清除方向键，等待底盘确认停车") : releaseRequired() ? "请松开方向键后重新按下" :
      unknown ? "连接中断，请现场核实车辆及停车状态" : waiting ? "等待车端撤销导航目标并停稳" : auto ? "切回手动将结束任务，保留地图和感知" :
      unconfirmed ? (state.blocked || "请在现场核实车辆已停稳") : state.blocked || (connected ?
      "按住 WASD 或方向键行驶，松开停车" : pendingClaim || token ? "等待底盘连接，超时请松开重按" :
      other ? "请先在控制页面解除手动接管" : "在下方确认手动接管后可使用方向键"));
    const enabled = canInput();
    controls.forEach((b) => {
      if (b.disabled !== !enabled) b.disabled = !enabled;
    });
  }
  function clearInput() {
    clearInterval(timer);
    clearTimeout(neutralTimer);
    clearTimeout(pendingTimer);
    keyDeadline = 0;
    held = "";
    pointer = null;
    keys.clear();
    controls.forEach((b) => b.classList.remove("pressed"));
  }
  function disarm(session) {
    post("disarm", {token:session}, true).catch(() => notify("未确认解除接管，请检查车辆"));
  }
  function drop(send = true) {
    const session = token;
    claim++;
    pendingClaim = 0;
    token = undefined;
    connected = false;
    clearInterval(manualTimer);
    clearTimeout(linkTimer);
    linkUntil = 0;
    paused = false;
    pauseReason = "";
    releasePointer = null;
    releaseKeys.clear();
    clearInput();
    controls.forEach((b) => b.disabled = true);
    // A late blur or arm reply may only release its own manual session.
    if (send && session) disarm(session);
  }
  $("arm").onclick = async () => {
    setPicking(false);
    if (token) return drop();
    const id = ++claim;
    if (state.mode === "auto") {
      stopping = true;
      renderManual();
      try {
        await post("stop");
        const until = performance.now()+4500;
        while (id === claim && ["auto","stopping"].includes(state.mode) && performance.now()<until)
          await new Promise(resolve=>setTimeout(resolve,80));
        if (id !== claim) return;
        if (!["manual","unconfirmed"].includes(state.mode)) return notify("尚未确认停车，请现场核实");
      } catch(e) {
        return notify(e.message);
      } finally {
        stopping = false;
        renderManual();
      }
    }
    const {profile, revision, mode} = state;
    const ackStop = mode === "unconfirmed";
    if (!(await ask(
      ackStop ? "现场核实停车并接管" : "接管实车遥控",
      (ackStop ? "上轮停车未获确认，请先在现场确认车辆已停稳、导航已退出。" : "") +
        (profile === "shared" ? "共享 ROS 11311 将复用车端现有遥控接口。" : "当前使用本组 ROS 11321。") +
        "请确认已交接、其他控制器已停止、周围安全且可现场停车。按住方向键移动实车，松开停车，空格解除接管。",
      ackStop ? "已停稳并完成交接" : "已交接，接管",
    ))) return;
    if (id !== claim || !focused() || state.mode !== mode || state.revision !== revision || state.armed)
      return notify("状态已变化，请重新确认交接");
    pendingClaim = id;
    renderManual();
    try {
      const ans = await post("arm", {confirm:profile, handover:profile === "shared", ackStop, revision});
      if (id !== claim || !focused()) return disarm(ans.token);
      token = ans.token;
      armFrame = (ans.frame ?? state.frame) + 1;
      controlFrame = armFrame - 1;
      resetLink();
      manualTimer = setInterval(checkManual, 100);
      checkManual();
    } catch (e) {
      clearInput();
      notify(e.message);
    } finally {
      if (pendingClaim === id) pendingClaim = 0;
      renderManual();
    }
  };
  $("stop").onclick = () => {
    if ($("dialog").open) $("dialog").close();
    if ($("dwellDialog").open) $("dwellDialog").close();
    if ($("preflightDialog").open) $("preflightDialog").close();
    stopped++;
    drop(false);
    owner = undefined;
    post("stop", {}, true).catch(() => notify("未确认停止，请检查车辆"));
  };

  function linkExpired() {
    if (!token) return true;
    if (performance.now() < linkUntil) return false;
    drop();
    renderManual();
    notify("手动控制通道中断，请检查停车状态");
    return true;
  }
  function resetLink() {
    clearTimeout(linkTimer);
    linkUntil = performance.now() + LINK_LIMIT;
    linkTimer = setTimeout(linkExpired, LINK_LIMIT);
  }
  // The server checks vehicle freshness and explicitly pauses stale keys.
  // Only a control response can renew this page's link, never a map watch.
  async function checkManual() {
    if (linkExpired()) return;
    if (!focused()) return drop();
    const session = token, id = claim, order = ++requestOrder, start = performance.now();
    try {
      const answer = await post("manual_status", {token:session});
      if (!session || session !== token || id !== claim || order <= statusOrder ||
          order <= neutralOrder || linkExpired() || performance.now() - start >= LINK_LIMIT) return;
      if (!Number.isSafeInteger(answer.frame) || answer.frame < controlFrame) return;
      statusOrder = order;
      if (!answer.owned || !answer.armed || answer.mode !== "manual") {
        drop(false);
        return renderManual();
      }
      resetLink();
      controlFrame = answer.frame;
      pauseReason = answer.paused && typeof answer.pauseReason === "string" ? answer.pauseReason.trim() : "";
      if (answer.paused) {
        connected = !!answer.connected;
        return pauseInput();
      }
      if (answer.blocked || (connected && !answer.connected)) {
        drop();
        return renderManual();
      }
      if (paused) return pauseInput();
      if (!connected && answer.frame >= armFrame && answer.connected) {
        connected = true;
        if (keyDeadline) {
          if (performance.now() >= keyDeadline || !canInput()) expireInput();
          else {
            clearTimeout(pendingTimer);
            keyDeadline = 0;
            if (held) startPulses();
          }
        }
        renderManual();
      }
    } catch {
      // A failed poll never extends the control link.
    }
  }
  function pauseInput() {
    if (!token) return;
    if (!paused) {
      for (const code of keys) releaseKeys.add(code);
      releasePointer = pointer;
      clearInput();
      paused = true;
      neutralAt = -Infinity;
    }
    // Do not overtake an in-flight stop acknowledgement on a slow link.
    if (performance.now() - neutralAt >= NEUTRAL_RETRY) sendKey("");
    renderManual();
  }
  function expireInput() {
    clearInput();
    notify("连接等待超时，请松开后重新按键");
  }
  async function sendKey(key) {
    if (linkExpired()) return;
    const n = ++serial, session = token, id = claim, order = ++requestOrder, start = performance.now();
    clearTimeout(neutralTimer);
    if (!key) {
      neutralAt = start;
      if (!paused) neutralTimer = setTimeout(pauseInput, NEUTRAL_RETRY);
    }
    try {
      const answer = await post("drive", {token:session, n, key, frame:controlFrame,
        linear:+$("linear").value, angular:+$("angular").value}, !key);
      if (session !== token || id !== claim || n <= acknowledged || order <= neutralOrder ||
          linkExpired() || performance.now() - start >= LINK_LIMIT) return;
      acknowledged = n;
      if (order > statusOrder && answer.ok && !answer.paused &&
          Number.isSafeInteger(answer.frame) && answer.frame >= controlFrame) {
        statusOrder = order;
        controlFrame = answer.frame;
        resetLink();
      }
      if (answer.paused || !answer.ok) {
        if (!key && n === serial) neutralAt = -Infinity;
        if (!paused) pauseInput();
        return;
      }
      if (!key && n === serial) {
        neutralOrder = order;
        clearTimeout(neutralTimer);
        paused = false;
        pauseReason = "";
        renderManual();
      }
    } catch (error) {
      // Never retry a nonzero key here. A physical hold generates its own pulses.
      if (session === token && id === claim && n === serial && !paused &&
          (!key || error.rejected)) pauseInput();
    }
  }
  function pulse() {
    if (linkExpired()) return;
    if (!focused() || !token || !connected) return drop();
    if (held && pointer === null && !keys.size) return pauseInput();
    if (!canInput()) return pauseInput();
    sendKey(held);
  }
  function startPulses() {
    clearInterval(timer);
    pulse();
    if (held) timer = setInterval(pulse, PULSE_MS);
  }
  function move(key) {
    if (!canInput()) return pauseInput();
    if (!connected) {
      // Retain a first press only while physically held, for one short window.
      if (pointer === null && !keys.size) return clearInput();
      if (!keyDeadline) {
        keyDeadline = performance.now() + FIRST_KEY_LIMIT;
        pendingTimer = setTimeout(expireInput, FIRST_KEY_LIMIT);
      }
    }
    if (held === key) return;
    clearInterval(timer);
    held = key;
    controls.forEach((b) => b.classList.toggle("pressed", b.dataset.key === held));
    if (connected) startPulses();
  }
  controls.forEach((b) => {
    b.oncontextmenu = (e) => e.preventDefault();
    b.onpointerdown = (e) => {
      if (!e.isPrimary || e.button !== 0 || pointer !== null || keys.size || b.disabled || !canInput()) return;
      e.preventDefault();
      b.setPointerCapture(e.pointerId);
      pointer = e.pointerId;
      move(b.dataset.key);
    };
    b.onpointercancel =
      b.onlostpointercapture =
      b.onpointerup =
        (e) => {
          if (releasePointer === e.pointerId) {
            releasePointer = null;
            renderManual();
            return;
          }
          if (pointer === e.pointerId) {
            pointer = null;
            move("");
          }
        };
  });
  const directions = new Set(["KeyW","KeyA","KeyS","KeyD","ArrowUp","ArrowLeft","ArrowDown","ArrowRight"]);
  function steering() {
    const forward = keys.has("KeyW") || keys.has("ArrowUp"), reverse = keys.has("KeyS") || keys.has("ArrowDown");
    const left = keys.has("KeyA") || keys.has("ArrowLeft"), right = keys.has("KeyD") || keys.has("ArrowRight");
    const direction = forward === reverse ? "" : forward ? "w" : "s";
    const turn = left === right ? "" : left ? "a" : "d";
    move(direction ? direction + turn : "");
  }
  function keyboard(e) {
    if (e.type === "keyup" && releaseKeys.delete(e.code)) {
      renderManual();
      return;
    }
    // Editable Wi-Fi fields must not steer the car or interpret a space as
    // a stop request. Retain emergency stop if control changed in another tab.
    if ($("deviceDialog").open) {
      if (!state?.armed && !state?.task.active && !token && !pendingClaim) return;
      $("deviceDialog").close();
    }
    if (e.code === "Space" && (state?.armed || state?.task.active || token || pendingClaim || transitioning ||
      (state?.autonomous && !$("dialog").open))) {
      e.preventDefault();
      if (!e.repeat && e.type === "keydown") $("stop").click();
      return;
    }
    if ($("preflightDialog").open) return;
    if (e.key === "Escape" && e.type === "keydown") {
      if (picking) setPicking(false);
      document.querySelector(".expanded")?.classList.remove("expanded");
      if (token || pendingClaim) drop();
      return;
    }
    if ((!token && !pendingClaim) || pointer !== null) return;
    if (e.type === "keydown" && (e.metaKey || e.ctrlKey || e.altKey)) {
      if (keys.size) drop();
      return;
    }
    if (!directions.has(e.code)) return;
    if (e.type === "keydown") {
      if (e.repeat) {
        if (keys.has(e.code) || releaseKeys.has(e.code)) e.preventDefault();
        return;
      }
      if (!canInput()) return;
      if (e.target.type === "range" && e.code.startsWith("Arrow")) return;
      keys.add(e.code);
    } else if (!keys.delete(e.code)) return;
    e.preventDefault();
    steering();
  }
  window.addEventListener("keydown", keyboard);
  window.addEventListener("keyup", keyboard);
  window.addEventListener("blur", () => drop());
  window.addEventListener("pagehide", () => drop());
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) drop();
  });
  function setPicking(on) {
    picking = on;
    seedDrag = null;
    $("seedArrow").hidden = true;
    $("pickHint").hidden = !on;
    scope.classList.toggle("picking", on);
    $("pick").setAttribute("aria-pressed", on);
    if (on) text("pickHint", (state.map.mode === "live" ? "固定当前图 · " : "") + "按住车位向车头拖动 · Esc 取消");
  }
  function loadMap(mode, extra = {}) {
    setPicking(false);
    return choose("map", {mode, ...extra});
  }
  $("mapChoice").onchange = (e) => {
    if (e.target.value !== "import") return loadMap(e.target.value);
    e.target.value = state.map.mode;
    $("mapFiles").value = "";
    $("mapFiles").click();
  };
  $("mapFiles").onchange = async (e) => {
    const files = [...e.target.files];
    const meta = files.find(f => /[.]ya?ml$/i.test(f.name));
    const grid = files.find(f => /[.](pgm|png)$/i.test(f.name));
    if (!meta || !grid || files.length !== 2) return notify("请同时选择一份 YAML 和对应的 PGM 或 PNG");
    if (meta.size > 8192 || grid.size > 4194304) return notify("YAML 最多 8 KiB，图片最多 4 MiB");
    try {
      const yaml = await meta.text(), bytes = new Uint8Array(await grid.arrayBuffer());
      let raw = "";
      for (let i = 0; i < bytes.length; i += 8192) raw += String.fromCharCode(...bytes.subarray(i, i+8192));
      await loadMap("custom", { name:meta.name, yaml, image:btoa(raw) });
    } catch { notify("文件读取失败"); }
  };
  $("resetStart").onclick = () => state.task.preparing && !state.autonomous ? choose("task_reset") : loadMap("race");
  $("pick").onclick = () => setPicking(!picking);
  $("relocate").onclick = () => {
    setPicking(false);
    if (state.map.running) return choose("relocate_stop");
    if (state.map.mode === "blank") return loadMap("blank");
    choose("relocate");
  };
  function ground(x, y, basis) {
    const rect = scope.getBoundingClientRect();
    const [w, h] = size(rect.width, rect.height);
    const u = 0.5 + (x - rect.left - rect.width / 2) / w;
    const v = 0.5 + (y - rect.top - rect.height / 2) / h;
    return [0, 1].map(i => basis[i] + (basis[i+2]-basis[i])*u + (basis[i+4]-basis[i])*v);
  }
  function camera(mode, a = 0, b = 0) {
    if (!bitmap || !state.image) return;
    post("camera", { mode, a, b }).catch((e) => notify(e.message));
  }
  $("view").onclick = () => camera("home");
  $("fitMap").onclick = () => camera("fit");
  $("plus").onclick = () => camera("zoom", 1.25);
  $("minus").onclick = () => camera("zoom", 0.8);
  let drag, wheelTimer, wheel = 0;
  scope.addEventListener("wheel", (event) => {
    if (!bitmap || event.ctrlKey) return;
    event.preventDefault();
    wheel += event.deltaY;
    if (wheelTimer) return;
    wheelTimer = setTimeout(() => {
      if (wheel) camera("zoom", wheel < 0 ? 1.18 : 1 / 1.18);
      wheelTimer = wheel = 0;
    }, 80);
  }, { passive: false });
  scope.onpointerdown = (e) => {
    if (!bitmap || !e.isPrimary || e.button !== 0) return;
    scope.setPointerCapture(e.pointerId);
    if (picking && imageMap?.basis) {
      seedDrag = { x:e.clientX, y:e.clientY, id:e.pointerId, map:imageMap };
      return;
    }
    drag = { x: e.clientX, y: e.clientY, id: e.pointerId, time: 0 };
  };
  scope.onpointermove = scope.onpointerup = (e) => {
    if (bitmap && seedDrag?.id === e.pointerId) {
      const { x, y, map } = seedDrag, dx = e.clientX-x, dy = e.clientY-y;
      const rect = scope.getBoundingClientRect(), len = Math.hypot(dx,dy);
      $("seedArrow").hidden = false;
      Object.assign($("seedArrow").style, { left:x-rect.left+"px", top:y-rect.top+"px", width:len+"px", transform:"rotate("+Math.atan2(dy,dx)+"rad)" });
      if (e.type !== "pointerup") return;
      $("seedArrow").hidden = true;
      if (len < 12) return notify("请拖动箭头指定车头朝向");
      if (map.id !== state.map.id || map.attempt !== state.map.attempt) return setPicking(false);
      const [a,b]=ground(x,y,map.basis), [c,d]=ground(e.clientX,e.clientY,map.basis);
      setPicking(false);
      choose("relocate", { pose:[a,b,Math.atan2(d-b,c-a)] });
      return;
    }
    if (!bitmap || e.pointerId !== drag?.id) return;
    if (e.type === "pointermove" && performance.now() - drag.time < 85) return;
    const [w, h] = size(scope.clientWidth, scope.clientHeight);
    const dx = (e.clientX - drag.x) / w, dy = (e.clientY - drag.y) / h;
    if (dx || dy) camera("pan", dx, dy);
    drag = { x: e.clientX, y: e.clientY, id: e.pointerId, time: performance.now() };
  };
  scope.onlostpointercapture = () => { drag = seedDrag = null; $("seedArrow").hidden = true; };
  for (const [id, el] of [
    ["expand", $("main")],
    ["mapExpand", document.querySelector(".map")],
  ]) {
    $(id).onclick = async () => {
      if (token) drop();
      if (document.fullscreenElement) return document.exitFullscreen();
      if (el.classList.contains("expanded")) return el.classList.remove("expanded");
      try {
        await el.requestFullscreen();
      } catch {
        el.classList.add("expanded");
      }
    };
  }
  new ResizeObserver(draw).observe($("scope"));
  new ResizeObserver(drawTrack).observe($("map"));
  fetch("/api/race/course")
    .then((r) => r.json())
    .then((p) => {
      plan = p;
      for (const [i, name] of plan.stages.entries()) {
        const el = document.createElement("li"),
          n = document.createElement("b");
        n.textContent = i + 1;
        el.dataset.stage = name;
        el.append(n, name);
        $("stages").append(el);
      }
      drawTrack();
    })
    .catch(() => notify("期末赛道图读取失败"));
  function unavailable() {
    if (token || pendingClaim) {
      mark("status", "观测延迟", "warn");
      return;
    }
    if (!state) return text("empty", "本机服务未连接，重试中");
    if (state.autonomous && $("dialog").open) $("dialog").close();
    const elapsed = (performance.now() - latest) / 1000;
    latest = performance.now();
    state = {
      ...state,
      sample: null,
      display: null,
      scanAge: state.scanAge == null ? null : state.scanAge + elapsed,
      image: performance.now() - decodedAt < 2000 ? state.image : null,
      renderer: "本机服务未连接，重试中",
      location: null,
      message: "本机服务未连接",
      ...(state.autonomous ? {
        mode:"unknown", vehicleOnline:false, task:{state:"UNKNOWN", detail:"本机服务失联，自动任务可能仍在运行，请现场核实"},
      } : {}),
      preflight:null,
      armed: false,
      blocked: "等待重连",
    };
    render();
  }
  async function watch() {
    if (!document.hidden) {
      const baseline = state, watchedClaim = claim, session = token, watchedOwner = owner, started = performance.now();
      try {
        const reply = await post("watch", {owner:watchedOwner});
        // A setup response can overtake a watch that started before the change.
        if (watchedClaim === claim && session === token && (state === baseline || reply.revision > state.revision ||
          (reply.revision === state.revision && reply.frame >= state.frame))) {
          if (reply.frame < state?.frame || reply.revision !== state?.revision) {
            imageId = null;
          }
          if (reply.autonomous && !reply.vehicleOnline && $("dialog").open) $("dialog").close();
          if (reply.autonomous && reply.vehicleOnline && reply.mode === "auto" &&
              (state?.mode === "unknown" || !state)) notify("已同步车端正在执行的任务，未重复发车");
          state = reply;
          latest = started;
          if (owner && owner === watchedOwner && !reply.autoOwned) owner = undefined;
          render();
        }
      } catch {
        if (watchedClaim === claim && session === token) unavailable();
      }
    }
    setTimeout(watch, document.hidden ? 600 : 100);
  }
  const devices = window.attachDeviceBar?.(() => Boolean(
    state && !token && !pendingClaim && !stopping && !transitioning && !state.armed &&
    !state.intervening && !state.task.active && !state.sample?.driving &&
    ["manual","unknown"].includes(state.mode) && state.survey.state !== "mapping" &&
    ["idle","saved","error"].includes(state.recording.state)
  ));
  watch();
})();
