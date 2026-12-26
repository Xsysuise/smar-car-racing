"use strict";
(() => {
  const $ = (id) => document.getElementById(id),
    text = (id, v) => ($(id).textContent = v);
  const all = (s) => [...document.querySelectorAll(s)];
  const fmt = (v, k = 2) => (Number.isFinite(v) ? (Math.abs(v) < 0.5 * 10 ** -k ? 0 : v).toFixed(k) : "—");
  let state,
    plan,
    token,
    serial = 0,
    latest = 0,
    imageProfile, imageMap, picking = false, seedDrag, lastNote = "",
    decodedAt = 0,
    bitmap,
    imageId,
    unstableUntil = 0,
    loading = false;
  let held = "",
    pointer = null,
    keys = new Set(),
    timer,
    flash,
    claim = 0, pendingClaim = 0,
    armFrame = 0;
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
      signal: keepalive ? undefined : AbortSignal.timeout(action === "watch" ? 500 : action === "map" ? 9000 : 1500),
    });
    const ans = await resp.json();
    if (!resp.ok) throw Error(ans.error || "操作失败");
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
      legs = plan.routes[bay];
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
    for (const [label, u, v, color] of [
      ["起终点", 178, 48, blue],
      ["装货", 237, 114],
      ["坡道", 173, 201],
      ["卸货", 114, 142],
      ["A", 114, 91.5, bay === "A" ? amber : null],
      ["B", 114, 78.5, bay === "B" ? amber : null],
    ]) {
      c.fillStyle = color || "#b1cadd";
      c.fillText(label, ...xy([u, v]));
    }
    const estimate = loc?.pose || (state?.map?.mode === "race" && state.map.pose);
    if (estimate) {
      if (!loc?.pose) c.globalAlpha = 0.63;
      const [x, y, yaw] = estimate,
        [a, b] = xy([(x + 10) / 0.05 - 0.5, 383.5 - (y + 10) / 0.05]);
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
    const seen = bitmap && performance.now() - decodedAt < 1600;
    const age = state.scanAge;
    const delayed = age > 0.75;
    const lost = age > 2;
    if (delayed) unstableUntil = performance.now() + 1400;
    const uneven = performance.now() < unstableUntil;
    const waiting = age == null || !state.beams;
    mark("scanStatus",
      !seen ? "视口未就绪" : lost ? "扫描中断" : waiting ? "等待扫描" : uneven ? "间隔波动" : "实时扫描",
      !seen || waiting ? "warn" : lost ? "lost" : uneven ? "warn" : "good");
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
    const labels = {done:"定位完成 · 里程计推算",timeout:"定位超时 · 已停止",cancelled:"定位已停止 · 里程计推算",
      failed:"定位失败 · 请重试",interrupted:"上次定位已中断",mapping:"GMapping 建图",loading:"加载中",live:frame === "map" ? "车端定位" : "里程计",
      matched:m.purpose==="tracking" ? "AMCL 跟踪中" : "起点已匹配 · 等待确认",
      weak:"匹配不足", pick:"请指定位姿", odom:"相对里程计", seeding:"定位中"};
    $("match").title = m.running ? "本机 AMCL 匹配中，百分比为激光端点吻合率" :
      m.state === "done" ? "AMCL 已退出，百分比为结束时的吻合率。当前位置由里程计推算" : "";
    const countdown = m.running && m.remaining != null ? " · 剩余 " + m.remaining + " s" : "";
    text("match", (labels[m.state] || "等待定位") + countdown + (m.quality != null ? " · " + m.quality + "%" : ""));
    $("match").className = ["matched","done"].includes(m.state) ? "good" :
      ["weak","pick","seeding","timeout","failed","interrupted"].includes(m.state) ? "warn" : "";
    const notes = {no_map:"尚无车端地图",no_pose:"请先在地图上指定位姿",occupied:"起点落在障碍物或未知区域，请重新指定"};
    if (m.note && m.note !== lastNote) notify(notes[m.note] || m.note);
    lastNote = m.note || "";
    $("mapChoice").value = m.mode;
    $("mapChoice").disabled = state.armed;
    text("customName", m.name || "自选地图");
    $("mapChoice").title = m.name || "加载地图";
    $("fitMap").hidden = !m.extent;
    $("resetStart").hidden = m.mode !== "race";
    $("resetStart").disabled = state.armed || !seen;
    $("pick").disabled = state.armed || !seen || !m.basis;
    const matching = m.running && m.purpose !== "tracking";
    $("relocate").disabled = state.armed || (!matching && (!seen || m.state === "pick" || (live && !state.sample?.grid)));
    $("relocate").classList.toggle("matching", !!matching);
    $("relocate").title = matching ? "结束本机 AMCL，保留当前地图和里程计观察" :
      m.mode === "blank" ? "以当前位置为里程计原点" : "从当前位姿匹配一次，12 秒内未匹配会自动停止";
    text("relocate", matching ? "停止定位" : m.mode === "blank" ? "里程归零" : "重定位");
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
    $("profile").disabled = state.armed;
    mark("status", f ? "实车在线" : "未连接", f ? "good" : "warn");
    text("speed", fmt(f?.v));
    text("turn", fmt(f?.w));
    text("hz", fmt(f?.hz, 1));
    text("age", f?.scan_age < 60 ? Math.round(f.scan_age * 1000) : "—");
    $("age").classList.toggle("warn", !f?.scan);
    const target = leg?.target, mapped = f?.mapped;
    text("distance", fmt(state.task.active ? (target && mapped ?
      Math.hypot((target[0]+0.5)*0.05-10-mapped[0],(383.5-target[1])*0.05-10-mapped[1]) : null) : loc?.distance));
    text("task", state.task.preparing ? "起点定位" : leg?.name || (loc?.pose ? loc.info : race ? "等待匹配" : different ? "未对齐赛道" : "等待赛道定位"));
    all("#stages li").forEach((li) => {
      li.classList.toggle("current", li.dataset.stage === leg?.stage);
      if (li.dataset.stage === leg?.stage) li.setAttribute("aria-current", "step");
      else li.removeAttribute("aria-current");
    });
    bays.forEach((b) => {
      b.setAttribute("aria-pressed", b.dataset.bay === state.bay);
      b.disabled = state.armed || !f;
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
    $("align").disabled = state.armed;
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
    if (token && !state.armed && state.frame >= armFrame) drop(false);
    const mine = !!token && state.armed;
    viewportStatus();
    const current = bitmap && performance.now() - decodedAt < 600;
    const waitingForScan = state.profile === "shared" && f?.route === "shared" && f?.odom &&
      f?.scan_age < 2 && ["等待 RViz 实时扫描","等待新鲜扫描、安装变换和里程计"].includes(state.blocked);
    $("arm").disabled = !!pendingClaim || (state.armed && !mine) || (!mine && !state.task.active && (!current || (!!state.blocked && !waitingForScan)));
    $("stop").disabled = !pendingClaim && !state.armed && !token && !state.task.active;
    mark(
      "authority",
      mine ? (state.blocked ? "已暂停" : f?.connected ? "已接管" : "等待底盘") : state.armed ? "其他页面已接管" : "只读观察",
      state.armed ? "warn" : "",
    );
    text("arm", pendingClaim ? "等待交接" : mine ? "退出手动控制" : "手动控制");
    text("route", f?.route === "shared" ? "共享遥控 · 需确认交接" : f?.route === "team" ? "本组遥控 · 独立 ROS" : "");
    text("hint", state.task.active ? "手动控制将先结束本轮任务" : state.blocked || (mine ? "按住行驶，松开停车 · "+fmt(+$("linear").value)+" m/s" : "在下方选择手动控制后可使用方向键"));
    operations(mine);
    controls.forEach((b) => (b.disabled = !mine || !f?.connected || !!state.blocked || !current));
    drawTrack();
    picture();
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
  function operations(mine) {
    const t = state.task, r = state.recording, s = state.survey;
    const mapping = s.state === "mapping", driving = t.active && !t.preparing;
    const busy = t.active || mapping;
    if (busy) {
      $("profile").disabled = $("mapChoice").disabled = $("align").disabled = true;
      bays.forEach(b => b.disabled = true);
      if (!t.preparing) $("relocate").disabled = $("pick").disabled = $("resetStart").disabled = true;
    }
    text("phaseLabel",t.active ? "任务执行阶段" : "赛道阶段估计");
    const label = {IDLE:"待命",LOCALIZING:"起点定位",BLOCKED:"未放行",STOPPING:"停车核验",ABORTED:"已取消",
      UNCONFIRMED:"核查停车",FAILED:"失败",FINISHED:"已完成"}[t.state] || "执行中";
    flag("taskFlag",label,["UNCONFIRMED","BLOCKED","FAILED"].includes(t.state) ? "warn" : t.active ? "good" : "");
    const retry = retryLocalization();
    details("taskDetail",t.state==="LOCALIZING" ? (retry ? "定位已结束，请重新定位并核对起点" :
      state.map.state==="matched" ? "已匹配，请核对起点和车头方向" : "正在起点定位，可在 RViz 指定位姿") :
      t.detail || "加载期末图，确认起点定位后执行 " + state.bay + " 库路线");
    text("begin",driving ? "停止任务" : retry ? "重新定位起点" : t.preparing ? "结束定位并启动" : "开始任务");
    $("begin").disabled = mapping || state.armed || t.state==="STOPPING" || !!pendingClaim;
    $("abortTask").hidden = !t.preparing;
    flag("driveFlag",mine ? "已接管" : pendingClaim ? "交接中" : "未接管",mine ? "good" : "");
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
    $("survey").disabled = t.active || state.armed || !!pendingClaim;
    $("discard").hidden = !mapping;
    $("discard").disabled = state.armed;
    details("surveyDetail",mapping ? state.armed ? "请先退出手动控制，再保存地图" : state.map.note || (state.map.updates ? "地图已更新 "+state.map.updates+" 次，可手动驾驶探索" : "等待首张激光栅格图") :
      s.file ? "run/maps/"+s.file : "从空白图开始，手动探索后保存到 run/maps");
  }
  function retryLocalization() {
    return state.task.preparing && (state.task.state === "BLOCKED" ||
      ["timeout","failed","cancelled","interrupted"].includes(state.map.state));
  }
  $("begin").onclick = async () => {
    setPicking(false);
    const t = state.task, revision = state.revision;
    if (!t.active) return choose("task_start");
    if (!t.preparing) return $("stop").click();
    if (retryLocalization()) return choose("task_reset");
    if (await ask("结束定位并启动任务", "目标为 "+state.bay+" 库。检查通过后小车会立即行驶，请确认起点和车头方向正确、赛道已清空，并已取得控制权。","确认并检查"))
      await choose("task_launch",{confirm:true,revision});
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
  for (const id of ["linear","angular"]) $(id).oninput = () => {
    text(id+"Value",fmt(+$(id).value)+(id==="linear"?" m/s":" rad/s"));
  };
  async function choose(action, extra = {}) {
    try {
      state = await post(action, extra);
      render();
    } catch (e) {
      notify(e.message);
    }
  }
  $("profile").onchange = (e) => choose("profile", { profile: e.target.value });
  bays.forEach((b) => (b.onclick = () => choose("bay", { bay: b.dataset.bay })));
  $("align").onclick = async () => {
    if (state.location?.source === "DR") return choose("clear");
    if (!state.location?.canAlign || state.map.mode !== "live") return loadMap("race");
    const revision = state.revision;
    if (
      await ask(
        "对齐期末赛道起点",
        "仅当小车已停在起点且车头沿图中起点的路线朝下时确认。本机将由此推算位置，误差会随行驶累积。此操作不会改变车端定位。",
        "确认在起点",
      )
    )
      choose("align", { confirm: true, revision });
  };
  function drop(send = true) {
    const active = !!token;
    token = null;
    claim++;
    pendingClaim = 0;
    held = "";
    pointer = null;
    keys.clear();
    clearInterval(timer);
    controls.forEach((b) => {
      b.classList.remove("pressed");
      b.disabled = true;
    });
    if (send && active) post("stop", {}, true).catch(() => notify("未确认停止，请检查车辆"));
  }
  $("arm").onclick = async () => {
    setPicking(false);
    if (token) return drop();
    if (state.task.active) {
      try {
        await post("stop");
        const until = performance.now()+4500;
        while (state.task.active && performance.now()<until) await new Promise(resolve=>setTimeout(resolve,80));
        if (state.task.active || state.task.state==="UNCONFIRMED") return notify("尚未确认停车，请现场核实");
      } catch(e) {return notify(e.message);}
    }
    const profile = state.profile,
      revision = state.revision;
    if (
      !(await ask(
        "接管实车遥控",
        "当前来源为" +
          (profile === "shared" ? "共享 ROS 11311，将复用车端现有遥控接口" : "本组 ROS 11321") +
          "。请确认已完成交接、其他控制器已停止、周围安全且可立即现场停车。按住方向键会移动实车，松开停车，空格解除接管。",
        "已交接，接管",
      ))
    )
      return;
    const id = ++claim;
    try {
      pendingClaim = id;
      const deadline = performance.now() + 1800;
      while (state.blocked && performance.now() < deadline &&
             ["等待 RViz 实时扫描","等待新鲜扫描、安装变换和里程计"].includes(state.blocked)) {
        if (id !== claim || document.hidden || !document.hasFocus()) return;
        await new Promise(resolve => setTimeout(resolve, 60));
      }
      if (id !== claim || document.hidden || !document.hasFocus()) return;
      if (state.blocked || !bitmap || performance.now()-decodedAt>600) throw Error(state.blocked || "等待实时画面，请重试");
      const ans = await post("arm", { confirm: profile, handover: profile === "shared", revision });
      if (id !== claim || document.hidden || !document.hasFocus()) {
        await post("stop");
        return;
      }
      token = ans.token;
      armFrame = state.frame + 1;
    } catch (e) {
      notify(e.message);
    } finally {
      if (pendingClaim === id) pendingClaim = 0;
    }
  };
  $("stop").onclick = () => {
    if (token || pendingClaim) drop();
    else post("stop").catch(() => notify("未确认停止，请检查车辆"));
  };
  function pulse() {
    if (
      !token ||
      !state.armed ||
      performance.now() - latest > 260 ||
      !bitmap || performance.now() - decodedAt > 600 ||
      document.hidden ||
      !document.hasFocus()
    ) {
      drop();
      return;
    }
    const key = held,
      n = ++serial;
    post("drive", { token, n, key, frame: state.frame, linear:+$("linear").value,angular:+$("angular").value }).catch((e) => {
      if (n === serial && token) {
        drop();
        notify(e.message);
      }
    });
  }
  function move(key) {
    if (!token || !state.sample?.connected || !state.armed || held === key) return;
    clearInterval(timer);
    held = key;
    pulse();
    controls.forEach((b) => b.classList.toggle("pressed", b.dataset.key === held));
    if (held) timer = setInterval(pulse, 85);
  }
  controls.forEach((b) => {
    b.oncontextmenu = (e) => e.preventDefault();
    b.onpointerdown = (e) => {
      if (!e.isPrimary || e.button !== 0 || pointer !== null || keys.size || b.disabled) return;
      e.preventDefault();
      b.setPointerCapture(e.pointerId);
      pointer = e.pointerId;
      move(b.dataset.key);
    };
    b.onpointercancel =
      b.onlostpointercapture =
      b.onpointerup =
        (e) => {
          if (pointer === e.pointerId) {
            pointer = null;
            move("");
          }
        };
  });
  function steering() {
    const direction = keys.has("w") === keys.has("s") ? "" : keys.has("w") ? "w" : "s";
    const turn = keys.has("a") === keys.has("d") ? "" : keys.has("a") ? "a" : "d";
    move(direction ? direction + turn : "");
  }
  function keyboard(e) {
    if (e.code === "Space" && (state?.armed || state?.task.active || token || pendingClaim)) {
      e.preventDefault();
      if (!e.repeat && e.type === "keydown") $("stop").click();
      return;
    }
    if (e.key === "Escape") {
      if (picking) setPicking(false);
      document.querySelector(".expanded")?.classList.remove("expanded");
      if (token) drop();
      return;
    }
    if (!token || pointer !== null || e.repeat || (e.target.type==="range" && e.code.startsWith("Arrow") && e.type==="keydown")) return;
    if (e.type === "keydown" && (e.metaKey || e.ctrlKey || e.altKey)) {
      drop();
      return;
    }
    const key = {
      KeyW: "w",
      KeyS: "s",
      KeyA: "a",
      KeyD: "d",
      ArrowUp: "w",
      ArrowDown: "s",
      ArrowLeft: "a",
      ArrowRight: "d",
    }[e.code];
    if (!key) return;
    e.preventDefault();
    if (e.type === "keydown") keys.add(key);
    else keys.delete(key);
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
  $("resetStart").onclick = () => state.task.preparing ? choose("task_reset") : loadMap("race");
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
    drop();
    if (!state) return text("empty", "本机服务未连接，重试中");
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
      armed: false,
      blocked: "等待重连",
    };
    render();
  }
  async function watch() {
    if (!document.hidden) {
      try {
        const reply = await post("watch");
        if (!state || !state.sample || reply.revision >= state.revision || reply.frame < state.frame) {
          if (reply.frame < state?.frame || reply.revision !== state?.revision) {
            imageId = null;
          }
          state = reply;
          latest = performance.now();
          render();
        }
      } catch {
        unavailable();
      }
    }
    setTimeout(watch, document.hidden ? 600 : 100);
  }
  watch();
})();
