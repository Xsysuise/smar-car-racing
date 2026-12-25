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
    zoom = 1,
    onlyWeb = false,
    bitmap,
    imageId,
    unstableUntil = 0,
    loading = false;
  let held = "",
    pointer = null,
    keys = new Set(),
    timer,
    flash,
    claim = 0,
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
      signal: keepalive ? undefined : AbortSignal.timeout(action === "watch" ? 500 : 1500),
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
      const active = loc?.index === i,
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
      ["装货", 237, 126],
      ["坡道", 173, 201],
      ["卸货", 114, 146],
      ["A", 114, 91.5, bay === "A" ? amber : null],
      ["B", 114, 78.5, bay === "B" ? amber : null],
    ]) {
      c.fillStyle = color || "#b1cadd";
      c.fillText(label, ...xy([u, v]));
    }
    if (loc?.pose) {
      const [x, y, yaw] = loc.pose,
        [a, b] = xy([(x + 10) / 0.05 - 0.5, 383.5 - (y + 10) / 0.05]);
      if (a > 0 && b > 0 && a < w && b < h) arrow(c, a, b, Math.min(scale * 5.7, 15), Math.PI - yaw);
      else {
        c.fillStyle = amber;
        c.fillText("车辆在图外", w / 2, h - 13);
      }
    }
  }
  function visibleScan() {
    return state?.display?.scan ?? state?.sample?.scan;
  }
  function draw() {
    const { c, w, h } = surface($("scope"));
    if (!w || !h) return;
    const scan = visibleScan(),
      native = !!(scan && state.image && imageId === state.image && bitmap && !onlyWeb);
    const meter = Math.max(w / 11.2, h / 6.38) * zoom;
    c.translate(w / 2, h / 2);
    if (native) {
      c.drawImage(bitmap, -5.6 * meter, -3.19 * meter, 11.2 * meter, 6.38 * meter);
    } else {
      for (let j = -16; j <= 16; j++) {
        const t = (j * meter) / 2;
        line(
          c,
          [
            [t, -h / 2],
            [t, h / 2],
          ],
          j ? "#172c3d" : "#295065",
        );
        line(
          c,
          [
            [-w / 2, t],
            [w / 2, t],
          ],
          j ? "#172c3d" : "#295065",
        );
      }
      for (let i = 1; i < 8; i++) {
        c.beginPath();
        c.arc(0, 0, i * meter, 0, Math.PI * 2);
        c.strokeStyle = "#29495c";
        c.stroke();
      }
      if (scan?.mount) {
        const pos = state.display ? state.display.pose : state.location?.pose;
        if (pos && plan) {
          const [x, y, yaw] = pos,
            s = Math.sin(yaw),
            t = Math.cos(yaw);
          c.fillStyle = "#598ec3";
          for (const [u, v] of plan.walls) {
            const dx = (u + 0.5) * 0.05 - 10 - x,
              dy = (383.5 - v) * 0.05 - 10 - y;
            c.fillRect(
              (dx * s - dy * t - 0.025) * meter,
              (-dx * t - dy * s - 0.025) * meter,
              meter * 0.05,
              meter * 0.05,
            );
          }
        }
        c.strokeStyle = amber;
        c.lineWidth = 2;
        c.strokeRect(-0.15 * meter, -0.3 * meter, 0.3 * meter, 0.6 * meter);
        arrow(c, 0, 0, meter * 0.13, 0);
      }
      if (scan) {
        const [x, y, yaw] = scan.mount || [0, 0, 0];
        c.fillStyle = mint;
        scan.mm.forEach((mm, i) => {
          if (!mm) return;
          const a = scan.angle + scan.step * i + yaw,
            d = mm / 1000;
          c.fillRect(-(y + d * Math.sin(a)) * meter - 1.5, -(x + d * Math.cos(a)) * meter - 1.5, 3, 3);
        });
      }
    }
    c.fillStyle = "#829bb0";
    c.font = "11px monospace";
    c.textAlign = "center";
    for (let n = 1; n <= 5; n++) if (n * meter < w / 2 - 25) c.fillText(n + " m", n * meter, -7);
    const display = state?.display;
    const age = native ? display?.imageAge : display?.age;
    const frozen = display?.status === "lost" || age > 2;
    if (display?.status === "delayed" || age > 0.75) unstableUntil=performance.now()+1400;
    const uneven = performance.now()<unstableUntil;
    text("renderer", native ? "RViz" : scan ? "Web" : "等待数据");
    mark(
      "scanStatus",
      !scan ? "等待扫描" : frozen ? "画面冻结" : uneven ? "间隔波动" : "实时扫描",
      frozen ? "lost" : !scan || uneven ? "warn" : "good",
    );
    text("frameAge",Number.isFinite(age)?fmt(age,2)+" s":"");
    $("frameAge").classList.toggle("warn", age>.75);
    $("scope").classList.toggle("frozen", !!frozen);
    $("wallLabel").hidden = !scan?.mount || !(display ? display.pose : state?.location?.pose);
    $("bodyLabel").hidden = $("front").hidden = !scan?.mount;
    const status = !scan
      ? state?.message || "等待第一帧有效扫描"
      : frozen
        ? (state.message || "扫描中断") + " · 显示最后一帧"
        : !scan.mount
          ? "雷达坐标系 · 缺少车体变换"
          : "";
    $("empty").hidden = !status;
    text("empty", status);
  }
  async function picture() {
    const id = state?.image;
    if (!id || id === imageId || loading || onlyWeb || !state.sample) return;
    loading = true;
    try {
      const r = await fetch("/api/live/rviz.jpg?id=" + id, { signal: AbortSignal.timeout(900) });
      if (r.status !== 200) return draw();
      const next = await createImageBitmap(await r.blob());
      if (state?.image !== id) {
        next.close();
        return;
      }
      bitmap?.close();
      bitmap = next;
      imageId = id;
      draw();
    } catch {
      draw();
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
      scan = visibleScan(),
      leg = plan?.routes[state.bay]?.[loc?.index];
    $("profile").value = state.profile;
    $("profile").disabled = state.armed;
    mark("status", f ? "实车在线" : "未连接", f ? "good" : "warn");
    text("beam", scan ? scan.mm.filter(Boolean).length + " 点" : "—");
    text("speed", fmt(f?.v));
    text("turn", fmt(f?.w));
    text("hz", fmt(f?.hz, 1));
    text("age", f?.scan_age < 60 ? Math.round(f.scan_age * 1000) : "—");
    $("age").classList.toggle("warn", !f?.scan);
    text("distance", fmt(loc?.distance));
    text("task", leg?.name || (loc?.pose ? loc.info : "等待定位"));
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
    text("position", dr ? "里程计推算" : xy ? loc.source + " 定位" : "未定位");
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
        : loc?.info || "等待地图定位",
    );
    text("align", dr ? "清除对齐" : "起点对齐");
    $("align").disabled = state.armed || (!dr && !loc?.canAlign);
    text(
      "info",
      state.message ||
        [
          dr
            ? "起点对齐后按里程计推算，位置可能漂移"
            : xy
              ? "期末地图已匹配"
              : "未对齐期末地图，暂停阶段估计",
          f?.odom ? "里程计 (" + fmt(f.odom[0]) + ", " + fmt(f.odom[1]) + ") m" : "无里程计",
          xy ? loc.info : null,
          onlyWeb ? null : state.renderer,
        ]
          .filter(Boolean)
          .join("  ·  "),
    );
    if (token && !state.armed && state.frame >= armFrame) drop(false);
    const mine = !!token && state.armed;
    $("arm").disabled = !!state.blocked || state.armed;
    $("stop").disabled = !state.armed && !token;
    mark(
      "authority",
      mine ? (f?.connected ? "已接管" : "等待底盘") : state.armed ? "其他页面已接管" : "只读观察",
      state.armed ? "warn" : "",
    );
    text("arm", mine ? "已接管" : "接管实车");
    text("hint", state.blocked || "按住行驶，松开停车 · 0.10 m/s");
    controls.forEach((b) => (b.disabled = !mine || !f?.connected));
    drawTrack();
    // Keep the current RViz image during the local JPEG fetch.
    if (!state.sample || !state.image || !bitmap || onlyWeb || imageId === state.image) draw();
    picture();
  }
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
    const profile = state.profile,
      revision = state.revision;
    if (
      !(await ask(
        "接管实车遥控",
        "当前来源为" +
          (profile === "shared" ? "共享 ROS 11311" : "本组 ROS 11321") +
          "。请确认已完成交接、其他控制器已停止、周围安全且可立即现场停车。按住方向键会移动实车，松开停车，空格解除接管。",
        "已交接，接管",
      ))
    )
      return;
    const id = ++claim;
    try {
      const ans = await post("arm", { confirm: profile, revision });
      if (id !== claim || document.hidden || !document.hasFocus()) {
        await post("stop");
        return;
      }
      token = ans.token;
      armFrame = state.frame + 1;
    } catch (e) {
      notify(e.message);
    }
  };
  $("stop").onclick = () => {
    if (token) drop();
    else post("stop").catch(() => notify("未确认停止，请检查车辆"));
  };
  function pulse() {
    if (
      !token ||
      !state.armed ||
      performance.now() - latest > 260 ||
      document.hidden ||
      !document.hasFocus()
    ) {
      drop();
      return;
    }
    const key = held,
      n = ++serial;
    post("drive", { token, n, key, frame: state.frame }).catch((e) => {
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
    if (e.code === "Space" && (state?.armed || token)) {
      e.preventDefault();
      if (!e.repeat && e.type === "keydown") $("stop").click();
      return;
    }
    if (e.key === "Escape") {
      document.querySelector(".expanded")?.classList.remove("expanded");
      if (token) drop();
      return;
    }
    if (!token || pointer !== null || e.repeat) return;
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
  function setZoom(x) {
    zoom = Math.max(1, Math.min(3, x));
    text("center", zoom + "×");
    $("plus").disabled = zoom === 3;
    $("minus").disabled = zoom === 1;
    draw();
  }
  $("plus").onclick = () => setZoom(zoom + 0.5);
  $("minus").onclick = () => setZoom(zoom - 0.5);
  $("center").onclick = () => setZoom(1);
  $("view").onclick = () => {
    onlyWeb = !onlyWeb;
    text("view", onlyWeb ? "切回 RViz" : "网页视图");
    draw();
    picture();
  };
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
  setZoom(1);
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
    const prior = state.display;
    const scan = visibleScan();
    const age = prior ? prior.age + elapsed : Infinity;
    latest = performance.now();
    const display =
      scan && age <= 12
        ? { ...prior, scan, age, imageAge: (prior.imageAge ?? prior.age) + elapsed, status: "lost" }
        : null;
    state = {
      ...state,
      sample: null,
      display,
      image: display ? state.image : null,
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
