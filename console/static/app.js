(() => {
  "use strict";

  const $ = (id) => document.getElementById(id);
  const state = { status: null, jobs: [], logTab: "watch", modalSubmit: null };
  const teleop = {
    enabled: false, keys: new Set(), linear: 0.12, angular: 0.40,
    maxLinear: 0.25, maxAngular: 0.80, armedAt: 0, last: null,
    failCount: 0, sendTimer: null, pollTimer: null,
    polling: false, sending: false,
  };
  const levelRank = { ok: 0, info: 1, warn: 2, error: 3 };

  function setText(id, value) {
    const el = $(id);
    if (el) el.textContent = value === null || value === undefined || value === "" ? "—" : String(value);
  }

  function fmt(value, suffix = "") {
    if (value === null || value === undefined || value === "") return "—";
    if (typeof value === "number") return value.toFixed(2).replace(/\.00$/, "") + suffix;
    return String(value) + suffix;
  }

  async function api(path, options = {}) {
    const resp = await fetch(path, { cache: "no-store", ...options });
    const text = await resp.text();
    let data;
    try { data = JSON.parse(text); } catch (e) { data = { error: text }; }
    if (!resp.ok) throw new Error(data.error || ("HTTP " + resp.status));
    return data;
  }

  function toast(message, isError = false) {
    const el = $("toast");
    el.textContent = message;
    el.classList.toggle("error", !!isError);
    el.classList.remove("hidden");
    clearTimeout(toast._timer);
    toast._timer = setTimeout(() => el.classList.add("hidden"), 7000);
  }

  function statusLevel(s) {
    if (!s) return "gray";
    if (s.car && s.ros && s.ros.ok) return (s.checks || []).some(c => c.level === "error") ? "yellow" : "green";
    return "red";
  }

  function renderStatus(s) {
    state.status = s;
    const checks = s.checks || [];
    const errors = checks.filter(c => c.level === "error").length;
    const warns = checks.filter(c => c.level === "warn").length;
    const level = statusLevel(s);
    $("status-dot").className = "dot dot-" + level;
    setText("status-text", level === "green" ? "车端在线 / 可用" : level === "yellow" ? "在线但有告警" : "车端离线 / 待连接");
    setText("clock", new Date().toLocaleTimeString());
    setText("hero-ts", s.ts || "—");
    const car = s.car;
    const local = s.local || {};
    const ros = s.ros || {};
    const rates = s.rates || {};
    const exp = s.experiment || {};
    if (car) {
      setText("hero-title", `车端在线 · ${car.ip}`);
      setText("hero-sub", `${car.host || "scorpio"} · ${car.wifi_mode === "AP" ? "热点模式" : "客户端模式"} · ${checks.length} 项检查`);
    } else {
      setText("hero-title", "车端离线");
      setText("hero-sub", "检查电源、网线，或设置 SCORPIO_IP；仍可查看本地实验与文档");
    }
    setText("hero-car", car ? car.ip : "不可达");
    setText("hero-local", local.wifi_ssid || local.ips?.enp5s0 || "—");
    setText("hero-link", car ? (local.wifi_ssid === car.wifi_ssid ? "同一热点" : (local.ips?.enp5s0 ? "有线/局域网" : "未知")) : "未连接");

    $("car-pill").className = "pill " + (car ? (car.ssh_ok ? (ros.ok ? "ok" : "warn") : "error") : "error");
    setText("car-pill", car ? (car.ssh_ok ? "SSH OK" : "SSH 失败") : "离线");
    setText("car-host", car?.host || "—");
    setText("car-ip", car?.ip || "—");
    setText("car-wifi", car ? `${car.wifi_mode || "?"} ${car.wifi_ssid || ""}` : "—");
    setText("car-nodes", car?.nodes ?? "—");
    setText("car-load", car ? `${car.load || "?"} / ${car.temp_c ?? "?"} °C` : "—");
    setText("car-disk", car?.disk || "—");
    setText("car-procs", car?.processes?.length ? car.processes.join(" · ") : "无关键进程/未采集");

    $("ros-pill").className = "pill " + (ros.ok ? "ok" : "error");
    setText("ros-pill", ros.ok ? "11321 OK" : "11321 关闭");
    setText("ros-master", ros.ok ? "ROS master 在线" : "ROS master 不可达");
    setText("ros-scan", rates.scan == null ? "—" : fmt(rates.scan, " Hz"));
    setText("ros-odom", rates.odom == null ? "—" : fmt(rates.odom, " Hz"));
    setText("ros-map", rates.map || "—");
    setText("ros-nodes", ros.nodes ?? "—");
    setText("ros-detail", s.web?.ok ? `网页 8180：enabled=${s.web.enabled} lin=${s.web.linear} ang=${s.web.angular}` : "网页 8180 不可达");

    $("local-pill").className = "pill " + (local.wifi_ssid ? "ok" : "warn");
    setText("local-pill", local.wifi_ssid || "WiFi 未连");
    setText("local-wifi", local.wifi_ssid || "—");
    setText("local-signal", local.wifi_signal == null ? "—" : `${local.wifi_signal}%`);
    setText("local-ip", Object.entries(local.ips || {}).map(([k, v]) => `${k}=${v}`).join("  ") || "—");
    setText("local-rviz", local.rviz_procs ? `${local.rviz_procs} 个` : "未运行");
    setText("local-docker", local.docker?.length ? local.docker[0] : "未运行");
    setText("local-load", local.load1 == null ? "—" : `${fmt(local.load1)} / ${local.mem_avail_mb ?? "?"} MB free`);

    $("exp-pill").className = "pill " + (exp.active ? "ok" : "info");
    setText("exp-pill", exp.active ? "记录中" : (exp.run_id ? "已结束" : "无"));
    setText("exp-id", exp.run_id || "还没有实验");
    setText("exp-local", exp.monitor_samples ?? "—");
    setText("exp-car", exp.car_samples ?? "—");
    setText("exp-bag", exp.bag_mb == null ? "—" : `${fmt(exp.bag_mb)} MB`);
    setText("exp-screen", exp.screen_mb == null ? (exp.screen_active ? "录制中" : "—") : `${fmt(exp.screen_mb)} MB`);
    setText("exp-report", exp.report ? "已生成" : "未生成");
    const link = $("exp-report-link");
    if (exp.run_id && exp.report) {
      link.classList.remove("hidden");
      link.textContent = "查看报告 / summary";
      link.onclick = (ev) => { ev.preventDefault(); showReport(exp.run_id); };
    } else {
      link.classList.add("hidden");
    }

    renderChecks(checks, errors, warns);
    const webLink = $("web-link");
    if (webLink) webLink.classList.add("hidden");
  }

  function teleopSetStatus(text, level) {
    const el = $("teleop-status");
    el.textContent = text;
    el.className = "pill " + (level || "");
  }

  function teleopSetEnabledUI(on) {
    const btn = $("teleop-enable");
    btn.textContent = on ? "已使能（点击结束）" : "使能";
    btn.classList.toggle("primary", !on);
    btn.classList.toggle("danger", on);
  }

  function teleopRender(d) {
    const s = d && d.state ? d.state : null;
    if (!s) return;
    teleop.last = s;
    teleop.failCount = 0;
    if (typeof s.max_linear === "number" && s.max_linear > 0) teleop.maxLinear = s.max_linear;
    if (typeof s.max_angular === "number" && s.max_angular > 0) teleop.maxAngular = s.max_angular;
    teleop.linear = Math.min(teleop.linear, teleop.maxLinear);
    teleop.angular = Math.min(teleop.angular, teleop.maxAngular);
    const lin = $("teleop-linear"), ang = $("teleop-angular");
    lin.max = String(teleop.maxLinear); ang.max = String(teleop.maxAngular);
    lin.value = String(teleop.linear); ang.value = String(teleop.angular);
    setText("teleop-linear-val", teleop.linear.toFixed(2) + " m/s");
    setText("teleop-angular-val", teleop.angular.toFixed(2) + " rad/s");
    setText("teleop-current", `${Number(s.linear || 0).toFixed(2)} / ${Number(s.angular || 0).toFixed(2)}`);
    setText("teleop-target", `${Number(s.target_linear || 0).toFixed(2)} / ${Number(s.target_angular || 0).toFixed(2)}`);
    setText("teleop-base", s.base_connected ? "已连接" : "等待");
    setText("teleop-save-state", s.save_status || "—");
    // SSH-only architecture: do not link to car:8180 directly; use console keyboard.
    const link = $("teleop-web-link");
    if (link) link.classList.add("hidden");
    if (teleop.enabled) {
      teleopSetStatus(s.enabled ? "已使能 · 连续操作" : "已使能 · 等待车端", "warn");
    } else if (!s.base_connected) {
      teleopSetStatus("等待底盘连接", "warn");
    } else {
      teleopSetStatus("未使能", "");
    }
    teleopSetEnabledUI(teleop.enabled);
  }

  async function teleopPoll() {
    if (teleop.polling) return;
    const can = !!(state.status && state.status.car && state.status.web && state.status.web.ok);
    if (!can) {
      $("teleop-enable").disabled = true;
      $("teleop-save").disabled = true;
      $("teleop-web-link").classList.add("hidden");
      teleopSetStatus("车端网页遥控离线", "error");
      if (teleop.enabled) {
        teleop.enabled = false;
        teleop.keys.clear();
        updateTeleopKeys();
        teleopSetEnabledUI(false);
      }
      return;
    }
    teleop.polling = true;
    try {
      const d = await api("/api/teleop/state");
      teleopRender(d);
    } catch (e) {
      teleop.failCount++;
      teleopSetStatus("车端网页遥控离线（保持使能）", "error");
      $("teleop-web-link").classList.add("hidden");
    } finally {
      teleop.polling = false;
      const canNow = !!(state.status && state.status.car && state.status.web && state.status.web.ok);
      $("teleop-enable").disabled = !canNow;
      $("teleop-save").disabled = !canNow;
    }
  }

  function teleopCommand() {
    let lin = 0, ang = 0;
    if (teleop.keys.has("w") || teleop.keys.has("q") || teleop.keys.has("e")) lin += 1;
    if (teleop.keys.has("s") || teleop.keys.has("z") || teleop.keys.has("c")) lin -= 1;
    if (teleop.keys.has("a") || teleop.keys.has("q") || teleop.keys.has("z")) ang += 1;
    if (teleop.keys.has("d") || teleop.keys.has("e") || teleop.keys.has("c")) ang -= 1;
    return { linear: lin * teleop.linear, angular: ang * teleop.angular };
  }

  async function teleopSend() {
    if (!teleop.enabled || teleop.sending) return;
    teleop.sending = true;
    const cmd = teleopCommand();
    try {
      const d = await api("/api/teleop/cmd", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ linear: cmd.linear, angular: cmd.angular, active: true }),
      });
      teleop.failCount = 0;
      teleopRender(d);
    } catch (e) {
      teleop.failCount++;
      teleopSetStatus("指令失败，等待重试（保持使能）", "error");
      if (teleop.failCount === 1) toast("遥控指令失败：" + e.message, true);
    } finally {
      teleop.sending = false;
    }
  }

  function updateTeleopKeys() {
    document.querySelectorAll("[data-teleop-key]").forEach(el => {
      el.classList.toggle("active", teleop.keys.has(el.dataset.teleopKey));
    });
  }

  async function teleopEnable() {
    if (!(state.status && state.status.car && state.status.web && state.status.web.ok)) {
      toast("车端网页遥控不可达，先启动建图/网页或检查连接。", true);
      return;
    }
    if (!state.status.web.base_connected) {
      toast("底盘还没有连接 /cmd_vel，先检查底盘驱动。", true);
      return;
    }
    teleop.enabled = true;
    teleop.armedAt = Date.now();
    teleop.failCount = 0;
    teleopSetEnabledUI(true);
    teleopSetStatus("已使能 · 松开即停", "warn");
    await teleopSend();
    document.body.focus();
  }

  async function teleopIdle() {
    if (!teleop.enabled) return;
    teleop.keys.clear();
    updateTeleopKeys();
    await teleopSend();  // active=true + zero: car remains enabled, but stopped
  }

  async function teleopStop(send = true) {
    const wasEnabled = teleop.enabled;
    teleop.enabled = false;
    teleop.keys.clear();
    updateTeleopKeys();
    teleopSetEnabledUI(false);
    teleopSetStatus(wasEnabled ? "已停车" : "未使能", wasEnabled ? "warn" : "");
    if (send) {
      try {
        const d = await api("/api/teleop/stop", {
          method: "POST", headers: { "Content-Type": "application/json" }, body: "{}",
        });
        teleopRender(d);
      } catch (e) { /* car timeout will also stop */ }
    }
  }

  async function teleopSaveMap() {
    try {
      const d = await api("/api/teleop/save_map", {
        method: "POST", headers: { "Content-Type": "application/json" }, body: "{}",
      });
      teleopRender(d);
      toast("已提交保存地图");
    } catch (e) {
      toast("保存地图失败：" + e.message, true);
    }
  }

  function isTypingTarget(el) {
    return !!el && (["INPUT", "TEXTAREA", "SELECT"].includes(el.tagName) || el.isContentEditable);
  }

  function teleopKeyDown(e) {
    if (!teleop.enabled) return;
    const k = (e.key || "").toLowerCase();
    if (!["w","a","s","d","q","e","z","c"].includes(k)) return;
    if (isTypingTarget(e.target) || !$("modal").classList.contains("hidden")) return;
    if (e.ctrlKey || e.metaKey || e.altKey) return;
    e.preventDefault();
    if (e.repeat) return;
    teleop.keys.add(k);
    updateTeleopKeys();
  }

  function teleopKeyUp(e) {
    const k = (e.key || "").toLowerCase();
    if (!["w","a","s","d","q","e","z","c"].includes(k)) return;
    if (teleop.keys.delete(k)) {
      if (teleop.enabled) e.preventDefault();
      updateTeleopKeys();
    }
  }

  function teleopBindKeys() {
    document.querySelectorAll("[data-teleop-key]").forEach(el => {
      const k = el.dataset.teleopKey;
      el.addEventListener("pointerdown", (e) => {
        e.preventDefault();
        if (!teleop.enabled) {
          toast("请先点“使能”", true);
          return;
        }
        el.setPointerCapture(e.pointerId);
        teleop.keys.add(k);
        updateTeleopKeys();
      });
      el.addEventListener("pointerup", (e) => { e.preventDefault(); teleop.keys.delete(k); updateTeleopKeys(); });
      el.addEventListener("pointercancel", () => { teleop.keys.delete(k); updateTeleopKeys(); });
      el.addEventListener("pointerleave", () => { teleop.keys.delete(k); updateTeleopKeys(); });
    });
  }

  function renderChecks(checks, errors, warns) {
    const box = $("checks");
    box.textContent = "";
    setText("checks-summary", `${errors} error · ${warns} warn · ${checks.length} checks`);
    for (const c of checks) {
      const row = document.createElement("div");
      row.className = "check " + (c.level || "info");
      const bar = document.createElement("div"); bar.className = "bar";
      const body = document.createElement("div");
      const title = document.createElement("div"); title.className = "check-title"; title.textContent = c.title || c.id;
      const detail = document.createElement("div"); detail.className = "check-detail"; detail.textContent = c.detail || "";
      body.appendChild(title); body.appendChild(detail);
      row.appendChild(bar); row.appendChild(body);
      if (c.action) {
        const btn = document.createElement("button");
        btn.className = "btn ghost";
        btn.textContent = "处理";
        btn.onclick = () => handleAction(c.action);
        row.appendChild(btn);
      } else {
        row.appendChild(document.createElement("span"));
      }
      box.appendChild(row);
    }
  }

  async function refreshStatus() {
    try {
      const s = await api("/api/status");
      renderStatus(s);
    } catch (e) {
      $("status-dot").className = "dot dot-red";
      setText("status-text", "控制台状态读取失败");
      toast("状态读取失败：" + e.message, true);
    }
  }

  async function refreshJobs() {
    try {
      const d = await api("/api/jobs");
      state.jobs = d.jobs || [];
      const box = $("jobs");
      box.textContent = "";
      if (!state.jobs.length) {
        const empty = document.createElement("div"); empty.className = "muted"; empty.textContent = "还没有动作"; box.appendChild(empty);
        return;
      }
      for (const j of state.jobs.slice(0, 8)) {
        const row = document.createElement("div"); row.className = "job";
        const left = document.createElement("div");
        const label = document.createElement("div"); label.textContent = `${j.label} · ${j.action}`;
        const meta = document.createElement("div"); meta.className = "job-meta"; meta.textContent = `${j.started_at || ""} · pid ${j.pid || "?"}`;
        left.appendChild(label); left.appendChild(meta);
        const right = document.createElement("div");
        const st = document.createElement("span"); st.className = "job-status " + j.status; st.textContent = j.status;
        const btn = document.createElement("button"); btn.className = "btn ghost"; btn.textContent = "日志"; btn.style.marginLeft = "8px";
        btn.onclick = () => showJob(j.id);
        right.appendChild(st); right.appendChild(btn);
        row.appendChild(left); row.appendChild(right);
        box.appendChild(row);
      }
    } catch (e) { /* offline console still usable */ }
  }

  async function refreshMaps() {
    try {
      const d = await api("/api/maps");
      setText("map-dir", d.dir || "—");
      const box = $("map-grid");
      box.textContent = "";
      const maps = d.maps || [];
      if (!maps.length) {
        const empty = document.createElement("div");
        empty.className = "map-empty";
        empty.textContent = "本地还没有地图；结束建图并保存后会自动同步到这里。";
        box.appendChild(empty);
        return;
      }
      for (const m of maps) {
        const card = document.createElement("div");
        card.className = "map-card";
        const img = document.createElement("img");
        img.className = "map-thumb";
        img.loading = "lazy";
        img.src = m.preview;
        img.alt = m.name;
        img.onerror = () => { img.style.opacity = "0.25"; };
        img.onclick = () => showMapPreview(m);
        const info = document.createElement("div");
        info.className = "map-info";
        const name = document.createElement("div");
        name.className = "map-name";
        name.textContent = m.name;
        const meta = document.createElement("div");
        meta.className = "map-meta";
        meta.textContent = `${m.size_mb} MB · ${m.width || "?"}×${m.height || "?"} · ${m.resolution ?? "?"} m/cell · ${m.mtime || ""}`;
        const badges = document.createElement("div");
        badges.className = "map-badges";
        if (m.is_latest) badges.innerHTML += '<span class="map-badge latest">latest</span>';
        if (m.is_auto) badges.innerHTML += '<span class="map-badge auto">auto</span>';
        const links = document.createElement("div");
        links.className = "map-links";
        const y = document.createElement("a"); y.href = m.yaml_url; y.target = "_blank"; y.textContent = "YAML";
        const p = document.createElement("a"); p.href = m.pgm_url; p.target = "_blank"; p.textContent = "PGM";
        links.appendChild(y); links.appendChild(p);
        info.appendChild(name); info.appendChild(meta); info.appendChild(badges); info.appendChild(links);
        card.appendChild(img); card.appendChild(info);
        box.appendChild(card);
      }
    } catch (e) {
      $("map-grid").textContent = "地图库读取失败：" + e.message;
    }
  }

  function showMapPreview(m) {
    const body = document.createElement("div");
    const img = document.createElement("img");
    img.className = "map-modal-img";
    img.src = m.preview;
    img.alt = m.name;
    const meta = document.createElement("div");
    meta.className = "muted";
    meta.style.marginTop = "8px";
    meta.textContent = `${m.name} · ${m.width || "?"}×${m.height || "?"} · ${m.resolution ?? "?"} m/cell · ${m.mtime || ""}
${m.yaml}`;
    meta.style.whiteSpace = "pre-wrap";
    body.appendChild(img); body.appendChild(meta);
    openCustom("地图预览 · " + m.name, body, false);
  }

  async function refreshExperiments() {
    try {
      const d = await api("/api/experiments");
      const body = $("experiments-body");
      body.textContent = "";
      const list = d.experiments || [];
      if (!list.length) {
        const tr = document.createElement("tr");
        const td = document.createElement("td"); td.colSpan = 6; td.className = "muted"; td.textContent = "还没有实验记录";
        tr.appendChild(td); body.appendChild(tr); return;
      }
      for (const e of list) {
        const tr = document.createElement("tr");
        const cells = [e.run_id, e.name || "—", e.started_at || "—", `${e.size_mb} MB`, e.active ? "记录中" : (e.report ? "有报告" : "已结束")];
        for (const v of cells) { const td = document.createElement("td"); td.textContent = v; tr.appendChild(td); }
        const td = document.createElement("td");
        if (e.report) {
          const b = document.createElement("button"); b.className = "btn ghost"; b.textContent = "查看报告";
          b.onclick = () => showReport(e.run_id); td.appendChild(b);
        } else {
          td.textContent = "—";
        }
        tr.appendChild(td); body.appendChild(tr);
      }
    } catch (e) { /* ignore */ }
  }

  async function showReport(runId) {
    try {
      const d = await api("/api/experiment?run_id=" + encodeURIComponent(runId));
      const pre = document.createElement("pre");
      pre.textContent = d.report || (d.summary ? JSON.stringify(d.summary, null, 2) : "没有报告；先运行“生成报告”。");
      openCustom("实验报告 · " + runId, pre, false);
    } catch (e) { toast("报告读取失败：" + e.message, true); }
  }

  async function showJob(jobId) {
    try {
      const d = await api("/api/logs?name=job&job=" + encodeURIComponent(jobId) + "&lines=400");
      const pre = document.createElement("pre");
      pre.textContent = (d.path ? d.path + "\n\n" : "") + (d.lines || []).join("\n");
      openCustom("动作日志 · " + jobId, pre, false);
    } catch (e) { toast("日志读取失败：" + e.message, true); }
  }

  async function showOldDoc() {
    try {
      const d = await api("/api/docs/old");
      const pre = document.createElement("pre");
      pre.textContent = d.text || "本组说明不存在";
      openCustom("旧版详细说明", pre, false);
    } catch (e) { toast("本组说明读取失败：" + e.message, true); }
  }

  function openCustom(title, node, showSubmit) {
    if (teleop.enabled) teleopIdle();
    $("modal-title").textContent = title;
    const body = $("modal-body");
    body.textContent = "";
    body.appendChild(node);
    $("modal-submit").classList.toggle("hidden", !showSubmit);
    $("modal").classList.remove("hidden");
    state.modalSubmit = null;
  }

  function closeModal() {
    $("modal").classList.add("hidden");
    state.modalSubmit = null;
  }

  function openForm(title, fields, submitLabel, onSubmit) {
    if (teleop.enabled) teleopIdle();
    $("modal-title").textContent = title;
    const body = $("modal-body");
    body.textContent = "";
    const values = {};
    for (const f of fields) {
      const wrap = document.createElement("div");
      wrap.className = "field" + (f.type === "checkbox" ? " checkbox" : "");
      if (f.type === "checkbox") {
        const input = document.createElement("input");
        input.type = "checkbox"; input.id = "f_" + f.name; input.checked = !!f.value;
        const label = document.createElement("label"); label.htmlFor = input.id; label.textContent = f.label;
        wrap.appendChild(input); wrap.appendChild(label);
        values[f.name] = input;
      } else {
        const label = document.createElement("label"); label.htmlFor = "f_" + f.name; label.textContent = f.label;
        const input = document.createElement("input");
        input.type = f.type || "text"; input.id = "f_" + f.name; input.value = f.value ?? ""; input.placeholder = f.placeholder || "";
        wrap.appendChild(label); wrap.appendChild(input);
        values[f.name] = input;
      }
      body.appendChild(wrap);
    }
    const submit = $("modal-submit");
    submit.classList.remove("hidden");
    submit.textContent = submitLabel || "执行";
    state.modalSubmit = async () => {
      const payload = {};
      for (const [k, input] of Object.entries(values)) payload[k] = input.type === "checkbox" ? input.checked : input.value;
      await onSubmit(payload);
    };
    $("modal").classList.remove("hidden");
  }

  async function runAction(action, payload = {}, confirmText = "") {
    if (confirmText && !window.confirm(confirmText)) return;
    try {
      const d = await api("/api/action", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ action, ...payload }),
      });
      toast(`已启动：${d.job?.label || action}\njob ${d.job?.id || ""}`);
      await refreshJobs();
      setTimeout(refreshStatus, 900);
      setTimeout(refreshMaps, 2500);
    } catch (e) {
      toast("执行失败：" + e.message, true);
    }
  }

  function handleAction(action) {
    runAction(action, {});
  }

  async function loadLog(name = state.logTab) {
    state.logTab = name;
    document.querySelectorAll("#log-tabs .tab").forEach(t => t.classList.toggle("active", t.dataset.log === name));
    try {
      const d = await api("/api/logs?name=" + encodeURIComponent(name) + "&lines=220");
      setText("log-path", d.path || "—");
      $("logbox").textContent = (d.lines && d.lines.length) ? d.lines.join("\n") : "暂无日志";
    } catch (e) {
      setText("log-path", "读取失败");
      $("logbox").textContent = e.message;
    }
  }

  document.addEventListener("click", (ev) => {
    const btn = ev.target.closest("[data-action]");
    if (btn) handleAction(btn.dataset.action);
    const tab = ev.target.closest("#log-tabs .tab");
    if (tab) loadLog(tab.dataset.log);
  });

  $("refresh-btn").onclick = refreshStatus;
  $("map-refresh").onclick = refreshMaps;
  $("old-doc-btn").onclick = showOldDoc;
  $("teleop-enable").onclick = teleopEnable;
  $("teleop-stop").onclick = () => teleopStop();
  $("teleop-save").onclick = teleopSaveMap;
  $("teleop-linear").addEventListener("input", (e) => {
    teleop.linear = Math.min(parseFloat(e.target.value), teleop.maxLinear);
    setText("teleop-linear-val", teleop.linear.toFixed(2) + " m/s");
  });
  $("teleop-angular").addEventListener("input", (e) => {
    teleop.angular = Math.min(parseFloat(e.target.value), teleop.maxAngular);
    setText("teleop-angular-val", teleop.angular.toFixed(2) + " rad/s");
  });
  document.addEventListener("keydown", teleopKeyDown);
  document.addEventListener("keyup", teleopKeyUp);
  window.addEventListener("blur", () => { if (teleop.enabled) teleopIdle(); });
  document.addEventListener("visibilitychange", () => {
    if (document.hidden && teleop.enabled) teleopIdle();
  });
  window.addEventListener("beforeunload", () => {
    if (!teleop.enabled) return;
    try {
      navigator.sendBeacon("/api/teleop/stop", new Blob([JSON.stringify({})], { type: "application/json" }));
    } catch (e) { /* ignore */ }
  });
  teleopBindKeys();
  $("modal-close").onclick = closeModal;
  $("modal-cancel").onclick = closeModal;
  $("modal-submit").onclick = async () => {
    if (state.modalSubmit) {
      try { await state.modalSubmit(); } catch (e) { toast(e.message, true); }
    }
  };
  $("modal").addEventListener("click", (ev) => { if (ev.target === $("modal")) closeModal(); });

  refreshStatus();
  refreshJobs();
  refreshExperiments();
  refreshMaps();
  loadLog();
  setInterval(refreshStatus, 2500);
  setInterval(refreshJobs, 4000);
  setInterval(teleopPoll, 250);
  setInterval(teleopSend, 100);
  setInterval(() => { if (["watch", "commands"].includes(state.logTab)) loadLog(state.logTab); }, 6000);
  setInterval(refreshExperiments, 12000);
  setInterval(refreshMaps, 15000);
})();
