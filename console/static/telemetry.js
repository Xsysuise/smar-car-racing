"use strict";
(() => {
  const $ = (id) => document.getElementById(id);
  const set = (id, v) => {
    $(id).textContent = v;
  };
  const fields = [
    ["odom_x", "里程计 X", "m"],
    ["odom_y", "里程计 Y", "m"],
    ["odom_yaw", "里程计航向", "°"],
    ["map_x", "地图 X", "m"],
    ["map_y", "地图 Y", "m"],
    ["map_yaw", "地图航向", "°"],
    ["turn", "实测角速度", "rad/s"],
    ["cmd_w", "指令角速度", "rad/s"],
    ["pitch", "俯仰", "°"],
    ["roll", "横滚", "°"],
    ["scan_age", "激光帧年龄", "s"],
    ["scan_valid", "有效距离占比", "%"],
    ["cpu", "CPU 使用率", "%"],
    ["mem", "内存使用率", "%"],
    ["temp", "CPU 温度", "°C"],
    ["disk_gb", "剩余空间", "GiB"],
    ["odom_age", "里程计年龄", "s"],
    ["cmd_age", "指令年龄", "s"],
  ];
  const labels = {
    SCAN_STALE: "激光过期",
    ODOM_STALE: "里程计过期",
    IMU_STALE: "IMU 过期",
    ROS_OFFLINE: "ROS 离线",
    SCAN_GAP: "激光间隔过长",
    NO_RANGES: "激光无有效束",
    NAV_FAILURE: "导航异常",
  };
  const stamp = new Intl.DateTimeFormat("zh-CN", {
    timeZone: "Asia/Shanghai",
    hour12: false,
    hour: "2-digit",
    minute: "2-digit",
    second: "2-digit",
  });
  const day = new Intl.DateTimeFormat("zh-CN", {
    timeZone: "Asia/Shanghai",
    month: "2-digit",
    day: "2-digit",
  });
  const time = (t) => stamp.format(new Date(t * 1000));
  const title = (row) =>
    (row.profile === "shared" ? "共享" : "本组") +
    " · " +
    day.format(new Date(row.start * 1000)) +
    " " +
    time(row.start);
  const flags = (v) =>
    (v.flags || "")
      .split("|")
      .filter(Boolean)
      .map((k) => labels[k] || k)
      .join("、");
  const fmt = (n, d = 2) => (Number.isFinite(n) ? n.toFixed(d) : "—");
  let busy = false,
    records = [],
    lastKey = "",
    lastSelection = "",
    error = "",
    first = true;
  function message(s) {
    set("notice", s);
    $("notice").hidden = !s;
  }
  for (const [k, label] of fields) {
    const cell = document.createElement("div"),
      name = document.createElement("span"),
      value = document.createElement("b");
    name.textContent = label;
    value.id = k;
    value.textContent = "—";
    cell.append(name, value);
    $("readgrid").append(cell);
  }
  function draw(id, keys, minimum) {
    const colors = ["#4fe1be", "#68baff", "#ffb359"];
    const nums = records.flatMap((r) => keys.map((k) => r.values[k])).filter(Number.isFinite);
    const hi = Math.max(minimum, ...nums) * 1.1,
      lo = Math.min(0, ...nums) * 1.1;
    const x = (i) => 54 + (548 * i) / Math.max(1, records.length - 1),
      y = (v) => 16 + (134 * (hi - v)) / (hi - lo);
    let svg = '<svg class="plotline" viewBox="0 0 628 190" aria-hidden="true">';
    for (let i = 0; i <= 4; i++) {
      const z = lo + ((hi - lo) * i) / 4;
      svg +=
        '<path stroke="#293b4b" d="M54 ' +
        y(z) +
        'h548"/><text text-anchor="end" x="46" y="' +
        (y(z) + 4) +
        '">' +
        fmt(z, minimum > 1 ? 1 : 2) +
        "</text>";
    }
    if (nums.length) {
      keys.forEach((k, j) => {
        let path = "",
          fresh = true;
        records.forEach((r, i) => {
          const v = r.values[k];
          if (!Number.isFinite(v)) {
            fresh = true;
            return;
          }
          const gap = i && (r.time - records[i - 1].time > 2.5 || r.seq !== records[i - 1].seq + 1);
          path += (fresh || gap ? "M" : "L") + x(i) + " " + y(v) + " ";
          if (fresh || gap || i === records.length - 1)
            svg += '<circle r="2.6" fill="' + colors[j] + '" cx="' + x(i) + '" cy="' + y(v) + '"/>';
          fresh = false;
        });
        svg +=
          '<path d="' +
          path +
          '" fill="none" stroke="' +
          colors[j] +
          '" stroke-width="2.4" stroke-linejoin="round"/>';
      });
    } else svg += '<text text-anchor="middle" x="320" y="78">暂无有效样本</text>';
    if (records.length) {
      svg += '<text x="54" y="178">' + time(records[0].time) + "</text>";
      if (records.length > 1)
        svg +=
          '<text x="602" y="178" text-anchor="end">' + time(records[records.length - 1].time) + "</text>";
    }
    $(id).innerHTML = svg + "</svg>";
  }
  function table() {
    const body = $("rows");
    body.replaceChildren();
    for (const r of [...records].reverse()) {
      const v = r.values,
        f = flags(v);
      if ($("warnings").checked && !f) continue;
      const tr = document.createElement("tr");
      for (const value of [
        time(r.time),
        r.seq,
        fmt(v.speed),
        fmt(v.cmd_v),
        fmt(v.scan_hz),
        fmt(v.scan_gap, 3),
        fmt(v.odom_hz),
        v.nav || "—",
        f || "—",
      ]) {
        const td = document.createElement("td");
        td.textContent = value;
        tr.append(td);
      }
      if (f) tr.lastChild.className = "alert";
      body.append(tr);
    }
    if (!body.children.length)
      body.innerHTML =
        '<tr><td class="blank" colspan="9">' +
        (records.length
          ? "当前窗口没有异常记录"
          : "暂无实车采样。选择来源并开始采集，或补传车端已有记录。") +
        "</td></tr>";
  }
  function show(s, h) {
    const active = s.desired !== "off",
      remote = s.remote;
    const fresh = s.synced && s.now - s.synced < 8 && !s.error;
    const online =
      active &&
      fresh &&
      remote.running &&
      remote.age != null &&
      remote.age < 4 &&
      remote.profile === s.desired;
    if (s.desired === "team" || s.desired === "shared") $("profile").value = s.desired;
    $("capture").disabled = $("pull").disabled = busy || !s.configured || active;
    $("profile").disabled = busy || active;
    $("stop").disabled = busy || !active || s.desired === "stopping";
    const status = !s.configured
      ? "只查看本机记录"
      : !active
        ? "采集已关闭"
        : s.error
          ? "等待重连"
          : s.desired === "stopping"
            ? "正在确认停止"
            : s.desired === "pull"
              ? "正在补传"
              : online
                ? "正在采集"
                : "等待车端确认";
    set("connection", status);
    $("connection").style.color = online ? "var(--mint)" : active ? "var(--orange)" : "var(--sub)";
    set(
      "sync",
      "已同步至 #" + s.cursor + " · 待补 " + s.pending + " 条" + (s.synced ? " · " + time(s.synced) : ""),
    );
    message(
      [
        error,
        s.error,
        !s.configured ? "请在本机配置 SCORPIO_LOG_IP 后重启控制台。" : "",
        s.missed ? "车端缓存曾轮转，累计 " + s.missed + " 条记录已无法补传。" : "",
      ]
        .filter(Boolean)
        .join("  "),
    );
    const select = $("session"),
      selected = select.value;
    const sessionKey = h.sessions.map((x) => x.session).join("|");
    if (first || lastSelection !== sessionKey) {
      select.replaceChildren(new Option("跟随最新", ""));
      for (const row of h.sessions) select.add(new Option(title(row), row.session));
      if (h.sessions.some((v) => v.session === selected)) select.value = selected;
      first = false;
      lastSelection = sessionKey;
    }
    const row = h.sessions.find((x) => x.session === (select.value || h.samples[0]?.session));
    set("summary", row ? title(row) + " · " + row.count + " 条" : "暂无记录");
    for (const fmt of ["csv", "jsonl"]) {
      $(fmt).hidden = !row;
      if (row) $(fmt).href = "/api/telemetry/export?session=" + row.session + "&format=" + fmt;
    }
    const latest = h.samples.at(-1),
      live =
        latest &&
        online &&
        latest.session === remote.session &&
        !s.pending &&
        Math.abs(remote.car_time - latest.time) < 4;
    set("reading", latest ? (live ? "实时快照" : "历史快照") + " · " + time(latest.time) : "采样快照");
    const key = [latest?.session, latest?.seq, select.value].join("/");
    if (key === lastKey) return;
    lastKey = key;
    records = h.samples;
    const values = latest?.values || {};
    set("flags", latest ? flags(values) || "无异常标记" : "等待数据");
    for (const [key, _, unit] of fields)
      set(key, Number.isFinite(values[key]) ? fmt(values[key]) + " " + unit : "—");
    for (const k of ["speed", "cmd_v", "scan_hz", "odom_hz", "imu_hz"]) set(k, fmt(values[k]));
    draw("motion", ["speed", "cmd_v"], 0.2);
    draw("frequency", ["scan_hz", "odom_hz", "imu_hz"], 10);
    table();
  }
  async function api(path, body) {
    const response = await fetch(
      "/api/telemetry" + path,
      body
        ? { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) }
        : { cache: "no-store" },
    );
    const data = await response.json();
    if (!response.ok) throw Error(data.error || "请求失败");
    return data;
  }
  let generation = 0;
  async function refresh() {
    const ticket = ++generation;
    const qs = $("session").value ? "?session=" + encodeURIComponent($("session").value) : "";
    try {
      const [s, h] = await Promise.all([api(""), api("/history" + qs)]);
      if (ticket === generation) show(s, h);
    } catch (e) {
      if (ticket === generation) {
        message("控制台连接中断 · " + e.message);
        set("connection", "无法确认采集状态");
        set("reading", "本机缓存快照");
      }
    }
  }
  async function send(action) {
    if (busy) return;
    busy = true;
    error = "";
    generation++;
    for (const id of ["capture", "stop", "pull", "profile"]) $(id).disabled = true;
    try {
      await api("", { action });
    } catch (e) {
      error = e.message;
    } finally {
      busy = false;
      await refresh();
    }
  }
  $("capture").onclick = () => send($("profile").value);
  $("stop").onclick = () => send("stop");
  $("pull").onclick = () => send("pull");
  $("warnings").onchange = table;
  $("session").onchange = refresh;
  const poll = async () => {
    if (!busy) await refresh();
    setTimeout(poll, 1700);
  };
  poll();
})();
