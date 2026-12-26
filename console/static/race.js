"use strict";
(() => {
  const $ = (id) => document.getElementById(id);
  const text = (id, value) => {
    $(id).textContent = value;
  };
  const stateNames = {
    CHECK: "预检",
    NAVIGATING: "导航中",
    VERIFY: "核实停稳",
    REACHED: "已到达",
    RETRY: "重规划",
    SCAN_HOLD: "停车等待扫描",
    FINISHED: "已完成",
    STOPPING: "核实停车",
    FAILED: "未完成",
    UNCONFIRMED: "停车未确认",
    ABORTED: "已终止",
  };
  const blue = "#66b9ff",
    mint = "#4fe1be",
    amber = "#ffb359",
    red = "#ff838c";
  const pad = (n) => String(n).padStart(2, "0");
  const time = (s) =>
    pad(Math.floor(s / 60)) + ":" + pad(Math.floor(s % 60)) + "." + (Math.round(s * 10) % 10);
  const xy = ([u, v]) => [111 + (190 - v) * 4.08, 52 + (u - 120) * 4.08];
  const point = (p) =>
    xy(p)
      .map((n) => n.toFixed(2))
      .join(",");
  const safe = (s) => String(s).replace(/[&<>"']/g, (c) => "&#" + c.charCodeAt(0) + ";");
  let data,
    desk,
    bay = "A",
    scenario = "normal",
    focus = null,
    busy = false,
    generation = 0;
  let routeKey = "",
    eventKey = "",
    carAngle = 0;
  function notice(message) {
    text("notice", message);
    $("notice").hidden = !message;
  }
  async function request(path, body) {
    const res = await fetch(
      "/api/race" + path,
      body
        ? { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) }
        : { cache: "no-store" },
    );
    const value = await res.json();
    if (!res.ok) throw new Error(value.error || "控制台请求失败");
    return value;
  }
  function drawFloor() {
    const cells = (rows, color) => {
      let d = "";
      for (const [u, v, width = 1] of rows) {
        const [x, y] = xy([u - 0.5, v - 0.5]);
        d +=
          "M" +
          x.toFixed(2) +
          " " +
          y.toFixed(2) +
          "h-" +
          (width * 4.08 + 0.04).toFixed(2) +
          "v4.12h" +
          (width * 4.08 + 0.04).toFixed(2) +
          "Z";
      }
      return '<path fill="' + color + '" d="' + d + '"/>';
    };
    $("ground").innerHTML = cells(data.floor, "#172a39") + cells(data.walls, "#7693a6");
  }
  function drawMap(run, completed) {
    const legs = data.routes[bay];
    const rerouted = run?.events.some((e) => e.state === "RETRY" && legs[e.index].key === "inner");
    const key = [bay, scenario, run?.index, run?.state, completed, focus, rerouted].join("/");
    if (key !== routeKey) {
      routeKey = key;
      const checked = data.verification[bay];
      text(
        "mapStatus",
        checked
          ? checked.ok
            ? rerouted
              ? "原图核验通过 · 已改道"
              : "原图核验通过  ·  " + checked.length.toFixed(2) + " m"
            : "静态检查异常"
          : data.map === "missing"
            ? "无原图 · 路线示意"
            : "地图不符 · 路线示意",
      );
      let marks = "",
        lines = "",
        under = "";
      for (const [i, leg] of legs.entries()) {
        const path = leg.key === "inner" && rerouted ? data.detour : leg.path;
        const coords = path.map(point).join(" ");
        const isActive = run && !run.done && run.index === i;
        const reverse = leg.speed < 0,
          selected = focus === leg.stage;
        const color = reverse ? amber : i < completed ? mint : blue;
        const alpha = focus && !selected ? 0.28 : 1;
        const stroke = selected || isActive ? 5 : 3.2;
        under +=
          '<polyline points="' +
          coords +
          '" fill="none" stroke="#091521" stroke-linecap="round" stroke-width="8"/>';
        const segment =
          '<polyline points="' +
          coords +
          '" class="route" style="stroke-width:' +
          stroke +
          '" stroke="' +
          color +
          '" opacity="' +
          alpha +
          '" ' +
          (reverse ? 'stroke-dasharray="7 8"' : "") +
          "/>";
        lines = reverse ? lines + segment : segment + lines;
        const mid = Math.floor(path.length * 0.56);
        const [x, y] = xy(path[mid]),
          [x2, y2] = xy(path[mid + 1]);
        const angle = (Math.atan2(y2 - y, x2 - x) * 180) / Math.PI;
        if (leg.key !== "exit")
          marks +=
            '<path d="M-6 -5 2 0 -6 5" transform="translate(' +
            x +
            " " +
            y +
            ") rotate(" +
            angle +
            ')" stroke="' +
            color +
            '" stroke-width="3" fill="none" stroke-linecap="round" stroke-linejoin="round" opacity="' +
            alpha +
            '"/>';
        const [tx, ty] = xy(leg.target);
        marks +=
          '<circle cx="' +
          tx +
          '" cy="' +
          ty +
          '" r="' +
          (isActive ? 7 : 4.4) +
          '" fill="#0a1620" stroke="' +
          color +
          '" stroke-width="2.8"><title>' +
          safe(leg.name) +
          "</title></circle>";
      }
      function marker(label, x, y, px, py, color = "#a8c3d9") {
        marks +=
          '<path d="M' +
          x +
          " " +
          y +
          "L" +
          px +
          " " +
          py +
          '" stroke="' +
          color +
          '" opacity=".65" stroke-width="1.4" fill="none"/>';
        marks +=
          '<text x="' +
          px +
          '" y="' +
          (py - 7) +
          '" text-anchor="middle" style="fill:' +
          color +
          '">' +
          label +
          "</text>";
      }
      const anchors = data.markers[bay];
      const [sx, sy] = xy(data.start);
      const [lx, ly] = xy(anchors.load);
      const [rx, ry] = xy(anchors.ramp);
      const [ux, uy] = xy(anchors.unload);
      const [ix, iy] = xy(anchors.inner);
      marker("起点 / 终点", sx, sy, 687, sy);
      marker("装货区", lx, ly, lx, 538);
      marker("坡道", rx, ry, 70, ry);
      marker("卸货区", ux, uy, ux, 37);
      marker("内场绕障", ix, iy, ix + 43, iy + 50);
      for (const id of ["A", "B"]) {
        const [x, y] = xy(data.markers[id].park);
        const heading = data.routes[id].find((leg) => leg.key === "park").heading;
        const color = id === bay ? amber : "#8599ad";
        marks +=
          '<rect transform="rotate(' + (-heading) + " " + x + " " + y + ')" x="' +
          (x - 12) +
          '" y="' +
          (y - 18) +
          '" width="24" height="36" rx="4" fill="' +
          color +
          '" fill-opacity=".08" stroke="' +
          color +
          '" stroke-dasharray="4 3"/>';
        marker(id + " 库", x, y - 19, x, 36, color);
      }
      if (scenario === "detour") {
        const [x, y] = xy(data.obstacle);
        marks +=
          '<circle cx="' +
          x +
          '" cy="' +
          y +
          '" r="' +
          data.obstacle[2] * 4.08 +
          '" fill="#622d29" stroke="' +
          red +
          '" stroke-width="2"><title>模拟障碍</title></circle>';
      }
      $("marks").innerHTML = marks;
      $("underlay").innerHTML = under;
      $("routes").innerHTML = lines;
    }
    const [x, y] = xy(run?.pixel || data.start);
    const angle = 180 - (run?.angle ?? data.startHeading);
    carAngle += ((((angle - carAngle) % 360) + 540) % 360) - 180;
    $("car").setAttribute("visibility", "visible");
    $("car").setAttribute("transform", "translate(" + x + " " + y + ") rotate(" + carAngle + ")");
  }

  function drawProgress(run, completed) {
    const legs = data.routes[bay],
      current = legs[run?.index || 0],
      active = run && !run.done;
    text("count", completed + " / " + legs.length + " 个目标");
    for (const [i, stage] of data.stages.entries()) {
      const indices = legs.map((l, k) => (l.stage === stage ? k : -1)).filter((k) => k >= 0);
      const finished = indices.every((k) => k < completed);
      const here = stage === current.stage;
      const failed = here && run?.done && !finished;
      const node = $("stages").children[i];
      node.className =
        "stage " +
        (finished ? "completed" : failed ? "failed" : here ? "active" : "") +
        (stage === focus ? " focus" : "");
      node.setAttribute("aria-pressed", String(stage === focus));
      node.querySelector(".bubble").textContent = finished ? "✓" : pad(i + 1);
      node.querySelector("small").textContent = finished
        ? "已完成"
        : failed
          ? stateNames[run.state]
          : active && here
            ? desk.paused
              ? "已暂停"
              : stateNames[run.state]
            : indices.length + " 个目标";
    }
    const info = focus ? legs.filter((l) => l.stage === focus) : [current];
    const activeText =
      run?.reason ||
      (active
        ? current.name + " · 第 " + run.attempt + " 次"
        : run?.done
          ? "已回起点并停稳"
          : "选择任务阶段，查看分段条件");
    const conditions = info.map(
      (l) =>
        safe(l.name) +
        " · " +
        Math.abs(l.speed).toFixed(2) +
        " m/s · " +
        l.timeout +
        " s 限时" +
        (l.dwell ? " · 停车 " + l.dwell + " s" : ""),
    );
    $("detail").innerHTML =
      "<strong>" +
      safe(focus ? focus + " · 路段参数" : activeText) +
      "</strong>" +
      conditions.join("<br>");
  }
  function records(r) {
    const key = [desk.number, r?.events.length, desk.history.length, r?.done].join("/");
    if (key === eventKey) return;
    eventKey = key;
    text("eventCount", (r?.events.length || 0) + " 条");
    $("events").innerHTML = r
      ? [...r.events]
          .reverse()
          .map(
            (e) =>
              '<div class="line"><time>' +
              time(e.t) +
              "</time><span>" +
              safe(stateNames[e.state]) +
              "</span>" +
              safe(e.message) +
              "</div>",
          )
          .join("")
      : '<div class="empty">开始后，这里会记录每次状态切换和停车结果。</div>';
    $("history").innerHTML =
      desk.history
        .map(
          (h) =>
            '<div class="line"><time>#' +
            pad(h.number) +
            "</time>" +
            h.bay +
            " 库 · " +
            safe(data.scenarios[h.scenario]) +
            '<span style="color:' +
            (h.state === "FINISHED" ? mint : red) +
            '">' +
            stateNames[h.state] +
            "</span><time>" +
            time(h.time) +
            "</time></div>",
        )
        .join("") || '<div class="empty">暂无演练记录</div>';
  }
  function render() {
    const r = desk.current,
      active = r && !r.done;
    if (r) {
      bay = r.bay;
      scenario = r.scenario;
    }
    $("scenario").value = scenario;
    $("rate").value = desk.rate;
    $("scenario").disabled = !!r;
    for (const btn of $("bay").children) {
      btn.disabled = !!r;
      btn.classList.toggle("selected", btn.dataset.bay === bay);
      btn.setAttribute("aria-pressed", String(btn.dataset.bay === bay));
    }
    $("start").disabled = busy;
    text(
      "start",
      !r ? "▶  开始演练" : r.done ? "准备下一轮" : desk.paused ? "▶  继续演练" : "Ⅱ  暂停演练",
    );
    for (const id of ["abort", "finish", "next"]) $(id).disabled = !active || busy;
    const elapsed = r?.time || 0;
    text("time", time(elapsed));
    text("remain", "剩余 " + Math.max(0, data.limit - elapsed).toFixed(1) + " s");
    $("spent").style.width = Math.min(100, (100 * elapsed) / data.limit) + "%";
    text("status", !r ? "待发车" : desk.paused ? "已暂停" : stateNames[r.state]);
    const failed = r?.done && r.state !== "FINISHED";
    $("status").style.color = failed ? red : !r ? blue : desk.paused ? amber : mint;
    $("spent").style.background = failed ? red : mint;
    text(
      "target",
      r
        ? r.done
          ? r.reason || "整圈完成"
          : pad(r.index + 1) + "  " + data.routes[bay][r.index].name
        : bay + " 库 · 起始区",
    );
    text("speed", (r?.speed || 0).toFixed(2));
    text("distance", r ? r.error.toFixed(2) : "—");
    text("yaw", (r?.angle ?? data.startHeading).toFixed(1));
    text("reverse", (r?.reverse || 0).toFixed(2));
    const completed = r?.events.filter((e) => e.state === "REACHED").length || 0;
    drawMap(r, completed);
    drawProgress(r, completed);
    records(r);
  }
  async function refresh() {
    if (busy) return;
    const ticket = ++generation;
    try {
      const snapshot = await request("/state");
      if (ticket !== generation) return;
      desk = snapshot;
      render();
      notice("");
    } catch (e) {
      if (ticket === generation) notice("无法同步演练状态 · " + e.message);
    }
  }
  async function command(action, fields = {}) {
    if (busy || !desk) return;
    busy = true;
    generation++;
    focus = null;
    render();
    try {
      desk = await request("", { action, revision: desk.revision, ...fields });
      notice("");
    } catch (e) {
      notice(e.message);
      try {
        desk = await request("/state");
      } catch (_) {}
    } finally {
      busy = false;
      render();
    }
  }
  async function init() {
    data = await request("/course");
    drawFloor();
    for (const [value, label] of Object.entries(data.scenarios))
      $("scenario").add(new Option(label, value));
    for (const value of data.rates) $("rate").add(new Option(value + " ×", value));
    data.stages.forEach((stage) => {
      const button = document.createElement("button");
      button.innerHTML = '<span class="bubble"></span>' + safe(stage) + "<small></small><em>›</em>";
      button.onclick = () => {
        if (desk) {
          focus = focus === stage ? null : stage;
          render();
        }
      };
      $("stages").append(button);
    });
    await refresh();
    $("bay").onclick = (e) => {
      if (e.target.dataset.bay && !desk.current) {
        bay = e.target.dataset.bay;
        render();
      }
    };
    $("scenario").onchange = (e) => {
      scenario = e.target.value;
      render();
    };
    $("rate").onchange = (e) => command("rate", { rate: Number(e.target.value) });
    $("start").onclick = () =>
      !desk.current
        ? command("start", { bay, scenario, rate: desk.rate })
        : command(desk.current.done ? "reset" : desk.paused ? "resume" : "pause");
    for (const key of ["next", "finish", "abort"]) $(key).onclick = () => command(key);
    $("expand").onclick = async () => {
      try {
        if (document.fullscreenElement) await document.exitFullscreen();
        else await document.querySelector(".map").requestFullscreen();
      } catch (_) {
        notice("此浏览器不支持全屏显示");
      }
    };
    const poll = async () => {
      await refresh();
      setTimeout(poll, desk?.current && !desk.current.done && !desk.paused ? 125 : 1200);
    };
    setTimeout(poll, 200);
  }
  init().catch((e) => notice("初始化失败，请刷新页面 · " + e.message));
})();
