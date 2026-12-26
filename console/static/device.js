"use strict";

// A separate, low-rate channel. A slow network check never blocks /api/live.
window.attachDeviceBar = function (idle) {
  const $ = id => document.getElementById(id);
  const dialog = $("deviceDialog");
  const report = $("deviceReport");
  const iface = $("deviceInterface"), profile = $("deviceProfile");
  const ssid = $("deviceSSID"), password = $("devicePassword");
  const buttons = {wired:"wiredConnect", wifi:"wifiConnect", recover:"deviceRecover"};
  let data, request = "", timer, generation = 0, selected = "", address = "", failure = "";
  function showReport(show) {
    report.hidden = !show;
    $("deviceDetails").setAttribute("aria-expanded", String(show));
  }
  const isNetwork = action => ["wired","wifi"].includes(action);
  const changing = () => Boolean((request && !["status","check","interfaces"].includes(request)) ||
    (data?.busy && ["connect","start","stop","recover"].includes(data.action)));
  const busy = () => Boolean((request && request !== "status") || data?.busy);
  const canCheck = () => Boolean(data && idle() && !data.blocked && !busy() && !dialog.open);
  const needsInspection = () => Boolean(data?.ip && !data.updated && !data.canStart && !data.canStop);
  function permitted(action) {
    if (!idle() || !data || busy() || failure || data.blocked) return false;
    if (isNetwork(action)) return !!data.canChange;
    if (action === "recover") return !!data.canRecover;
    return Boolean(data.ip && (action === "start" ? data.canStart : data.canStop));
  }
  function updateLocks() {
    for (const [action, id] of Object.entries(buttons)) $(id).disabled = !permitted(action);
    $("deviceCheck").disabled = !canCheck();
    $("deviceCheck").title = data?.blocked || (!idle() ? "停车并解除接管后可检查设备" : "按需检查连接和车端 ROS");
    $("rosSwitch").disabled = needsInspection() ? !canCheck() : !permitted(data?.running ? "stop" : "start");
    if (dialog.open) {
      if (!idle() || data?.ip !== address || !permitted(selected)) {
        dialog.close();
        return;
      }
      $("deviceApply").disabled = isNetwork(selected) &&
        (!iface.value || (profile.value === "new" && !ssid.value.trim()));
    }
  }
  function connection() {
    if (!data?.ip) return "未选择小车";
    if (data.waiting) return "车端已连接 · 等待 ROS";
    const online = data.online ?? data.connected;
    if (online === true) return "车端在线";
    if (online === false) return "等待车端连接";
    // Older status responses only describe the last inspection.
    if (data.running) return "上次检查 · 本组 ROS 运行中";
    if (data.mode === "idle") return "上次检查 · 本组 ROS 未启动";
    return "等待车端状态";
  }
  function render() {
    const checks = data?.checks || [];
    const activity = {connect:"正在连接小车", check:"正在自检", interfaces:"正在读取本机网络", start:"正在启动 ROS",
      stop:"正在停止本组 ROS", recover:"正在恢复连接"};
    const active = request && request !== "status" ? request : data?.action;
    const error = failure || (!busy() && data?.error);
    const status = busy() ? activity[active] || "正在读取设备状态" : connection();
    const message = $("deviceMessage");
    const alert = failure || (active !== "check" && error);
    message.textContent = alert || status;
    message.title = [status,error,data?.blocked].filter(Boolean).join(" · ");
    message.classList.toggle("warn", Boolean(alert));
    $("deviceIP").textContent = data?.ip || "未选小车";
    $("deviceUpdated").textContent = data?.updated
      ? "上次检查 " + new Date(data.updated * 1000).toLocaleTimeString("zh-CN",{hour12:false}) : "尚无结果";
    $("deviceResult").textContent = [...new Set([status,error || data?.message,data?.blocked].filter(Boolean))].join("  ·  ");
    $("checkList").replaceChildren(...checks.map(item => {
      const row = document.createElement("div"), label = document.createElement("strong"), detail = document.createElement("span");
      const kind = ["ok","error"].includes(item.state) ? item.state : "warn";
      row.className = "checkItem " + kind;
      label.textContent = ({ok:"✓ ",warn:"△ ",error:"× "})[kind] + item.name;
      detail.textContent = item.detail || "";
      row.append(label,detail);
      return row;
    }));
    const inspect = needsInspection();
    $("rosSwitch").textContent = inspect ? "核对 ROS 状态" : data?.running ? "停止本组 ROS" : "启动整套 ROS";
    $("rosSwitch").classList.toggle("running", Boolean(data?.running));
    $("rosSwitch").title = data?.blocked || (inspect ? "仅检查，启停需另行确认" :
      data?.running ? "仅停止本组流程" : "启动小车本组 ROS 11321");
    updateLocks();
  }
  async function send(action, extra = {}) {
    clearTimeout(timer);
    const id = ++generation;
    request = action;
    if (action !== "status") {
      failure = "";
      if (action !== "interfaces") showReport(true);
      render();
    }
    try {
      const response = await fetch("/api/device", {method:"POST", headers:{"Content-Type":"application/json"},
        body:JSON.stringify({action,...extra}), signal:AbortSignal.timeout(5000)});
      const result = await response.json();
      if (id !== generation) return;
      if (!response.ok) throw new Error(result.error || "操作被拒绝，请重新检查");
      data = result;
      failure = "";
    } catch (e) {
      if (id !== generation) return;
      if (data) data = {...data, busy:false};
      failure = e.name === "Error" ? e.message : "设备服务未响应，请自检。未自动重发操作";
    } finally {
      if (id === generation) {
        request = "";
        render();
        timer = setTimeout(() => send("status"), data?.busy ? 680 : 5000);
      }
    }
  }
  function networkChoices(mode) {
    const devices = (data.network?.interfaces || []).filter(d => d.type === mode);
    const saved = (data.network?.profiles || []).filter(p => p.type === mode);
    iface.replaceChildren(...devices.map(d => new Option(
      d.name + " · " + (d.connected ? "已连接 " + (d.ip || "") : "未连接"), d.name)));
    if (!devices.length) iface.add(new Option("未找到相应网卡，取消后重新自检", ""));
    else iface.value = (devices.find(d => d.connected) || devices[0]).name;
    function refreshProfiles() {
      const nic = devices.find(d => d.name === iface.value);
      profile.replaceChildren(new Option("沿用当前线路，仅验证", ""),
        ...saved.map(p => new Option(p.name + (p.id === nic?.profile ? " · 当前" : ""),p.id)));
      if (mode === "wifi") profile.add(new Option("连接新热点…","new"));
      if (!nic?.connected && !saved.length && mode === "wifi") profile.value = "new";
      refreshFields();
    }
    function refreshFields() {
      const fresh = mode === "wifi" && profile.value === "new";
      password.value = ssid.value = "";
      $("ssidLabel").hidden = $("passwordLabel").hidden = !fresh;
      $("networkHint").textContent = fresh ? "NetworkManager 可能保存新热点。操作台不会保存密码。" :
        "选择已保存的配置可切换网络。沿用当前线路时不会更改网卡配置。";
      updateLocks();
    }
    $("deviceAddress").value = "";
    iface.onchange = refreshProfiles;
    profile.onchange = refreshFields;
    ssid.oninput = updateLocks;
    refreshProfiles();
  }
  async function confirm(action) {
    if (!permitted(action) || dialog.open) return;
    if (isNetwork(action)) {
      await send("interfaces");
      if (!permitted(action) || dialog.open) return;
    }
    selected = action;
    address = data.ip;
    const network = isNetwork(action);
    const copy = {
      start:["启动本组 ROS · 11321", "将远程启动 " + address + " 的传感器、底盘、融合定位和导航节点。成功后切换至本组观测，自动驾驶仍需单独确认。",
        "底盘将上电，转向轮可能回中。请确认现场已交接、车辆已停稳、周围安全且有人看护。","已确认，启动 ROS"],
      stop:["停止本组 ROS · 11321", "将停止 " + address + " 上由本组管理的 ROS 会话。共享 ROS 不受影响。",
        "请先结束任务，确认小车停稳并已交接。紧急停车请用主界面的停止按钮。","确认停止 ROS"],
      recover:["恢复小车连接", "重新连接 " + (address || "当前小车") + "，重建本机 RViz 和遥测链路。必要时恢复已部署的车端常驻服务，或在停稳后重试本组预览导航。",
        "观察画面可能短暂中断。恢复操作不会给底盘上电或发起自动驾驶。","确认恢复"],
      connect:[(action === "wired" ? "有线" : "热点") + "连接", "连接并验证小车 SSH，通过后设为本组观测与控制目标。",
        "切换时连接可能中断。同车新地址验证通过后会记录主机公钥。请确认已停稳并交接。","确认连接"]
    }[network ? "connect" : action];
    ["deviceTitle","deviceInfo","deviceWarning","deviceApply"].forEach((id,i) => $(id).textContent = copy[i]);
    $("connectionFields").hidden = !network;
    if (network) networkChoices(action);
    dialog.showModal();
    updateLocks();
  }
  $("deviceDetails").onclick = () => showReport(report.hidden);
  $("closeReport").onclick = () => showReport(false);
  $("deviceCheck").onclick = () => { if (canCheck()) return send("check"); };
  $("rosSwitch").onclick = () => needsInspection() ? $("deviceCheck").onclick() :
    confirm(data?.running ? "stop" : "start");
  for (const [action,id] of Object.entries(buttons)) $(id).onclick = () => confirm(action);
  $("deviceCancel").onclick = () => dialog.close();
  dialog.onclose = () => { password.value = ssid.value = ""; updateLocks(); };
  $("deviceApply").onclick = () => {
    if (!dialog.open || !document.hasFocus() || !permitted(selected) || data.ip !== address) return dialog.close();
    const payload = {confirm:true};
    if (isNetwork(selected)) {
      const fresh = profile.value === "new";
      Object.assign(payload,{mode:selected, interface:iface.value, profile:fresh ? "" : profile.value,
        ip:$("deviceAddress").value.trim(), ssid:fresh ? ssid.value : "", password:fresh ? password.value : ""});
    } else if (selected !== "recover") payload.ip = address;
    dialog.close();
    send(isNetwork(selected) ? "connect" : selected, payload);
    password.value = payload.password = "";
  };
  updateLocks();
  send("status");
  return {updateLocks, changing};
};
