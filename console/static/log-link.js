// Show recording status without loading samples or changing the simulation.
(() => {
  const link = document.querySelector("a[href='/telemetry']");
  if (!link) return;
  const check = async () => {
    try {
      const r = await fetch("/api/telemetry", { cache: "no-store" });
      const s = await r.json();
      const fresh = s.synced && s.now - s.synced < 8;
      const on = ["team", "shared"].includes(s.desired);
      const live = on && fresh && s.remote.running && s.remote.age !== null && s.remote.age < 4;
      const message = s.error
        ? "重连中"
        : s.desired === "stopping"
          ? "停止中"
          : s.desired === "pull"
            ? "补传中"
            : live
              ? "采集中"
              : on
                ? "连接中"
                : "";
      link.textContent = (message ? "● " : "") + "实车日志";
      link.style.color = s.error ? "#ffb359" : live ? "#4fe1be" : "";
      link.title = message || "查看车端采样记录";
    } catch {
      link.textContent = "实车日志";
      link.style.color = "";
      link.title = "未能获取日志状态";
    }
    setTimeout(check, 4000);
  };
  check();
})();
