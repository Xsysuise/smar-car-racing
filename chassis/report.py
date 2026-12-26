"""Render a self-contained report from the current performance run."""

import json
from html import escape
from pathlib import Path
import sys

from competition.course import course
from competition.mission import LIMIT


def render(folder):
    def load(name):
        return json.loads((folder / name).read_text())

    sweep = load("sweep.json")
    checks = load("chassis.json")["routes"]
    trials = load("trial.json")
    vision = [json.loads(line) for line in (folder / "vision.jsonl").read_text().splitlines()]
    # Stop the comparison if route data changed during the run.
    sections = []
    for bay, static, batch in zip("AB", checks, sweep["routes"]):
        runs = [r for r in trials if r["bay"] == bay]
        plain, corrected, fault = runs
        legs = course(bay)
        keys = [l.key for l in legs]
        if (bay != static["bay"] or bay != batch["bay"]
                or any([l["key"] for l in data["legs"]] != keys for data in (static, batch))
                or [l["key"] for l in corrected["legs"]] != keys[:len(corrected["legs"])]):
            raise ValueError("各实验路线不一致")
        # Same nominal steering sequence, checked independently by scalar and tensor code.
        for a, b in zip(static["legs"], batch["legs"]):
            if (abs(a["end_m"] - b["corrected_m"]) > 1e-5 or
                    abs(a["stock_end_m"] - b["stock_m"]) > 1e-5):
                raise ValueError("标称转角的批量仿真与标量仿真不一致")
        reverse = sum(abs(l["distance_m"]) for l in corrected["legs"] if l["distance_m"] < 0)
        rows = []
        for leg, actual, nominal in zip(legs, corrected["legs"], static["legs"]):
            duration = actual["steps"] * 0.1
            rows.append(f"""<tr><td>{escape(leg.name)}</td><td>{nominal['gear']:+d}</td>
                <td>{actual['distance_m']:+.2f}</td><td>{duration:.1f}</td>
                <td><meter min="0" max="1" value="{duration / leg.timeout}"></meter>
                {leg.timeout - duration:.1f}</td><td>{actual['error_m']*1000:.1f}</td></tr>""")
        def status(run):
            return "完成" if run["state"] == "FINISHED" else "终止于" + escape(
                next(l.name for l in legs if l.key == run["last"]))
        reserve = LIMIT - corrected["elapsed_s"]
        sections.append(f"""
        <section><h2>{bay} 库　{status(corrected)}</h2>
        <strong>{corrected['elapsed_s']:.1f} s</strong>　剩余 {reserve:.1f} s　
        车身重叠 {corrected['hits']} 帧　倒车 {reverse:.2f} m
        <p>仅按参考弯度行驶时{status(plain)}。加上横向和航向反馈后{status(corrected)}。
        最后直退 {corrected['reverse_parking_m']:.3f} m。</p>
        <p>后方缺测试验{status(fault)}，末速 {fault['final_speed']:.3f} m/s。
        {escape(fault['detail'])}</p>
        <details open><summary>展开或收起逐段数据</summary>
        <table><thead><tr><th>路段</th><th>档位</th><th>里程 m</th><th>用时 s</th>
        <th>分段剩余 s</th><th>终点误差 mm</th></tr></thead><tbody>{''.join(rows)}</tbody></table>
        </details>
        <h3>参数敏感性 · {batch['cases']:,} 组</h3>
        <p>单独按后轴弧长和梯形速度估算，整圈约 {batch['fastest_s']:.1f} 至
        {batch['slowest_s']:.1f} 秒。较慢一端仅余 <b>{batch['reserve_s']:.1f} 秒</b>。
        固定档位下，误差上界最小的转角取整补偿为 {batch['recommended_simulation_offset_pwm']:+.2f} 个 PWM 计数。</p></section>""")

    first = vision[0]
    phases = list(dict.fromkeys(f["phase"] for f in vision))
    deck = first["front"]["ramp"]
    return f"""<!doctype html><html lang="zh-CN"><meta charset="utf-8">
    <title>SCORPIO · V4 离线性能</title><style>
    body{{max-width:1280px;margin:36px auto;background:#09121d;color:#dcebf6;
    font:15px/1.65 system-ui,sans-serif;padding:0 25px;font-variant-numeric:tabular-nums}}
    main{{display:grid;grid-template-columns:repeat(auto-fit,minmax(520px,1fr));gap:18px}}
    section{{background:#101f2e;border:1px solid #264257;padding:20px;border-radius:10px}}
    h1,h2{{margin:0 0 10px}}h3,summary,strong{{color:#66e3cc}}strong{{font-size:26px}}
    p{{color:#b7cadd}}b{{color:#ffcb7b}}table{{width:100%;margin-top:12px;border-collapse:collapse}}
    td,th{{padding:6px;text-align:right;border-bottom:1px solid #284053;white-space:nowrap}}
    td:first-child,th:first-child{{text-align:left}}th{{font-weight:500;color:#aac4d6}}
    meter{{width:48px}}summary{{cursor:pointer}}small{{letter-spacing:2px;color:#66e3cc}}
    </style><small>SCORPIO　/　V4　/　{escape(sweep["device"])}</small>
    <h1>整圈用时与倒车误差</h1><b>仅限离线评估 · 实车禁发</b>
    <p>连续仿真沿用比赛状态机。每 100 ms 更新一次后轴模型，跨段保留车姿，按静态地图计算车身重叠。
    反馈使用理想位姿。这里未运行 TEB，也未模拟真实定位噪声、打滑、坡道阻力或动态避障。</p>
    <main>{''.join(sections)}</main>
    <h2>合成感知回放</h2>
    <p>坡道入口前向 {deck['entry_x_m']:.2f} m，首帧低矮物体前向 {first['front']['nearest_raised_x_m']:.2f} m。
    双墙拟合相对中线 {first['corridor']['lateral_m']:+.2f} m。阶段为 {' → '.join(phases)}。
    这组无纹理平面不提供可靠视觉位移，运动测试另用带纹理的合成图像。</p>
    <p>批量实验把轮速比例从 90% 变到 110%，转角增益从 96% 变到 104%，零偏从 −0.4° 变到 +0.4°，
    取整补偿从 −0.5 变到 +1.5。每段重置位姿，独立估计末端误差及时间。网格覆盖不能用来推算完赛概率。</p>
    </html>"""


if __name__ == "__main__":
    folder = Path(sys.argv[1])
    target = folder / "index.html"
    target.write_text(render(folder), encoding="utf-8")
    print(target)
