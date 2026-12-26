// Run with node tests/test_manual_ui.cjs. No browser, ROS or network.
"use strict";
const {test} = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");
const script = fs.readFileSync(path.join(__dirname, "../console/static/live.js"), "utf8");
const flush = () => new Promise(resolve => setImmediate(resolve));

class Element extends EventTarget {
  classList = {toggle(){}, remove(){}, add(){}};
  dataset = {};
  setAttribute(){}
  setPointerCapture(){}
  after(node) {this.next = node;}
  replaceChildren(...nodes) {this.children = nodes;}
  getBoundingClientRect() {return {width:0, height:0};}
  getContext() {return {setTransform(){}, clearRect(){}};}
  click() {if (!this.disabled) return this.onclick();}
  showModal() {this.open = true;}
  close(value) {
    this.open = false;
    this.returnValue = value;
    this.dispatchEvent(new Event("close"));
  }
}

async function desk() {
  const nodes = {}, $ = id => nodes[id] ??= new Element();
  $("linear").value = "0.10";
  $("angular").value = "0.24";
  const pad = $("pad");
  pad.dataset.key = "wa";
  const window = new EventTarget();
  const document = Object.assign(new EventTarget(), {
    createElement:() => new Element(),
    getElementById:$, querySelector:$, querySelectorAll:s => s === "[data-key]" ? [pad] : [],
    hasFocus:() => true,
  });
  const timers = new Set();
  let now = 0;
  const timer = (fn, delay, repeat) => {
    const t = {fn, at:now+delay, repeat};
    timers.add(t);
    return t;
  };
  const tick = async (ms = 100) => {
    const end = now + ms;
    for (;;) {
      const t = [...timers].sort((a,b) => a.at - b.at)[0];
      if (!t || t.at > end) break;
      now = t.at;
      if (t.repeat) t.at += t.repeat;
      else timers.delete(t);
      // The next pulse can run while a watch is still in flight.
      t.fn();
      await flush();
    }
    now = end;
  };
  const state = {
    profile:"shared", mode:"manual", armed:false, frame:1, revision:1, bay:"B", blocked:"",
    sample:{connected:false, scan:null, scan_age:90, route:"shared"},
    image:null, map:{mode:"live",state:"loading"}, task:{state:"IDLE"},
    recording:{state:"idle"}, survey:{state:"idle"},
  };
  const requests = [];
  const calls = action => requests.filter(p => p.action === action);
  const drive = () => calls("drive").map(p => p.key);
  const backend = {
    watch(p) {
      state.frame++;
      return {...state, owned:state.armed && p.token === "manual", autoOwned:state.mode === "auto" && p.owner === "mission"};
    },
    arm() {state.armed = true; return {token:"manual", frame:state.frame};},
    manual_status(p) {
      return {frame:++state.frame, mode:state.mode, owned:state.armed && p.token === "manual",
        armed:state.armed, blocked:state.blocked || !state.sample, connected:!!state.sample?.connected,
        paused:!!state.paused, pauseReason:state.pauseReason || ""};
    },
    drive() {return {ok:true, paused:false, frame:state.frame};},
    disarm() {state.armed = false;},
    stop() {
      state.armed = false;
      state.mode = "manual";
      state.task = {state:"ABORTED"};
    },
  };
  async function fetch(url, opts) {
    if (url === "/api/race/course") return {json:() => ({routes:{},stages:[]})};
    assert.equal(url, "/api/live");
    const p = JSON.parse(opts.body);
    requests.push(p);
    const result = structuredClone(await backend[p.action]?.(p) ?? {ok:true});
    return {ok:!result.error, json:() => result};
  }
  vm.runInNewContext(script, {
    document, window, fetch, AbortSignal, devicePixelRatio:1, ResizeObserver:class {observe(){}},
    performance:{now:() => now}, setTimeout:(fn,n) => timer(fn,n), setInterval:(fn,n) => timer(fn,n,n),
    clearTimeout:t => timers.delete(t), clearInterval:t => timers.delete(t),
  });
  await flush();
  function key(code, down = true, repeat = false) {
    const e = new Event(down ? "keydown" : "keyup", {cancelable:true});
    Object.assign(e, {code, repeat});
    window.dispatchEvent(e);
    return e.defaultPrevented;
  }
  async function confirm(id, ok = true) {
    $(id).click();
    assert.equal($("dialog").open, true);
    $("dialog").close(ok ? "ok" : "cancel");
    await flush();
  }
  const delay = (ms, value) => new Promise(resolve => timer(() => resolve(value), ms));
  return {state,$,pad,window,document,backend,calls,drive,tick,key,confirm,delay,
    now:() => now, intervals:() => [...timers].filter(t => t.repeat).length};
}

test("preflight renders the watch results only, preserves manual ownership and allows space to stop", async () => {
  const {$,state,calls,key,tick,confirm,drive} = await desk();
  state.preflight = ["激光过期", "move_base 未连接"];
  state.sample.scan_issue = "扫描间隔 1.2 秒";
  await tick();
  assert.equal($("scanStatus").title, state.sample.scan_issue);
  $("preflight").click();
  assert.equal($("preflightDialog").open, true);
  assert.deepEqual($("preflightIssues").children.map(li => li.textContent), state.preflight);
  state.preflight = [];
  await tick();
  assert.match($("preflightSummary").textContent, /通过.*仍需驾驶员确认/);
  assert.equal($("preflightIssues").children.length, 0);
  $("preflightDialog").close();
  await confirm("arm");
  state.sample.connected = true;
  await tick();
  key("KeyW");
  $("preflight").click();
  assert.equal($("preflightDialog").open,false);
  key("KeyW", false);
  await tick();
  $("preflight").click();
  key("KeyW");
  assert.deepEqual(drive(), ["w",""]);
  assert.equal(calls("disarm").length,0);
  key("Space");
  assert.equal($("preflightDialog").open,false);
  assert.equal(calls("stop").length,1);
  for (const op of ["task_start","task_reset","task_launch","map","relocate"])
    assert.equal(calls(op).length,0);
  state.mode = "auto";
  await tick();
  assert.equal($("preflight").disabled,true);
});

test("handover is explicit, first held key survives the arm and connection delay without RViz or scans", async () => {
  const {$,state,backend,calls,drive,key,confirm,tick} = await desk();
  assert.equal($("authority").textContent,"手动待命");
  key("KeyW");
  await confirm("arm", false);
  assert.equal(calls("arm").length,0);
  let finish;
  const arm = backend.arm;
  backend.arm = () => new Promise(resolve => finish = () => resolve(arm()));
  await confirm("arm");
  assert.equal(calls("arm")[0].handover, true);
  key("KeyW");
  finish();
  await flush();
  await tick();
  assert.deepEqual(drive(),[]);
  state.sample.connected = true;
  await tick();
  assert.deepEqual(drive(),["w"]);
  key("ArrowUp");
  key("KeyW",false);
  key("KeyD");
  await tick(85);
  key("ArrowUp",false);
  assert.deepEqual(drive(),["w","wd","wd",""]);
  assert.deepEqual(calls("drive").map(p => p.n), [1,2,3,4]);
  await tick(400);
  assert.equal(drive().length,4);
});

for (const reason of ["release","expiry","blur","lost link","conflict"]) {
  test("a pending press is discarded on " + reason, async () => {
    const {state,window,key,confirm,tick,drive} = await desk();
    await confirm("arm");
    key("KeyW");
    if (reason === "release") key("KeyW",false);
    if (reason === "expiry") await tick(450);
    if (reason === "blur") window.dispatchEvent(new Event("blur"));
    if (reason === "lost link") {
      const sample = state.sample;
      state.sample = null;
      await tick();
      state.sample = sample;
    }
    if (reason === "conflict") {
      state.blocked = "其他控制源活动中";
      await tick();
      state.blocked = "";
    }
    state.sample.connected = true;
    await tick();
    key("KeyW",true,true);
    await tick();
    assert.deepEqual(drive(),[]);
  });
}

test("pointer release stops immediately, loss of control cannot replay a held key", async () => {
  const {state,pad,drive,key,calls,confirm,tick} = await desk();
  await confirm("arm");
  const event = {button:0, pointerId:7, isPrimary:true, preventDefault(){}};
  pad.onpointerdown(event);
  state.sample.connected = true;
  await tick();
  pad.onlostpointercapture(event);
  assert.deepEqual(drive(), ["wa",""]);
  key("ArrowDown");
  state.sample.connected = false;
  await tick();
  assert.equal(calls("disarm").at(-1).token,"manual");
  const before = drive();
  state.sample.connected = true;
  await tick();
  key("ArrowDown",true,true);
  await tick();
  assert.deepEqual(drive(),before);
});

test("a late arm reply after focus loss can only release the original session", async () => {
  const {backend,window,key,confirm,drive,calls} = await desk();
  let finish;
  backend.arm = () => new Promise(resolve => finish = resolve);
  await confirm("arm");
  key("KeyW");
  window.dispatchEvent(new Event("blur"));
  finish({token:"late"});
  await flush();
  assert.deepEqual(drive(), []);
  assert.equal(calls("disarm").at(-1).token,"late");
  assert.equal(calls("stop").length,0);
});

test("a stalled watch cannot invalidate a fresh manual channel", async () => {
  const {state,backend,key,confirm,tick,drive,calls} = await desk();
  await confirm("arm");
  state.sample.connected = true;
  await tick();
  const watch = backend.watch;
  let finish;
  backend.watch = p => new Promise(resolve => {
    const stale = {...watch(p), armed:false, sample:null, owned:false};
    finish = () => resolve(stale);
  });
  key("KeyW");
  await tick(650);
  assert.equal(calls("disarm").length,0);
  assert.equal(drive().length,11);
  assert.ok(calls("drive").at(-1).frame > calls("drive")[0].frame);
  backend.watch = watch;
  finish();
  await flush();
  await tick(100);
  key("KeyW",false);
  assert.equal(drive().at(-1),"");
  assert.equal(calls("disarm").length,0);
});

for (const failure of ["reordered", "dropped"]) {
  test("one minute held with delayed watch and isolated " + failure + " drive replies", async () => {
    const {state,backend,confirm,tick,key,drive,calls,delay,now,intervals} = await desk();
    await confirm("arm");
    state.sample.connected = true;
    await tick();
    const frame = () => 10 + Math.floor(now()/75);
    const status = backend.manual_status;
    backend.manual_status = p => delay(20, {...status(p), frame:frame()});
    backend.watch = () => delay(320, {...state, frame:frame()});
    backend.drive = p => {
      const reply = {ok:true, paused:false, frame:frame()};
      if (p.key && p.n % 79 === 0) {
        if (failure === "dropped") throw new TypeError("network reset");
        return delay(190, reply);
      }
      return delay(62, reply);
    };
    key("ArrowUp");
    for (let i = 0; i < 60; i++) {
      await tick(1000);
      assert.equal(drive().at(-1), "w", "unexpected stop after " + (i+1) + "s");
      assert.equal(intervals(), 2, "one control poll and one key interval only");
    }
    key("ArrowUp", false);
    assert.equal(drive().at(-1), "");
    assert.equal(drive().filter(k => !k).length, 1);
    await tick(400);
    assert.equal(intervals(), 1);
    assert.equal(calls("disarm").length, 0);
  });
}

test("held arrows consume browser repeats without scrolling, changing speed or extra pulses", async () => {
  const {state,confirm,tick,key,drive} = await desk();
  await confirm("arm");
  state.sample.connected = true;
  await tick();
  assert.equal(key("ArrowDown"), true);
  for (let i=0; i<20; i++) assert.equal(key("ArrowDown", true, true), true);
  assert.deepEqual(drive(), ["s"]);
  key("ArrowDown",false);
  assert.deepEqual(drive(), ["s",""]);
});

test("an explicit drive refusal stops immediately even when the status channel is healthy", async () => {
  const {state,backend,confirm,tick,key,drive} = await desk();
  await confirm("arm");
  state.sample.connected = true;
  await tick();
  backend.drive = p => p.key ? {error:"接管已解除"} : {ok:true,frame:state.frame};
  key("KeyW");
  await flush();
  assert.deepEqual(drive(), ["w",""]);
  key("KeyW",true,true);
  await tick(400);
  assert.deepEqual(drive(), ["w",""]);
});

test("lost control acknowledgements stop, disarm and never replay on reconnect", async () => {
  const {state,backend,key,confirm,tick,drive,calls} = await desk();
  await confirm("arm");
  state.sample.connected = true;
  await tick();
  const check = backend.manual_status;
  backend.manual_status = backend.drive = () => new Promise(() => {});
  key("KeyW");
  await tick(349);
  assert.equal(calls("disarm").length, 0);
  const last = drive();
  await tick(1);
  assert.deepEqual(drive(), last);
  assert.equal(calls("disarm").at(-1).token,"manual");
  const before = drive();
  backend.manual_status = check;
  key("KeyW",true,true);
  await tick(200);
  assert.deepEqual(drive(),before);
});

test("paused with temporary blocking retries neutral and requires physical release", async () => {
  const {state,backend,key,confirm,tick,drive,calls,$} = await desk();
  await confirm("arm");
  state.sample.connected = true;
  await tick();
  key("KeyW");
  await flush();
  state.paused = true;
  state.pauseReason = "车端回执滞后";
  state.blocked = "等待车端实时回执";
  backend.drive = p => ({ok:!p.key || !state.paused, frame:state.frame, paused:state.paused});
  await tick(120);
  assert.equal(drive().at(-1),"");
  assert.match($("hint").textContent, /手动暂停 · 车端回执滞后/);
  state.paused = false;
  state.blocked = "";
  await tick(150);
  assert.doesNotMatch($("hint").textContent, /车端回执滞后/);
  assert.ok(drive().filter(k => !k).length >= 2);
  const before = drive();
  key("KeyW", true, true);
  key("KeyS");
  await tick(150);
  assert.deepEqual(drive(),before);
  key("KeyW",false);
  key("KeyW");
  key("KeyW",false);
  assert.deepEqual(drive().slice(-2),["w",""]);
  assert.equal(calls("disarm").length,0);
});

test("healthy independent control link tolerates a 281–349ms response gap during a physical hold", async () => {
  const {state,backend,key,confirm,tick,drive,calls,delay} = await desk();
  await confirm("arm");
  state.sample.connected = true;
  await tick();
  const driveReply = backend.drive, check = backend.manual_status;
  const frame = state.frame;
  backend.manual_status = p => ({...check(p), frame});
  backend.drive = p => p.key ? delay([281, 315, 349][p.n % 3], {...driveReply(p), frame}) : driveReply(p);
  key("KeyW");
  await tick(349);
  assert.deepEqual(drive(), Array(6).fill("w"));
  backend.manual_status = check;
  await tick(400);
  assert.ok(drive().every(k => k === "w"));
  key("KeyW", false);
  const stopped = drive();
  assert.equal(stopped.at(-1),"");
  backend.drive = driveReply;
  key("KeyW",true,true);
  await tick(400);
  assert.deepEqual(drive(),stopped);
  key("KeyS");
  key("KeyS",false);
  assert.deepEqual(drive().slice(-2),["s",""]);
  assert.equal(calls("disarm").length,0);
});

test("late drive and manual status replies cannot restart a timed-out session", async () => {
  const {state,backend,key,confirm,tick,drive,calls,delay} = await desk();
  await confirm("arm");
  state.sample.connected = true;
  await tick();
  const check = backend.manual_status;
  backend.manual_status = p => delay(380, check(p));
  backend.drive = () => delay(360, {ok:true, frame:state.frame});
  key("KeyW");
  await tick(350);
  assert.equal(calls("disarm").length, 1);
  const stopped = drive();
  await tick(800);
  key("KeyW",true,true);
  await tick(300);
  assert.deepEqual(drive(),stopped);
});

test("an overtaken control reply cannot overwrite a later confirmed press", async () => {
  const {state,backend,key,confirm,tick,drive,calls,$} = await desk();
  await confirm("arm");
  state.sample.connected = true;
  await tick();
  let finish;
  const check = backend.manual_status;
  backend.manual_status = p => new Promise(resolve => {
    const stale = {...check(p), owned:false, paused:true, pauseReason:"早前暂停"};
    finish = () => resolve(stale);
  });
  await tick();
  key("KeyW");
  await flush();
  backend.manual_status = check;
  finish();
  await flush();
  assert.doesNotMatch($("hint").textContent, /早前暂停/);
  await tick(180);
  key("KeyW", false);
  assert.deepEqual(drive(),["w","w","w","w",""]);
  assert.equal(calls("disarm").length,0);
});

for (const reason of ["blur","pagehide","hidden"]) {
  test(reason + " releases a live session without replay", async () => {
    const {state,window,document,key,confirm,tick,drive,calls} = await desk();
    await confirm("arm");
    state.sample.connected = true;
    await tick();
    key("KeyW");
    if (reason === "hidden") {
      document.hidden = true;
      document.dispatchEvent(new Event("visibilitychange"));
      document.hidden = false;
    } else window.dispatchEvent(new Event(reason));
    key("KeyW",true,true);
    await tick(400);
    assert.equal(calls("disarm").length,1);
    assert.deepEqual(drive(),["w"]);
  });
}

test("reopening a resident trial can confirm the live checkpoint without replaying a launch", async () => {
  const {state,$,backend,window,document,calls,tick} = await desk();
  Object.assign(state, {profile:"team", mode:"auto", autonomous:true, vehicleOnline:true,
    canControl:true, sample:{trial:true, residentTrial:true},
    task:{id:"race", state:"NAVIGATING", trial:true, active:true, index:2}});
  await tick(200);
  assert.match($("onboardDetail").textContent, /断网续行/);
  window.dispatchEvent(new Event("pagehide"));
  document.hidden = true;
  document.dispatchEvent(new Event("visibilitychange"));
  await tick(2000);
  Object.assign(state.task, {state:"AWAITING", next_name:"上坡"});
  document.hidden = false;
  await tick(650);
  assert.equal(calls("stop").length + calls("task_launch").length + calls("trial_continue").length, 0);
  const button = $("begin").next;
  assert.equal(button.textContent, "确认上坡");
  backend.trial_continue = () => state;
  const pending = button.click();
  assert.match($("description").textContent, /断网期间无法远程停车/);
  $("dialog").close("ok");
  await pending;
  assert.deepEqual(calls("trial_continue"), [{action:"trial_continue", confirm:true, revision:1, run_id:"race", index:2}]);
});

test("an obstruction requires a clear corridor and a click for the same incident", async () => {
  const {state,$,backend,calls,tick} = await desk();
  Object.assign(state, {profile:"team", mode:"auto", autonomous:true, vehicleOnline:true,
    canControl:true, sample:{trial:true, residentTrial:true},
    task:{id:"race", state:"OBSTACLE_HOLD", trial:true, active:true, index:2,
      next_name:"过坡", hold_id:1, confirmation_issue:"前方近障"}});
  await tick(200);
  const button = $("begin").next;
  assert.equal(button.textContent,"继续当前路段");
  assert.equal(button.disabled,true);
  delete state.task.confirmation_issue;
  await tick(650);
  assert.equal(calls("trial_continue").length,0);
  const stale = button.click();
  state.task = {...state.task, hold_id:2};
  await tick(200);
  $("dialog").close("ok");
  await stale;
  assert.equal(calls("trial_continue").length,0);
  backend.trial_continue = () => state;
  const pending = button.click();
  $("dialog").close("ok");
  await pending;
  assert.deepEqual(calls("trial_continue"), [{action:"trial_continue",confirm:true,revision:1,run_id:"race",index:2,hold_id:2}]);
});

test("an empty global plan can only be retried from its own paused segment", async () => {
  const {state,$,backend,calls,tick} = await desk();
  Object.assign(state, {profile:"team", mode:"auto", autonomous:true, vehicleOnline:true,
    canControl:true, sample:{trial:true, residentTrial:true},
    task:{id:"race", state:"PLAN_HOLD", trial:true, active:true, index:1,
      next_name:"坡前对正", hold_id:3, detail:"全局规划无路"}});
  await tick(200);
  const button = $("begin").next;
  assert.equal(button.textContent,"重新规划当前路段");
  assert.equal(calls("trial_continue").length,0);
  backend.trial_continue = () => state;
  const pending = button.click();
  $("dialog").close("ok");
  await pending;
  assert.deepEqual(calls("trial_continue"), [{action:"trial_continue",confirm:true,revision:1,run_id:"race",index:1,hold_id:3}]);
});

test("an observer cannot steer or renew another page's control", async () => {
  const {state,$,key,tick,drive,calls} = await desk();
  state.armed = true;
  state.sample.connected = true;
  await tick();
  assert.equal($("arm").disabled,true);
  key("KeyW");
  await tick();
  assert.deepEqual(drive(),[]);
  assert.equal(calls("watch").at(-1).token,undefined);
  state.armed = false;
  state.mode = "auto";
  state.task = {active:true,state:"STARTING"};
  await tick(200);
  assert.equal(calls("watch").at(-1).owner,undefined);
});

test("unconfirmed parking requires separate physical acknowledgement", async () => {
  const {state,$,calls,confirm,tick} = await desk();
  state.mode = "unconfirmed";
  state.task = {state:"UNCONFIRMED"};
  await tick();
  await confirm("arm",false);
  assert.equal(calls("arm").length,0);
  await confirm("arm");
  assert.match($("title").textContent, /核实停车/);
  assert.equal(calls("arm").at(-1).ackStop,true);
});

test("space overrides a late launch reply and does not keep it alive", async () => {
  const {backend,state,key,confirm,tick,calls} = await desk();
  state.task = {state:"LOCALIZING",active:true,preparing:true};
  await tick();
  let finish;
  backend.task_launch = () => new Promise(resolve => finish = resolve);
  await confirm("begin");
  key("Space");
  finish({...state,mode:"auto",owner:"late"});
  await flush();
  await tick();
  assert.equal(calls("stop").length,1);
  assert.equal(calls("watch").at(-1).owner,undefined);
});

test("preparation and blocked launch stay manual, successful launch alone transfers ownership", async () => {
  const {state,$,backend,drive,key,calls,confirm,tick} = await desk();
  await confirm("arm");
  state.sample.connected = true;
  await tick();
  backend.task_start = backend.task_reset = () => {
    state.map = {id:5,mode:"race",state:"matched"};
    state.task = {state:"LOCALIZING",active:true,preparing:true};
    return state;
  };
  await $("begin").click();
  assert.equal(calls("task_start")[0].token, "manual");
  assert.equal(calls("task_launch").length,0);
  await confirm("begin",false);
  assert.equal(calls("task_launch").length,0);
  backend.task_launch = () => {
    state.task.state = "BLOCKED";
    return state;
  };
  await confirm("begin");
  key("KeyW");
  key("KeyW",false);
  assert.deepEqual(drive(),["w",""]);
  assert.equal(calls("stop").length,0);
  await $("begin").click();
  backend.task_launch = () => {
    state.mode = "auto";
    state.armed = false;
    state.task = {state:"STARTING",active:true};
    return {...state,owner:"mission"};
  };
  await confirm("begin");
  assert.equal(calls("task_launch").at(-1).confirm, true);
  await tick();
  assert.equal(calls("watch").at(-1).owner, "mission");
  key("KeyW");
  assert.deepEqual(drive(),["w",""]);
  const takeover = $("arm").click();
  await flush();
  await tick(200);
  assert.equal(calls("stop").length,1);
  assert.equal(calls("arm").length,1);
  $("dialog").close("ok");
  await takeover;
  await tick();
  assert.equal(calls("arm").length,2);
  assert.equal(calls("map").length,0);
  assert.equal($("mapChoice").value,"race");
});
