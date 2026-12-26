// Run with node tests/test_device_ui.cjs. All API responses and timers are local fakes.
"use strict";
const {test} = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const vm = require("node:vm");
const path = require("node:path");
const script = fs.readFileSync(path.join(__dirname, "../console/static/device.js"), "utf8");

class Element {
  value = "";
  children = [];
  classList = {toggle: (name, on) => {this[name] = on;}};
  setAttribute(name, value) { this[name] = value; }
  replaceChildren(...items) { this.children = items; }
  append(...items) { this.children.push(...items); }
  add(item) { this.children.push(item); }
  showModal() { this.open = true; }
  close() { this.open = false; this.onclose(); }
}

async function desk(fields = {}) {
  const nodes = {}, $ = id => nodes[id] ??= new Element();
  $("deviceReport").hidden = true;
  $("checkCount").textContent = "检查详情";
  const window = {}, actions = [];
  const data = {online:true, ip:"192.168.1.5", canChange:true, ...fields};
  let idle = true, timer;
  const document = {getElementById:$, createElement:() => new Element(), hasFocus:() => true};
  vm.runInNewContext(script, {
    window, document, AbortSignal, Option:class {}, clearTimeout(){}, setTimeout(fn){timer = fn;},
    async fetch(url, opts) {
      assert.equal(url, "/api/device");
      const {action} = JSON.parse(opts.body);
      actions.push(action);
      return {ok:true, json:async () => structuredClone(data)};
    },
  });
  const bar = window.attachDeviceBar(() => idle);
  await new Promise(resolve => setImmediate(resolve));
  return {$, actions, data, bar, refresh:() => timer(), drive(){idle = false; bar.updateLocks();}};
}

test("diagnostic rows never grade the connection or grant authority", async () => {
  const {$, actions, data, refresh} = await desk({
    action:"check", updated:1, canStart:true,
    checks:Array.from({length:15}, () => ({name:"扫描", state:"error", detail:"等待激光"})),
  });
  assert.equal($("deviceMessage").textContent, "车端在线");
  assert.equal($("deviceMessage").warn, false);
  assert.equal($("checkCount").textContent, "检查详情");
  assert.equal($("rosSwitch").disabled, false);
  $("deviceDetails").onclick();
  assert.equal($("deviceReport").hidden, false);
  assert.equal($("checkList").children[0].children[1].textContent, "等待激光");
  data.online = data.canStart = false;
  data.checks = [];
  await refresh();
  assert.equal($("deviceMessage").textContent, "等待车端连接");
  assert.equal($("rosSwitch").disabled, true);
  assert.deepEqual(actions, ["status","status"]);
});

test("no inspection in motion and an explicit inspection never starts ROS", async () => {
  const {$, actions, drive, bar} = await desk();
  assert.equal($("rosSwitch").textContent, "核对 ROS 状态");
  const check = $("rosSwitch").onclick();
  assert.equal(bar.changing(), false);
  await check;
  drive();
  assert.equal($("deviceCheck").disabled, true);
  $("deviceCheck").onclick();
  $("rosSwitch").onclick();
  assert.deepEqual(actions, ["status","check"]);
});

test("first wired selection requests local profiles only, then waits for confirmation", async () => {
  const {$, actions, drive} = await desk({ip:"", network:{
    interfaces:[{name:"eth0",type:"wired",connected:true}], profiles:[],
  }});
  await $("wiredConnect").onclick();
  assert.equal($("deviceInterface").value, "eth0");
  assert.equal($("deviceDialog").open, true);
  drive();
  assert.equal($("deviceDialog").open, false);
  assert.deepEqual(actions, ["status","interfaces"]);
});
