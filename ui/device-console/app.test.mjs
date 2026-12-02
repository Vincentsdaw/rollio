import { test } from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { createRequire } from 'node:module';
const require = createRequire(new URL('../web/package.json', import.meta.url));
const { JSDOM } = require('jsdom');
const html = readFileSync(new URL('./index.html', import.meta.url), 'utf8');
const script = readFileSync(new URL('./app.js', import.meta.url), 'utf8');
function fixture() {
  return { token: 'local-test-token', revision: 'version-1', config: '/local/config.toml', output: './output', collect_url: 'http://127.0.0.1:3000',
    bindings: { piper_left: 'can0', piper_right: 'can1', wrist_left: 'left-camera', wrist_right: 'right-camera', third_person: '/dev/video0' },
    inventory: { can: [], realsense: [], video: [], adb: [], errors: {}, scanned_at: null },
    verified: {}, processes: {}, logs: [{time:'10:00:00',message:'等待检测'}], job: null, vr_serial: null, vr_port: false };
}
async function mount(state = fixture()) {
  const dom = new JSDOM(html, {url: 'http://127.0.0.1:8766', runScripts:'outside-only'});
  const calls = [];
  dom.window.setTimeout = () => 1;
  dom.window.AbortSignal.timeout = () => undefined;
  dom.window.fetch = async (url, options) => {
    calls.push({url, options});
    if (url === '/api/action') {
      const payload = JSON.parse(options.body);
      if (payload.action === 'save') { state.bindings = payload.bindings; state.revision = 'version-2'; }
      state.job = {action:payload.action,status:'done'};
      return {ok:true,json: async () => ({accepted:true})};
    }
    return {ok:true,json:async () => structuredClone(state)};
  };
  dom.window.eval(script);
  await new Promise(resolve => setImmediate(resolve));
  return {dom, state, calls, $: id => dom.window.document.getElementById(id)};
}
function readyInventory(state) {
  state.inventory = {can:[{id:'can0',up:true,state:'ERROR-ACTIVE',bitrate:1000000},{id:'can1',up:true,state:'ERROR-ACTIVE',bitrate:1000000}],realsense:[{id:'left-camera'},{id:'right-camera'}],video:[{id:'/dev/video0'}],adb:[{id:'headset',state:'device'}],scanned_at:'10:01:00',errors:{}};
}
test('initial page never claims historical devices are currently ready', async () => {
  const {dom,$,calls} = await mount();
  assert.match($('piper_left-status').textContent,/等待检测/);
  assert.equal($('piper_left').value,'can0');
  assert.equal(dom.window.document.querySelector('[data-action="start_collect"]').disabled,true);
  assert.equal(calls.length,1);
  dom.window.close();
});
test('mapping edits survive polling and disable connection actions until saved', async () => {
  const state = fixture(); readyInventory(state);
  const {dom,$} = await mount(state);
  $('piper_left').value = 'can1';
  $('piper_left').dispatchEvent(new dom.window.Event('change'));
  await dom.window.eval('poll()');
  assert.equal($('piper_left').value,'can1');
  assert.match($('save-note').textContent,/请先保存/);
  assert.equal(dom.window.document.querySelector('[data-action="inspect"]').disabled,true);
  dom.window.close();
});
test('save completion updates revision, including an immediately completed job', async () => {
  const state = fixture(); readyInventory(state);
  const {dom,$,calls} = await mount(state);
  $('piper_left').value = 'can1'; $('piper_right').value = 'can0';
  await dom.window.eval('perform("save")');
  await dom.window.eval('perform("save")');
  assert.equal(JSON.parse(calls.filter(call => call.url === '/api/action')[1].options.body).revision,'version-2');
  assert.equal(dom.window.eval('dirty()'),false);
  assert.match($('save-note').textContent,/已保存/);
  assert.equal(calls.find(call => call.url === '/api/action').options.headers['X-Console-Token'],'local-test-token');
  dom.window.close();
});
test('unauthorized headset is visible but cannot connect', async () => {
  const state = fixture(); readyInventory(state); state.inventory.adb[0].state='unauthorized';
  const {dom,$} = await mount(state);
  assert.match($('vr-device').textContent,/请在头显中授权/);
  assert.equal(dom.window.document.querySelector('[data-action="connect_vr"]').disabled,true);
  dom.window.close();
});
test('connection failure disables all mutating actions', async () => {
  const {dom,$} = await mount();
  dom.window.fetch = async () => { throw new Error('offline'); };
  await dom.window.eval('poll()');
  assert.equal($('offline').hidden,false);
  assert.match($('offline').textContent,/连接中断/);
  assert.ok([...dom.window.document.querySelectorAll('button[data-action]')].every(button => button.disabled));
  dom.window.close();
});
test('hardware logs render as text without HTML injection', async () => {
  const state=fixture(); state.logs[0].message='<img src=x onerror="alert(1)">';
  const {dom,$}=await mount(state);
  assert.equal($('events').querySelector('img'),null);
  assert.match($('events').textContent,/<img/);
  dom.window.close();
});
test('running collection shows graceful stop and locks bindings', async () => {
  const state=fixture(); state.processes.collect={running:true,exit_code:null,log:'/tmp/log',tail:'running'};
  const {dom,$}=await mount(state);
  assert.equal($('collect-link').hidden,false);
  assert.equal($('piper_left').disabled,true);
  assert.equal(dom.window.document.querySelector('[data-action="stop_collect"]').hidden,false);
  assert.equal(dom.window.document.querySelector('[data-action="inspect"]').disabled,true);
  dom.window.close();
});
test('external config edits block actions until user reloads', async () => {
  const state=fixture(); readyInventory(state);
  const {dom,$}=await mount(state);
  $('arms-confirm').checked=true;
  state.revision='external-change'; state.bindings.piper_left='can2';
  await dom.window.eval('poll()');
  assert.match($('offline').textContent,/其他程序修改/);
  assert.equal(dom.window.document.querySelector('[data-action="inspect"]').disabled,true);
  assert.equal($('save').disabled,true);
  dom.window.close();
});
test('camera monitor follows standalone and collect lifecycles without reloading every poll', async () => {
  const state=fixture();
  const {dom,$}=await mount(state);
  assert.equal($('preview-frame').hasAttribute('src'),false);
  state.processes.preview={running:true,exit_code:null,log:'/tmp/preview',tail:''};
  await dom.window.eval('poll()');
  assert.equal($('preview-frame').getAttribute('src'),'/monitor?source=standalone');
  const set= $('preview-frame').setAttribute.bind($('preview-frame'));
  let changes=0;
  $('preview-frame').setAttribute=(...args)=>{changes++;set(...args);};
  await dom.window.eval('poll()');
  assert.equal(changes,0);
  state.processes.preview.running=false;
  state.processes.collect={running:true,exit_code:null,log:'/tmp/collect',tail:''};
  await dom.window.eval('poll()');
  assert.equal($('preview-frame').getAttribute('src'),'/monitor?source=collect');
  state.processes.collect.running=false;
  await dom.window.eval('poll()');
  assert.equal($('preview-frame').hidden,true);
  assert.equal($('preview-frame').hasAttribute('src'),false);
  dom.window.close();
});
